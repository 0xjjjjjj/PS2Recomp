#include "runtime/ee_scheduler.h"

#include "ps2_log.h"
#include "ps2_runtime_macros.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <vector>
#include <stdexcept>

extern int g_vifLogFrame; // [tmp] r3j window gate (defined in ps2_runtime.cpp / halogen src)
uint32_t Rcc2TargetTotal(uint32_t i); // [tmp] r4a: defined in ps2_runtime.cpp

void (*g_eeVblankHostHook)(uint64_t vsyncTick) = nullptr;
std::atomic<uint64_t> g_eeIdleNs{0};
// Host-clock vblank period in ns, set by a host that measured its display (0: 16667 us)
std::atomic<int64_t> g_eeHostVblankPeriodNs{0};
// Host-clock probes (FPLOG ftdist reads them): vblank fire past its deadline, pacing-wait oversleep
std::atomic<uint64_t> g_eeVblankLateNs{0}, g_eeVblankLateMaxNs{0}, g_eeVblankCount{0};
std::atomic<uint64_t> g_eePaceOverNs{0}, g_eePaceOverMaxNs{0}, g_eePaceWaits{0};
// Host-clock mode: steady_clock ns of the next vblank's deadline (the window host phase-locks it)
std::atomic<int64_t> g_eeVblankNextNs{0};
// FPLOG gtime (item 52): guest cycles by source, EE thread only; on while g_eeGtPc is set
uint64_t g_eeGtGen = 0, g_eeGtIdle = 0, g_eeGtCatch = 0, g_eeGtPaceN = 0, g_eeGtPaceNs = 0;
uint32_t *g_eeGtPc = nullptr;      // charged cycles by guest pc, (pc & 0x1ffffff) >> 2
uint32_t *g_eeGtPacePc = nullptr;  // pace waits by the running thread's pc, same index

namespace ps2host
{
void sleepPrecise(std::chrono::nanoseconds d); // HostWait.cpp
std::chrono::steady_clock::time_point now();   // HostWait.cpp: steady_clock::now(), cheaper on Windows
}

namespace
{
    void maxInto(std::atomic<uint64_t> &m, uint64_t v)
    {
        uint64_t cur = m.load(std::memory_order_relaxed);
        while (v > cur && !m.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {}
    }

    // Timed wait on the event cv. Windows: mingw's timed waits go through the coarse system clock
    // and wake up to 15.6 ms late (late vblanks), so wait in short precise sleeps instead.
    template <class Pred>
    bool waitEventsUntil(std::condition_variable &cv, std::unique_lock<std::mutex> &lock,
                         std::chrono::steady_clock::time_point deadline, Pred pred)
    {
#ifdef _WIN32
        if (deadline == std::chrono::steady_clock::time_point::max())
        {
            cv.wait(lock, pred);
            return true;
        }
        for (;;)
        {
            if (pred()) return true;
            const auto now = ps2host::now();
            if (now >= deadline) return false;
            lock.unlock();
            ps2host::sleepPrecise(std::min<std::chrono::nanoseconds>(deadline - now, std::chrono::microseconds(500)));
            lock.lock();
        }
#else
        return cv.wait_until(lock, deadline, pred);
#endif
    }
    struct EeIdleTimer // adds its lifetime to g_eeIdleNs
    {
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        ~EeIdleTimer()
        {
            g_eeIdleNs.fetch_add(uint64_t((std::chrono::steady_clock::now() - t0).count()),
                                 std::memory_order_relaxed);
        }
    };
}

bool eeDeterministicMode()
{
    static const bool enabled = std::getenv("HALOGEN_DET") != nullptr;
    return enabled;
}

static uint64_t g_hostClockVblanks = 0; // EE-thread only
// Context whose COP0 Count tracks m_eeCycle while it runs (host-clock mode only).
static R5900Context *g_hostClockCountCtx = nullptr;

static inline void gtCharge(uint32_t cycles) noexcept
{
    g_eeGtGen += cycles;
    if (g_hostClockCountCtx != nullptr)
        g_eeGtPc[(g_hostClockCountCtx->pc & 0x1ffffffu) >> 2] += cycles;
}

int eeHostClockMode()
{
    // HALOGEN_HOSTCLOCK=1: vblanks at 60 Hz wall time, EE clock caught up; =2 also unthrottled.
    static const int mode = []()
    {
        const char *v = std::getenv("HALOGEN_HOSTCLOCK");
        if (v == nullptr || eeDeterministicMode() || v[0] == '\0' || v[0] == '0')
            return 0;
        return v[0] == '2' ? 2 : 1;
    }();
    // HALOGEN_HOSTCLOCK_FROM=V: stay off until vblank V, so pad scripts timed with the mode off still apply.
    static const uint64_t from = []() -> uint64_t
    {
        const char *v = std::getenv("HALOGEN_HOSTCLOCK_FROM");
        return v != nullptr ? std::strtoull(v, nullptr, 10) : 0ull;
    }();
    return (from == 0u || g_hostClockVblanks >= from) ? mode : 0;
}

namespace
{
    // HALOGEN_EE_CYCLE_RATE=P: host-clock mode charges P% of generated code (default 50, 100: off)
    uint32_t hostClockCycleRateQ16()
    {
        static const uint32_t q = []() -> uint32_t
        {
            const char *v = std::getenv("HALOGEN_EE_CYCLE_RATE");
            const long p = v != nullptr ? std::strtol(v, nullptr, 10) : 50;
            return p > 0 && p < 100 ? uint32_t(p * 65536 / 100) : 0u;
        }();
        return q;
    }

    // Interpreting the IOP for a whole vblank of catch-up costs more than the EE frame itself.
    uint64_t hostClockIopCatchUpCycles()
    {
        static const uint64_t cycles = []() -> uint64_t
        {
            const char *v = std::getenv("HALOGEN_HC_IOP"); // EE cycles; 0 = full catch-up
            return v != nullptr ? std::strtoull(v, nullptr, 10) : 1228800ull;
        }();
        return cycles;
    }

    constexpr int KE_OK = 0;
    constexpr int KE_ERROR = -1;
    constexpr int KE_ILLEGAL_PRIORITY = -403;
    constexpr int KE_ILLEGAL_THID = -406;
    constexpr int KE_UNKNOWN_THID = -407;
    constexpr int KE_UNKNOWN_SEMID = -408;
    constexpr int KE_UNKNOWN_EVFID = -409;
    constexpr int KE_DORMANT = -413;
    constexpr int KE_NOT_DORMANT = -414;
    constexpr int KE_NOT_SUSPEND = -415;
    constexpr int KE_NOT_WAIT = -416;
    constexpr int KE_RELEASE_WAIT = -418;
    constexpr int KE_SEMA_ZERO = -419;
    constexpr int KE_SEMA_OVF = -420;
    constexpr int KE_EVF_COND = -421;
    constexpr int KE_WAIT_DELETE = -425;

    constexpr uint32_t WEF_OR = 0x01u;
    constexpr uint32_t WEF_CLEAR = 0x10u;
    constexpr uint32_t WEF_CLEAR_ALL = 0x20u;
    constexpr auto kVBlankPeriod = std::chrono::microseconds(16667);
    constexpr auto kVBlankDuration = std::chrono::microseconds(500);
    constexpr uint64_t kAlarmTickMicroseconds = 64u;
    constexpr uint32_t kDebugPublishDispatchInterval = 4096u;

    // [tmp] r3i: interrupt-delivery probe for round 3 item 2 (HALOGEN_R3I=1).
    bool r3iTraceEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R3I") != nullptr;
        return enabled;
    }

    // [tmp] r3j: timestamped IRQ timeline probe (HALOGEN_R3J=1).
    bool r3jTraceEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R3J") != nullptr;
        return enabled;
    }

    // [tmp] r3q: thread block/wake reason logging (HALOGEN_R3Q=1).
    bool r3qTraceEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R3Q") != nullptr;
        return enabled;
    }

    // [tmp] r4a (round 4 item 1): EE-clock vs wall-time probe (HALOGEN_R4A=1).
    // Prints m_eeCycle, delivered VBLANKs and host microseconds every 65536 run()
    // iterations so the charge model can be checked against cycles per second.
    bool r4aProbeEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R4A") != nullptr;
        return enabled;
    }

    // [tmp] r3n: slow-dispatch meter (HALOGEN_R3N=1).
    bool r3nTraceEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R3N") != nullptr;
        return enabled;
    }

    // [tmp] r3m: waitForEvent timing probe (HALOGEN_R3M=1).
    bool r3mTraceEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R3M") != nullptr;
        return enabled;
    }

    // [tmp] r3l: idle wall-clock charging experiment (HALOGEN_R3L=1).
    bool r3lIdleChargeEnabled()
    {
        static const bool enabled = std::getenv("HALOGEN_R3L") != nullptr;
        return enabled;
    }

    // [tmp] r3k (round 3 item 3 A5): host-paced vblank experiment. The vblank
    // chain's cycle deadlines only come due when m_eeCycle advances, and the
    // virtual clock lags wall time ~19x while the engine blocks on semas
    // (run item3a4b: 3.1 vblank/s instead of 60). With HALOGEN_R3K=1,
    // VBlankStart/VBlankEnd events are processed at their host deadline even
    // when their cycle deadline is in the future.
    bool r3kVblankHostPaced()
    {
        static const bool enabled = std::getenv("HALOGEN_R3K") != nullptr;
        return enabled;
    }

    // item 5a turbo (owner-approved 2026-12-24): deliver the VBlank chain from
    // guest EE cycles alone - no wall-clock gate, no real-time re-anchor - so a
    // headless run can outrun 60 Hz. HALOGEN_TURBO unset = old real-time-paced
    // behaviour; =N chains the vblank period N times shorter in charged EE
    // cycles, fast-forwarding the guest up to Nx. The event's hostDeadline is a
    // deadlock guard only (now + 8 periods): if the guest freezes with its
    // cycles behind, vblanks still trickle out instead of hanging threads that
    // block on the vsync semaphore.
    int turboVblankScale()
    {
        static const int scale = []()
        {
            const char *v = std::getenv("HALOGEN_TURBO");
            if (v == nullptr)
                return 1;
            int n = 0;
            for (const char *c = v; *c >= '0' && *c <= '9'; ++c)
                n = n * 10 + (*c - '0');
            return n < 1 ? 1 : n;
        }();
        return scale;
    }

    bool turboVblankEnabled()
    {
        static const char *raw = std::getenv("HALOGEN_TURBO");
        return raw != nullptr;
    }

    constexpr uint64_t microsecondsToEeCycles(uint64_t microseconds)
    {
        return (microseconds * EeScheduler::kEeClockHz + 999999ull) / 1000000ull;
    }

    std::chrono::nanoseconds eeCyclesToHostDuration(uint64_t cycles)
    {
        constexpr uint64_t kNanosecondsPerSecond = 1000000000ull;
        const uint64_t wholeSeconds = cycles / EeScheduler::kEeClockHz;
        const uint64_t remainingCycles = cycles % EeScheduler::kEeClockHz;
        const uint64_t remainingNanoseconds = (remainingCycles * kNanosecondsPerSecond + EeScheduler::kEeClockHz - 1u) / EeScheduler::kEeClockHz;
        return std::chrono::seconds(wholeSeconds) + std::chrono::nanoseconds(remainingNanoseconds);
    }

    constexpr uint64_t kVBlankPeriodCycles = microsecondsToEeCycles(16667u);
    constexpr uint64_t kVBlankDurationCycles = microsecondsToEeCycles(500u);

    // item 5a: the vblank chain period under turbo (charged cycles per event).
    uint64_t vblankPeriodCycles()
    {
        const int scale = turboVblankScale();
        return scale > 1 ? kVBlankPeriodCycles / static_cast<uint64_t>(scale)
                         : kVBlankPeriodCycles;
    }
    constexpr uint64_t kAlarmTickCycles = microsecondsToEeCycles(kAlarmTickMicroseconds);

    template <typename Map>
    int allocatePositiveId(int &nextId, const Map &objects)
    {
        const int first = std::max(1, nextId);
        int candidate = first;
        do
        {
            if (!objects.contains(candidate))
            {
                nextId = (candidate == std::numeric_limits<int>::max()) ? 1 : candidate + 1;
                return candidate;
            }
            candidate = (candidate == std::numeric_limits<int>::max()) ? 1 : candidate + 1;
        } while (candidate != first);
        return 0;
    }
}

EeScheduler::EeScheduler(PS2Runtime &runtime)
    : m_runtime(runtime)
{
}

EeScheduler::~EeScheduler()
{
    requestStop();
}

void EeScheduler::reset(uint8_t *rdram, const R5900Context &mainContext)
{
    m_executorThread = std::this_thread::get_id();
    m_rdram = rdram;
    m_readyQueues = {};
    m_threads.clear();
    m_semaphores.clear();
    m_eventFlags.clear();
    m_alarms.clear();
    m_intcHandlers.clear();
    m_dmacHandlers.clear();
    m_nextThreadId = kFirstThreadId;
    m_nextInvocationThreadId = -1;
    m_nextSemaphoreId = 1;
    m_nextEventFlagId = 1;
    m_nextAlarmId = 1;
    m_nextIntcHandlerId = 1;
    m_nextDmacHandlerId = 1;
    m_intcHeadOrder = 0;
    m_intcTailOrder = 1000;
    m_dmacHeadOrder = 0;
    m_dmacTailOrder = 1000;
    m_enabledIntcMask = 0xFFFFFFFFu;
    m_enabledDmacMask = 0xFFFFFFFFu;
    m_currentThreadId = 0;
    m_rescheduleRequested = false;
    m_timeSliceExpired = false;
    m_insideInterrupt = false;
    m_pendingEeTimerInterrupts = 0u;
    m_eeCycle = 0u;
    m_iopPendingEeCycles = 0u;
    m_sliceEndCycle = kDefaultTimeSliceCycles;
    m_stopRequested.store(false, std::memory_order_release);
    m_checkpointPending.store(false, std::memory_order_release);
    m_debugPublishCountdown = 0u;
    {
        std::lock_guard lock(m_eventMutex);
        m_events.clear();
        m_deadlines.clear();
        m_pendingInvocations.clear();
    }
    m_eventSequence = 0;
    m_invocationSequence = 0;
    m_vsyncTick = 0;
    m_vsyncFlagAddress = 0;
    m_vsyncTickAddress = 0;
    m_gsVSyncCallback = 0;
    m_gsVSyncCallbackGp = 0;
    m_gsVSyncCallbackSp = 0;
    m_runtime.memory().gs().vsyncTick.store(0u, std::memory_order_release);
    m_runtime.memory().resetEeTimers();

    GuestThread main{};
    main.id = kMainThreadId;
    main.context = mainContext;
    main.entry = mainContext.pc;
    // $sp is live execution state, not the stable initial stack descriptor
    // returned by ReferThreadStatus. SetupThread records that metadata.
    main.stack = 0u;
    main.gp = getRegU32(&mainContext, 28);
    main.initialPriority = 0;
    main.currentPriority = 0;
    main.status = EeThreadStatus::Ready;
    m_threads.emplace(main.id, std::move(main));
    m_readyQueues[0].push_back(kMainThreadId);
    scheduleEvent(m_eeCycle + vblankPeriodCycles(), // item 5a: turbo-scaled
                  std::chrono::steady_clock::now() + kVBlankPeriod,
                  EeEvent{EeEventType::VBlankStart, 0, 0},
                  turboVblankEnabled() ? std::chrono::steady_clock::now() + 8 * kVBlankPeriod
                                       : std::chrono::steady_clock::time_point{});
    publishSnapshot();
}

void EeScheduler::run()
{
    assertExecutor();
    m_running.store(true, std::memory_order_release);
    // [tmp] r3k: localize the run item3a5 stall (host-paced vblank froze
    // m_eeCycle at 0): capped progress prints.
    if (r3kVblankHostPaced())
        std::cerr << "[tmp] r3k RUN enter" << std::endl;
    int r3kIdlePrints = 0;
    int r3kRunPrints = 0;

    unsigned long long r4aN = 0;
    const bool r4aOn = r4aProbeEnabled();
    const auto r4aStart = std::chrono::steady_clock::now();
    // [tmp] r4b (round 4 item 1): split host time inside run() into guest-call,
    // blocked-wait and scheduler bookkeeping, so a slow phase can be told apart
    // from an emulator that is simply waiting for a hardware event.
    unsigned long long r4bCallUs = 0, r4bWaitUs = 0;
    unsigned long long r4bCalls = 0, r4bWaits = 0, r4bCallMax = 0;
    // [tmp] r4c: host microseconds per call site, so the slow phase can be
    // attributed to the guest functions that eat it (top entries printed).
    std::map<uint32_t, unsigned long long> r4cPcUs;
    long long r4bLastUs = 0; // [tmp] r4b: previous interval's wall timestamp
    const auto r4bUs = [](const std::chrono::steady_clock::time_point &a,
                          const std::chrono::steady_clock::time_point &b) -> long long {
        return std::chrono::duration_cast<std::chrono::microseconds>(b - a).count();
    };
    while (!m_stopRequested.load(std::memory_order_acquire))
    {
        if (r4aOn && ((++r4aN & 0x1FFFu) == 0u))
        {
            const long long r4aUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                        std::chrono::steady_clock::now() - r4aStart).count();
            const GuestThread *r4aTh = currentThread();
            std::cerr << "[tmp] r4a EE us=" << r4aUs << " cyc=" << m_eeCycle
                      << " vblank=" << m_r4aVblanks.load(std::memory_order_relaxed)
                      << " cycPerSec=" << (r4aUs > 0 ? (long long)m_eeCycle * 1000000 / r4aUs : 0)
                      << " dispatches=" << r4aN
                      << " engineFrames=" << Rcc2TargetTotal(0) // [tmp] r4a
                      << " callUs=" << r4bCallUs << " waitUs=" << r4bWaitUs
                      << " otherUs=" << (r4aUs - r4bLastUs - (long long)r4bCallUs
                                         - (long long)r4bWaitUs)
                      << " calls=" << r4bCalls
                      << " waits=" << r4bWaits << " callMaxUs=" << r4bCallMax; // [tmp] r4b
            { // [tmp] r4c: top 6 call sites by host time this interval
                std::vector<std::pair<unsigned long long, uint32_t>> r4cTop;
                r4cTop.reserve(r4cPcUs.size());
                for (const auto &kv : r4cPcUs)
                    r4cTop.emplace_back(kv.second, kv.first);
                std::sort(r4cTop.begin(), r4cTop.end(),
                          [](const auto &a, const auto &b) { return a.first > b.first; });
                for (std::size_t i = 0; i < r4cTop.size() && i < 6u; ++i)
                    std::cerr << " site=0x" << std::hex << r4cTop[i].second << std::dec
                              << ":" << r4cTop[i].first;
            }
            if (r4aTh != nullptr)
                std::cerr << " thr" << r4aTh->id << "=st" << (int)r4aTh->status
                          << ",pc0x" << std::hex << r4aTh->context.pc << std::dec;
            std::cerr << std::endl;
            r4bCallUs = r4bWaitUs = 0;
            r4bCalls = r4bWaits = r4bCallMax = 0;
            r4cPcUs.clear();
            r4bLastUs = r4aUs;
        }
        processPendingEvents();
        if (m_quiescentCallback) // item 39n: halogen savestate save point
        {
            std::function<void()> quiescent;
            {
                std::lock_guard<std::mutex> lock(m_quiescentMutex);
                quiescent = std::move(m_quiescentCallback);
                m_quiescentCallback = nullptr;
            }
            if (quiescent)
            {
                try
                {
                    quiescent();
                }
                catch (const std::exception &e)
                {
                    std::cerr << "[EeScheduler] quiescent callback threw: " << e.what() << std::endl;
                }
            }
        }
        if (r3kVblankHostPaced() && r3kRunPrints < 20 && (++r3kRunPrints % 4) == 0)
            std::cerr << "[tmp] r3k LOOP cur=" << m_currentThreadId
                      << " cyc=" << m_eeCycle << std::endl;
        if (m_stopRequested.load(std::memory_order_acquire))
        {
            break;
        }

        if (m_currentThreadId == 0)
        {
            GuestThread *next = selectReady();
            if (!next && m_pendingInvocations.empty())
            {
                if (r3kVblankHostPaced() && r3kIdlePrints < 5)
                {
                    ++r3kIdlePrints;
                    std::cerr << "[tmp] r3k IDLE cyc=" << m_eeCycle << std::endl;
                }
                copyMainContextToRuntime();
                publishIdleDebugContext();
                publishSnapshot();
                { // [tmp] r4b: host time blocked with no runnable thread
                    const auto r4bW0 = r4aOn ? ps2host::now() : std::chrono::steady_clock::time_point{};
                    waitForEvent();
                    const long long wUs = r4aOn ? r4bUs(r4bW0, ps2host::now()) : 0;
                    r4bWaitUs += (unsigned long long)(wUs > 0 ? wUs : 0);
                    ++r4bWaits;
                }
                continue;
            }
            if (next)
            {
                makeRunning(*next);
            }
            else
            {
                GuestThread *owner = &acquireInvocationThread();
                GuestInvocation invocation = std::move(m_pendingInvocations.front());
                m_pendingInvocations.pop_front();
                owner->status = EeThreadStatus::Running;
                m_currentThreadId = owner->id;
                renewTimeSlice();
                if (getRegU32(&invocation.context, 29) == 0u)
                {
                    SET_GPR_U32(&invocation.context, 29, invocationStackTop());
                }
                owner->invocations.push_back(std::move(invocation));
            }
        }

        GuestThread *running = currentThread();
        assert(running != nullptr);
        if (running->resumeCompletion)
        {
            auto completion = std::move(running->resumeCompletion);
            running->resumeCompletion = {};
            try
            {
                completion(running->activeContext());
            }
            catch (const EeDispatcherTransfer &)
            {
            }
            if (m_currentThreadId == 0)
            {
                continue;
            }
        }
        R5900Context &context = running->activeContext();
        if (m_debugPublishCountdown == 0u)
        {
            copyMainContextToRuntime();
            publishSnapshot();
            m_debugPublishCountdown = kDebugPublishDispatchInterval - 1u;
        }
        else
        {
            --m_debugPublishCountdown;
        }

        publishDebugContext(context);

        if (context.pc == 0u)
        {
            if (!running->invocations.empty())
            {
                GuestInvocation completed = std::move(running->invocations.back());
                running->invocations.pop_back();
                if (completed.onComplete)
                {
                    try
                    {
                        completed.onComplete(completed.context, running->activeContext());
                    }
                    catch (const EeDispatcherTransfer &)
                    {
                    }
                }
                continue;
            }
            // Returning from the entry point is a normal exit, but a null call or corrupt $ra lands here too.
            if (running->id > 0)
                std::cerr << "[EeScheduler] thread " << running->id << " reached pc=0 from branch_pc=0x" << std::hex
                      << context.branch_pc << " ra=0x" << getRegU32(&context, 31) << std::dec
                      << "; treating as thread exit" << std::endl;
            makeDormant(*running);
            m_currentThreadId = 0;
            copyMainContextToRuntime();
            publishIdleDebugContext();
            publishSnapshot();
            continue;
        }

        if (!m_pendingInvocations.empty() && running->invocations.empty())
        {
            GuestInvocation invocation = std::move(m_pendingInvocations.front());
            m_pendingInvocations.pop_front();
            if (getRegU32(&invocation.context, 29) == 0u)
            {
                SET_GPR_U32(&invocation.context, 29, invocationStackTop());
            }
            running->invocations.push_back(std::move(invocation));
            continue;
        }

        if (!m_runtime.hasFunction(context.pc))
        {
            if (!running->invocations.empty())
            {
                context.pc = 0u;
            }
            else
            {
                m_runtime.reportMissingFunction(m_rdram,
                                                &context,
                                                context.pc,
                                                context.pc,
                                                PS2Runtime::GuestBranchKind::DirectJump,
                                                "EE scheduler");
                makeDormant(*running);
                m_currentThreadId = 0;
            }
            continue;
        }
        PS2Runtime::RecompiledFunction function = m_runtime.lookupFunction(context.pc);

        if (checkpointDue(kGuestDispatchCycles))
        {
            continue;
        }

        try
        {
            m_insideInterrupt = !running->invocations.empty() && running->invocations.back().kind == GuestInvocationKind::Interrupt;
            m_guestExecuting.store(true, std::memory_order_release);
            // [tmp] r3n (round 3 item 3 A8): per-dispatch wall-time meter. Any
            // guest call over 5 ms is printed with its pc, window-gated to
            // guest frames 4700-5800, capped 300 - names whatever eats the
            // ~0.32 s between vblanks during the crawl (run item3a7: the EE
            // thread is NOT in waitForEvent; something else holds it).
            const uint32_t r3nPC = context.pc; // [tmp] r3n: pre-call pc (post-call it is gone)
            const bool r4Time = r4aOn || r3nTraceEnabled(); // [tmp] r4b/r3n timers only when printed
            const auto r3nStart = r4Time ? ps2host::now() : std::chrono::steady_clock::time_point{};
            const auto r4bC0 = r3nStart; // [tmp] r4b
            if (eeHostClockMode() != 0)
            {
                context.cop0_count = static_cast<uint32_t>(m_eeCycle);
                g_hostClockCountCtx = &context;
            }
            function(m_rdram, &context, &m_runtime);
            g_hostClockCountCtx = nullptr;
            const long long r4bCUs = r4Time ? r4bUs(r4bC0, ps2host::now()) : 0; // [tmp] r4b
            r4bCallUs += (unsigned long long)(r4bCUs > 0 ? r4bCUs : 0); // [tmp] r4b
            ++r4bCalls;                                                 // [tmp] r4b
            if ((unsigned long long)r4bCUs > r4bCallMax)               // [tmp] r4b
                r4bCallMax = (unsigned long long)r4bCUs;
            if (r4bCUs > 200)                                          // [tmp] r4c
                r4cPcUs[r3nPC] += (unsigned long long)r4bCUs;
            m_guestExecuting.store(false, std::memory_order_release);
            m_insideInterrupt = false;
            if (r3nTraceEnabled() && g_vifLogFrame >= 4700 && g_vifLogFrame <= 5800)
            {
                const long long r3nUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                            std::chrono::steady_clock::now() - r3nStart).count();
                if (r3nUs > 1000)
                {
                    static unsigned long long r3nN = 0;
                    if (r3nN < 2000u)
                    {
                        ++r3nN;
                        std::cerr << "[tmp] r3n SLOW us=" << r3nUs << " pc=0x" << std::hex
                                  << r3nPC << std::dec << " thread=" << running->id
                                  << std::endl;
                    }
                }
            }
        }
        catch (const EeDispatcherTransfer &)
        {
            g_hostClockCountCtx = nullptr;
            m_guestExecuting.store(false, std::memory_order_release);
            m_insideInterrupt = false;
        }
        catch (...)
        {
            g_hostClockCountCtx = nullptr;
            m_guestExecuting.store(false, std::memory_order_release);
            m_running.store(false, std::memory_order_release);
            publishSnapshot();
            throw;
        }

        processPendingEvents();
        if (m_rescheduleRequested && m_currentThreadId != 0)
        {
            GuestThread *preempted = currentThread();
            assert(preempted != nullptr);
            enqueueReady(*preempted, !m_timeSliceExpired);
            m_currentThreadId = 0;
            m_rescheduleRequested = false;
            m_timeSliceExpired = false;
        }
    }

    m_guestExecuting.store(false, std::memory_order_release);
    m_running.store(false, std::memory_order_release);
    copyMainContextToRuntime();
    publishSnapshot();
}

void EeScheduler::requestStop()
{
    m_stopRequested.store(true, std::memory_order_release);
    m_checkpointPending.store(true, std::memory_order_release);
    m_eventCv.notify_all();
}

void EeScheduler::postEvent(EeEvent event)
{
    if (event.type == EeEventType::Stop)
    {
        requestStop();
        return;
    }

    {
        std::lock_guard lock(m_eventMutex);
        m_events.push_back(event);
        m_checkpointPending.store(true, std::memory_order_release);
    }
    m_eventCv.notify_one();
}

bool EeScheduler::checkpointDue(uint32_t cycles) noexcept
{
    if (m_cycleRateQ16 != 0u)
        cycles = rateCycles(cycles);
    if (g_eeGtPc != nullptr)
        gtCharge(cycles);
    if (cycles != 0u)
        advanceGuestCycles(cycles);
    if (m_iopPendingEeCycles >= kIopBatchEeCycles)
    {
        flushIopCycles();
    }

    if (m_checkpointPending.load(std::memory_order_acquire) ||
        m_stopRequested.load(std::memory_order_acquire))
    {
        return true;
    }

    const uint64_t nextEventCycle = m_nextDeadlineCycle.load(std::memory_order_acquire);
    if (nextEventCycle != 0u && m_eeCycle >= nextEventCycle)
    {
        m_checkpointPending.store(true, std::memory_order_release);
        return true;
    }

    if (m_eeCycle < m_sliceEndCycle)
    {
        return false;
    }

    const GuestThread *running = currentThread();
    if (running != nullptr && hasReadyAtOrAbovePriority(running->currentPriority))
    {
        m_rescheduleRequested = true;
        m_timeSliceExpired = true;
        return true;
    }

    renewTimeSlice();
    return false;
}

void EeScheduler::accountCycles(uint32_t cycles) noexcept
{
    advanceGuestCycles(cycles);
    flushIopCycles();
}

// Charge for guest work the recompiler already counted (round 4 item 1).
// Unlike accountCycles() this never forces an IOP flush: checkpointDue() does
// that once enough EE time has piled up, and generated code charges on every
// function entry.
void EeScheduler::chargeCycles(uint32_t cycles) noexcept
{
    if (m_cycleRateQ16 != 0u)
        cycles = rateCycles(cycles);
    if (g_eeGtPc != nullptr)
        gtCharge(cycles);
    if (cycles != 0u)
        advanceGuestCycles(cycles);
    if (m_iopPendingEeCycles >= kIopBatchEeCycles)
    {
        flushIopCycles();
    }
}

// Host-clock mode: generated code is charged this share of its instruction count (EE overclock).
uint32_t EeScheduler::rateCycles(uint32_t cycles) noexcept
{
    const uint64_t a = uint64_t(cycles) * m_cycleRateQ16 + m_cycleRateAcc;
    m_cycleRateAcc = uint32_t(a & 0xffffu);
    return uint32_t(a >> 16);
}

void EeScheduler::advanceGuestCycles(uint32_t cycles) noexcept
{
    const uint64_t elapsed = std::max<uint64_t>(1u, cycles);
    m_eeCycle += elapsed;
    m_pendingEeTimerInterrupts |= m_runtime.memory().advanceEeTimers(elapsed);
    m_iopPendingEeCycles += elapsed;
    if (g_hostClockCountCtx != nullptr)
        g_hostClockCountCtx->cop0_count = static_cast<uint32_t>(m_eeCycle);
    if (m_pendingEeTimerInterrupts != 0u)
    {
        m_checkpointPending.store(true, std::memory_order_release);
    }
}

void EeScheduler::flushIopCycles() noexcept
{
    if (m_iopPendingEeCycles == 0u)
    {
        return;
    }
    const uint64_t pending = m_iopPendingEeCycles;
    m_iopPendingEeCycles = 0u;
    m_runtime.advanceIopEeCycles(pending);
}

bool EeScheduler::isExecutingGuest() const noexcept
{
    return m_guestExecuting.load(std::memory_order_acquire);
}

void EeScheduler::setupCurrentThread(uint32_t stack, uint32_t stackSize, uint32_t gp)
{
    assertExecutor();
    GuestThread *target = currentThread();
    if (!target)
    {
        return;
    }

    target->stack = stack;
    target->stackSize = stackSize;
    target->gp = gp;
    publishSnapshot();
}

int EeScheduler::createThread(const EeThreadCreateParams &params)
{
    assertExecutor();
    if (params.priority < 1 || params.priority >= kPriorityCount)
    {
        return KE_ILLEGAL_PRIORITY;
    }

    const int id = allocateThreadId();
    if (id == 0)
    {
        return KE_ERROR;
    }

    GuestThread thread{};
    thread.id = id;
    thread.entry = params.entry;
    thread.stack = params.stack;
    thread.stackSize = params.stackSize;
    thread.gp = params.gp;
    thread.attr = params.attr;
    thread.option = params.option;
    thread.initialPriority = params.priority;
    thread.currentPriority = params.priority;
    thread.status = EeThreadStatus::Dormant;
    m_threads.emplace(id, std::move(thread));
    publishSnapshot();
    return id;
}

int EeScheduler::deleteThread(int id, uint32_t &ownedStack)
{
    assertExecutor();
    ownedStack = 0;
    if (id <= kMainThreadId)
    {
        return KE_ILLEGAL_THID;
    }
    auto it = m_threads.find(id);
    if (it == m_threads.end())
    {
        return KE_UNKNOWN_THID;
    }
    if (it->second.status != EeThreadStatus::Dormant)
    {
        return KE_NOT_DORMANT;
    }
    if (it->second.ownsStack)
    {
        ownedStack = it->second.stack;
    }
    m_threads.erase(it);
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::startThread(int id, uint32_t arg, const R5900Context &caller, bool interruptSafe)
{
    assertExecutor();
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status != EeThreadStatus::Dormant)
    {
        return KE_NOT_DORMANT;
    }

    target->context = R5900Context{};
    target->context.pc = target->entry;
    target->arg = arg;
    target->suspendCount = 0;
    target->wakeupCount = 0;
    target->wait = {};
    SET_GPR_U32(&target->context, 4, arg);
    SET_GPR_U32(&target->context, 28, target->gp != 0u ? target->gp : getRegU32(&caller, 28));
    const uint32_t stackTop = target->stack != 0u
                                  ? (target->stack + target->stackSize) & ~0xFu
                                  : getRegU32(&caller, 29);
    SET_GPR_U32(&target->context, 29, stackTop);
    SET_GPR_U32(&target->context, 31, 0u);
    enqueueReady(*target);
    requestPreemptionIfHigher(*target, interruptSafe);
    publishSnapshot();
    return KE_OK;
}

[[noreturn]] void EeScheduler::exitCurrent(bool deleteThreadRecord)
{
    g_hostClockCountCtx = nullptr; // the context may move or die before the transfer
    assertExecutor();
    GuestThread *exiting = currentThread();
    assert(exiting != nullptr);
    const int id = exiting->id;
    const uint32_t ownedStack = deleteThreadRecord && exiting->ownsStack ? exiting->stack : 0u;
    makeDormant(*exiting);
    m_currentThreadId = 0;
    if (deleteThreadRecord && id != kMainThreadId)
    {
        m_threads.erase(id);
    }
    if (ownedStack != 0u)
    {
        m_runtime.guestFree(ownedStack);
    }
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

int EeScheduler::terminateThread(int id, uint32_t &ownedStack, bool interruptSafe)
{
    assertExecutor();
    ownedStack = 0;
    if (id == 0 || id == m_currentThreadId)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status == EeThreadStatus::Dormant)
    {
        return KE_DORMANT;
    }
    if (target->ownsStack)
    {
        ownedStack = target->stack;
        target->ownsStack = false;
    }
    makeDormant(*target);
    (void)interruptSafe;
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::suspendThread(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0)
    {
        id = m_currentThreadId;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status == EeThreadStatus::Dormant)
    {
        return KE_DORMANT;
    }

    ++target->suspendCount;
    switch (target->status)
    {
    case EeThreadStatus::Running:
        target->status = EeThreadStatus::Suspended;
        m_currentThreadId = 0;
        m_rescheduleRequested = true;
        break;
    case EeThreadStatus::Ready:
        removeReady(*target);
        target->status = EeThreadStatus::Suspended;
        break;
    case EeThreadStatus::Waiting:
        target->status = EeThreadStatus::WaitingSuspended;
        break;
    case EeThreadStatus::WaitingSuspended:
    case EeThreadStatus::Suspended:
        break;
    case EeThreadStatus::Dormant:
        break;
    }
    if (interruptSafe && m_insideInterrupt)
    {
        m_rescheduleRequested = true;
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::resumeThread(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->suspendCount == 0)
    {
        return KE_NOT_SUSPEND;
    }
    --target->suspendCount;
    if (target->suspendCount != 0)
    {
        return KE_OK;
    }
    if (target->status == EeThreadStatus::WaitingSuspended)
    {
        target->status = EeThreadStatus::Waiting;
    }
    else if (target->status == EeThreadStatus::Suspended)
    {
        enqueueReady(*target);
        requestPreemptionIfHigher(*target, interruptSafe);
    }
    publishSnapshot();
    return KE_OK;
}

void EeScheduler::sleepCurrent()
{
    assertExecutor();
    GuestThread *self = currentThread();
    assert(self != nullptr);
    if (self->wakeupCount != 0u)
    {
        --self->wakeupCount;
        // The EE kernel's SleepThread returns the caller's thread id.
        setReturnS32(&self->activeContext(), self->id);
        return;
    }
    blockCurrent(EeWaitState{EeWaitReason::Sleep, std::monostate{}});
}

int EeScheduler::wakeupThread(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0 || id == m_currentThreadId)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status == EeThreadStatus::Dormant)
    {
        return KE_DORMANT;
    }
    if ((target->status == EeThreadStatus::Waiting || target->status == EeThreadStatus::WaitingSuspended) &&
        target->wait.reason == EeWaitReason::Sleep)
    {
        makeReady(*target, target->id, interruptSafe);
    }
    else
    {
        ++target->wakeupCount;
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::cancelWakeup(int id)
{
    assertExecutor();
    if (id == 0)
    {
        id = m_currentThreadId;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    const int old = static_cast<int>(target->wakeupCount);
    target->wakeupCount = 0;
    publishSnapshot();
    return old;
}

int EeScheduler::changePriority(int id, int priority, bool interruptSafe, int &oldPriority)
{
    assertExecutor();
    if (priority < 1 || priority >= kPriorityCount)
    {
        return KE_ILLEGAL_PRIORITY;
    }
    if (id == 0)
    {
        id = m_currentThreadId;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    oldPriority = target->currentPriority;
    if (target->status == EeThreadStatus::Ready)
    {
        removeReady(*target);
        target->currentPriority = priority;
        enqueueReady(*target);
        requestPreemptionIfHigher(*target, interruptSafe);
    }
    else
    {
        target->currentPriority = priority;
        if (target->status == EeThreadStatus::Running)
        {
            for (int p = 0; p < target->currentPriority; ++p)
            {
                if (!m_readyQueues[p].empty())
                {
                    m_rescheduleRequested = true;
                    break;
                }
            }
        }
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::rotateReadyQueue(int priority, bool interruptSafe)
{
    assertExecutor();
    if (priority == 0)
    {
        const GuestThread *self = currentThread();
        priority = self ? self->currentPriority : 0;
    }
    if (priority < 0 || priority >= kPriorityCount)
    {
        return KE_ILLEGAL_PRIORITY;
    }

    GuestThread *self = currentThread();
    if (self && self->currentPriority == priority)
    {
        enqueueReady(*self);
        m_currentThreadId = 0;
        m_rescheduleRequested = true;
    }
    else
    {
        auto &queue = m_readyQueues[priority];
        if (queue.size() > 1u)
        {
            const int head = queue.front();
            queue.pop_front();
            queue.push_back(head);
        }
    }
    (void)interruptSafe;
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::releaseWait(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status != EeThreadStatus::Waiting && target->status != EeThreadStatus::WaitingSuspended)
    {
        return KE_NOT_WAIT;
    }
    removeFromWaitObject(*target);
    makeReady(*target, KE_RELEASE_WAIT, interruptSafe);
    publishSnapshot();
    return KE_OK;
}

void EeScheduler::transferIfRequested(bool interruptSafe)
{
    assertExecutor();
    if (interruptSafe || m_insideInterrupt || !m_rescheduleRequested)
    {
        return;
    }
    if (m_currentThreadId != 0)
    {
        GuestThread *self = currentThread();
        assert(self != nullptr);
        enqueueReady(*self, true);
        m_currentThreadId = 0;
    }
    m_rescheduleRequested = false;
    m_timeSliceExpired = false;
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

int EeScheduler::createSemaphore(int initCount, int maxCount, uint32_t attr, uint32_t option)
{
    assertExecutor();
    if (maxCount <= 0 || initCount < 0 || initCount > maxCount)
    {
        return KE_ERROR;
    }
    const int id = allocatePositiveId(m_nextSemaphoreId, m_semaphores);
    if (id == 0)
    {
        return KE_ERROR;
    }
    EeSemaphore semaphore{};
    semaphore.id = id;
    semaphore.count = initCount;
    semaphore.maxCount = maxCount;
    semaphore.initCount = initCount;
    semaphore.attr = attr;
    semaphore.option = option;
    m_semaphores.emplace(id, std::move(semaphore));
    publishSnapshot();
    return id;
}

int EeScheduler::deleteSemaphore(int id, bool interruptSafe)
{
    assertExecutor();
    auto it = m_semaphores.find(id);
    if (it == m_semaphores.end())
    {
        return KE_UNKNOWN_SEMID;
    }
    std::deque<int> waiters = std::move(it->second.waiters);
    m_semaphores.erase(it);
    for (const int threadId : waiters)
    {
        if (GuestThread *waiter = thread(threadId))
        {
            makeReady(*waiter, KE_WAIT_DELETE, interruptSafe);
        }
    }
    publishSnapshot();
    return id;
}

int EeScheduler::signalSemaphore(int id, bool interruptSafe)
{
    assertExecutor();
    EeSemaphore *object = semaphore(id);
    if (!object)
    {
        return KE_UNKNOWN_SEMID;
    }
    if (!object->waiters.empty())
    {
        const int waiterId = object->waiters.front();
        object->waiters.pop_front();
        GuestThread *waiter = thread(waiterId);
        assert(waiter != nullptr);
        makeReady(*waiter, id, interruptSafe);
        publishSnapshot();
        return id;
    }
    if (object->count == object->maxCount)
    {
        return KE_SEMA_OVF;
    }
    ++object->count;
    publishSnapshot();
    return id;
}

int EeScheduler::pollSemaphore(int id)
{
    assertExecutor();
    EeSemaphore *object = semaphore(id);
    if (!object)
    {
        return KE_UNKNOWN_SEMID;
    }
    if (object->count == 0)
    {
        return KE_SEMA_ZERO;
    }
    --object->count;
    publishSnapshot();
    return id;
}

void EeScheduler::waitSemaphore(int id)
{
    assertExecutor();
    EeSemaphore *object = semaphore(id);
    if (!object)
    {
        GuestThread *self = currentThread();
        assert(self != nullptr);
        setReturnS32(&self->activeContext(), KE_UNKNOWN_SEMID);
        return;
    }
    if (object->count != 0)
    {
        --object->count;
        GuestThread *self = currentThread();
        assert(self != nullptr);
        setReturnS32(&self->activeContext(), id);
        publishSnapshot();
        return;
    }
    GuestThread *self = currentThread();
    assert(self != nullptr);
    object->waiters.push_back(self->id);
    blockCurrent(EeWaitState{EeWaitReason::Semaphore, EeSemaphoreWait{id}});
}

int EeScheduler::createEventFlag(uint32_t initialBits, uint32_t attr, uint32_t option)
{
    assertExecutor();
    const int id = allocatePositiveId(m_nextEventFlagId, m_eventFlags);
    if (id == 0)
    {
        return KE_ERROR;
    }
    EeEventFlag flag{};
    flag.id = id;
    flag.attr = attr;
    flag.option = option;
    flag.initBits = initialBits;
    flag.bits = initialBits;
    m_eventFlags.emplace(id, std::move(flag));
    publishSnapshot();
    return id;
}

int EeScheduler::deleteEventFlag(int id, bool interruptSafe)
{
    assertExecutor();
    auto it = m_eventFlags.find(id);
    if (it == m_eventFlags.end())
    {
        return KE_UNKNOWN_EVFID;
    }
    std::deque<int> waiters = std::move(it->second.waiters);
    m_eventFlags.erase(it);
    for (const int threadId : waiters)
    {
        if (GuestThread *waiter = thread(threadId))
        {
            makeReady(*waiter, KE_WAIT_DELETE, interruptSafe);
        }
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::setEventFlag(int id, uint32_t bits, bool interruptSafe)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    if (!flag)
    {
        return KE_UNKNOWN_EVFID;
    }
    flag->bits |= bits;
    finishEventWaiters(*flag, interruptSafe);
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::clearEventFlag(int id, uint32_t mask)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    if (!flag)
    {
        return KE_UNKNOWN_EVFID;
    }
    flag->bits &= mask;
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::pollEventFlag(int id, uint32_t bits, uint32_t mode, uint32_t &observedBits)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    if (!flag)
    {
        return KE_UNKNOWN_EVFID;
    }
    if (!eventCondition(flag->bits, bits, mode))
    {
        return KE_EVF_COND;
    }
    observedBits = flag->bits;
    if ((mode & WEF_CLEAR_ALL) != 0u)
    {
        flag->bits = 0;
    }
    else if ((mode & WEF_CLEAR) != 0u)
    {
        flag->bits &= ~bits;
    }
    publishSnapshot();
    return KE_OK;
}

void EeScheduler::waitEventFlag(int id, uint32_t bits, uint32_t mode, uint32_t resultAddress)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    GuestThread *self = currentThread();
    assert(self != nullptr);
    if (!flag)
    {
        setReturnS32(&self->activeContext(), KE_UNKNOWN_EVFID);
        return;
    }
    if (eventCondition(flag->bits, bits, mode))
    {
        const uint32_t observed = flag->bits;
        writeGuestU32(resultAddress, observed);
        if ((mode & WEF_CLEAR_ALL) != 0u)
        {
            flag->bits = 0;
        }
        else if ((mode & WEF_CLEAR) != 0u)
        {
            flag->bits &= ~bits;
        }
        setReturnS32(&self->activeContext(), KE_OK);
        publishSnapshot();
        return;
    }
    flag->waiters.push_back(self->id);
    blockCurrent(EeWaitState{EeWaitReason::EventFlag,
                             EeEventFlagWait{id, bits, mode, resultAddress}});
}

int EeScheduler::setAlarm(uint16_t ticks,
                          uint32_t handler,
                          uint32_t argument,
                          uint32_t gp,
                          uint32_t sp)
{
    assertExecutor();
    if (handler == 0u || !m_runtime.hasFunction(handler))
    {
        return KE_ERROR;
    }
    const int id = allocatePositiveId(m_nextAlarmId, m_alarms);
    if (id == 0)
    {
        return KE_ERROR;
    }
    m_alarms.emplace(id, EeAlarm{id, ticks, handler, argument, gp, sp});
    const uint64_t tickCount = ticks == 0u ? 1u : static_cast<uint64_t>(ticks);
    scheduleEvent(m_eeCycle + tickCount * kAlarmTickCycles,
                  std::chrono::steady_clock::now() + std::chrono::microseconds(tickCount * kAlarmTickMicroseconds),
                  EeEvent{EeEventType::Alarm, static_cast<uint32_t>(id), 0});
    return id;
}

int EeScheduler::cancelAlarm(int id)
{
    assertExecutor();
    if (m_alarms.erase(id) == 0u)
    {
        return KE_ERROR;
    }
    {
        std::lock_guard lock(m_eventMutex);
        std::erase_if(m_deadlines, [id](const ScheduledEvent &scheduled)
                      { return scheduled.event.type == EeEventType::Alarm &&
                               scheduled.event.id == static_cast<uint32_t>(id); });
        updateNextDeadline();
    }
    return KE_OK;
}

void EeScheduler::queueInvocation(GuestInvocation invocation)
{
    assertExecutor();
    invocation.sequence = ++m_invocationSequence;
    m_pendingInvocations.push_back(std::move(invocation));
    m_checkpointPending.store(true, std::memory_order_release);
}

[[noreturn]] void EeScheduler::invokeCurrent(GuestInvocation invocation)
{
    g_hostClockCountCtx = nullptr; // the context may move or die before the transfer
    assertExecutor();
    GuestThread *owner = currentThread();
    assert(owner != nullptr);
    if (getRegU32(&invocation.context, 29) == 0u)
    {
        SET_GPR_U32(&invocation.context, 29, invocationStackTop());
    }
    invocation.sequence = ++m_invocationSequence;
    owner->invocations.push_back(std::move(invocation));
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

[[noreturn]] void EeScheduler::invokeCurrentSequence(std::vector<GuestInvocation> invocations)
{
    g_hostClockCountCtx = nullptr; // the context may move or die before the transfer
    assertExecutor();
    GuestThread *owner = currentThread();
    assert(owner != nullptr);
    assert(!invocations.empty());
    for (auto it = invocations.rbegin(); it != invocations.rend(); ++it)
    {
        if (getRegU32(&it->context, 29) == 0u)
        {
            SET_GPR_U32(&it->context, 29, invocationStackTop());
        }
        it->sequence = ++m_invocationSequence;
        owner->invocations.push_back(std::move(*it));
    }
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

bool EeScheduler::hasInvocation(GuestInvocationKind kind, uint64_t tag) const
{
    const GuestThread *owner = currentThread();
    if (!owner)
    {
        return false;
    }
    return std::any_of(owner->invocations.begin(), owner->invocations.end(),
                       [kind, tag](const GuestInvocation &invocation)
                       {
                           return invocation.kind == kind && invocation.tag == tag;
                       });
}

uint32_t EeScheduler::invocationStackTop()
{
    assertExecutor();
    const GuestThread *owner = currentThread();
    if (!owner)
    {
        throw std::logic_error("EE invocation stack requested without a current guest context");
    }
    const size_t depth = owner ? owner->invocations.size() : 0u;
    const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(owner->id)) << 32u) |
                         static_cast<uint32_t>(depth);
    const auto existing = m_invocationStackTops.find(key);
    if (existing != m_invocationStackTops.end())
    {
        return existing->second;
    }
    constexpr uint32_t kInvocationStackSize = 0x4000u;
    const uint32_t top = m_runtime.reserveAsyncCallbackStack(kInvocationStackSize, 16u);
    if (top == 0u)
    {
        throw std::runtime_error("EE invocation stack space exhausted");
    }
    m_invocationStackTops.emplace(key, top);
    return top;
}

int EeScheduler::addIrqHandler(bool dmac,
                               uint32_t cause,
                               uint32_t handler,
                               bool append,
                               uint32_t argument,
                               uint32_t gp,
                               uint32_t sp)
{
    assertExecutor();
    auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    int &nextId = dmac ? m_nextDmacHandlerId : m_nextIntcHandlerId;
    const int id = allocatePositiveId(nextId, handlers);
    if (id == 0)
    {
        return KE_ERROR;
    }
    int &head = dmac ? m_dmacHeadOrder : m_intcHeadOrder;
    int &tail = dmac ? m_dmacTailOrder : m_intcTailOrder;
    if (r3iTraceEnabled())
    {
        std::cerr << "[tmp] r3i ADD " << (dmac ? "DMAC" : "INTC") << " id=" << id
                  << " cause=" << cause << " handler=" << std::hex << handler << std::dec
                  << " append=" << append << "\n";
    }
    handlers.emplace(id,
                     EeIrqHandler{id,
                                  cause,
                                  handler,
                                  argument,
                                  gp,
                                  sp,
                                  true,
                                  append ? ++tail : --head});
    return id;
}

int EeScheduler::removeIrqHandler(bool dmac, uint32_t cause, int id)
{
    assertExecutor();
    auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    auto it = handlers.find(id);
    if (it != handlers.end() && it->second.cause == cause)
    {
        handlers.erase(it);
    }
    return KE_OK;
}

int EeScheduler::setIrqHandlerEnabled(bool dmac, int id, bool enabled)
{
    assertExecutor();
    auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    auto it = handlers.find(id);
    if (it != handlers.end())
    {
        it->second.enabled = enabled;
    }
    return KE_OK;
}

int EeScheduler::setIrqCauseEnabled(bool dmac, uint32_t cause, bool enabled)
{
    assertExecutor();
    if (cause < 32u)
    {
        uint32_t &mask = dmac ? m_enabledDmacMask : m_enabledIntcMask;
        if (enabled)
        {
            mask |= 1u << cause;
        }
        else
        {
            mask &= ~(1u << cause);
        }
    }
    return KE_OK;
}

void EeScheduler::dispatchIrq(bool dmac, uint32_t cause)
{
    assertExecutor();
    const uint32_t mask = dmac ? m_enabledDmacMask : m_enabledIntcMask;
    if (r3iTraceEnabled())
    {
        // [tmp] r3i counters: first hit then every 512th, per channel+cause.
        static std::map<std::pair<bool, uint32_t>, uint64_t> r3iCounts;
        uint64_t &count = r3iCounts[{dmac, cause}];
        ++count;
        if (count == 1u || (count % 512u) == 0u)
        {
            std::cerr << "[tmp] r3i DISPATCH " << (dmac ? "DMAC" : "INTC") << " cause=" << cause
                      << " n=" << count << " mask=" << std::hex << mask << std::dec << "\n";
        }
    }
    // [tmp] r3j (round 3 item 3): timestamped IRQ-dispatch timeline,
    // HALOGEN_R3J=1, guest-frame window 4700-5800 (ungated cap was exhausted
    // by boot IRQs in run item3a4), capped 8000.
    if (r3jTraceEnabled() && g_vifLogFrame >= 4700 && g_vifLogFrame <= 5800)
    {
        static unsigned long long r3jN = 0;
        if (r3jN < 8000u)
        {
            ++r3jN;
            const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count();
            std::cerr << "[tmp] r3j IRQ us=" << us << " dmac=" << (dmac ? 1 : 0)
                      << " cause=" << cause << " mask=" << std::hex << mask << std::dec << "\n";
        }
    }
    if (cause < 32u && (mask & (1u << cause)) == 0u)
    {
        return;
    }
    const auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    std::vector<EeIrqHandler> matching;
    for (const auto &[id, handler] : handlers)
    {
        (void)id;
        if (handler.enabled && handler.cause == cause && handler.handler != 0u &&
            m_runtime.hasFunction(handler.handler))
        {
            matching.push_back(handler);
        }
    }
    std::sort(matching.begin(), matching.end(), [](const EeIrqHandler &left, const EeIrqHandler &right)
              { return left.order < right.order; });
    if (r3iTraceEnabled())
    {
        // [tmp] r3i: one line per dispatch site; empty matches counted separately.
        static std::map<std::pair<bool, uint32_t>, uint64_t> r3iQueueCounts;
        uint64_t &count = r3iQueueCounts[{dmac, cause}];
        ++count;
        if (count == 1u || (count % 512u) == 0u)
        {
            std::cerr << "[tmp] r3i QUEUE " << (dmac ? "DMAC" : "INTC") << " cause=" << cause
                      << " n=" << matching.size() << " total=" << count;
            for (const EeIrqHandler &handler : matching)
            {
                std::cerr << " h=" << std::hex << handler.handler << std::dec;
            }
            std::cerr << "\n";
        }
    }
    for (const EeIrqHandler &handler : matching)
    {
        GuestInvocation invocation{};
        invocation.kind = GuestInvocationKind::Interrupt;
        invocation.context.pc = handler.handler;
        SET_GPR_U32(&invocation.context, 4, cause);
        SET_GPR_U32(&invocation.context, 5, handler.argument);
        SET_GPR_U32(&invocation.context, 28, handler.gp);
        SET_GPR_U32(&invocation.context, 29, 0u);
        SET_GPR_U32(&invocation.context, 31, 0u);
        queueInvocation(std::move(invocation));
    }
}

void EeScheduler::setVSyncFlag(uint32_t flagAddress, uint32_t tickAddress)
{
    assertExecutor();
    m_vsyncFlagAddress = flagAddress;
    m_vsyncTickAddress = tickAddress;
    writeGuestU32(flagAddress, 0u);
    if (tickAddress != 0u)
    {
        const uint32_t physical = tickAddress & 0x1FFFFFFFu;
        if (m_rdram && physical <= PS2_RAM_SIZE - sizeof(uint64_t))
        {
            const uint64_t zero = 0u;
            std::memcpy(m_rdram + physical, &zero, sizeof(zero));
        }
    }
}

uint64_t EeScheduler::currentVSyncTick() const noexcept
{
    return m_vsyncTick;
}

uint32_t EeScheduler::setGsVSyncCallback(uint32_t callback, uint32_t gp, uint32_t sp)
{
    assertExecutor();
    (void)sp;
    const uint32_t previous = m_gsVSyncCallback;
    m_gsVSyncCallback = callback;
    m_gsVSyncCallbackGp = gp;
    m_gsVSyncCallbackSp = 0u;
    return previous;
}

[[noreturn]] void EeScheduler::waitVSync(uint64_t afterTick, int fixedResult, std::function<void(R5900Context &)> completion)
{
    blockCurrent(EeWaitState{
        EeWaitReason::VSync,
        EeVSyncWait{afterTick, fixedResult},
        std::move(completion)});
}

void EeScheduler::completeVSync(uint64_t tick)
{
    assertExecutor();
    std::vector<int> completed;
    for (const auto &[id, candidate] : m_threads)
    {
        if ((candidate.status == EeThreadStatus::Waiting || candidate.status == EeThreadStatus::WaitingSuspended) &&
            candidate.wait.reason == EeWaitReason::VSync &&
            std::get<EeVSyncWait>(candidate.wait.payload).afterTick < tick)
        {
            completed.push_back(id);
        }
    }
    std::sort(completed.begin(), completed.end());
    for (const int id : completed)
    {
        GuestThread *waiter = thread(id);
        assert(waiter != nullptr);
        const EeVSyncWait wait = std::get<EeVSyncWait>(waiter->wait.payload);
        const int result = wait.fixedResult >= 0
                               ? wait.fixedResult
                               : static_cast<int>((tick - 1u) & 1u);
        makeReady(*waiter, result, false);
    }
    publishSnapshot();
}

void EeScheduler::completeExternalWait(uint32_t type, uint64_t token, int result)
{
    assertExecutor();
    std::vector<int> completed;
    for (const auto &[id, candidate] : m_threads)
    {
        if ((candidate.status != EeThreadStatus::Waiting && candidate.status != EeThreadStatus::WaitingSuspended) ||
            (candidate.wait.reason != EeWaitReason::External &&
             candidate.wait.reason != EeWaitReason::Mpeg))
        {
            continue;
        }
        const auto &external = std::get<EeExternalWait>(candidate.wait.payload);
        if (external.type == type && external.token == token)
        {
            completed.push_back(id);
        }
    }
    std::sort(completed.begin(), completed.end());
    for (const int id : completed)
    {
        GuestThread *waiter = thread(id);
        assert(waiter != nullptr);
        makeReady(*waiter, result, false);
    }
    publishSnapshot();
}

[[noreturn]] void EeScheduler::waitExternal(EeWaitReason reason,
                                            uint32_t type,
                                            uint64_t token,
                                            std::function<void(R5900Context &)> completion)
{
    EeWaitState wait{reason, EeExternalWait{type, token}, std::move(completion)};
    blockCurrent(std::move(wait));
}

GuestThread *EeScheduler::thread(int id)
{
    auto it = m_threads.find(id);
    return it == m_threads.end() ? nullptr : &it->second;
}

const GuestThread *EeScheduler::thread(int id) const
{
    auto it = m_threads.find(id);
    return it == m_threads.end() ? nullptr : &it->second;
}

EeSemaphore *EeScheduler::semaphore(int id)
{
    auto it = m_semaphores.find(id);
    return it == m_semaphores.end() ? nullptr : &it->second;
}

const EeSemaphore *EeScheduler::semaphore(int id) const
{
    auto it = m_semaphores.find(id);
    return it == m_semaphores.end() ? nullptr : &it->second;
}

EeEventFlag *EeScheduler::eventFlag(int id)
{
    auto it = m_eventFlags.find(id);
    return it == m_eventFlags.end() ? nullptr : &it->second;
}

const EeEventFlag *EeScheduler::eventFlag(int id) const
{
    auto it = m_eventFlags.find(id);
    return it == m_eventFlags.end() ? nullptr : &it->second;
}

GuestThread *EeScheduler::currentThread()
{
    return thread(m_currentThreadId);
}

const GuestThread *EeScheduler::currentThread() const
{
    return thread(m_currentThreadId);
}

int EeScheduler::currentThreadId() const noexcept
{
    return m_currentThreadId;
}

R5900Context *EeScheduler::currentContext()
{
    GuestThread *self = currentThread();
    return self ? &self->activeContext() : nullptr;
}

uint8_t *EeScheduler::rdram() const noexcept
{
    return m_rdram;
}

void EeScheduler::bindMainContextForSyscall(R5900Context &ctx, uint8_t *rdram)
{
    if (m_executorThread == std::thread::id{})
    {
        reset(rdram, ctx);
        GuestThread *main = selectReady();
        assert(main != nullptr);
        makeRunning(*main);
        return;
    }
    assertExecutor();
    m_rdram = rdram;
    if (m_currentThreadId == 0)
    {
        GuestThread *main = thread(kMainThreadId);
        assert(main != nullptr);
        assert(main->status == EeThreadStatus::Ready);
        removeReady(*main);
        makeRunning(*main);
    }
}

EeKernelSnapshot EeScheduler::snapshot() const
{
    std::lock_guard lock(m_snapshotMutex);
    return m_snapshot;
}

void EeScheduler::publishSnapshot()
{
    EeKernelSnapshot next{};
    next.sequence = ++m_snapshotSequence;
    next.eeCycle = m_eeCycle;
    next.sliceEndCycle = m_sliceEndCycle;
    next.nextEventCycle = m_nextDeadlineCycle.load(std::memory_order_acquire);
    next.runningThreadId = m_currentThreadId;
    next.threads.reserve(m_threads.size());
    for (const auto &[id, item] : m_threads)
    {
        if (id < 0)
        {
            continue;
        }
        EeThreadSnapshot snapshot{};
        snapshot.id = id;
        const R5900Context &context = item.activeContext();
        snapshot.pc = context.pc;
        snapshot.ra = getRegU32(&context, 31);
        snapshot.sp = getRegU32(&context, 29);
        snapshot.contextGp = getRegU32(&context, 28);
        snapshot.entry = item.entry;
        snapshot.stack = item.stack;
        snapshot.stackSize = item.stackSize;
        snapshot.gp = item.gp;
        snapshot.initialPriority = item.initialPriority;
        snapshot.currentPriority = item.currentPriority;
        snapshot.status = item.status;
        snapshot.waitReason = item.wait.reason;
        snapshot.waitId = waitObjectId(item.wait);
        snapshot.suspendCount = item.suspendCount;
        snapshot.wakeupCount = item.wakeupCount;
        snapshot.invocationDepth = static_cast<uint32_t>(item.invocations.size());
        next.threads.push_back(snapshot);
    }
    std::sort(next.threads.begin(), next.threads.end(), [](const auto &left, const auto &right)
              { return left.id < right.id; });
    next.semaphores.reserve(m_semaphores.size());
    for (const auto &[id, item] : m_semaphores)
    {
        next.semaphores.push_back(EeSemaphoreSnapshot{id,
                                                      item.count,
                                                      item.maxCount,
                                                      static_cast<uint32_t>(item.waiters.size())});
    }
    std::sort(next.semaphores.begin(), next.semaphores.end(), [](const auto &left, const auto &right)
              { return left.id < right.id; });
    next.eventFlags.reserve(m_eventFlags.size());
    for (const auto &[id, item] : m_eventFlags)
    {
        next.eventFlags.push_back(EeEventFlagSnapshot{id,
                                                      item.bits,
                                                      item.initBits,
                                                      item.attr,
                                                      static_cast<uint32_t>(item.waiters.size())});
    }
    std::sort(next.eventFlags.begin(), next.eventFlags.end(), [](const auto &left, const auto &right)
              { return left.id < right.id; });
    {
        std::lock_guard lock(m_snapshotMutex);
        m_snapshot = std::move(next);
    }
}

void EeScheduler::assertExecutor() const
{
    assert(m_executorThread == std::this_thread::get_id());
}

int EeScheduler::allocateThreadId()
{
    for (int attempts = 0; attempts <= kLastThreadId - kFirstThreadId; ++attempts)
    {
        const int candidate = m_nextThreadId;
        m_nextThreadId = candidate == kLastThreadId ? kFirstThreadId : candidate + 1;
        if (!m_threads.contains(candidate))
        {
            return candidate;
        }
    }
    return 0;
}

GuestThread &EeScheduler::acquireInvocationThread()
{
    for (auto &[id, candidate] : m_threads)
    {
        if (id < 0 && candidate.status == EeThreadStatus::Dormant && candidate.invocations.empty())
        {
            return candidate;
        }
    }

    GuestThread dispatcher{};
    dispatcher.id = m_nextInvocationThreadId--;
    dispatcher.initialPriority = 0;
    dispatcher.currentPriority = 0;
    dispatcher.status = EeThreadStatus::Dormant;
    return m_threads.emplace(dispatcher.id, std::move(dispatcher)).first->second;
}

void EeScheduler::enqueueReady(GuestThread &item, bool front)
{
    assert(item.currentPriority >= 0 && item.currentPriority < kPriorityCount);
    item.status = EeThreadStatus::Ready;
    auto &queue = m_readyQueues[item.currentPriority];
    if (front)
    {
        queue.push_front(item.id);
    }
    else
    {
        queue.push_back(item.id);
    }
}

void EeScheduler::removeReady(GuestThread &item)
{
    if (item.status != EeThreadStatus::Ready)
    {
        return;
    }
    auto &queue = m_readyQueues[item.currentPriority];
    auto it = std::find(queue.begin(), queue.end(), item.id);
    assert(it != queue.end());
    queue.erase(it);
}

GuestThread *EeScheduler::selectReady()
{
    for (auto &queue : m_readyQueues)
    {
        if (queue.empty())
        {
            continue;
        }
        const int id = queue.front();
        queue.pop_front();
        GuestThread *selected = thread(id);
        assert(selected != nullptr);
        assert(selected->status == EeThreadStatus::Ready);
        return selected;
    }
    return nullptr;
}

void EeScheduler::makeRunning(GuestThread &item)
{
    assert(m_currentThreadId == 0);
    assert(item.status == EeThreadStatus::Ready);
    item.status = EeThreadStatus::Running;
    m_currentThreadId = item.id;
    renewTimeSlice();
}

void EeScheduler::makeDormant(GuestThread &item)
{
    removeReady(item);
    removeFromWaitObject(item);
    item.status = EeThreadStatus::Dormant;
    // The EE kernel drops a ChangeThreadPriority when the thread exits or is terminated.
    item.currentPriority = item.initialPriority;
    item.wait = {};
    item.resumeCompletion = {};
    item.suspendCount = 0;
    item.wakeupCount = 0;
    item.invocations.clear();
}

void EeScheduler::removeFromWaitObject(GuestThread &item)
{
    const int id = item.id;
    if (item.wait.reason == EeWaitReason::Semaphore)
    {
        const int objectId = std::get<EeSemaphoreWait>(item.wait.payload).id;
        if (EeSemaphore *object = semaphore(objectId))
        {
            auto it = std::find(object->waiters.begin(), object->waiters.end(), id);
            if (it != object->waiters.end())
            {
                object->waiters.erase(it);
            }
        }
    }
    else if (item.wait.reason == EeWaitReason::EventFlag)
    {
        const int objectId = std::get<EeEventFlagWait>(item.wait.payload).id;
        if (EeEventFlag *object = eventFlag(objectId))
        {
            auto it = std::find(object->waiters.begin(), object->waiters.end(), id);
            if (it != object->waiters.end())
            {
                object->waiters.erase(it);
            }
        }
    }
    item.wait = {};
}

void EeScheduler::blockCurrent(EeWaitState wait)
{
    g_hostClockCountCtx = nullptr; // the context may move or die before the transfer
    GuestThread *self = currentThread();
    assert(self != nullptr);
    // [tmp] r3q (round 3 item 3 A12): log every thread block with its wait
    // reason/payload and every wake with its result, window-gated to guest
    // frames >= 4400 (the freeze under r3o starts ~f4500), capped 500. This
    // is the wait-reason logging item 3 A3 planned and never ran.
    if (r3qTraceEnabled() && g_vifLogFrame >= 4400)
    {
        static unsigned long long r3qN = 0;
        if (r3qN < 500u)
        {
            ++r3qN;
            int detail = -1;
            if (wait.reason == EeWaitReason::Semaphore)
                detail = static_cast<int>(std::get<EeSemaphoreWait>(wait.payload).id);
            else if (wait.reason == EeWaitReason::EventFlag)
                detail = static_cast<int>(std::get<EeEventFlagWait>(wait.payload).id);
            else if (wait.reason == EeWaitReason::VSync)
                detail = static_cast<int>(std::get<EeVSyncWait>(wait.payload).fixedResult);
            std::cerr << "[tmp] r3q BLOCK th=" << self->id << " pc=0x" << std::hex
                      << self->context.pc << " reason=" << static_cast<int>(wait.reason)
                      << " detail=" << detail << std::dec << std::endl;
        }
    }
    self->wait = std::move(wait);
    self->status = self->suspendCount == 0 ? EeThreadStatus::Waiting : EeThreadStatus::WaitingSuspended;
    m_currentThreadId = 0;
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

void EeScheduler::makeReady(GuestThread &item, int result, bool interruptSafe)
{
    // [tmp] r3q: wake-side counterpart (only for threads that were waiting).
    if (r3qTraceEnabled() && g_vifLogFrame >= 4400 && item.status == EeThreadStatus::Waiting)
    {
        static unsigned long long r3qWN = 0;
        if (r3qWN < 500u)
        {
            ++r3qWN;
            std::cerr << "[tmp] r3q WAKE th=" << item.id << " result=" << result
                      << " pc=0x" << std::hex << item.context.pc << std::dec << std::endl;
        }
    }
    auto completion = std::move(item.wait.completion);
    item.wait = {};
    setReturnS32(&item.activeContext(), result);
    item.resumeCompletion = std::move(completion);
    if (item.suspendCount != 0)
    {
        item.status = EeThreadStatus::Suspended;
        return;
    }
    enqueueReady(item);
    requestPreemptionIfHigher(item, interruptSafe);
}

void EeScheduler::requestPreemptionIfHigher(const GuestThread &readyThread, bool interruptSafe)
{
    const GuestThread *running = currentThread();
    if (!running || readyThread.currentPriority >= running->currentPriority)
    {
        return;
    }
    m_rescheduleRequested = true;
    if (interruptSafe || m_insideInterrupt)
    {
        m_checkpointPending.store(true, std::memory_order_release);
    }
}

void EeScheduler::applyPendingPreemption()
{
    if (!m_rescheduleRequested)
    {
        return;
    }
    if (m_currentThreadId == 0)
    {
        m_rescheduleRequested = false;
        m_timeSliceExpired = false;
        return;
    }
    GuestThread *self = currentThread();
    assert(self != nullptr);
    enqueueReady(*self, !m_timeSliceExpired);
    m_currentThreadId = 0;
    m_rescheduleRequested = false;
    m_timeSliceExpired = false;
}

void EeScheduler::processPendingEvents()
{
    assertExecutor();
    processDueDeadlines();
    const uint32_t timerInterrupts = m_pendingEeTimerInterrupts;
    m_pendingEeTimerInterrupts = 0u;
    for (uint32_t timer = 0u; timer < 4u; ++timer)
    {
        if ((timerInterrupts & (1u << timer)) != 0u)
        {
            dispatchIrq(false, 9u + timer);
        }
    }
    {
        std::unique_lock lock(m_eventMutex);
        if (!m_events.empty()) // a std::deque allocates when constructed: build one only for events
        {
            std::deque<EeEvent> pending;
            pending.swap(m_events);
            lock.unlock();
            for (const EeEvent &event : pending)
            {
                processEvent(event);
            }
        }
    }

    {
        std::lock_guard lock(m_eventMutex);
        const uint64_t nextEventCycle = m_nextDeadlineCycle.load(std::memory_order_acquire);
        const bool cycleEventDue = nextEventCycle != 0u && m_eeCycle >= nextEventCycle;
        const bool pendingWork = !m_events.empty() || cycleEventDue || m_stopRequested.load(std::memory_order_acquire);
        m_checkpointPending.store(pendingWork, std::memory_order_release);
    }
    applyPendingPreemption();
}

void EeScheduler::processDueDeadlines()
{
    for (;;)
    {
        std::vector<ScheduledEvent> due;
        std::chrono::steady_clock::time_point pacingDeadline{};
        uint64_t catchUpTo = 0u;
        {
            std::unique_lock lock(m_eventMutex);
            if (eeDeterministicMode())
            {
                // det mode: an event is due when its guest cycle has passed; no host pacing at all.
                auto firstFuture = std::partition(m_deadlines.begin(), m_deadlines.end(),
                                                  [this](const ScheduledEvent &item)
                                                  { return item.deadlineCycle <= m_eeCycle; });
                due.insert(due.end(), std::make_move_iterator(m_deadlines.begin()),
                           std::make_move_iterator(firstFuture));
                m_deadlines.erase(m_deadlines.begin(), firstFuture);
                updateNextDeadline();
            }
            else if (eeHostClockMode() != 0)
            {
                // Vblanks fire at wall-clock deadlines; other events stay on the guest cycle clock.
                const bool unthrottled = eeHostClockMode() == 2;
                const auto isVblank = [](const ScheduledEvent &item)
                {
                    return item.event.type == EeEventType::VBlankStart ||
                           item.event.type == EeEventType::VBlankEnd;
                };
                auto now = ps2host::now();
                for (const ScheduledEvent &item : m_deadlines)
                {
                    if (isVblank(item) && item.hostDeadline <= now && item.deadlineCycle > m_eeCycle)
                        catchUpTo = std::max(catchUpTo, item.deadlineCycle);
                }
                if (catchUpTo == 0u)
                {
                    const auto isDue = [&](const ScheduledEvent &item)
                    {
                        return item.deadlineCycle <= m_eeCycle &&
                               (unthrottled || !isVblank(item) || item.hostDeadline <= now);
                    };
                    bool anyDue = false;
                    for (const ScheduledEvent &item : m_deadlines)
                    {
                        if (isDue(item))
                            anyDue = true;
                        else if (isVblank(item) && item.deadlineCycle <= m_eeCycle &&
                                 (pacingDeadline == std::chrono::steady_clock::time_point{} ||
                                  item.hostDeadline < pacingDeadline))
                            pacingDeadline = item.hostDeadline; // guest ran ahead of wall time
                    }
                    if (!anyDue && pacingDeadline != std::chrono::steady_clock::time_point{})
                    {
                        EeIdleTimer idle;
                        waitEventsUntil(m_eventCv, lock, pacingDeadline, [this]()
                                             { return !m_events.empty() ||
                                                      m_stopRequested.load(std::memory_order_acquire); });
                        if (!m_events.empty() || m_stopRequested.load(std::memory_order_acquire))
                        {
                            updateNextDeadline();
                            return;
                        }
                        now = std::chrono::steady_clock::now();
                        const uint64_t over = now > pacingDeadline ? uint64_t((now - pacingDeadline).count()) : 0u;
                        g_eePaceOverNs.fetch_add(over, std::memory_order_relaxed);
                        g_eePaceWaits.fetch_add(1, std::memory_order_relaxed);
                        maxInto(g_eePaceOverMaxNs, over);
                        if (g_eeGtPc != nullptr)
                        {
                            ++g_eeGtPaceN;
                            g_eeGtPaceNs += uint64_t((now - idle.t0).count());
                            if (const R5900Context *c = currentContext())
                                ++g_eeGtPacePc[(c->pc & 0x1ffffffu) >> 2];
                        }
                    }
                    auto firstFuture = std::partition(m_deadlines.begin(), m_deadlines.end(), isDue);
                    due.insert(due.end(), std::make_move_iterator(m_deadlines.begin()),
                               std::make_move_iterator(firstFuture));
                    m_deadlines.erase(m_deadlines.begin(), firstFuture);
                }
                updateNextDeadline();
            }
            else
            {
            const auto now = std::chrono::steady_clock::now();
            const bool hostPacedVblank = r3kVblankHostPaced();
            const bool turboVblank = turboVblankEnabled(); // item 5a
            bool anyDueExists = false;                    // item 5a
            for (const ScheduledEvent &item : m_deadlines)
            {
                const bool vblankItem =
                    item.event.type == EeEventType::VBlankStart ||
                    item.event.type == EeEventType::VBlankEnd;
                // [tmp] r3k: vblank events count as due at their host deadline
                // regardless of the lagging virtual clock.
                // item 5a: turbo vblanks are due on their guest cycle alone, or
                // once their deadlock guard (8 periods out, own field) has
                // passed - never early, never real-time paced. hostDeadline
                // stays the sleep hint for waitForEvent and is not checked here.
                const bool itemDue = hostPacedVblank && vblankItem
                                         ? true
                                         : turboVblank && vblankItem
                                               ? (item.deadlineCycle <= m_eeCycle ||
                                                  (item.hostFailsafe != std::chrono::steady_clock::time_point{} &&
                                                   now > item.hostFailsafe))
                                               : item.deadlineCycle <= m_eeCycle;
                if (itemDue)
                {
                    anyDueExists = true;
                    // item 5a: a turbo vblank sets no host pacing deadline.
                    if (turboVblank && vblankItem)
                        continue;
                    if (pacingDeadline == std::chrono::steady_clock::time_point{} ||
                        item.hostDeadline < pacingDeadline)
                    {
                        pacingDeadline = item.hostDeadline;
                    }
                }
            }

            if (pacingDeadline == std::chrono::steady_clock::time_point{})
            {
                // item 5a: cycle/failsafe-due turbo vblanks are dispatchable
                // even when no host pacing deadline is set.
                if (!(turboVblank && anyDueExists))
                {
                    updateNextDeadline();
                    return;
                }
            }

            if (pacingDeadline != std::chrono::steady_clock::time_point{} && now < pacingDeadline)
            {
                EeIdleTimer idle;
                waitEventsUntil(m_eventCv, lock, pacingDeadline, [this]()
                                     { return !m_events.empty() ||
                                              m_stopRequested.load(std::memory_order_acquire); });
                if (!m_events.empty() || m_stopRequested.load(std::memory_order_acquire))
                {
                    updateNextDeadline();
                    return;
                }
            }

            const auto pacedNow = std::chrono::steady_clock::now();
            auto firstFuture = std::partition(m_deadlines.begin(), m_deadlines.end(),
                                              [this, pacedNow, hostPacedVblank, turboVblank](const ScheduledEvent &item)
                                              { const bool vblankItem =
                                                    item.event.type == EeEventType::VBlankStart ||
                                                    item.event.type == EeEventType::VBlankEnd;
                                                return (hostPacedVblank && vblankItem)
                                                           ? item.hostDeadline <= pacedNow
                                                           : item.deadlineCycle <= m_eeCycle &&
                                                                 (turboVblank && vblankItem ||
                                                                  item.hostDeadline <= pacedNow); });
            due.insert(due.end(),
                       std::make_move_iterator(m_deadlines.begin()),
                       std::make_move_iterator(firstFuture));
            m_deadlines.erase(m_deadlines.begin(), firstFuture);
            updateNextDeadline();
            }
        }

        if (catchUpTo > m_eeCycle)
        {
            // Clock catch-up outside the lock; the IOP gets at most hostClockIopCatchUpCycles() of it.
            const uint64_t iopBefore = m_iopPendingEeCycles;
            if (g_eeGtPc != nullptr)
                g_eeGtCatch += catchUpTo - m_eeCycle;
            for (uint64_t remaining = catchUpTo - m_eeCycle; remaining > 0u;)
            {
                const uint32_t step = static_cast<uint32_t>(std::min<uint64_t>(remaining, 1u << 20));
                advanceGuestCycles(step);
                remaining -= step;
            }
            if (const uint64_t cap = hostClockIopCatchUpCycles(); cap != 0u)
                m_iopPendingEeCycles = std::min(m_iopPendingEeCycles, iopBefore + cap);
            flushIopCycles();
            renewTimeSlice(); // the jump is not guest work; no round-robin rotation for it
            continue;
        }

        std::sort(due.begin(), due.end(), [](const ScheduledEvent &left, const ScheduledEvent &right)
                  {
                      if (left.deadlineCycle != right.deadlineCycle)
                      {
                          return left.deadlineCycle < right.deadlineCycle;
                      }
                      if (left.event.type != right.event.type)
                      {
                          return left.event.type < right.event.type;
                      }
                      if (left.event.id != right.event.id)
                      {
                          return left.event.id < right.event.id;
                      }
                      return left.sequence < right.sequence; });

        if (due.empty())
        {
            return;
        }

        for (ScheduledEvent &scheduled : due)
        {
            if (scheduled.event.type == EeEventType::VBlankStart)
            {
                // A vblank that fired more than a period late (the GS or EE fell behind real
                // time) is re-anchored to now. Chaining from the missed deadline would leave a
                // backlog of past deadlines that fire back-to-back once the load drops, running
                // the game faster than real time until the debt is repaid.
                const auto now = std::chrono::steady_clock::now();
                // item 5a: turbo chains on the (possibly scaled) guest cycle
                // period; the host deadlines are only the deadlock guard.
                if (turboVblankEnabled())
                {
                    const uint64_t turboPeriod = vblankPeriodCycles();
                    // hostDeadline stays the blocked-thread sleep hint (one real
                    // period out, as without turbo); the 8-period guard only
                    // releases events when the guest's cycles have frozen.
                    scheduleEvent(scheduled.deadlineCycle + kVBlankDurationCycles,
                                  now + kVBlankDuration,
                                  EeEvent{EeEventType::VBlankEnd, 0, m_vsyncTick + 1u},
                                  now + 8 * kVBlankPeriod);
                    scheduleEvent(scheduled.deadlineCycle + turboPeriod,
                                  now + kVBlankPeriod,
                                  EeEvent{EeEventType::VBlankStart, 0, 0},
                                  now + 8 * kVBlankPeriod);
                }
                else
                {
                    // Host-clock mode repays up to 2 s of missed vblanks so guest time keeps wall time.
                    const auto maxLate = eeHostClockMode() != 0 ? std::chrono::microseconds(2000000)
                                                                : std::chrono::microseconds(kVBlankPeriod);
                    const auto hostBase =
                        (now - scheduled.hostDeadline > maxLate) ? now : scheduled.hostDeadline;
                    if (eeHostClockMode() != 0)
                    {
                        const uint64_t late = now > scheduled.hostDeadline
                                                  ? uint64_t((now - scheduled.hostDeadline).count())
                                                  : 0u;
                        g_eeVblankLateNs.fetch_add(late, std::memory_order_relaxed);
                        g_eeVblankCount.fetch_add(1, std::memory_order_relaxed);
                        maxInto(g_eeVblankLateMaxNs, late);
                    }
                    scheduleEvent(scheduled.deadlineCycle + kVBlankDurationCycles,
                                  hostBase + kVBlankDuration,
                                  EeEvent{EeEventType::VBlankEnd, 0, m_vsyncTick + 1u});
                    const int64_t hostNs = eeHostClockMode() != 0
                                               ? g_eeHostVblankPeriodNs.load(std::memory_order_relaxed)
                                               : 0;
                    const auto period = hostNs > 0 ? std::chrono::nanoseconds(hostNs)
                                                   : std::chrono::nanoseconds(kVBlankPeriod);
                    scheduleEvent(scheduled.deadlineCycle + kVBlankPeriodCycles,
                                  hostBase + period,
                                  EeEvent{EeEventType::VBlankStart, 0, 0});
                    if (eeHostClockMode() != 0)
                        g_eeVblankNextNs.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                   (hostBase + period).time_since_epoch()).count(),
                                               std::memory_order_relaxed);
                }
            }
            processEvent(scheduled.event);
        }
        // Host-clock mode: one vblank per pass, so the guest runs between repaid vblanks.
        if (eeHostClockMode() != 0 &&
            std::any_of(due.begin(), due.end(), [](const ScheduledEvent &item)
                        { return item.event.type == EeEventType::VBlankStart; }))
        {
            break;
        }
        // [tmp] r3k: with host-paced vblanks there is always something due one
        // period later, so the drain loop would never return and run() would
        // never dispatch the guest (run item3a5 stall). Yield to the guest
        // between batches; run() re-enters processPendingEvents itself.
        if (r3kVblankHostPaced())
        {
            break;
        }
    }
}

void EeScheduler::processEvent(const EeEvent &event)
{
    switch (event.type)
    {
    case EeEventType::Stop:
        requestStop();
        break;
    case EeEventType::VBlankStart:
        m_r4aVblanks.fetch_add(1, std::memory_order_relaxed); // [tmp] r4a
        // [tmp] r3k: virtual-clock lag probe (HALOGEN_R3K=1): wall us and the
        // EE-cycle gap since the previous vblank, capped at 200 lines.
        if (r3kVblankHostPaced())
        {
            static unsigned long long r3kN = 0;
            if (r3kN < 200u)
            {
                ++r3kN;
                static uint64_t r3kLastCycle = 0;
                static bool r3kFirst = true;
                const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                                    std::chrono::steady_clock::now().time_since_epoch())
                                    .count();
                std::cerr << "[tmp] r3k VB us=" << us << " cycle=" << m_eeCycle;
                if (!r3kFirst)
                    std::cerr << " dcycle=" << (m_eeCycle - r3kLastCycle);
                r3kLastCycle = m_eeCycle;
                r3kFirst = false;
                std::cerr << std::endl;
            }
        }
        ++m_vsyncTick;
        g_hostClockVblanks = m_vsyncTick;
        m_cycleRateQ16 = eeHostClockMode() != 0 ? hostClockCycleRateQ16() : 0u;
        m_runtime.memory().gs().vsyncTick.store(m_vsyncTick, std::memory_order_release);
        if (g_eeVblankHostHook != nullptr)
            g_eeVblankHostHook(m_vsyncTick); // det mode: host captures/inputs at a guest-fixed point
        if ((m_vsyncTick & 1u) != 0u)
        {
            m_runtime.memory().gs().csr.fetch_or(0x2000ull, std::memory_order_acq_rel);
        }
        else
        {
            m_runtime.memory().gs().csr.fetch_and(~0x2000ull, std::memory_order_acq_rel);
        }
        writeGuestU32(m_vsyncFlagAddress, 1u);
        if (m_vsyncTickAddress != 0u)
        {
            const uint32_t physical = m_vsyncTickAddress & 0x1FFFFFFFu;
            if (m_rdram && physical <= PS2_RAM_SIZE - sizeof(uint64_t))
            {
                std::memcpy(m_rdram + physical, &m_vsyncTick, sizeof(m_vsyncTick));
            }
        }
        m_vsyncFlagAddress = 0u;
        m_vsyncTickAddress = 0u;
        completeVSync(m_vsyncTick);
        if (m_gsVSyncCallback != 0u && m_runtime.hasFunction(m_gsVSyncCallback))
        {
            GuestInvocation invocation{};
            invocation.kind = GuestInvocationKind::GsCallback;
            invocation.context.pc = m_gsVSyncCallback;
            SET_GPR_U32(&invocation.context, 4, static_cast<uint32_t>(m_vsyncTick));
            SET_GPR_U32(&invocation.context, 28, m_gsVSyncCallbackGp);
            SET_GPR_U32(&invocation.context, 29, m_gsVSyncCallbackSp);
            SET_GPR_U32(&invocation.context, 31, 0u);
            queueInvocation(std::move(invocation));
        }
        // INTC causes: 0 = GS, 1 = SBUS, 2 = VBLANK_START, 3 = VBLANK_END
        // (PS2SDK INTC_GS=0 / INTC_VBLANK_S=2; the game's own registration agrees:
        // gsIntHandler on cause 0, vblankHandler on cause 2). Cause 0 is raised from
        // the GS event itself, gated by the GS IMR (0x12001010), whose bits are MASKS
        // (1 = masked): a FINISH register write dispatches it from the GS frontend
        // when IMR bit 9 is clear, and the VSYNC edge does so here when IMR bit 11
        // is clear. Measured for Champions the IMR is 0x7d00, so FINISH (bit 9
        // clear) is the only enabled GS event -- one cause-0 interrupt per frame,
        // matching the game's per-frame FINISH write; the VSYNC edge is masked.
        if ((m_runtime.memory().gs().imr & (1ull << 11)) == 0u)
        {
            dispatchIrq(false, 0u);
        }
        dispatchIrq(false, 2u);
        break;
    case EeEventType::ExternalWake:
        completeExternalWait(event.id, event.value, KE_OK);
        break;
    case EeEventType::VBlankEnd:
        dispatchIrq(false, 3u);
        break;
    case EeEventType::Dmac:
        break;
    case EeEventType::Alarm:
    {
        auto it = m_alarms.find(static_cast<int>(event.id));
        if (it == m_alarms.end())
        {
            break;
        }
        const EeAlarm alarm = it->second;
        m_alarms.erase(it);
        GuestInvocation invocation{};
        invocation.kind = GuestInvocationKind::Alarm;
        invocation.context.pc = alarm.handler;
        SET_GPR_U32(&invocation.context, 4, static_cast<uint32_t>(alarm.id));
        SET_GPR_U32(&invocation.context, 5, static_cast<uint32_t>(alarm.ticks));
        SET_GPR_U32(&invocation.context, 6, alarm.argument);
        SET_GPR_U32(&invocation.context, 28, alarm.gp);
        SET_GPR_U32(&invocation.context, 29, 0u);
        SET_GPR_U32(&invocation.context, 31, 0u);
        queueInvocation(std::move(invocation));
        break;
    }
    }
}

void EeScheduler::finishEventWaiters(EeEventFlag &flag, bool interruptSafe)
{
    for (auto it = flag.waiters.begin(); it != flag.waiters.end();)
    {
        GuestThread *waiter = thread(*it);
        assert(waiter != nullptr);
        const EeEventFlagWait wait = std::get<EeEventFlagWait>(waiter->wait.payload);
        if (!eventCondition(flag.bits, wait.bits, wait.mode))
        {
            ++it;
            continue;
        }
        const uint32_t observed = flag.bits;
        writeGuestU32(wait.resultAddress, observed);
        if ((wait.mode & WEF_CLEAR_ALL) != 0u)
        {
            flag.bits = 0;
        }
        else if ((wait.mode & WEF_CLEAR) != 0u)
        {
            flag.bits &= ~wait.bits;
        }
        it = flag.waiters.erase(it);
        makeReady(*waiter, KE_OK, interruptSafe);
    }
}

bool EeScheduler::eventCondition(uint32_t current, uint32_t requested, uint32_t mode)
{
    return (mode & WEF_OR) != 0u ? (current & requested) != 0u
                                 : (current & requested) == requested;
}

int EeScheduler::waitObjectId(const EeWaitState &wait)
{
    switch (wait.reason)
    {
    case EeWaitReason::Semaphore:
        return std::get<EeSemaphoreWait>(wait.payload).id;
    case EeWaitReason::EventFlag:
        return std::get<EeEventFlagWait>(wait.payload).id;
    default:
        return 0;
    }
}

void EeScheduler::writeGuestU32(uint32_t address, uint32_t value)
{
    if (address == 0u)
    {
        return;
    }
    const uint32_t physical = address & 0x1FFFFFFFu;
    if (!m_rdram || physical > PS2_RAM_SIZE - sizeof(value))
    {
        return;
    }
    std::memcpy(m_rdram + physical, &value, sizeof(value));
}

void EeScheduler::waitForEvent()
{
    std::unique_lock lock(m_eventMutex);
    if (!m_events.empty() || m_stopRequested.load(std::memory_order_acquire))
    {
        return;
    }
    const uint64_t timerCycles = m_runtime.memory().cyclesUntilNextEeTimerInterrupt();
    const bool hasTimerDeadline = timerCycles != std::numeric_limits<uint64_t>::max();
    if (m_deadlines.empty() && !hasTimerDeadline)
    {
        EeIdleTimer idle;
        m_eventCv.wait(lock, [this]()
                       { return !m_events.empty() || m_stopRequested.load(std::memory_order_acquire); });
        return;
    }

    uint64_t deadlineCycle = 0u;
    auto hostDeadline = std::chrono::steady_clock::time_point::max();
    if (!m_deadlines.empty())
    {
        const auto next = std::min_element(m_deadlines.begin(), m_deadlines.end(),
                                           [](const ScheduledEvent &left, const ScheduledEvent &right)
                                           {
                                               if (left.deadlineCycle != right.deadlineCycle)
                                               {
                                                   return left.deadlineCycle < right.deadlineCycle;
                                               }
                                               return left.sequence < right.sequence;
                                           });
        deadlineCycle = next->deadlineCycle;
        hostDeadline = next->hostDeadline;
    }
    if (eeDeterministicMode() || eeHostClockMode() == 2)
    {
        // det mode: idle time is skipped, the EE clock jumps straight to the next guest deadline.
        if (hasTimerDeadline && (m_deadlines.empty() || m_eeCycle + timerCycles < deadlineCycle))
            deadlineCycle = m_eeCycle + timerCycles;
        const uint64_t skip = deadlineCycle > m_eeCycle ? deadlineCycle - m_eeCycle : 0u;
        if (g_eeGtPc != nullptr)
            g_eeGtIdle += skip;
        lock.unlock();
        for (uint64_t remaining = skip; remaining > 0u;)
        {
            const uint32_t step = static_cast<uint32_t>(std::min<uint64_t>(remaining, std::numeric_limits<uint32_t>::max()));
            accountCycles(step);
            remaining -= step;
        }
        m_checkpointPending.store(true, std::memory_order_release);
        return;
    }
    if (hasTimerDeadline)
    {
        const auto timerHostDeadline = std::chrono::steady_clock::now() + eeCyclesToHostDuration(timerCycles);
        if (timerHostDeadline < hostDeadline)
        {
            deadlineCycle = m_eeCycle + timerCycles;
            hostDeadline = timerHostDeadline;
        }
    }

    const auto r3mStart = std::chrono::steady_clock::now();
    const bool signaled = waitEventsUntil(m_eventCv, lock, hostDeadline, [this]()
                                               { return !m_events.empty() ||
                                                        m_stopRequested.load(std::memory_order_acquire); });
    g_eeIdleNs.fetch_add(uint64_t((std::chrono::steady_clock::now() - r3mStart).count()),
                         std::memory_order_relaxed);
    // [tmp] r3m (round 3 item 3 A7): where does the EE thread spend wall time
    // during the crawl? One line per waitForEvent call, window-gated to guest
    // frames 4700-5800 via g_vifLogFrame, capped 600. Shows the next event's
    // type/deadlines and how long the wait actually took.
    if (r3mTraceEnabled() && g_vifLogFrame >= 4700 && g_vifLogFrame <= 5800)
    {
        static unsigned long long r3mN = 0;
        if (r3mN < 600u)
        {
            ++r3mN;
            const auto r3mEnd = std::chrono::steady_clock::now();
            const long long us = std::chrono::duration_cast<std::chrono::microseconds>(
                                     r3mEnd - r3mStart).count();
            const long long hostMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                         hostDeadline - r3mStart).count();
            int nextType = -1;
            uint64_t nextCyc = 0;
            if (!m_deadlines.empty())
            {
                const auto nx = std::min_element(
                    m_deadlines.begin(), m_deadlines.end(),
                    [](const ScheduledEvent &a, const ScheduledEvent &b)
                    { return a.deadlineCycle < b.deadlineCycle; });
                nextType = static_cast<int>(nx->event.type);
                nextCyc = nx->deadlineCycle;
            }
            std::cerr << "[tmp] r3m WAIT us=" << us << " hostMs=" << hostMs
                      << " sig=" << (signaled ? 1 : 0) << " cyc=" << m_eeCycle
                      << " nextCyc=" << nextCyc << " type=" << nextType << std::endl;
        }
    }
    // [tmp] r3l (round 3 item 3 A6): charge idle wall time to the virtual EE
    // clock on EVERY wake, not only on timeout. Early wakes (external postEvent
    // from IOP/DMA paths) skipped the charge, so while the engine blocked on
    // semas m_eeCycle lagged wall time ~19x and vblank events (gated on
    // deadlineCycle <= m_eeCycle) fired at 3 Hz instead of 60 (run item3a4b).
    // Gated by HALOGEN_R3L=1 for the experiment.
    if (!signaled || r3lIdleChargeEnabled())
    {
        const uint64_t elapsed = deadlineCycle > m_eeCycle ? deadlineCycle - m_eeCycle : 0u;
        if (g_eeGtPc != nullptr)
            g_eeGtIdle += elapsed;
        lock.unlock();
        uint64_t remaining = elapsed;
        while (remaining > 0u)
        {
            const uint32_t step = static_cast<uint32_t>(std::min<uint64_t>(remaining, std::numeric_limits<uint32_t>::max()));
            accountCycles(step);
            remaining -= step;
        }
        m_checkpointPending.store(true, std::memory_order_release);
    }
}

void EeScheduler::scheduleEvent(uint64_t deadlineCycle,
                                std::chrono::steady_clock::time_point hostDeadline,
                                EeEvent event,
                                std::chrono::steady_clock::time_point hostFailsafe) // item 5a
{
    {
        std::lock_guard lock(m_eventMutex);
        m_deadlines.push_back(ScheduledEvent{deadlineCycle, hostDeadline, hostFailsafe, event,
                                             ++m_eventSequence});
        updateNextDeadline();
    }
    m_eventCv.notify_one();
}

void EeScheduler::updateNextDeadline()
{
    if (m_deadlines.empty())
    {
        m_nextDeadlineCycle.store(0u, std::memory_order_release);
        return;
    }
    const auto it = std::min_element(m_deadlines.begin(), m_deadlines.end(),
                                     [](const ScheduledEvent &left, const ScheduledEvent &right)
                                     {
                                         if (left.deadlineCycle != right.deadlineCycle)
                                         {
                                             return left.deadlineCycle < right.deadlineCycle;
                                         }
                                         return left.sequence < right.sequence;
                                     });
    m_nextDeadlineCycle.store(it->deadlineCycle, std::memory_order_release);
}

bool EeScheduler::hasReadyAtOrAbovePriority(int priority) const
{
    const int last = std::clamp(priority, 0, kPriorityCount - 1);
    for (int p = 0; p <= last; ++p)
    {
        if (!m_readyQueues[static_cast<size_t>(p)].empty())
        {
            return true;
        }
    }
    return false;
}

void EeScheduler::renewTimeSlice()
{
    m_sliceEndCycle = m_eeCycle + kDefaultTimeSliceCycles;
    m_timeSliceExpired = false;
}

void EeScheduler::copyMainContextToRuntime()
{
    const GuestThread *main = thread(kMainThreadId);
    if (main)
    {
        m_runtime.m_cpuContext = main->context;
    }
}

void EeScheduler::publishDebugContext(const R5900Context &context)
{
    m_runtime.m_debugPc.store(context.pc, std::memory_order_relaxed);
    m_runtime.m_debugRa.store(getRegU32(&context, 31), std::memory_order_relaxed);
    m_runtime.m_debugSp.store(getRegU32(&context, 29), std::memory_order_relaxed);
    m_runtime.m_debugGp.store(getRegU32(&context, 28), std::memory_order_relaxed);
}

void EeScheduler::publishIdleDebugContext()
{
    // Temporary IRQ/RPC/alarm invocations deliberately return to PC=0. Once
    // the scheduler is idle, show a real EE thread context instead of leaving
    // the debugger pinned to that completed dispatcher frame.
    const GuestThread *selected = thread(kMainThreadId);
    if (!selected)
    {
        for (const auto &[id, candidate] : m_threads)
        {
            if (id > 0 && candidate.status != EeThreadStatus::Dormant)
            {
                selected = &candidate;
                break;
            }
        }
    }

    if (selected)
    {
        publishDebugContext(selected->activeContext());
    }
}

// ---------------------------------------------------------------------------
// Item 39n (halogen savestates): full kernel-state capture and restore.
// ---------------------------------------------------------------------------

void EeScheduler::requestQuiescentCallback(std::function<void()> callback)
{
    std::lock_guard<std::mutex> lock(m_quiescentMutex);
    m_quiescentCallback = std::move(callback);
}

namespace
{
    void writeWaitPayload(ps2x::SavestateWriter &writer, const EeWaitState &wait)
    {
        writer.u8(static_cast<uint32_t>(wait.reason));
        switch (wait.reason)
        {
        case EeWaitReason::Semaphore:
            if (const auto *p = std::get_if<EeSemaphoreWait>(&wait.payload))
                writer.i32(p->id);
            else
                writer.i32(0);
            break;
        case EeWaitReason::EventFlag:
            if (const auto *p = std::get_if<EeEventFlagWait>(&wait.payload))
            {
                writer.i32(p->id);
                writer.u32(p->bits);
                writer.u32(p->mode);
                writer.u32(p->resultAddress);
            }
            else
            {
                writer.i32(0);
                writer.u32(0);
                writer.u32(0);
                writer.u32(0);
            }
            break;
        case EeWaitReason::VSync:
            if (const auto *p = std::get_if<EeVSyncWait>(&wait.payload))
            {
                writer.u64(p->afterTick);
                writer.i32(p->fixedResult);
            }
            else
            {
                writer.u64(0);
                writer.i32(-1);
            }
            break;
        case EeWaitReason::External:
            if (const auto *p = std::get_if<EeExternalWait>(&wait.payload))
            {
                writer.u32(p->type);
                writer.u64(p->token);
            }
            else
            {
                writer.u32(0);
                writer.u64(0);
            }
            break;
        default:
            break;
        }
    }

    EeWaitState readWaitPayload(ps2x::SavestateReader &reader)
    {
        EeWaitState wait{};
        wait.reason = static_cast<EeWaitReason>(reader.u8());
        switch (wait.reason)
        {
        case EeWaitReason::Semaphore:
            wait.payload = EeSemaphoreWait{static_cast<int>(reader.i32())};
            break;
        case EeWaitReason::EventFlag:
        {
            EeEventFlagWait flag{};
            flag.id = reader.i32();
            flag.bits = static_cast<uint32_t>(reader.u32());
            flag.mode = static_cast<uint32_t>(reader.u32());
            flag.resultAddress = static_cast<uint32_t>(reader.u32());
            wait.payload = flag;
            break;
        }
        case EeWaitReason::VSync:
        {
            EeVSyncWait vsync{};
            vsync.afterTick = reader.u64();
            vsync.fixedResult = reader.i32();
            wait.payload = vsync;
            break;
        }
        case EeWaitReason::External:
        {
            EeExternalWait external{};
            external.type = static_cast<uint32_t>(reader.u32());
            external.token = reader.u64();
            wait.payload = external;
            break;
        }
        default:
            break;
        }
        return wait;
    }

    void writeInvocation(ps2x::SavestateWriter &writer, const GuestInvocation &invocation)
    {
        writer.u8(static_cast<uint32_t>(invocation.kind));
        writer.u64(invocation.sequence);
        writer.u64(invocation.tag);
        writer.pod(invocation.context);
    }

    GuestInvocation readInvocation(ps2x::SavestateReader &reader)
    {
        GuestInvocation invocation{};
        invocation.kind = static_cast<GuestInvocationKind>(reader.u8());
        invocation.sequence = reader.u64();
        invocation.tag = reader.u64();
        reader.pod(invocation.context);
        return invocation;
    }

    void writeIntList(ps2x::SavestateWriter &writer, const std::deque<int> &ids)
    {
        writer.u32(ids.size());
        for (const int id : ids)
            writer.i32(id);
    }

    std::deque<int> readIntList(ps2x::SavestateReader &reader)
    {
        std::deque<int> ids;
        const uint64_t count = reader.u32();
        for (uint64_t i = 0; i < count && reader.ok(); ++i)
            ids.push_back(reader.i32());
        return ids;
    }
} // namespace

void EeScheduler::writeState(ps2x::SavestateWriter &writer) const
{
    writer.u32(1); // format version
    writer.u64(m_eeCycle);
    writer.u64(m_iopPendingEeCycles);
    writer.u64(m_sliceEndCycle);
    writer.u32(m_cycleRateQ16);
    writer.u32(m_cycleRateAcc);
    writer.u64(m_vsyncTick);
    writer.u64(m_eventSequence);
    writer.u64(m_invocationSequence);
    writer.u32(m_vsyncFlagAddress);
    writer.u32(m_vsyncTickAddress);
    writer.u32(m_gsVSyncCallback);
    writer.u32(m_gsVSyncCallbackGp);
    writer.u32(m_gsVSyncCallbackSp);
    writer.u32(m_pendingEeTimerInterrupts);
    writer.u32(m_enabledIntcMask);
    writer.u32(m_enabledDmacMask);
    writer.i32(m_nextThreadId);
    writer.i32(m_nextInvocationThreadId);
    writer.i32(m_nextSemaphoreId);
    writer.i32(m_nextEventFlagId);
    writer.i32(m_nextAlarmId);
    writer.i32(m_nextIntcHandlerId);
    writer.i32(m_nextDmacHandlerId);
    writer.i32(m_intcHeadOrder);
    writer.i32(m_intcTailOrder);
    writer.i32(m_dmacHeadOrder);
    writer.i32(m_dmacTailOrder);
    writer.i32(m_currentThreadId);
    writer.u8(m_rescheduleRequested ? 1u : 0u);
    writer.u8(m_timeSliceExpired ? 1u : 0u);

    writer.u32(kPriorityCount);
    for (const auto &queue : m_readyQueues)
        writeIntList(writer, queue);

    writer.u32(m_threads.size());
    for (const auto &[id, thread] : m_threads)
    {
        writer.i32(thread.id);
        writer.u8(static_cast<uint32_t>(thread.status));
        writer.i32(thread.initialPriority);
        writer.i32(thread.currentPriority);
        writer.u32(thread.entry);
        writer.u32(thread.stack);
        writer.u32(thread.stackSize);
        writer.u32(thread.gp);
        writer.u32(thread.attr);
        writer.u32(thread.option);
        writer.u32(thread.arg);
        writer.i32(thread.suspendCount);
        writer.u32(thread.wakeupCount);
        writer.u8(thread.ownsStack ? 1u : 0u);
        writer.u32(thread.tlsBase);
        writer.pod(thread.context);
        writeWaitPayload(writer, thread.wait);
        writer.u8(thread.wait.completion ? 1u : 0u); // dropped: not serializable
        writer.u8(thread.resumeCompletion ? 1u : 0u);
        writer.u32(thread.invocations.size());
        for (const auto &invocation : thread.invocations)
            writeInvocation(writer, invocation);
    }


    writer.u32(m_semaphores.size());
    for (const auto &[id, semaphore] : m_semaphores)
    {
        writer.i32(semaphore.id);
        writer.i32(semaphore.count);
        writer.i32(semaphore.maxCount);
        writer.i32(semaphore.initCount);
        writer.u32(semaphore.attr);
        writer.u32(semaphore.option);
        writeIntList(writer, semaphore.waiters);
    }

    writer.u32(m_eventFlags.size());
    for (const auto &[id, flag] : m_eventFlags)
    {
        writer.i32(flag.id);
        writer.u32(flag.attr);
        writer.u32(flag.option);
        writer.u32(flag.initBits);
        writer.u32(flag.bits);
        writeIntList(writer, flag.waiters);
    }

    writer.u32(m_alarms.size());
    for (const auto &[id, alarm] : m_alarms)
    {
        writer.i32(alarm.id);
        writer.u16(alarm.ticks);
        writer.u32(alarm.handler);
        writer.u32(alarm.argument);
        writer.u32(alarm.gp);
        writer.u32(alarm.sp);
    }

    const auto writeHandlers = [&writer](const std::unordered_map<int, EeIrqHandler> &handlers)
    {
        writer.u32(handlers.size());
        for (const auto &[id, handler] : handlers)
        {
            writer.i32(handler.id);
            writer.u32(handler.cause);
            writer.u32(handler.handler);
            writer.u32(handler.argument);
            writer.u32(handler.gp);
            writer.u32(handler.sp);
            writer.u8(handler.enabled ? 1u : 0u);
            writer.i32(handler.order);
        }
    };
    writeHandlers(m_intcHandlers);
    writeHandlers(m_dmacHandlers);

    {
        std::lock_guard<std::mutex> lock(m_eventMutex);
        writer.u32(m_deadlines.size());
        for (const auto &scheduled : m_deadlines)
        {
            writer.u64(scheduled.deadlineCycle);
            writer.u8(static_cast<uint32_t>(scheduled.event.type));
            writer.u32(scheduled.event.id);
            writer.u64(scheduled.event.value);
            writer.u64(scheduled.sequence);
        }
        writer.u32(m_events.size());
        for (const auto &event : m_events)
        {
            writer.u8(static_cast<uint32_t>(event.type));
            writer.u32(event.id);
            writer.u64(event.value);
        }
        writer.u32(m_pendingInvocations.size());
        for (const auto &invocation : m_pendingInvocations)
            writeInvocation(writer, invocation);
        writer.u32(m_invocationStackTops.size());
        for (const auto &[key, value] : m_invocationStackTops)
        {
            writer.u64(key);
            writer.u32(value);
        }
        writer.u64(m_nextDeadlineCycle.load(std::memory_order_relaxed));
    }
}

bool EeScheduler::readState(ps2x::SavestateReader &reader)
{
    assertExecutor();
    const uint64_t version = reader.u32();
    if (version != 1u || !reader.ok())
    {
        std::cerr << "[EeScheduler] savestate: bad kernel version " << version << std::endl;
        return false;
    }
    m_eeCycle = reader.u64();
    m_iopPendingEeCycles = reader.u64();
    m_sliceEndCycle = reader.u64();
    m_cycleRateQ16 = static_cast<uint32_t>(reader.u32());
    m_cycleRateAcc = static_cast<uint32_t>(reader.u32());
    m_vsyncTick = reader.u64();
    m_eventSequence = reader.u64();
    m_invocationSequence = reader.u64();
    m_vsyncFlagAddress = static_cast<uint32_t>(reader.u32());
    m_vsyncTickAddress = static_cast<uint32_t>(reader.u32());
    m_gsVSyncCallback = static_cast<uint32_t>(reader.u32());
    m_gsVSyncCallbackGp = static_cast<uint32_t>(reader.u32());
    m_gsVSyncCallbackSp = static_cast<uint32_t>(reader.u32());
    m_pendingEeTimerInterrupts = static_cast<uint32_t>(reader.u32());
    m_enabledIntcMask = static_cast<uint32_t>(reader.u32());
    m_enabledDmacMask = static_cast<uint32_t>(reader.u32());
    m_nextThreadId = reader.i32();
    m_nextInvocationThreadId = reader.i32();
    m_nextSemaphoreId = reader.i32();
    m_nextEventFlagId = reader.i32();
    m_nextAlarmId = reader.i32();
    m_nextIntcHandlerId = reader.i32();
    m_nextDmacHandlerId = reader.i32();
    m_intcHeadOrder = reader.i32();
    m_intcTailOrder = reader.i32();
    m_dmacHeadOrder = reader.i32();
    m_dmacTailOrder = reader.i32();
    m_currentThreadId = reader.i32();
    m_rescheduleRequested = reader.u8() != 0u;
    m_timeSliceExpired = reader.u8() != 0u;

    m_readyQueues = {};
    const uint64_t priorities = reader.u32();
    for (uint64_t i = 0; i < priorities && i < kPriorityCount && reader.ok(); ++i)
        m_readyQueues[i] = readIntList(reader);

    m_threads.clear();
    const uint64_t threadCount = reader.u32();
    int droppedFunctions = 0;
    for (uint64_t i = 0; i < threadCount && reader.ok(); ++i)
    {
        GuestThread thread{};
        thread.id = reader.i32();
        thread.status = static_cast<EeThreadStatus>(reader.u8());
        thread.initialPriority = reader.i32();
        thread.currentPriority = reader.i32();
        thread.entry = static_cast<uint32_t>(reader.u32());
        thread.stack = static_cast<uint32_t>(reader.u32());
        thread.stackSize = static_cast<uint32_t>(reader.u32());
        thread.gp = static_cast<uint32_t>(reader.u32());
        thread.attr = static_cast<uint32_t>(reader.u32());
        thread.option = static_cast<uint32_t>(reader.u32());
        thread.arg = static_cast<uint32_t>(reader.u32());
        thread.suspendCount = reader.i32();
        thread.wakeupCount = static_cast<uint32_t>(reader.u32());
        thread.ownsStack = reader.u8() != 0u;
        thread.tlsBase = static_cast<uint32_t>(reader.u32());
        reader.pod(thread.context);
        thread.wait = readWaitPayload(reader);
        if (reader.u8() != 0u)
            ++droppedFunctions; // wait completion: dropped
        if (reader.u8() != 0u)
            ++droppedFunctions; // resumeCompletion: dropped
        const uint64_t invocationCount = reader.u32();
        for (uint64_t k = 0; k < invocationCount && reader.ok(); ++k)
        {
            GuestInvocation invocation = readInvocation(reader);
            if (invocation.onComplete)
                ++droppedFunctions;
            thread.invocations.push_back(std::move(invocation));
        }
        m_threads[thread.id] = std::move(thread);
    }

    m_semaphores.clear();
    const uint64_t semaphoreCount = reader.u32();
    for (uint64_t i = 0; i < semaphoreCount && reader.ok(); ++i)
    {
        EeSemaphore semaphore{};
        semaphore.id = reader.i32();
        semaphore.count = reader.i32();
        semaphore.maxCount = reader.i32();
        semaphore.initCount = reader.i32();
        semaphore.attr = static_cast<uint32_t>(reader.u32());
        semaphore.option = static_cast<uint32_t>(reader.u32());
        semaphore.waiters = readIntList(reader);
        m_semaphores[semaphore.id] = std::move(semaphore);
    }

    m_eventFlags.clear();
    const uint64_t eventFlagCount = reader.u32();
    for (uint64_t i = 0; i < eventFlagCount && reader.ok(); ++i)
    {
        EeEventFlag flag{};
        flag.id = reader.i32();
        flag.attr = static_cast<uint32_t>(reader.u32());
        flag.option = static_cast<uint32_t>(reader.u32());
        flag.initBits = static_cast<uint32_t>(reader.u32());
        flag.bits = static_cast<uint32_t>(reader.u32());
        flag.waiters = readIntList(reader);
        m_eventFlags[flag.id] = std::move(flag);
    }

    m_alarms.clear();
    const uint64_t alarmCount = reader.u32();
    for (uint64_t i = 0; i < alarmCount && reader.ok(); ++i)
    {
        EeAlarm alarm{};
        alarm.id = reader.i32();
        alarm.ticks = static_cast<uint16_t>(reader.u16());
        alarm.handler = static_cast<uint32_t>(reader.u32());
        alarm.argument = static_cast<uint32_t>(reader.u32());
        alarm.gp = static_cast<uint32_t>(reader.u32());
        alarm.sp = static_cast<uint32_t>(reader.u32());
        m_alarms[alarm.id] = std::move(alarm);
    }

    const auto readHandlers = [this, &reader](std::unordered_map<int, EeIrqHandler> &handlers)
    {
        handlers.clear();
        const uint64_t count = reader.u32();
        for (uint64_t i = 0; i < count && reader.ok(); ++i)
        {
            EeIrqHandler handler{};
            handler.id = reader.i32();
            handler.cause = static_cast<uint32_t>(reader.u32());
            handler.handler = static_cast<uint32_t>(reader.u32());
            handler.argument = static_cast<uint32_t>(reader.u32());
            handler.gp = static_cast<uint32_t>(reader.u32());
            handler.sp = static_cast<uint32_t>(reader.u32());
            handler.enabled = reader.u8() != 0u;
            handler.order = reader.i32();
            handlers[handler.id] = std::move(handler);
        }
    };
    readHandlers(m_intcHandlers);
    readHandlers(m_dmacHandlers);

    {
        std::lock_guard<std::mutex> lock(m_eventMutex);
        m_events.clear();
        m_pendingInvocations.clear();
        m_invocationStackTops.clear();
        m_deadlines.clear();
        // Host deadlines from the saving process are meaningless here: re-anchor
        // every event to now plus its remaining guest-cycle distance (nominal
        // EE clock). Late vblanks re-anchor themselves in processDueDeadlines.
        const auto now = std::chrono::steady_clock::now();
        const uint64_t deadlineCount = reader.u32();
        for (uint64_t i = 0; i < deadlineCount && reader.ok(); ++i)
        {
            ScheduledEvent scheduled{};
            scheduled.deadlineCycle = reader.u64();
            scheduled.event.type = static_cast<EeEventType>(reader.u8());
            scheduled.event.id = static_cast<uint32_t>(reader.u32());
            scheduled.event.value = reader.u64();
            scheduled.sequence = reader.u64();
            const uint64_t delta = scheduled.deadlineCycle > m_eeCycle ? scheduled.deadlineCycle - m_eeCycle : 0u;
            // ~ns at the nominal EE clock (1e9 / 294912000 ~= 1000/295), clamped to 200 ms.
            uint64_t hostNs = delta * 1000ull / 295ull;
            if (hostNs > 200000000ull)
                hostNs = 200000000ull;
            scheduled.hostDeadline = now + std::chrono::nanoseconds(static_cast<long long>(hostNs));
            m_deadlines.push_back(std::move(scheduled));
        }
        const uint64_t eventCount = reader.u32();
        for (uint64_t i = 0; i < eventCount && reader.ok(); ++i)
        {
            EeEvent event{};
            event.type = static_cast<EeEventType>(reader.u8());
            event.id = static_cast<uint32_t>(reader.u32());
            event.value = reader.u64();
            m_events.push_back(event);
        }
        const uint64_t invocationCount = reader.u32();
        for (uint64_t i = 0; i < invocationCount && reader.ok(); ++i)
            m_pendingInvocations.push_back(readInvocation(reader));
        const uint64_t stackTopCount = reader.u32();
        for (uint64_t i = 0; i < stackTopCount && reader.ok(); ++i)
            m_invocationStackTops[reader.u64()] = static_cast<uint32_t>(reader.u32());
        m_nextDeadlineCycle.store(reader.u64(), std::memory_order_relaxed);
    }
    updateNextDeadline();
    m_insideInterrupt = false;
    m_debugPublishCountdown = 0u;

    if (droppedFunctions > 0)
        std::cerr << "[EeScheduler] savestate: dropped " << droppedFunctions
                  << " non-serializable completion callbacks" << std::endl;
    if (!reader.ok())
    {
        std::cerr << "[EeScheduler] savestate: kernel state truncated" << std::endl;
        return false;
    }
    std::cerr << "[EeScheduler] savestate: restored " << m_threads.size() << " threads, "
              << m_semaphores.size() << " semas, " << m_eventFlags.size() << " event flags, eeCycle="
              << m_eeCycle << " vsyncTick=" << m_vsyncTick << std::endl;
    return true;
}
