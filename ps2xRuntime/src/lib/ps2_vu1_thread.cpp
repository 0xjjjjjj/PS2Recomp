#include "runtime/ps2_vu1_thread.h"

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif
#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#endif
#include "runtime/ps2_round.h"
#include "runtime/ps2_fpenv.h"

namespace vu1thread
{
void recycleBufs(Item &item);
}
namespace vu1thread
{
std::atomic<uint64_t> g_stat[kStats];
std::atomic<uint64_t> g_waitNs{0}, g_workNs{0}; // EE waits; worker time in items
std::atomic<uint64_t> g_waitBy[kStats], g_waitNsBy[kStats];
alignas(64) std::atomic<uint64_t> g_posted{0}; // ring write index (EE), its own cache line
alignas(64) std::atomic<uint64_t> g_done{0};   // ring read index (worker)
bool g_statsOn = [] { // or FPLOG token vu1stats (winbridge)
    const char *s = std::getenv("HALOGEN_VU1_THREAD_STATS");
    const char *f = std::getenv("HALOGEN_FPLOG");
    return (s && std::atoi(s) != 0) || (f && std::strstr(f, "vu1stats"));
}();

namespace
{
const bool g_enabled = [] { // HALOGEN_VU1_THREAD=1 (or FPLOG token vu1thread, for winbridge): on
    const char *t = std::getenv("HALOGEN_VU1_THREAD");
    if (t)
        return std::atoi(t) != 0;
    const char *f = std::getenv("HALOGEN_FPLOG");
    return f && std::strstr(f, "vu1thread") && !std::strstr(f, "novu1thread");
}();
constexpr uint64_t kRing = 1024; // kicks in flight: the EE waits past this, so latency stays bounded
Item g_ring[kRing];              // single producer (EE), single consumer (worker)
alignas(64) std::atomic<uint64_t> g_queuedBytes{0};
alignas(64) std::atomic<bool> g_sleeping{false};
std::atomic<int> g_waiters{0}; // threads in waitDrained (EE, plus GS entries from other threads)
// Only for the condition variables (an OS wait after a bounded spin). Never destroyed: the
// worker still waits on them while exit() runs static destructors (that hung at exit).
std::mutex &g_mu = *new std::mutex;
std::condition_variable &g_cvWork = *new std::condition_variable, &g_cvDone = *new std::condition_variable;
std::atomic<uint64_t> g_workerTid{0};
RunFn g_run = nullptr;
FbrstFn g_fbrstFn = nullptr;
void *g_fbrstUser = nullptr;
uint32_t g_curFbrst = 0; // worker only
void *g_user = nullptr;
std::mutex g_spareMu;
std::vector<std::vector<uint8_t>> g_spareBufs;
std::vector<Item> g_spareItems;
constexpr size_t kMaxQueuedBytes = 32u << 20; // the EE waits past this: a bound, never a deadlock

uint64_t tid()
{
#ifdef _WIN32
    return GetCurrentThreadId();
#elif defined(__APPLE__)
    return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(pthread_self())); // pthread_t is a pointer
#else
    return static_cast<uint64_t>(pthread_self());
#endif
}

size_t bytesOf(const Item &it)
{
    size_t n = 0;
    for (const auto &b : it.gif) n += b.size();
    for (const auto &b : it.vif1) n += b.size();
    return n;
}

void fpGet(uint32_t &mxcsr, uint16_t &cw)
{
#if (defined(__x86_64__) || defined(_M_X64)) && defined(__GNUC__)
    __asm__ __volatile__("stmxcsr %0" : "=m"(mxcsr));
    __asm__ __volatile__("fnstcw %0" : "=m"(cw));
#else
    mxcsr = static_cast<uint32_t>(ps2round::get());
    cw = 0;
#endif
}

void fpSet(uint32_t mxcsr, uint16_t cw)
{
#if (defined(__x86_64__) || defined(_M_X64)) && defined(__GNUC__)
    __asm__ __volatile__("ldmxcsr %0" : : "m"(mxcsr));
    __asm__ __volatile__("fldcw %0" : : "m"(cw));
#else
    (void)cw;
    ps2round::set(static_cast<int>(mxcsr));
#endif
}

inline void pause()
{
#if defined(__x86_64__) || defined(_M_X64)
    _mm_pause();
#else
    std::this_thread::yield();
#endif
}

void loop()
{
    ps2fpenv::threadStart("vu1");
    g_workerTid.store(tid(), std::memory_order_release);
    uint32_t curMx = 0;
    uint16_t curCw = 0;
    fpGet(curMx, curCw);
    for (uint64_t done = 0;; )
    {
        // kicks come in bursts: a short spin first, then sleep (a futex/condition wait per kick costs the EE)
        for (int i = 0; i < 4000 && g_posted.load(std::memory_order_acquire) == done; ++i)
            pause();
        if (g_posted.load(std::memory_order_acquire) == done)
        {
            std::unique_lock<std::mutex> lk(g_mu);
            g_sleeping.store(true, std::memory_order_seq_cst);
            g_cvWork.wait(lk, [done] { return g_posted.load(std::memory_order_seq_cst) != done; });
            g_sleeping.store(false, std::memory_order_relaxed);
        }
        Item &it = g_ring[done % kRing];
        g_queuedBytes.fetch_sub(bytesOf(it), std::memory_order_relaxed);
        if (it.mxcsr != curMx || it.fpucw != curCw)
        {
            fpSet(it.mxcsr, it.fpucw);
            curMx = it.mxcsr;
            curCw = it.fpucw;
        }
        g_curFbrst = it.fbrst;
        const auto w0 = g_statsOn ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        g_run(g_user, it);
        if (g_statsOn)
            g_workNs.fetch_add(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now() - w0).count()),
                               std::memory_order_relaxed);
        recycleBufs(it);
        g_done.store(++done, std::memory_order_seq_cst);
        if (g_waiters.load(std::memory_order_seq_cst) > 0)
        {
            std::lock_guard<std::mutex> lk(g_mu);
            g_cvDone.notify_all();
        }
    }
}
} // namespace

bool enabled() { return g_enabled; }

bool onWorker() { return g_workerTid.load(std::memory_order_relaxed) == tid(); }

void start(RunFn fn, void *user)
{
    if (!g_enabled || g_run)
        return;
    g_run = fn;
    g_user = user;
    std::thread(loop).detach(); // lives as long as the process: the EE may post until exit
    std::fprintf(stderr, "[vu1thread] worker on: VIF1 and GIF kicks run on their own thread\n");
}

void setFbrst(FbrstFn fn, void *user)
{
    g_fbrstFn = fn;
    g_fbrstUser = user;
}

uint32_t itemFbrst() { return g_curFbrst; }

void post(Item &&item)
{
    fpGet(item.mxcsr, item.fpucw);
    item.fbrst = g_fbrstFn ? g_fbrstFn(g_fbrstUser) : 0u;
    const size_t n = bytesOf(item);
    const uint64_t at = g_posted.load(std::memory_order_relaxed);
    if (at - g_done.load(std::memory_order_acquire) >= kRing ||
        g_queuedBytes.load(std::memory_order_relaxed) + n > kMaxQueuedBytes)
        waitDrained(false, SyncOther); // ring full: let the worker catch up (bounded latency, never a deadlock)
    g_queuedBytes.fetch_add(n, std::memory_order_relaxed);
    g_ring[at % kRing] = std::move(item);
    g_posted.store(at + 1, std::memory_order_seq_cst);
    if (g_sleeping.load(std::memory_order_seq_cst))
    {
        std::lock_guard<std::mutex> lk(g_mu);
        g_cvWork.notify_one();
    }
    deliverLate();
}

void waitDrained(bool deliver, Stat why)
{
    if (onWorker())
        return;
    const uint64_t target = g_posted.load(std::memory_order_relaxed);
    if (g_done.load(std::memory_order_acquire) >= target)
        return;
    count(SyncWaited);
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 2000 && g_done.load(std::memory_order_acquire) < target; ++i)
        pause();
    if (g_done.load(std::memory_order_acquire) < target)
    {
        std::unique_lock<std::mutex> lk(g_mu);
        g_waiters.fetch_add(1, std::memory_order_seq_cst); // a bool here: the first waiter out muted the rest
        g_cvDone.wait(lk, [target] { return g_done.load(std::memory_order_seq_cst) >= target; });
        g_waiters.fetch_sub(1, std::memory_order_relaxed);
    }
    const uint64_t ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count());
    g_waitNs.fetch_add(ns, std::memory_order_relaxed);
    g_waitBy[why].fetch_add(1, std::memory_order_relaxed);
    g_waitNsBy[why].fetch_add(ns, std::memory_order_relaxed);
    if (deliver)
        deliverLate();
}

namespace
{
IrqFn g_irqFn = nullptr;
void *g_irqUser = nullptr;
std::atomic<int64_t> g_finishCredit{0}; // predicted FINISH interrupts the worker has not reached
std::atomic<uint32_t> g_late{0};
}

void setGsIrq(IrqFn fn, void *user)
{
    g_irqFn = fn;
    g_irqUser = user;
}

uint32_t scanFinish(const uint8_t *d, size_t n, uint32_t *signals)
{
    uint32_t found = 0;
    size_t pos = 0;
    while (pos + 16u <= n)
    {
        uint64_t tag, regs;
        std::memcpy(&tag, d + pos, 8);
        std::memcpy(&regs, d + pos + 8, 8);
        pos += 16u;
        const uint32_t nloop = tag & 0x7FFFu, flg = (tag >> 58) & 3u;
        uint32_t nreg = (tag >> 60) & 0xFu;
        if (nreg == 0u)
            nreg = 16u;
        if (flg == 0u)
        {
            for (uint32_t l = 0; l < nloop && pos + 16u <= n; ++l)
                for (uint32_t r = 0; r < nreg && pos + 16u <= n; ++r, pos += 16u)
                    if (((regs >> (4u * r)) & 0xFu) == 0xEu && (d[pos + 8] == 0x61u || d[pos + 8] == 0x60u))
                    {
                        if (d[pos + 8] == 0x61u)
                            ++found;
                        else if (signals)
                            ++*signals;
                    }
        }
        else if (flg == 1u)
            pos += 16u * ((static_cast<size_t>(nloop) * nreg + 1u) / 2u);
        else
            pos += 16u * static_cast<size_t>(nloop);
    }
    return found;
}

void predictFinish(uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        g_finishCredit.fetch_add(1, std::memory_order_relaxed);
        if (g_irqFn)
            g_irqFn(g_irqUser, 0u);
    }
}

void workerFinish()
{
    if (g_finishCredit.fetch_sub(1, std::memory_order_relaxed) > 0)
        return;
    g_finishCredit.fetch_add(1, std::memory_order_relaxed);
    count(FinishLate);
    g_late.fetch_add(1, std::memory_order_release);
}

void deliverLate()
{
    if (g_late.load(std::memory_order_relaxed) == 0u)
        return;
    for (uint32_t n = g_late.exchange(0, std::memory_order_acquire); n && g_irqFn; --n)
        g_irqFn(g_irqUser, 0u);
}

void recycleBufs(Item &item)
{
    std::lock_guard<std::mutex> lk(g_spareMu);
    for (auto *v : {&item.gif, &item.vif1})
    {
        for (auto &b : *v)
            if (b.capacity() && b.capacity() <= (4u << 20) && g_spareBufs.size() < 256u)
            {
                b.clear();
                g_spareBufs.push_back(std::move(b));
            }
        v->clear();
    }
}

void recycle(Item &item)
{
    recycleBufs(item);
    std::lock_guard<std::mutex> lk(g_spareMu);
    if (g_spareItems.size() < 64u)
        g_spareItems.push_back(std::move(item));
}

std::vector<uint8_t> takeBuf()
{
    std::lock_guard<std::mutex> lk(g_spareMu);
    if (g_spareBufs.empty())
        return {};
    std::vector<uint8_t> b = std::move(g_spareBufs.back());
    g_spareBufs.pop_back();
    return b;
}

Item takeItem()
{
    std::lock_guard<std::mutex> lk(g_spareMu);
    if (g_spareItems.empty())
        return {};
    Item it = std::move(g_spareItems.back());
    g_spareItems.pop_back();
    return it;
}

void report(int frame)
{
    if (!g_statsOn)
        return;
    static auto last = std::chrono::steady_clock::now(); // every 10 s (load-save frame numbers jump)
    const auto now = std::chrono::steady_clock::now();
    if (now - last < std::chrono::seconds(10))
        return;
    last = now;
    static const char *const names[kStats] = {
        "postVif1", "postGif", "postNormal", "gsPrivRd", "gsPrivWr", "vu1Mem", "vif1Reg", "vif1Fifo", "gifStat",
        "stub", "frameEnd", "vblank", "mesh", "slots", "gsEntry", "host", "other", "waited",
        "sig0", "sig1", "sig2", "sig3", "fin0", "fin1", "fin2", "fin3", "lbl0", "lbl1", "lbl2", "lbl3",
        "finIrq", "finLate", "mskp3", "p3held", "inline", "postCsr", "gsDisplayWr", "meshRace"};
    std::fprintf(stderr, "[vu1thread] f=%d waitMs=%.1f workMs=%.1f finCredit=%lld", frame, g_waitNs.load() / 1e6,
                 g_workNs.load() / 1e6, static_cast<long long>(g_finishCredit.load()));
    for (int i = 0; i < kStats; ++i)
        if (const uint64_t v = g_stat[i].load(std::memory_order_relaxed))
            std::fprintf(stderr, " %s=%llu", names[i], static_cast<unsigned long long>(v));
    for (int i = 0; i < kStats; ++i)
        if (const uint64_t v = g_waitBy[i].load(std::memory_order_relaxed))
            std::fprintf(stderr, " w.%s=%llu/%.0fms", names[i], static_cast<unsigned long long>(v),
                         g_waitNsBy[i].load() / 1e6);
    std::fprintf(stderr, "\n");
}
} // namespace vu1thread
