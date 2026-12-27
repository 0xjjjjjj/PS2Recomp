#include "runtime/ps2_vu1.h"
#include "runtime/gs/ps2_gif_arbiter.h"
#include "runtime/gs/gs_frontend.h"
#include "runtime/ps2_memory.h"
#include "ps2_vu1_detail.h"

#include <algorithm>
#include <cfenv>
#include <chrono>
#include <atomic> // [tmp] r7a item 1a
#include <iostream> // [tmp] r3a item 1
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <ps2_log.h>
#include <string>
#include <vector>

// [tmp] Task 1 (3D pipeline): current halogen display frame; defined in
// halogen's src/main_headless_render.cpp, weak so other binaries still link.
#ifdef _WIN32 // PE/COFF weak data is unreliable: one owner (halogen core or vif1)
extern int g_vifLogFrame;
#else
__attribute__((weak)) int g_vifLogFrame = 0;
#endif
// [tmp] item 2: enable switch for the [tmp] per-event logs below (0 = off).
// Halogen may provide a strong definition to re-enable. Remove with [tmp] logs.
#ifdef _WIN32 // PE/COFF weak data is unreliable: one owner (halogen core or vif1)
extern int g_vifTmpLog;
#else
__attribute__((weak)) int g_vifTmpLog = 0;
#endif
#define TMP_LOG(x)                                                                                                     \
    do                                                                                                                 \
    {                                                                                                                  \
        if (g_vifTmpLog)                                                                                               \
            RUNTIME_ERROR(x);                                                                                          \
    } while (0)

namespace
{
    constexpr uint8_t laneForComponent(uint32_t component)
    {
        return static_cast<uint8_t>(1u << (3u - component));
    }
}

void VU1Interpreter::addVfRead(InstructionUsage &usage, uint8_t reg, uint8_t lanes)
{
    if (lanes == 0u)
        return;
    for (uint32_t index = 0; index < usage.vfReadCount; ++index)
    {
        if (usage.vfRead[index].reg == reg)
        {
            usage.vfRead[index].lanes |= lanes;
            return;
        }
    }
    if (usage.vfReadCount < usage.vfRead.size())
        usage.vfRead[usage.vfReadCount++] = {reg, lanes};
}

void VU1Interpreter::addVfWrite(InstructionUsage &usage, uint8_t reg, uint8_t lanes)
{
    if (reg == 0u || lanes == 0u)
        return;
    if (usage.vfWrite.reg == 0u)
        usage.vfWrite = {reg, lanes};
    else if (usage.vfWrite.reg == reg)
        usage.vfWrite.lanes |= lanes;
}

uint8_t VU1Interpreter::vfReadLanes(const InstructionUsage &usage, uint8_t reg)
{
    for (uint32_t index = 0; index < usage.vfReadCount; ++index)
    {
        if (usage.vfRead[index].reg == reg)
            return usage.vfRead[index].lanes;
    }
    return 0u;
}

VU1Interpreter::VU1Interpreter(Unit unit)
    : m_unit(unit)
{
    reset();
}

void VU1Interpreter::resetScheduler()
{
    m_flagPipeline = {};
    m_fdiv = {};
    m_efu = {};
    { // [tmp] r3m: stores still queued when execute()/reset() wipes the pipeline
        uint32_t r3mN = 0;
        for (const PendingStore &store : m_storePipeline)
            if (store.valid)
                ++r3mN;
        if (r3mN > 0)
            std::cerr << "[tmp] r3m WIPE n=" << r3mN << " cyc=" << m_cycle
                      << " mscal=0x" << std::hex << g_tmpVuMscalPC
                      << " frame=" << std::dec << g_vifLogFrame << '\n';
    }
    m_storePipeline = {};
    m_vfWritePipeline = {};
    m_viWritePipeline = {};
    m_accWritePipeline = {};
    m_xgkick = {};
    m_vfReady = {};
    m_viReady = {};
    m_accReady = {};
    m_vfLatestWrite = {};
    m_viLatestWrite = {};
    m_accLatestWrite = {};
    m_nextWriteSequence = 0;
    m_efuResourceReady = 0;
    m_commitMinReady = 0;
    m_workingClip = m_state.clip;
    m_viBranchBackupValue = 0;
    m_viBranchBackupReg = 0;
    m_viBranchBackupValid = false;
    m_stopRequested = false;
    m_pendingHaltD = false;
    m_pendingHaltT = false;
}

void VU1Interpreter::reset()
{
    std::memset(&m_state, 0, sizeof(m_state));
    m_state.vf[0][3] = 1.0f;
    m_state.q = 1.0f;
    m_state.r = 0x3F800000u;
    m_cycle = 0;
    resetScheduler();
}

float VU1Interpreter::broadcast(const float *vf, uint8_t bc)
{
    return normalizeOperand(vf[bc & 3u]);
}

// [tmp] r7a item 1a (round 5): does CoN's VU1 ever see exponent-255 (host Inf/NaN)
// operands, given normalizeOperand clamps them? Armed with HALOGEN_R7A=1.
static std::atomic<unsigned long long> g_tmpR7aNormCalls{0};
static std::atomic<unsigned long long> g_tmpR7aExp255{0};
static const bool g_tmpR7aOn = std::getenv("HALOGEN_R7A") != nullptr;

// [tmp] vustat: per-start-PC VU1 cycles/pairs/budget exits per HALOGEN_VUSTAT frames
namespace
{
    struct TmpVuStat
    {
        unsigned long long runs, resumes, cycles, pairs, budgetExits, eEnds, hostNs;
    };
    TmpVuStat g_tmpVuStat[3 * 2048]; // unit 0 = VU0, 1 = VU1 interpreted, 2 = VU1 native
    const int g_tmpVuStatEvery = [] {
        const char *e = std::getenv("HALOGEN_VUSTAT");
        return e ? std::atoi(e) : 0;
    }();
    int g_tmpVuStatNext = 0;
    uint32_t g_tmpVuStatEngine0 = 0;
}
uint32_t Rcc2TargetTotal(uint32_t i) __attribute__((weak)); // [tmp] vustat: engine frame count
static void tmpVuStatRecord(uint32_t pc, bool resumed, unsigned long long cyc, unsigned long long pairs,
                            bool budget, bool ended, int unit = 1, unsigned long long hostNs = 0)
{
    TmpVuStat &s = g_tmpVuStat[unit * 2048 + ((pc >> 3) & 2047u)];
    s.hostNs += hostNs;
    (resumed ? s.resumes : s.runs) += 1;
    s.cycles += cyc;
    s.pairs += pairs;
    s.budgetExits += budget ? 1 : 0;
    s.eEnds += ended ? 1 : 0;
    if (g_vifLogFrame < g_tmpVuStatNext)
        return;
    const uint32_t eng = Rcc2TargetTotal ? Rcc2TargetTotal(0) : 0;
    if (g_tmpVuStatNext != 0)
    {
        const uint32_t de = eng - g_tmpVuStatEngine0;
        unsigned long long tc = 0, tp = 0, ns[3] = {0, 0, 0};
        for (uint32_t i = 0; i < 3u * 2048u; ++i)
        {
            tc += g_tmpVuStat[i].cycles;
            tp += g_tmpVuStat[i].pairs;
            ns[i / 2048u] += g_tmpVuStat[i].hostNs;
        }
        static auto wall0 = std::chrono::steady_clock::now();
        const auto wall1 = std::chrono::steady_clock::now();
        const double wallNs = std::chrono::duration<double, std::nano>(wall1 - wall0).count();
        wall0 = wall1;
        std::fprintf(stderr, "[tmp] vustat f=%d engineFrames=%u dEngine=%u cyc=%llu pairs=%llu cycPerEng=%llu "
                     "host%% vu0=%.1f vu1interp=%.1f vu1native=%.1f\n", g_vifLogFrame, eng, de, tc, tp,
                     de ? tc / de : 0ull, 100.0 * ns[0] / wallNs, 100.0 * ns[1] / wallNs, 100.0 * ns[2] / wallNs);
        static const char *const unitName[3] = {"vu0", "vu1", "vu1native"};
        for (uint32_t i = 0; i < 3u * 2048u; ++i)
        {
            const TmpVuStat &t = g_tmpVuStat[i];
            if (t.runs + t.resumes == 0)
                continue;
            std::fprintf(stderr,
                         "[tmp] vustat  unit=%s pc=0x%x runs=%llu resumes=%llu cyc=%llu pairs=%llu budget=%llu eEnd=%llu "
                         "hostUs=%llu\n", unitName[i / 2048u], (i % 2048u) << 3, t.runs, t.resumes, t.cycles, t.pairs,
                         t.budgetExits, t.eEnds, t.hostNs / 1000ull);
        }
    }
    std::memset(g_tmpVuStat, 0, sizeof(g_tmpVuStat));
    g_tmpVuStatEngine0 = eng;
    g_tmpVuStatNext = g_vifLogFrame + g_tmpVuStatEvery;
}
// [tmp] HALOGEN_VU_NOFAST=1 turns off the three VU1 fast paths for in-game A/B timing
static const bool g_tmpVuNoFast = std::getenv("HALOGEN_VU_NOFAST") != nullptr;
static uint32_t g_tmpVuStatStartPcU[2] = {0, 0}; // [tmp] vustat: start PC of the last execute(), per unit
#define g_tmpVuStatStartPc g_tmpVuStatStartPcU[m_unit == Unit::VU1 ? 1 : 0]
static bool g_tmpVuStatResumed = false; // [tmp] vustat: current run() came from resume()

float VU1Interpreter::normalizeOperand(float value) const
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    const uint32_t exponent = (bits >> 23) & 0xFFu;
    if (g_tmpR7aOn)
    {
        unsigned long long n = g_tmpR7aNormCalls.fetch_add(1, std::memory_order_relaxed);
        if ((n & 0xFFFFFFu) == 0)
            std::fprintf(stderr, "[tmp] r7a norm-calls=%llu exp255=%llu vu=%d\n", n,
                         g_tmpR7aExp255.load(std::memory_order_relaxed), (int)m_unit);
        if (exponent == 0xFFu)
        {
            unsigned long long c = g_tmpR7aExp255.fetch_add(1, std::memory_order_relaxed) + 1;
            if (c <= 20)
                std::fprintf(stderr, "[tmp] r7a exp255 operand #%llu bits=%#08x vu=%d\n", c, bits,
                             (int)m_unit);
        }
    }
    if (exponent == 0u)
    {
        bits &= 0x80000000u;
    }
    else if (exponent == 0xFFu)
    {
        bits = (bits & 0x80000000u) | 0x7F7FFFFFu;
    }
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

float VU1Interpreter::normalizeResult(float value, uint32_t &laneFlags) const
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    const uint32_t sign = bits & 0x80000000u;
    const uint32_t magnitude = bits & 0x7FFFFFFFu;
    const uint32_t exponent = (bits >> 23) & 0xFFu;

    laneFlags = sign != 0u ? 0x2u : 0u;
    if (magnitude == 0u)
    {
        laneFlags |= 0x1u;
    }
    else if (exponent == 0u)
    {
        laneFlags |= 0x5u;
        bits = sign;
    }
    else if (exponent == 0xFFu)
    {
        laneFlags |= 0x8u;
        bits = sign | 0x7F7FFFFFu;
    }

    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

uint32_t VU1Interpreter::microAddressMask() const
{
    return m_unit == Unit::VU1 ? 0x3FFFu : 0x0FFFu;
}

// [tmp] r5s8d item 8 A8 (2026-12-24, KEPT after two scored runs 0.4338/0.4339 vs the
// 0.1294-0.1354 control band): the stale-value backup that delaysNextBranchRead writes
// keep for branch reads made the mscal 0xf0 palette sweep's IBNE exit (I2==I3) unreachable,
// so the sweep ran forever and kept rewriting staging with record-family palette data.
// Fresh I-register reads are now the default; HALOGEN_VU_BRBACK=1 restores upstream.
static const int g_tmpBrBackOff = [] {
    const char *e = std::getenv("HALOGEN_VU_BRBACK");
    return (e && e[0] == '1') ? 0 : 1;
}();


int32_t VU1Interpreter::readBranchVi(uint8_t reg) const
{
    if (reg == 0u)
        return 0;
    if (!g_tmpBrBackOff && m_viBranchBackupValid &&
        m_viBranchBackupReg == reg)
    {
        return m_viBranchBackupValue;
    }
    return m_state.vi[reg];
}

void VU1Interpreter::recordViWriteForBranch(uint8_t reg, int32_t oldValue)
{
    if (reg == 0u)
        return;
    m_viBranchBackupValue = oldValue;
    m_viBranchBackupReg = reg;
    m_viBranchBackupValid = true;
}

void VU1Interpreter::applyDest(float *dst, const float *result, uint8_t dest)
{
    if (dest & 0x8u)
        dst[0] = result[0];
    if (dest & 0x4u)
        dst[1] = result[1];
    if (dest & 0x2u)
        dst[2] = result[2];
    if (dest & 0x1u)
        dst[3] = result[3];
    // [tmp] r3z3 item 1: gated trace of every synchronous VF/ACC write, to
    // identify which program writes the huge-exponent residual state that the
    // char matrix program (0x60) inherits into VF1-4/ACC.
    if (!g_tmpVuTraceOff && g_tmpVuVfTraceN > 0 && g_vifLogFrame >= 5000 && g_vifLogFrame < 5800)
    {
        --g_tmpVuVfTraceN;
        int vreg = -1;
        for (int v = 0; v < 32; ++v)
        {
            if (dst == m_state.vf[v])
            {
                vreg = v;
                break;
            }
        }
        const bool isAcc = (dst == m_state.acc);
        if (vreg >= 0 || isAcc)
        {
            uint32_t rw[4] = {0, 0, 0, 0};
            for (int c = 0; c < 4; ++c)
                std::memcpy(&rw[c], &result[c], 4);
            char lbuf[128];
            std::snprintf(lbuf, sizeof lbuf,
                          "[tmp] r3z3 VFWR %s%02d dest=0x%x pc=0x%x mscal=0x%x res=%08x %08x %08x %08x",
                          isAcc ? "acc" : "vf", isAcc ? 0 : vreg, dest,
                          static_cast<uint32_t>(m_state.pc), g_tmpVuMscalPC,
                          rw[0], rw[1], rw[2], rw[3]);
            std::cerr << lbuf << '\n';
        }
    }
}

void VU1Interpreter::applyDestAcc(const float *result, uint8_t dest)
{
    applyDest(m_state.acc, result, dest);
}

void VU1Interpreter::normalizeFmacResult(float *result, uint8_t dest,
                                         uint8_t laneFlags[4])
{
    for (uint32_t component = 0; component < 4u; ++component)
    {
        laneFlags[component] = 0u;
        if ((dest & laneForComponent(component)) == 0u)
            continue;

        long double exactResult = 0.0L;
        if (calculateFmacExactResult(component, exactResult))
        {
            laneFlags[component] = normalizeFmacExactResult(result[component], exactResult);
            continue;
        }

        uint32_t flags = 0u;
        result[component] = normalizeResult(result[component], flags);
        laneFlags[component] = static_cast<uint8_t>(flags);
    }
}

bool VU1Interpreter::calculateFmacExactResult(uint32_t component,
                                               long double &result) const
{
    const uint32_t upper = m_currentUpperInstruction;
    const uint8_t op = static_cast<uint8_t>(upper & 0x3Fu);
    const uint8_t special = op >= 0x3Cu
                                ? static_cast<uint8_t>((upper & 3u) | ((upper >> 4) & 0x7Cu))
                                : 0xFFu;
    const uint8_t fs = FS(upper);
    const uint8_t ft = FT(upper);

    const auto operand = [this](float value)
    {
        return static_cast<long double>(normalizeOperand(value));
    };
    const auto vs = [&](uint32_t lane)
    {
        return operand(m_state.vf[fs][lane]);
    };
    const auto vt = [&](uint32_t lane)
    {
        return operand(m_state.vf[ft][lane]);
    };
    const auto acc = [&](uint32_t lane)
    {
        return operand(m_state.acc[lane]);
    };

    const long double q = operand(m_state.q);
    const long double i = operand(m_state.i);

    if (op < 0x3Cu)
    {
        if (op <= 0x03u)
            result = vs(component) + vt(op & 3u);
        else if (op <= 0x07u)
            result = vs(component) - vt(op & 3u);
        else if (op <= 0x0Bu)
            result = acc(component) + vs(component) * vt(op & 3u);
        else if (op <= 0x0Fu)
            result = acc(component) - vs(component) * vt(op & 3u);
        else if (op >= 0x18u && op <= 0x1Bu)
            result = vs(component) * vt(op & 3u);
        else
        {
            switch (op)
            {
            case 0x1Cu:
                result = vs(component) * q;
                break;
            case 0x1Eu:
                result = vs(component) * i;
                break;
            case 0x20u:
                result = vs(component) + q;
                break;
            case 0x21u:
                result = acc(component) + vs(component) * q;
                break;
            case 0x22u:
                result = vs(component) + i;
                break;
            case 0x23u:
                result = acc(component) + vs(component) * i;
                break;
            case 0x24u:
                result = vs(component) - q;
                break;
            case 0x25u:
                result = acc(component) - vs(component) * q;
                break;
            case 0x26u:
                result = vs(component) - i;
                break;
            case 0x27u:
                result = acc(component) - vs(component) * i;
                break;
            case 0x28u:
                result = vs(component) + vt(component);
                break;
            case 0x29u:
                result = acc(component) + vs(component) * vt(component);
                break;
            case 0x2Au:
                result = vs(component) * vt(component);
                break;
            case 0x2Cu:
                result = vs(component) - vt(component);
                break;
            case 0x2Du:
                result = acc(component) - vs(component) * vt(component);
                break;
            case 0x2Eu:
            {
                static constexpr uint8_t left[4] = {1u, 2u, 0u, 3u};
                static constexpr uint8_t right[4] = {2u, 0u, 1u, 3u};
                result = component == 3u
                             ? 0.0L
                             : acc(component) - vs(left[component]) * vt(right[component]);
                break;
            }
            default:
                return false;
            }
        }
        return true;
    }

    if (special <= 0x03u)
        result = vs(component) + vt(special & 3u);
    else if (special <= 0x07u)
        result = vs(component) - vt(special & 3u);
    else if (special <= 0x0Bu)
        result = acc(component) + vs(component) * vt(special & 3u);
    else if (special <= 0x0Fu)
        result = acc(component) - vs(component) * vt(special & 3u);
    else if (special >= 0x18u && special <= 0x1Bu)
        result = vs(component) * vt(special & 3u);
    else
    {
        switch (special)
        {
        case 0x1Cu:
            result = vs(component) * q;
            break;
        case 0x1Eu:
            result = vs(component) * i;
            break;
        case 0x20u:
            result = vs(component) + q;
            break;
        case 0x21u:
            result = acc(component) + vs(component) * q;
            break;
        case 0x22u:
            result = vs(component) + i;
            break;
        case 0x23u:
            result = acc(component) + vs(component) * i;
            break;
        case 0x24u:
            result = vs(component) - q;
            break;
        case 0x25u:
            result = acc(component) - vs(component) * q;
            break;
        case 0x26u:
            result = vs(component) - i;
            break;
        case 0x27u:
            result = acc(component) - vs(component) * i;
            break;
        case 0x28u:
            result = vs(component) + vt(component);
            break;
        case 0x29u:
            result = acc(component) + vs(component) * vt(component);
            break;
        case 0x2Au:
            result = vs(component) * vt(component);
            break;
        case 0x2Cu:
            result = vs(component) - vt(component);
            break;
        case 0x2Du:
            result = acc(component) - vs(component) * vt(component);
            break;
        case 0x2Eu:
        {
            static constexpr uint8_t left[4] = {1u, 2u, 0u, 3u};
            static constexpr uint8_t right[4] = {2u, 0u, 1u, 3u};
            result = component == 3u
                         ? 0.0L
                         : vs(left[component]) * vt(right[component]);
            break;
        }
        default:
            return false;
        }
    }
    return true;
}

uint8_t VU1Interpreter::normalizeFmacExactResult(float &value,
                                                  long double exactResult) const
{
    const bool negative = std::signbit(exactResult);
    const long double magnitude = std::fabs(exactResult);
    const long double maximum = static_cast<long double>(std::numeric_limits<float>::max());
    const long double minimum = static_cast<long double>(std::numeric_limits<float>::min());
    uint8_t flags = negative ? 0x2u : 0u;

    uint32_t bits = negative ? 0x80000000u : 0u;
    if (magnitude == 0.0L)
    {
        flags |= 0x1u;
        std::memcpy(&value, &bits, sizeof(value));
    }
    else if (magnitude > maximum)
    {
        flags |= 0x8u;
        bits |= 0x7F7FFFFFu;
        std::memcpy(&value, &bits, sizeof(value));
    }
    else if (magnitude < minimum)
    {
        flags |= 0x5u;
        std::memcpy(&value, &bits, sizeof(value));
    }

    return flags;
}

uint32_t VU1Interpreter::calculateFmacProductSticky(uint8_t dest) const
{
    uint32_t extraSticky = 0u;
    const uint32_t upper = m_currentUpperInstruction;
    const uint8_t op = static_cast<uint8_t>(upper & 0x3Fu);
    const uint8_t special = op >= 0x3Cu ? static_cast<uint8_t>((upper & 3u) | ((upper >> 4) & 0x7Cu)) : 0xFFu;
    const bool productSum =
        (op >= 0x08u && op <= 0x0Fu) ||
        op == 0x21u || op == 0x23u || op == 0x25u || op == 0x27u ||
        op == 0x29u || op == 0x2Du || op == 0x2Eu ||
        (special >= 0x08u && special <= 0x0Fu) ||
        special == 0x21u || special == 0x23u || special == 0x25u ||
        special == 0x27u || special == 0x29u || special == 0x2Du;
    if (!productSum)
        return 0u;

    const uint8_t fs = FS(upper);
    const uint8_t ft = FT(upper);
    for (uint32_t component = 0; component < 4u; ++component)
    {
        if ((dest & laneForComponent(component)) == 0u)
            continue;
        static constexpr uint8_t crossLeft[4] = {1u, 2u, 0u, 3u};
        static constexpr uint8_t crossRight[4] = {2u, 0u, 1u, 3u};
        const uint8_t leftComponent = op == 0x2Eu ? crossLeft[component] : static_cast<uint8_t>(component);
        const float left = normalizeOperand(m_state.vf[fs][leftComponent]);
        float right = 0.0f;
        if ((op >= 0x08u && op <= 0x0Fu) || (special >= 0x08u && special <= 0x0Fu))
        {
            right = normalizeOperand(m_state.vf[ft][(op >= 0x08u && op <= 0x0Fu ? op : special) & 3u]);
        }
        else if (op == 0x21u || op == 0x25u || special == 0x21u || special == 0x25u)
        {
            right = normalizeOperand(m_state.q);
        }
        else if (op == 0x23u || op == 0x27u || special == 0x23u || special == 0x27u)
        {
            right = normalizeOperand(m_state.i);
        }
        else if (op == 0x2Eu)
        {
            right = normalizeOperand(m_state.vf[ft][crossRight[component]]);
        }
        else
        {
            right = normalizeOperand(m_state.vf[ft][component]);
        }

        float product = left * right;
        const long double exactProduct = static_cast<long double>(left) * static_cast<long double>(right);
        const uint8_t productFlags = normalizeFmacExactResult(product, exactProduct);
        // Product-sum instructions report Z/S/U/O from the add/subtract result
        // as current flags, while every product condition accumulates into the
        // corresponding sticky flag.
        extraSticky |= productFlags & 0xFu;
    }
    return extraSticky;
}

void VU1Interpreter::updateFmacFlags(const uint8_t laneFlags[4], uint8_t dest,
                                     uint32_t extraSticky)
{
    if (dest == 0u)
        return;

    uint32_t mac = 0u;
    uint32_t status = 0u;
    for (uint32_t component = 0; component < 4u; ++component)
    {
        const uint8_t lane = laneForComponent(component);
        if ((dest & lane) == 0u)
            continue;

        const uint32_t flags = laneFlags[component];
        if ((flags & 0x1u) != 0u)
            mac |= lane;
        if ((flags & 0x2u) != 0u)
            mac |= static_cast<uint32_t>(lane) << 4;
        if ((flags & 0x4u) != 0u)
            mac |= static_cast<uint32_t>(lane) << 8;
        if ((flags & 0x8u) != 0u)
            mac |= static_cast<uint32_t>(lane) << 12;
        status |= flags;
    }

    FlagPipelineEntry *entry = nullptr;
    for (FlagPipelineEntry &candidate : m_flagPipeline)
    {
        if (!candidate.valid)
        {
            entry = &candidate;
            break;
        }
    }
    if (!entry)
    {
        reportReservedInstruction(true, 0xFFFFFFFFu);
        return;
    }

    *entry = {};
    entry->valid = true;
    entry->issueCycle = m_cycle;
    entry->readyCycle = m_cycle + kFmacLatency;
    m_commitMinReady = std::min(m_commitMinReady, entry->readyCycle);
    entry->mac = mac;
    entry->status = status;
    entry->extraSticky = extraSticky;
    entry->writesMac = true;
    entry->writesStatus = true;
}

void VU1Interpreter::applyFmacDest(float *dst, float *result, uint8_t dest)
{
    uint8_t laneFlags[4]{};
    normalizeFmacResult(result, dest, laneFlags);
    updateFmacFlags(laneFlags, dest, calculateFmacProductSticky(dest));
    applyDest(dst, result, dest);
}

void VU1Interpreter::applyFmacDestAcc(float *result, uint8_t dest)
{
    uint8_t laneFlags[4]{};
    normalizeFmacResult(result, dest, laneFlags);
    updateFmacFlags(laneFlags, dest, calculateFmacProductSticky(dest));
    applyDestAcc(result, dest);
}

void VU1Interpreter::queueFsset(uint16_t immediate)
{
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (entry.valid && entry.issueCycle == m_cycle)
            entry.writesStatus = false;
    }

    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid)
        {
            entry = {};
            entry.valid = true;
            entry.issueCycle = m_cycle;
            entry.readyCycle = m_cycle + kFmacLatency;
            m_commitMinReady = std::min(m_commitMinReady, entry.readyCycle);
            entry.status = static_cast<uint32_t>(immediate) & 0xFC0u;
            entry.writesSticky = true;
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFFEu);
}

void VU1Interpreter::queueClip(uint32_t clip)
{
    m_workingClip = ((m_workingClip << 6) | (clip & 0x3Fu)) & 0xFFFFFFu;
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid)
        {
            entry = {};
            entry.valid = true;
            entry.issueCycle = m_cycle;
            entry.readyCycle = m_cycle + kFmacLatency;
            m_commitMinReady = std::min(m_commitMinReady, entry.readyCycle);
            entry.clip = m_workingClip;
            entry.writesClip = true;
            return;
        }
    }
    reportReservedInstruction(true, 0xFFFFFFFDu);
}

void VU1Interpreter::queueFcset(uint32_t clip)
{
    m_workingClip = clip & 0xFFFFFFu;
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (entry.valid && entry.issueCycle == m_cycle)
            entry.writesClip = false;
    }
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid)
        {
            entry = {};
            entry.valid = true;
            entry.issueCycle = m_cycle;
            entry.readyCycle = m_cycle + kFmacLatency;
            m_commitMinReady = std::min(m_commitMinReady, entry.readyCycle);
            entry.clip = m_workingClip;
            entry.writesClip = true;
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFFAu);
}

void VU1Interpreter::queueQ(float value, uint32_t latency, uint32_t statusDi)
{
    uint32_t ignoredFlags = 0u;
    value = normalizeResult(value, ignoredFlags);
    m_fdiv.valid = true;
    m_fdiv.readyCycle = m_cycle + latency;
    m_commitMinReady = std::min(m_commitMinReady, m_fdiv.readyCycle);
    m_fdiv.value = value;
    m_fdiv.statusDi = statusDi & 0x30u;
}

void VU1Interpreter::queueP(float value, uint32_t latency)
{
    uint32_t ignoredFlags = 0u;
    value = normalizeResult(value, ignoredFlags);
    for (ScalarPipelineEntry &entry : m_efu)
    {
        if (!entry.valid)
        {
            entry.valid = true;
            entry.readyCycle = m_cycle + latency;
            m_commitMinReady = std::min(m_commitMinReady, entry.readyCycle);
            entry.value = value;
            // EFU throughput is one cycle shorter than result visibility.
            m_efuResourceReady = m_cycle + (latency > 0u ? latency - 1u : 0u);
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFF9u);
}

void VU1Interpreter::queueStore(uint32_t address, const uint32_t words[4], uint8_t laneMask)
{
    // [tmp] r3u: suppression is now opt-in via HALOGEN_R3O so the default run is baseline.
    static const bool r3oEnabled = std::getenv("HALOGEN_R3O") != nullptr;
    if (r3oEnabled && g_tmpVuMscalPC == 0x60u && address >= 0x300u && address < 0x400u)
    { // [tmp] r3o diagnostic: suppress program 0x60's stores into the char block,
      // to test whether char then reads the sane matrix rows written by 0x1d0.
        static int r3oN = 0;
        if (++r3oN <= 3)
            std::cerr << "[tmp] r3o SUPP cyc=" << std::dec << m_cycle << " addr=0x" << std::hex
                      << address << " w=0x" << words[0] << std::dec << '\n';
        return;
    }
    for (PendingStore &store : m_storePipeline)
    {
        if (!store.valid)
        {
            store.valid = true;
            store.readyCycle = m_cycle + 1u;
            m_commitMinReady = std::min(m_commitMinReady, store.readyCycle);
            store.address = address;
            store.laneMask = laneMask;
            std::copy(words, words + 4, store.words.begin());
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFFCu);
}

void VU1Interpreter::queueVfWrite(uint8_t reg, uint8_t laneMask,
                                  const float value[4], uint32_t latency)
{
    if (reg == 0u || laneMask == 0u)
        return;
    for (PendingVfWrite &write : m_vfWritePipeline)
    {
        if (!write.valid)
        {
            write = {};
            write.valid = true;
            write.readyCycle = m_cycle + latency;
            m_commitMinReady = std::min(m_commitMinReady, write.readyCycle);
            write.sequence = ++m_nextWriteSequence;
            write.reg = reg;
            write.laneMask = laneMask;
            std::copy(value, value + 4, write.value.begin());
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((laneMask & laneForComponent(component)) != 0u)
                    m_vfLatestWrite[reg][component] = write.sequence;
            }
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFF7u);
}

void VU1Interpreter::queueViWrite(uint8_t reg, int32_t value, uint32_t latency)
{
    if (reg == 0u)
        return;
    for (PendingViWrite &write : m_viWritePipeline)
    {
        if (!write.valid)
        {
            write = {};
            write.valid = true;
            write.readyCycle = m_cycle + latency;
            m_commitMinReady = std::min(m_commitMinReady, write.readyCycle);
            write.sequence = ++m_nextWriteSequence;
            write.reg = reg;
            write.value = value;
            m_viLatestWrite[reg] = write.sequence;
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFF6u);
}

void VU1Interpreter::queueAccWrite(uint8_t laneMask, const float value[4], uint32_t latency)
{
    if (laneMask == 0u)
        return;
    for (PendingAccWrite &write : m_accWritePipeline)
    {
        if (!write.valid)
        {
            write = {};
            write.valid = true;
            write.readyCycle = m_cycle + latency;
            m_commitMinReady = std::min(m_commitMinReady, write.readyCycle);
            write.sequence = ++m_nextWriteSequence;
            write.laneMask = laneMask;
            std::copy(value, value + 4, write.value.begin());
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((laneMask & laneForComponent(component)) != 0u)
                    m_accLatestWrite[component] = write.sequence;
            }
            return;
        }
    }
    reportReservedInstruction(true, 0xFFFFFFF5u);
}

void VU1Interpreter::commitReadyPipelines()
{
    if (m_cycle < m_commitMinReady && !g_tmpVuNoFast)
        return;
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid || entry.readyCycle > m_cycle)
            continue;

        if (entry.writesMac)
            m_state.mac = entry.mac;
        if (entry.writesStatus)
        {
            const uint32_t current = entry.status & 0xFu;
            m_state.status = (m_state.status & 0xFF0u) | current | ((current | entry.extraSticky) << 6);
        }
        if (entry.writesSticky)
        {
            m_state.status = (m_state.status & 0x03Fu) | (entry.status & 0xFC0u);
        }
        if (entry.writesClip)
            m_state.clip = entry.clip;
        entry = {};
    }

    if (m_fdiv.valid && m_fdiv.readyCycle <= m_cycle)
    {
        m_state.q = m_fdiv.value;
        const uint32_t currentDi = m_fdiv.statusDi & 0x30u;
        m_state.status = (m_state.status & 0xFCFu) | currentDi | (currentDi << 6);
        m_fdiv = {};
    }

    for (ScalarPipelineEntry &entry : m_efu)
    {
        if (entry.valid && entry.readyCycle <= m_cycle)
        {
            m_state.p = entry.value;
            entry = {};
        }
    }

    for (PendingStore &store : m_storePipeline)
    {
        if (!store.valid || store.readyCycle > m_cycle)
            continue;
        if (m_activeVuData && store.address + 16u <= m_activeVuDataSize)
        {
            uint32_t oldWords[4]{};
            std::memcpy(oldWords, m_activeVuData + store.address, sizeof(oldWords));
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((store.laneMask & laneForComponent(component)) != 0u)
                    oldWords[component] = store.words[component];
            }
            std::memcpy(m_activeVuData + store.address, oldWords, sizeof(oldWords));
            if (((store.address >= 0x300u && store.address < 0x400u) || store.address >= 0x3f80u)
                && g_vifLogFrame >= 4900 && !g_tmpVuTraceOff) // [tmp] r3n: log stores as they land, char era only
                std::cerr << "[tmp] r3m F u" << (m_unit == Unit::VU1 ? 1 : 0) << " f=" << g_vifLogFrame
                          << " cyc=" << m_cycle << " addr=0x" << std::hex << store.address
                          << " w=0x" << store.words[0] << std::dec << '\n';
        }
        store = {};
    }

    for (PendingVfWrite &write : m_vfWritePipeline)
    {
        if (!write.valid || write.readyCycle > m_cycle)
            continue;
        // [tmp] r3z3 item 1: deferred upper-op VF write trace (no pc here).
        if (!g_tmpVuTraceOff && g_tmpVuVfTraceN > 0 && g_vifLogFrame >= 5000 && g_vifLogFrame < 5800)
        {
            --g_tmpVuVfTraceN;
            uint32_t vw[4] = {0, 0, 0, 0};
            for (uint32_t c = 0; c < 4u; ++c)
                std::memcpy(&vw[c], &write.value[c], 4);
            char lbuf[112];
            std::snprintf(lbuf, sizeof lbuf,
                          "[tmp] r3z3 VFPC vf%02d lane=0x%x mscal=0x%x cyc=%llu val=%08x %08x %08x %08x",
                          write.reg, write.laneMask, g_tmpVuMscalPC,
                          static_cast<unsigned long long>(m_cycle), vw[0], vw[1], vw[2], vw[3]);
            std::cerr << lbuf << '\n';
        }
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((write.laneMask & laneForComponent(component)) != 0u &&
                m_vfLatestWrite[write.reg][component] == write.sequence)
            {
                m_state.vf[write.reg][component] = write.value[component];
            }
        }
        write = {};
    }

    for (PendingViWrite &write : m_viWritePipeline)
    {
        if (!write.valid || write.readyCycle > m_cycle)
            continue;
        if (m_viLatestWrite[write.reg] == write.sequence)
            m_state.vi[write.reg] = static_cast<int16_t>(write.value);
        write = {};
    }

    for (PendingAccWrite &write : m_accWritePipeline)
    {
        if (!write.valid || write.readyCycle > m_cycle)
            continue;
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((write.laneMask & laneForComponent(component)) != 0u &&
                m_accLatestWrite[component] == write.sequence)
            {
                m_state.acc[component] = write.value[component];
            }
        }
        write = {};
    }

    if (g_tmpVuNoFast)
        return;
    uint64_t minReady = std::numeric_limits<uint64_t>::max();
    for (const FlagPipelineEntry &e : m_flagPipeline)
        if (e.valid) minReady = std::min(minReady, e.readyCycle);
    if (m_fdiv.valid) minReady = std::min(minReady, m_fdiv.readyCycle);
    for (const ScalarPipelineEntry &e : m_efu)
        if (e.valid) minReady = std::min(minReady, e.readyCycle);
    for (const PendingStore &e : m_storePipeline)
        if (e.valid) minReady = std::min(minReady, e.readyCycle);
    for (const PendingVfWrite &e : m_vfWritePipeline)
        if (e.valid) minReady = std::min(minReady, e.readyCycle);
    for (const PendingViWrite &e : m_viWritePipeline)
        if (e.valid) minReady = std::min(minReady, e.readyCycle);
    for (const PendingAccWrite &e : m_accWritePipeline)
        if (e.valid) minReady = std::min(minReady, e.readyCycle);
    m_commitMinReady = minReady;
}

void VU1Interpreter::progressXgkick()
{
    if (!m_xgkick.active || !m_activeVuData || m_activeVuDataSize == 0u)
        return;

    ++m_xgkick.cycleCredit;
    while (m_xgkick.active && m_xgkick.cycleCredit >= 2u)
    {
        m_xgkick.cycleCredit -= 2u;
            // Oversized transfers: hardware keeps streaming the packet, it does
            // not kill the microprogram. Flush the chunk copied so far and
            // continue in a fresh buffer (r5.9 A1: the old kill set
            // m_stopRequested, which resume() never cleared, so every MSCNT
            // resume after an overflow was a dead no-op until the next MSCAL.
            // This removed the 3864-event reserved storm; measured later the
            // same day: the ef~1750-3750 crawl is NOT caused by this - it is
            // VU1 interpreter throughput inside reloadDMA, see QUEUE 5a A17).
            if (m_xgkick.copiedBytes + 16u > XgkickPipeline::kBufferSize)
            {
                if (m_xgkick.copiedBytes > 0u)
                {
                    submitXgkickChunk(m_xgkick.copiedBytes);
                    if (m_xgkick.currentTagEnd != 0u &&
                        m_xgkick.currentTagEnd > m_xgkick.copiedBytes)
                        m_xgkick.currentTagEnd -= m_xgkick.copiedBytes;
                    else
                        m_xgkick.currentTagEnd = 0u;
                }
                m_xgkick.copiedBytes = 0u;
            }
        const uint32_t qwordOffset = m_xgkick.copiedBytes;
        const uint32_t source0 = (m_xgkick.sourceAddress + m_xgkick.streamBytes) % m_activeVuDataSize;
        if (source0 + 16u <= m_activeVuDataSize && !g_tmpVuNoFast)
            std::memcpy(m_xgkick.packet.data() + qwordOffset, m_activeVuData + source0, 16u);
        else
            for (uint32_t i = 0; i < 16u; ++i)
            {
                const uint32_t source =
                    (m_xgkick.sourceAddress + m_xgkick.streamBytes + i) % m_activeVuDataSize;
                m_xgkick.packet[m_xgkick.copiedBytes + i] = m_activeVuData[source];
            }
        m_xgkick.copiedBytes += 16u;
            m_xgkick.streamBytes += 16u;

        if (m_xgkick.currentTagEnd == 0u)
        {
            uint64_t tagLo = 0;
            std::memcpy(&tagLo, m_xgkick.packet.data() + qwordOffset, sizeof(tagLo));
            const uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFFu);
            const uint32_t format = static_cast<uint32_t>((tagLo >> 58) & 0x3u);
            uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xFu);
            if (nreg == 0u)
                nreg = 16u;

            uint64_t tagBytes = 16u;
            if (format == 0u)
                tagBytes += static_cast<uint64_t>(nloop) * nreg * 16u;
            else if (format == 1u)
                tagBytes += ((static_cast<uint64_t>(nloop) * nreg + 1u) & ~1ull) * 8u;
            else if (format == 2u || format == 3u) // FLG=3 ("disabled" in the GS manual) behaves exactly like IMAGE: NLOOP qwords of image data.
                tagBytes += static_cast<uint64_t>(nloop) * 16u;
            else
            {
                reportReservedInstruction(false, 0xFFFFFFF8u);
                m_xgkick.active = false;
                return;
            }

            m_xgkick.currentTagEnd = qwordOffset + static_cast<uint32_t>(tagBytes);
            m_xgkick.currentTagEop = ((tagLo >> 15) & 1u) != 0u;
            if (m_xgkick.currentTagEop)
                m_xgkick.totalBytes = m_xgkick.currentTagEnd;
        }

        if (m_xgkick.copiedBytes >= m_xgkick.currentTagEnd)
        {
            if (m_xgkick.currentTagEop)
                finishXgkick();
            else
            {
                // The next transferred qword is another GIFtag.
                m_xgkick.currentTagEnd = 0u;
                m_xgkick.currentTagEop = false;
            }
        }
    }
}

void VU1Interpreter::finishXgkick()
{
    if (!m_xgkick.active)
        return;

    // With chunked streaming the earlier chunks were already submitted at their
    // buffer boundaries; only the final partial chunk remains here.
    submitXgkickChunk(m_xgkick.copiedBytes);
    m_xgkick.active = false;
}


const uint8_t *g_halogenVu1Code = nullptr; // micro memory the native hook fingerprints
// Draw-list recorder (HALOGEN_DL_REC=file, HALOGEN_DL_PCS=0x230,0x220) and native program hook.
bool HalogenNativeVu1(uint32_t startPC, VU1State &st, uint8_t *data, uint32_t dataSize,
                      std::vector<uint8_t> &gif) __attribute__((weak));
namespace
{
    struct DlRec
    {
        FILE *f = nullptr;
        uint32_t pcs[16]{};
        uint32_t npcs = 0, maxPer = 1500, counts[16]{};
        int fromFrame = 0;
        bool active = false, suppress = false;
        int slot = -1;
        uint32_t pc = 0, top = 0, itop = 0;
        VU1State pre{};
        std::vector<uint8_t> preData, out;
        uint32_t nativePcs[16]{};
        uint32_t nnative = 0;
        DlRec()
        {
            auto parse = [](const char *e, uint32_t *dst, uint32_t &n) {
                while (e && *e && n < 16)
                {
                    char *end = nullptr;
                    dst[n++] = static_cast<uint32_t>(std::strtoul(e, &end, 0));
                    e = (end && *end == ',') ? end + 1 : nullptr;
                }
            };
            if (const char *path = std::getenv("HALOGEN_DL_REC"))
            {
                f = std::fopen(path, "wb");
                parse(std::getenv("HALOGEN_DL_PCS") ? std::getenv("HALOGEN_DL_PCS") : "0x230,0x220", pcs, npcs);
                if (const char *m = std::getenv("HALOGEN_DL_MAX")) maxPer = std::strtoul(m, nullptr, 0);
                if (const char *fr = std::getenv("HALOGEN_DL_FROM")) fromFrame = std::atoi(fr);
            }
            parse(std::getenv("HALOGEN_NATIVE_VU"), nativePcs, nnative);
            const char *ed = std::getenv("HALOGEN_ENGINE_DRAW"); // halogen's native mesh program (MSCAL 0x7ff)
            if (ed && std::strcmp(ed, "replace") == 0 && nnative < 16) nativePcs[nnative++] = 0x3FF8u;
        }
        bool isNative(uint32_t p) const
        {
            for (uint32_t i = 0; i < nnative; ++i) if (nativePcs[i] == p) return true;
            return false;
        }
    };
    DlRec g_dl;
    void dlWrite(const VU1State &post, const uint8_t *data, uint32_t size, uint64_t cyc)
    {
        const uint32_t hdr[8] = {g_halogenVu1Code ? 0x32524c44u : 0x31524c44u, g_dl.pc, g_dl.top, g_dl.itop, static_cast<uint32_t>(g_vifLogFrame),
                                 static_cast<uint32_t>(g_dl.out.size()), static_cast<uint32_t>(sizeof(VU1State)),
                                 static_cast<uint32_t>(cyc)};
        std::fwrite(hdr, 1, sizeof hdr, g_dl.f);
        std::fwrite(&g_dl.pre, 1, sizeof(VU1State), g_dl.f);
        std::fwrite(g_dl.preData.data(), 1, size, g_dl.f);
        std::fwrite(&post, 1, sizeof(VU1State), g_dl.f);
        std::fwrite(data, 1, size, g_dl.f);
        std::fwrite(g_dl.out.data(), 1, g_dl.out.size(), g_dl.f);
        if (g_halogenVu1Code) std::fwrite(g_halogenVu1Code, 1, 16384, g_dl.f); // DLR2: live code per record
        std::fflush(g_dl.f);
    }
}

void VU1Interpreter::submitXgkickChunk(uint32_t sizeBytes)
{
    if (sizeBytes == 0u)
        return;
    if (g_dl.active) // draw-list recorder: capture this program's PATH1 output
        g_dl.out.insert(g_dl.out.end(), m_xgkick.packet.data(), m_xgkick.packet.data() + sizeBytes);
    if (g_dl.suppress) // check mode with native output: the native bytes are sent instead
        return;
    if (m_activeMemory)
        m_activeMemory->submitGifPacket(GifPathId::Path1, m_xgkick.packet.data(), sizeBytes);
    else if (m_activeGs)
        m_activeGs->processGIFPacket(m_xgkick.packet.data(), sizeBytes);
}

void VU1Interpreter::startXgkick(uint32_t qwordAddress)
{
    if (m_unit != Unit::VU1 || !m_activeVuData || m_activeVuDataSize < 16u)
        return;

    const uint32_t sourceAddress = (qwordAddress * 16u) % m_activeVuDataSize;
    { // [tmp] Task 1: log every XGKICK issue: issuing PC, VI16 value, source
      // byte address, and the tag qword (w0,w1) plus first data qword (w2,w3)
      // as present in VU1 data memory at issue time. Remove with [tmp] logs.
        uint32_t w[4] = {0, 0, 0, 0};
        std::memcpy(w, m_activeVuData + sourceAddress, sizeof(w));
        TMP_LOG("[tmp] VU1 XGKICK f=" << g_vifLogFrame
                        << " pc=0x" << std::hex << m_state.pc
                        << " vi16=0x" << std::setw(4) << std::setfill('0') << qwordAddress
                        << " src=0x" << std::setw(4) << sourceAddress
                        << " w0=0x" << std::setw(8) << w[0]
                        << " w1=0x" << std::setw(8) << w[1]
                        << " w2=0x" << std::setw(8) << w[2]
                        << " w3=0x" << std::setw(8) << w[3] << std::dec << '\n');
    }
    { // [tmp] Task 2: (a) payload dumps for healthy kicks in frames 5000..5399
      // (tag + first min(4,NLOOP) loops, capped at 8 regs/loop); (b) one-shot
      // stale-kick context at the first pc=0x33f8 issue: VI/VF/TOP/ITOP state,
      // plus full VU1 code and data memory. Remove with [tmp] logs.
        static bool s_codeDumped = false;
        static bool s_dataDumped = false;
        static bool s_staleDumped = false;
        static uint32_t s_count[3] = {0, 0, 0};
        static const uint32_t s_pcs[3] = {0x2fd8u, 0x2b48u, 0x33e0u};
        const int f = g_vifLogFrame;
        for (int k = 0; k < 3; ++k)
        {
            if (m_state.pc != s_pcs[k] || f < 5000 || f >= 5400)
                continue;
            if (s_count[k] % 4000u == 0u)
            {
                uint32_t w[4] = {0, 0, 0, 0};
                std::memcpy(w, m_activeVuData + sourceAddress, sizeof(w));
                const uint64_t tagLo = (static_cast<uint64_t>(w[1]) << 32) | w[0];
                const uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFFu);
                const uint32_t format = static_cast<uint32_t>((tagLo >> 58) & 0x3u);
                uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xFu);
                if (nreg == 0u)
                    nreg = 16u;
                const uint32_t loops = nloop < 4u ? nloop : 4u;
                const uint32_t regs = nreg < 8u ? nreg : 8u;
                const uint32_t bytes = 16u + loops * regs * 16u;
                TMP_LOG("[tmp] VU1 PAYLOAD f=" << f
                                << " pc=0x" << std::hex << m_state.pc
                                << " src=0x" << sourceAddress
                                << " nloop=0x" << nloop
                                << " fmt=" << std::dec << static_cast<int>(format)
                                << " nreg=" << static_cast<int>(nreg)
                                << " eop=" << static_cast<int>((tagLo >> 15) & 1u)
                                << std::hex << " data:");
                for (uint32_t off = 0u; off < bytes; off += 16u)
                {
                    uint32_t q[4];
                    std::memcpy(q, m_activeVuData + sourceAddress + off, sizeof(q));
                    RUNTIME_ERROR("  q" << std::dec << std::setw(3) << (off / 16u)
                                    << std::hex << ": 0x" << std::setw(8) << q[0]
                                    << " 0x" << std::setw(8) << q[1]
                                    << " 0x" << std::setw(8) << q[2]
                                    << " 0x" << std::setw(8) << q[3] << std::dec);
                }
            }
            ++s_count[k];
        }
        if (m_state.pc == 0x33f8u && !s_staleDumped)
        {
            s_staleDumped = true;
            uint32_t pbits = 0;
            std::memcpy(&pbits, &m_state.p, sizeof(pbits));
            TMP_LOG("[tmp] VU1 STALE f=" << f
                            << " pc=0x" << std::hex << m_state.pc
                            << " src=0x" << sourceAddress
                            << " top=0x" << (m_state.top & 0x3FFu)
                            << " itop=0x" << (m_state.itop & 0x3FFu)
                            << " p=0x" << pbits
                            << " r=0x" << m_state.r << std::dec);
            for (int v = 0; v < 16; v += 4)
                TMP_LOG("[tmp] VU1 STALE vi" << v << " = 0x" << std::hex
                                << std::setw(4) << std::setfill('0')
                                << (static_cast<uint32_t>(m_state.vi[v]) & 0xFFFFu)
                                << " vi" << v + 1 << " = 0x"
                                << std::setw(4) << (static_cast<uint32_t>(m_state.vi[v + 1]) & 0xFFFFu)
                                << " vi" << v + 2 << " = 0x"
                                << std::setw(4) << (static_cast<uint32_t>(m_state.vi[v + 2]) & 0xFFFFu)
                                << " vi" << v + 3 << " = 0x"
                                << std::setw(4) << (static_cast<uint32_t>(m_state.vi[v + 3]) & 0xFFFFu)
                                << std::setfill(' ') << std::dec);
            for (int v = 0; v < 32; ++v)
            {
                uint32_t fw[4];
                for (int c = 0; c < 4; ++c)
                    std::memcpy(&fw[c], &m_state.vf[v][c], 4);
                TMP_LOG("[tmp] VU1 STALE vf" << std::setw(2) << v << " = 0x"
                                << std::hex << std::setw(8) << fw[0] << " 0x"
                                << std::setw(8) << fw[1] << " 0x" << std::setw(8) << fw[2]
                                << " 0x" << std::setw(8) << fw[3] << std::dec);
            }
            if (m_activeMemory && !s_codeDumped)
            {
                const uint8_t *code = m_activeMemory->getVU1Code();
                if (code)
                {
                    s_codeDumped = true;
                    const uint32_t codeEnd = 0x3440u;
                    for (uint32_t off = 0u; off < codeEnd; off += 64u)
                    {
                        uint32_t cw[16];
                        std::memcpy(cw, code + off, sizeof(cw));
                        std::string line = "[tmp] VU1 CODE 0x" + [] (uint32_t o) {
                            char b[8]; std::snprintf(b, sizeof(b), "%04x", o); return std::string(b);
                        }(off) + " ";
                        for (int c2 = 0; c2 < 16; ++c2)
                        {
                            char b[10]; std::snprintf(b, sizeof(b), "%08x", cw[c2]);
                            line += b;
                        }
                        RUNTIME_ERROR(line << std::endl);
                    }
                }
            }
            if (!s_dataDumped)
            {
                s_dataDumped = true;
                const uint32_t dataEnd = 0x4000u;
                for (uint32_t off = 0u; off < dataEnd; off += 64u)
                {
                    uint32_t dw[16];
                    std::memcpy(dw, m_activeVuData + off, sizeof(dw));
                    std::string line = "[tmp] VU1 DATA 0x" + [] (uint32_t o) {
                        char b[8]; std::snprintf(b, sizeof(b), "%04x", o); return std::string(b);
                    }(off) + " ";
                    for (int c2 = 0; c2 < 16; ++c2)
                    {
                        char b[10]; std::snprintf(b, sizeof(b), "%08x", dw[c2]);
                        line += b;
                    }
                    RUNTIME_ERROR(line << std::endl);
                }
            }
        }
    }
    m_xgkick = {};
    m_xgkick.active = true;
    m_xgkick.sourceAddress = sourceAddress;
    m_xgkick.cycleCredit = 1u; // XGKICK's issue cycle counts toward PATH1.
    m_xgkick.issueCycle = m_cycle;
}

void VU1Interpreter::advanceOneCycle()
{
    ++m_cycle;
    m_state.cycles = m_cycle;
    // LSU commits become visible at the cycle boundary before PATH1 consumes
    // its next qword from VU memory.
    commitReadyPipelines();
    progressXgkick();
}

void VU1Interpreter::advanceTo(uint64_t targetCycle)
{
    while (m_cycle < targetCycle)
        advanceOneCycle();
}

bool VU1Interpreter::pipelinesPending() const
{
    if (m_fdiv.valid || m_xgkick.active)
        return true;
    for (const ScalarPipelineEntry &entry : m_efu)
        if (entry.valid)
            return true;
    for (const FlagPipelineEntry &entry : m_flagPipeline)
        if (entry.valid)
            return true;
    for (const PendingStore &store : m_storePipeline)
        if (store.valid)
            return true;
    for (const PendingVfWrite &write : m_vfWritePipeline)
        if (write.valid)
            return true;
    for (const PendingViWrite &write : m_viWritePipeline)
        if (write.valid)
            return true;
    for (const PendingAccWrite &write : m_accWritePipeline)
        if (write.valid)
            return true;
    return false;
}

void VU1Interpreter::flushPipelines()
{
    while (pipelinesPending())
        advanceOneCycle();
}

uint64_t VU1Interpreter::calculatePairReadyCycle(const DecodedInstructionPair &decoded) const
{
    uint64_t ready = m_cycle;
    const InstructionUsage *usages[2] = {
        &decoded.upperUsage,
        &decoded.lowerUsage};
    for (const InstructionUsage *usage : usages)
    {
        if (!usage)
            continue;
        for (uint32_t index = 0; index < usage->vfReadCount; ++index)
        {
            const VfAccess &access = usage->vfRead[index];
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((access.lanes & laneForComponent(component)) != 0u)
                    ready = std::max(ready, m_vfReady[access.reg][component]);
            }
        }
        for (uint32_t bits = usage->viRead & 0xFFFEu; bits != 0u; bits &= bits - 1u)
            ready = std::max(ready, m_viReady[static_cast<uint32_t>(__builtin_ctz(bits))]);
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((usage->accRead & laneForComponent(component)) != 0u)
                ready = std::max(ready, m_accReady[component]);
        }
    }

    if (decoded.lowerUsage.pipeline == PipelineFdiv && m_fdiv.valid)
        ready = std::max(ready, m_fdiv.readyCycle);
    if (decoded.lowerUsage.pipeline == PipelineEfu)
        ready = std::max(ready, m_efuResourceReady);
    if (decoded.lowerUsage.waitQ && m_fdiv.valid)
        ready = std::max(ready, m_fdiv.readyCycle);
    if (decoded.lowerUsage.waitP)
    {
        for (const ScalarPipelineEntry &entry : m_efu)
            if (entry.valid)
                ready = std::max(ready, entry.readyCycle);
    }
    if (decoded.lowerUsage.pipeline == PipelineXgkick && m_xgkick.active)
        ready = std::max(ready, m_cycle + 1u);
    return ready;
}

void VU1Interpreter::markPairWrites(const DecodedInstructionPair &decoded)
{
    const VfAccess lowerWrite = decoded.lowerUsage.vfWrite;
    if (lowerWrite.reg != 0u &&
        decoded.suppressedLowerVf != lowerWrite.reg)
    {
        const uint32_t latency = decoded.lowerUsage.vfLatency != 0u
                                     ? decoded.lowerUsage.vfLatency
                                     : decoded.lowerUsage.latency;
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((lowerWrite.lanes & laneForComponent(component)) != 0u)
                m_vfReady[lowerWrite.reg][component] = m_cycle + latency;
        }
    }

    const VfAccess upperWrite = decoded.upperUsage.vfWrite;
    if (upperWrite.reg != 0u)
    {
        const uint32_t latency = decoded.upperUsage.vfLatency != 0u
                                     ? decoded.upperUsage.vfLatency
                                     : decoded.upperUsage.latency;
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((upperWrite.lanes & laneForComponent(component)) != 0u)
                m_vfReady[upperWrite.reg][component] = m_cycle + latency;
        }
    }

    for (uint32_t reg = 1; reg < m_viReady.size(); ++reg)
    {
        if ((decoded.lowerUsage.viWrite & (1u << reg)) != 0u)
            m_viReady[reg] = m_cycle + (decoded.lowerUsage.viLatency != 0u ? decoded.lowerUsage.viLatency : decoded.lowerUsage.latency);
    }
    for (uint32_t component = 0; component < 4u; ++component)
    {
        if ((decoded.upperUsage.accWrite & laneForComponent(component)) != 0u)
            m_accReady[component] = m_cycle + kAccForwardLatency;
    }
}

VU1Interpreter::InstructionUsage VU1Interpreter::decodeUpperUsage(uint32_t upper) const
{
    InstructionUsage usage;
    usage.pipeline = PipelineFmac;
    usage.latency = kFmacLatency;

    const uint8_t op = static_cast<uint8_t>(upper & 0x3Fu);
    const uint8_t dest = DEST(upper);
    const uint8_t fs = FS(upper);
    const uint8_t ft = FT(upper);
    const uint8_t fd = FD(upper);

    if (op <= 0x2Fu)
    {
        addVfRead(usage, fs, dest);
        addVfWrite(usage, fd, dest);
        if (op <= 0x1Bu)
            addVfRead(usage, ft, laneForComponent(op & 3u));
        else if (op >= 0x28u)
            addVfRead(usage, ft, op == 0x2Eu ? 0xEu : dest);
        if (op == 0x08u || op == 0x09u || op == 0x0Au || op == 0x0Bu ||
            op == 0x0Cu || op == 0x0Du || op == 0x0Eu || op == 0x0Fu ||
            op == 0x21u || op == 0x23u || op == 0x25u || op == 0x27u ||
            op == 0x29u || op == 0x2Du || op == 0x2Eu)
        {
            usage.accRead = dest;
        }
        return usage;
    }

    if (op >= 0x3Cu)
    {
        const uint8_t special = static_cast<uint8_t>((upper & 3u) | ((upper >> 4) & 0x7Cu));
        const bool writesAcc =
            special <= 0x0Fu ||
            (special >= 0x18u && special <= 0x1Cu) ||
            special == 0x1Eu ||
            (special >= 0x20u && special <= 0x2Au) ||
            (special >= 0x2Cu && special <= 0x2Eu);
        if (writesAcc)
        {
            addVfRead(usage, fs, dest);
            if (special <= 0x1Bu)
                addVfRead(usage, ft, laneForComponent(special & 3u));
            else if ((special >= 0x28u && special <= 0x2Eu))
                addVfRead(usage, ft, special == 0x2Eu ? 0xEu : dest);
            usage.accWrite = dest;
            if ((special >= 0x08u && special <= 0x0Fu) ||
                special == 0x21u || special == 0x23u || special == 0x25u ||
                special == 0x27u || special == 0x29u || special == 0x2Du)
            {
                usage.accRead = dest;
            }
        }
        else if (special >= 0x10u && special <= 0x17u)
        {
            addVfRead(usage, fs, dest);
            addVfWrite(usage, ft, dest);
        }
        else if (special == 0x1Du)
        {
            addVfRead(usage, fs, dest);
            addVfWrite(usage, ft, dest);
        }
        else if (special == 0x1Fu)
        {
            addVfRead(usage, fs, 0xEu);
            addVfRead(usage, ft, 0x1u);
            usage.writesClip = true;
        }
        else if (special != 0x2Fu && special != 0x30u)
        {
            usage.reserved = true;
        }
        return usage;
    }

    usage.reserved = true;
    return usage;
}

VU1Interpreter::InstructionUsage VU1Interpreter::decodeLowerUsage(uint32_t lower) const
{
    InstructionUsage usage;
    if (lower == 0u || lower == 0x8000033Cu)
        return usage;

    const uint8_t opHi = static_cast<uint8_t>((lower >> 25) & 0x7Fu);
    const uint8_t vfT = FT(lower);
    const uint8_t vfS = FS(lower);
    const uint8_t viT = VIT(lower);
    const uint8_t viS = VIS(lower);
    const uint8_t viD = VID(lower);
    const uint8_t dest = DEST(lower);
    auto readVi = [&](uint8_t reg)
    {
        if (reg != 0u)
            usage.viRead |= static_cast<uint16_t>(1u << reg);
    };
    auto writeVi = [&](uint8_t reg)
    {
        if (reg != 0u)
            usage.viWrite |= static_cast<uint16_t>(1u << reg);
    };

    switch (opHi)
    {
    case 0x00:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        readVi(viS);
        addVfWrite(usage, vfT, dest);
        return usage;
    case 0x01:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        readVi(viT);
        addVfRead(usage, vfS, dest);
        return usage;
    case 0x04:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x05:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        readVi(viS);
        readVi(viT);
        return usage;
    case 0x08:
    case 0x09:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x10:
    case 0x12:
    case 0x13:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.readsClip = true;
        writeVi(1u);
        return usage;
    case 0x11:
        usage.pipeline = PipelineFmac;
        usage.latency = kFmacLatency;
        usage.writesClip = true;
        return usage;
    case 0x14:
    case 0x16:
    case 0x17:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        writeVi(viT);
        return usage;
    case 0x15:
        usage.pipeline = PipelineFmac;
        usage.latency = kFmacLatency;
        return usage;
    case 0x18:
    case 0x1A:
    case 0x1B:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x1C:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.readsClip = true;
        writeVi(viT);
        return usage;
    case 0x20:
        usage.pipeline = PipelineBranch;
        return usage;
    case 0x21:
        usage.pipeline = PipelineBranch;
        usage.latency = 1u;
        writeVi(viT);
        return usage;
    case 0x24:
        usage.pipeline = PipelineBranch;
        readVi(viS);
        return usage;
    case 0x25:
        usage.pipeline = PipelineBranch;
        usage.latency = 1u;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x28:
    case 0x29:
        usage.pipeline = PipelineBranch;
        readVi(viS);
        readVi(viT);
        return usage;
    case 0x2C:
    case 0x2D:
    case 0x2E:
    case 0x2F:
        usage.pipeline = PipelineBranch;
        readVi(viS);
        return usage;
    case 0x40:
        break;
    default:
        usage.reserved = true;
        return usage;
    }

    const uint8_t direct = static_cast<uint8_t>(lower & 0x3Fu);
    if (direct == 0x30u || direct == 0x31u || direct == 0x34u || direct == 0x35u)
    {
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        readVi(viT);
        writeVi(viD);
        return usage;
    }
    if (direct == 0x32u)
    {
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        writeVi(viT);
        return usage;
    }
    if (direct < 0x3Cu)
    {
        usage.reserved = true;
        return usage;
    }

    const uint8_t special = static_cast<uint8_t>((lower & 3u) | ((lower >> 4) & 0x7Cu));
    switch (special)
    {
    case 0x30:
    case 0x31:
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        addVfRead(usage, vfS, special == 0x31u ? 0xFu : dest);
        addVfWrite(usage, vfT, dest);
        break;
    case 0x34:
    case 0x36:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        usage.viLatency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        writeVi(viS);
        addVfWrite(usage, vfT, dest);
        break;
    case 0x35:
    case 0x37:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viT);
        writeVi(viT);
        addVfRead(usage, vfS, dest);
        break;
    case 0x38:
        usage.pipeline = PipelineFdiv;
        usage.latency = 7u;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        addVfRead(usage, vfT, laneForComponent((lower >> 23) & 3u));
        break;
    case 0x39:
        usage.pipeline = PipelineFdiv;
        usage.latency = 7u;
        addVfRead(usage, vfT, laneForComponent((lower >> 23) & 3u));
        break;
    case 0x3A:
        usage.pipeline = PipelineFdiv;
        usage.latency = 13u;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        addVfRead(usage, vfT, laneForComponent((lower >> 23) & 3u));
        break;
    case 0x3B:
        usage.pipeline = PipelineFdiv;
        usage.waitQ = true;
        break;
    case 0x3C:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        writeVi(viT);
        break;
    case 0x3D:
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        readVi(viS);
        addVfWrite(usage, vfT, dest);
        break;
    case 0x3E:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        readVi(viS);
        writeVi(viT);
        break;
    case 0x3F:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        readVi(viS);
        readVi(viT);
        break;
    case 0x40:
    case 0x41:
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        addVfWrite(usage, vfT, dest);
        break;
    case 0x42:
    case 0x43:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        break;
    case 0x64:
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        addVfWrite(usage, vfT, dest);
        break;
    case 0x68:
    case 0x69:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        writeVi(viT);
        break;
    case 0x6C:
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineXgkick;
        usage.latency = 2u;
        readVi(viS);
        break;
    case 0x70:
    case 0x71:
    case 0x72:
    case 0x73:
    case 0x74:
    case 0x75:
    case 0x76:
    case 0x78:
    case 0x79:
    case 0x7A:
    case 0x7C:
    case 0x7D:
    case 0x7E:
        // EFU (PCSX2 LowerOP_T3_xx): ESADD 70, ERSADD 71, ELENG 72, ERLENG 73, EATANxy 74, EATANxz 75, ESUM 76, ESQRT 78,
        // ERSQRT 79, ERCPR 7A, ESIN 7C, EATAN 7D, EEXP 7E (77 is invalid)
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineEfu;
        switch (special)
        {
        case 0x70:
            usage.latency = 11u;
            break;
        case 0x71:
        case 0x72:
        case 0x79:
            usage.latency = 18u;
            break;
        case 0x73:
            usage.latency = 24u;
            break;
        case 0x74:
        case 0x75:
        case 0x7D:
            usage.latency = 54u;
            break;
        case 0x76:
        case 0x78:
        case 0x7A:
            usage.latency = 12u;
            break;
        case 0x7C:
            usage.latency = 29u;
            break;
        case 0x7E:
            usage.latency = 44u;
            break;
        default:
            break;
        }
        if (special >= 0x70u && special <= 0x73u)
            addVfRead(usage, vfS, 0xEu);
        else if (special == 0x74u)
            addVfRead(usage, vfS, 0xCu);
        else if (special == 0x75u)
            addVfRead(usage, vfS, 0xAu);
        else if (special == 0x76u)
            addVfRead(usage, vfS, 0xFu);
        else
            addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        break;
    case 0x7B:
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineEfu;
        usage.waitP = true;
        break;
    default:
        usage.reserved = true;
        break;
    }
    return usage;
}

VU1Interpreter::DecodedInstructionPair VU1Interpreter::decodeInstructionPair(const uint8_t *vuCode, uint32_t pc) const
{
    DecodedInstructionPair decoded;
    std::memcpy(&decoded.lower, vuCode + pc, sizeof(decoded.lower));
    std::memcpy(&decoded.upper, vuCode + pc + sizeof(decoded.lower), sizeof(decoded.upper));
    decoded.iBit = (decoded.upper & 0x80000000u) != 0u;
    decoded.eBit = (decoded.upper & 0x40000000u) != 0u;
    decoded.mBit = (decoded.upper & 0x20000000u) != 0u;
    decoded.dBit = (decoded.upper & 0x10000000u) != 0u;
    decoded.tBit = (decoded.upper & 0x08000000u) != 0u;
    decoded.upperUsage = decodeUpperUsage(decoded.upper);
    if (!decoded.iBit)
        decoded.lowerUsage = decodeLowerUsage(decoded.lower);

    const uint8_t upperWriteReg = decoded.upperUsage.vfWrite.reg;
    if (upperWriteReg != 0u && (vfReadLanes(decoded.lowerUsage, upperWriteReg) != 0u || decoded.lowerUsage.vfWrite.reg == upperWriteReg))
    {
        decoded.upperVfShadowReg = upperWriteReg;
        if (decoded.lowerUsage.vfWrite.reg == upperWriteReg)
            decoded.suppressedLowerVf = upperWriteReg;
    }
    return decoded;
}

void VU1Interpreter::rebuildDecodedCodeCache(const uint8_t *vuCode, uint32_t codeSize,
                                             const PS2Memory *memory, uint64_t generation)
{
    const uint32_t pairCount = std::min<uint32_t>(codeSize / 8u, kMaxDecodedPairs);
    for (uint32_t i = 0; i < pairCount; ++i)
        m_decodedCodeCache[i] = decodeInstructionPair(vuCode, i * 8u);

    m_cachedVuCode = vuCode;
    m_cachedMemory = memory;
    m_cachedCodeSize = codeSize;
    m_cachedCodeGeneration = generation;
    m_decodedCodeCacheValid = true;
}

VU1Interpreter::DecodedInstructionPair VU1Interpreter::getDecodedInstructionPairForPc(
    const uint8_t *vuCode, uint32_t codeSize, PS2Memory *memory, uint32_t pc)
{
    if ((pc & 7u) != 0u)
        return decodeInstructionPair(vuCode, pc);

    const bool trackedVu1Code = memory != nullptr &&
                                ((m_unit == Unit::VU1 && vuCode == memory->getVU1Code()) ||
                                 (m_unit == Unit::VU0 && vuCode == memory->getVU0Code()));
    if (!trackedVu1Code)
        return decodeInstructionPair(vuCode, pc);

    const uint64_t generation = m_unit == Unit::VU1 ? memory->getVU1CodeGeneration() : memory->getVU0CodeGeneration();
    if (!m_decodedCodeCacheValid ||
        m_cachedVuCode != vuCode ||
        m_cachedMemory != memory ||
        m_cachedCodeSize != codeSize ||
        m_cachedCodeGeneration != generation)
    {
        rebuildDecodedCodeCache(vuCode, codeSize, memory, generation);
    }
    const uint32_t pairIndex = pc / 8u;
    if (pairIndex >= kMaxDecodedPairs)
        return decodeInstructionPair(vuCode, pc);
    return m_decodedCodeCache[pairIndex];
}

void VU1Interpreter::reportReservedInstruction(bool upper, uint32_t instruction)
{
    RUNTIME_ERROR(
        "[VU" << (m_unit == Unit::VU1 ? "1" : "0")
              << " reserved " << (upper ? "upper" : "lower")
              << "] cycle=" << m_cycle
              << " pc=0x" << std::hex << m_state.pc
              << " instruction=0x" << instruction
              << std::dec << '\n');
    m_stopRequested = true;
}

void VU1Interpreter::execute(uint8_t *vuCode, uint32_t codeSize,
                             uint8_t *vuData, uint32_t dataSize,
                             GS &gs, PS2Memory *memory,
                             uint32_t startPC, uint32_t top, uint32_t itop,
                             uint32_t maxCycles)
{
    resetScheduler();
    m_state.pc = startPC & microAddressMask();
    g_tmpVuStatStartPc = m_state.pc; // [tmp] vustat
    g_tmpVuStatResumed = false;
    m_state.ebit = false;
    m_state.haltAfterDelaySlot = false;
    m_state.stoppedByD = false;
    m_state.stoppedByT = false;
    m_state.top = top;
    m_state.itop = itop;
    { // [tmp] r3z7: one-shot dump of the live VU1 code image at the first 0x60
      // mscal after frame 5000, to settle whether the runtime microcode matches
      // the ELF blobs (VIDMARaster/Billboard) or was corrupted/patched.
        static bool r3z7Done = false;
        if (!r3z7Done && g_vifLogFrame >= 5000 && (startPC & microAddressMask()) == 0x60u)
        {
            r3z7Done = true;
            if (FILE *f = std::fopen("/tmp/vu1_code_live_5100.bin", "wb"))
            {
                std::fwrite(vuCode, 1, codeSize, f);
                std::fclose(f);
                RUNTIME_ERROR("[tmp] r3z7 dumped " << codeSize << " bytes of VU1 code at mscal=0x60 f="
                                                   << g_vifLogFrame);
            }
        }
    }
    static const char *const r3v = std::getenv("HALOGEN_R3V"); // was a getenv per kick
    if (r3v && (startPC & microAddressMask()) == 0x210u)
    { // [tmp] r3v diagnostic: no writer in any run ever puts affine row-3
      // [0,0,0,1] into the row-3 quads (0x30 mod 0x40, low 1KB) that char's
      // skinning loop reads; write them here so the mechanism test isolates
      // bad row-3 data from everything else. r3v=2 writes a full identity
      // matrix into all 16 slots (A23): separates bad rows 0-2 from row-3 alone.
        const uint32_t one = 0x3f800000u;
        for (uint32_t a = 0u; a + 64u <= 0x400u; a += 0x40u)
        {
            if (r3v[0] == '2')
            {
                const uint32_t id[16] = {one, 0u, 0u, 0u,
                                         0u, one, 0u, 0u,
                                         0u, 0u, one, 0u,
                                         0u, 0u, 0u, one};
                std::memcpy(vuData + a, id, sizeof(id));
            }
            else
            {
                const uint32_t row[4] = {0u, 0u, 0u, one};
                std::memcpy(vuData + a + 0x30u, row, sizeof(row));
            }
        }
    }
    if (r3v && (startPC & microAddressMask()) == 0x60u)
    { // [tmp] r3v=3/4/5: program 0x60's MADD chain multiplies the sane uploaded
      // rows by residual register state and stores garbage back; reset residuals
      // at program start to identify which registers carry the huge exponents.
      const float one = 1.0f, zero = 0.0f;
      if (r3v[0] == '5')
      {
          for (int reg = 1; reg <= 4; ++reg)
              for (int l = 0; l < 4; ++l) m_state.vf[reg][l] = zero;
          for (int l = 0; l < 4; ++l) m_state.acc[l] = zero;
      }
      else if (r3v[0] == '3' || r3v[0] == '4')
      {
          for (int reg = 1; reg <= 2; ++reg)
          {
              if (r3v[0] == '3')
              {
                  m_state.vf[reg][0] = zero; m_state.vf[reg][1] = zero;
                  m_state.vf[reg][2] = zero; m_state.vf[reg][3] = one;
              }
              else
              {
                  for (int l = 0; l < 4; ++l) m_state.vf[reg][l] = one;
              }
          }
          if (r3v[0] == '3')
          {
              m_state.acc[0] = zero; m_state.acc[1] = zero;
              m_state.acc[2] = zero; m_state.acc[3] = one;
          }
          else
          {
              for (int l = 0; l < 4; ++l) m_state.acc[l] = zero;
          }
      }
    }
    m_state.branchPending = false;
    m_state.branchTarget = 0;
    m_state.branchDelay = 0;
    m_state.vf[0][0] = 0.0f;
    m_state.vf[0][1] = 0.0f;
    m_state.vf[0][2] = 0.0f;
    m_state.vf[0][3] = 1.0f;
    const uint32_t dlPc = startPC & microAddressMask();
    g_halogenVu1Code = vuCode;
    static const char *const dlCheck = std::getenv("HALOGEN_NATIVE_VU_CHECK"); // file for mismatches
    static const uint32_t dlCheckSkip = std::getenv("HALOGEN_NATIVE_VU_CHECK_SKIP") ? // e.g. engine draw 0x3ff8
        static_cast<uint32_t>(std::strtoul(std::getenv("HALOGEN_NATIVE_VU_CHECK_SKIP"), nullptr, 0)) : 0xFFFFFFFFu;
    if (dlCheck && m_unit == Unit::VU1 && HalogenNativeVu1 && g_dl.isNative(dlPc) && dlPc != dlCheckSkip)
    { // check mode: run native on copies, then interpret as usual and compare everything
        static FILE *cf = std::fopen(dlCheck, "wb");
        static unsigned long long nk = 0, nbad = 0, nfall = 0;
        VU1State ns = m_state;
        std::vector<uint8_t> nd(vuData, vuData + dataSize), ngif;
        const bool handled = HalogenNativeVu1(dlPc, ns, nd.data(), dataSize, ngif);
        g_dl.active = true;
        g_dl.pc = dlPc; g_dl.top = top; g_dl.itop = itop;
        g_dl.pre = m_state;
        g_dl.preData.assign(vuData, vuData + dataSize);
        g_dl.out.clear();
        static const bool useNative = std::getenv("HALOGEN_NATIVE_VU_CHECK_USE") != nullptr; // [tmp]
        g_dl.suppress = useNative && handled;
        run(vuCode, codeSize, vuData, dataSize, gs, memory, maxCycles);
        g_dl.active = false;
        g_dl.suppress = false;
        if (useNative && handled)
        { // keep the interpreter's internal state, replace everything compared with the native result
            std::memcpy(vuData, nd.data(), dataSize);
            std::memcpy(m_state.vf, ns.vf, sizeof(ns.vf));
            std::memcpy(m_state.vi, ns.vi, sizeof(ns.vi));
            std::memcpy(m_state.acc, ns.acc, sizeof(ns.acc));
            m_state.q = ns.q; m_state.i = ns.i; m_state.mac = ns.mac; m_state.status = ns.status;
            m_state.clip = ns.clip; m_state.pc = ns.pc;
            size_t pos = 0;
            while (pos + 16u <= ngif.size())
            {
                size_t end = pos;
                while (end + 16u <= ngif.size())
                {
                    uint64_t tag;
                    std::memcpy(&tag, ngif.data() + end, 8);
                    const uint32_t nloop = tag & 0x7FFFu, flg = (tag >> 58) & 3u;
                    uint32_t nreg = (tag >> 60) & 0xFu;
                    if (nreg == 0u) nreg = 16u;
                    const uint32_t q = flg == 0u ? nloop * nreg : flg == 1u ? (nloop * nreg + 1u) / 2u : nloop;
                    end += 16u * (q + 1u);
                    if ((tag >> 15) & 1u) break;
                }
                end = std::min(end, ngif.size());
                if (memory)
                    memory->submitGifPacket(GifPathId::Path1, ngif.data() + pos, static_cast<uint32_t>(end - pos));
                pos = end;
            }
        }
        ++nk;
        const VU1State &is = m_state;
        const bool same = handled && ngif == g_dl.out && std::memcmp(nd.data(), vuData, dataSize) == 0 &&
                          std::memcmp(ns.vf[1], is.vf[1], 16 * 31) == 0 &&
                          std::memcmp(&ns.vi[1], &is.vi[1], 4 * 15) == 0 &&
                          std::memcmp(ns.acc, is.acc, 16) == 0 && std::memcmp(&ns.q, &is.q, 4) == 0 &&
                          ns.mac == is.mac && ns.status == is.status && ns.clip == is.clip && ns.pc == is.pc;
        { // [tmp] fields check mode did not compare before: report the first few that differ
            static int extra = 0;
            if (handled && extra < 12)
            {
                const bool di = std::memcmp(&ns.i, &is.i, 4) != 0, dp = std::memcmp(&ns.p, &is.p, 4) != 0;
                const bool dr = ns.r != is.r, de = ns.ebit != is.ebit || ns.haltAfterDelaySlot != is.haltAfterDelaySlot;
                const bool ds = ns.stoppedByD != is.stoppedByD || ns.stoppedByT != is.stoppedByT;
                const bool db = ns.branchPending != is.branchPending || ns.branchTarget != is.branchTarget ||
                                ns.branchDelay != is.branchDelay;
                const bool dt = ns.top != is.top || ns.itop != is.itop;
                if (di || dp || dr || de || ds || db || dt)
                {
                    ++extra;
                    uint32_t a1, b1;
                    std::memcpy(&a1, &ns.i, 4); std::memcpy(&b1, &is.i, 4);
                    std::fprintf(stderr, "[native-check] EXTRA f=%d pc=0x%x i=%08x/%08x p=%d r=%d ebit=%d stop=%d "
                                 "branch=%d topitop=%d native pend=%d tgt=%x dly=%u interp pend=%d tgt=%x dly=%u\n",
                                 g_vifLogFrame, dlPc, a1, b1, dp, dr, de, ds, db, dt, ns.branchPending,
                                 ns.branchTarget, ns.branchDelay, is.branchPending, is.branchTarget, is.branchDelay);
                }
            }
        }
        if (!handled)
            ++nfall; // fell back to the interpreter: nothing to compare
        else if (!same)
        {
            ++nbad;
            if (nbad <= 8)
                std::fprintf(stderr, "[native-check] MISMATCH f=%d pc=0x%x handled=%d gif=%d mem=%d vf=%d vi=%d "
                             "acc=%d q=%d mac=%x/%x st=%x/%x clip=%d pc=%x/%x\n", g_vifLogFrame, dlPc, handled,
                             ngif == g_dl.out, std::memcmp(nd.data(), vuData, dataSize) == 0,
                             std::memcmp(ns.vf[1], is.vf[1], 16 * 31) == 0,
                             std::memcmp(&ns.vi[1], &is.vi[1], 4 * 15) == 0, std::memcmp(ns.acc, is.acc, 16) == 0,
                             std::memcmp(&ns.q, &is.q, 4) == 0, ns.mac, is.mac, ns.status, is.status,
                             ns.clip == is.clip, ns.pc, is.pc);
            if (cf && nbad <= 200)
            {
                FILE *keep = g_dl.f;
                g_dl.f = cf;
                dlWrite(m_state, vuData, dataSize, 0);
                g_dl.f = keep;
            }
        }
        if ((nk & 0x3FFFFu) == 0u)
            std::fprintf(stderr, "[native-check] f=%d kicks=%llu fallbacks=%llu mismatches=%llu\n", g_vifLogFrame,
                         nk, nfall, nbad);
        return;
    }
    if (m_unit == Unit::VU1 && g_dl.nnative && HalogenNativeVu1 && g_dl.isNative(dlPc))
    { // native draw list in place of interpreting this program
        std::vector<uint8_t> gif;
        const auto nt0 = std::chrono::steady_clock::now();
        if (HalogenNativeVu1(dlPc, m_state, vuData, dataSize, gif))
        {
            static const long spinNs = std::getenv("HALOGEN_NATIVE_VU_SPIN") ? // [tmp] host-speed experiment
                                           std::atol(std::getenv("HALOGEN_NATIVE_VU_SPIN")) : 0;
            if (spinNs > 0)
                while (std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - nt0)
                           .count() < spinNs) {}
            if (g_tmpVuStatEvery > 0)
                tmpVuStatRecord(dlPc, false, 0, 0, false, true, 2,
                                static_cast<unsigned long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    std::chrono::steady_clock::now() - nt0).count()));
            size_t pos = 0; // one submit per XGKICK, as the interpreter does: split at EOP tags
            while (pos + 16u <= gif.size())
            {
                size_t end = pos;
                while (end + 16u <= gif.size())
                {
                    uint64_t tag;
                    std::memcpy(&tag, gif.data() + end, 8);
                    const uint32_t nloop = tag & 0x7FFFu, flg = (tag >> 58) & 3u;
                    uint32_t nreg = (tag >> 60) & 0xFu;
                    if (nreg == 0u) nreg = 16u;
                    const uint32_t q = flg == 0u ? nloop * nreg : flg == 1u ? (nloop * nreg + 1u) / 2u : nloop;
                    end += 16u * (q + 1u);
                    if ((tag >> 15) & 1u) break;
                }
                end = std::min(end, gif.size());
                const uint32_t n = static_cast<uint32_t>(end - pos);
                if (memory)
                    memory->submitGifPacket(GifPathId::Path1, gif.data() + pos, n);
                else
                    gs.processGIFPacket(gif.data() + pos, n);
                pos = end;
            }
            return;
        }
    }
    int dlSlot = -1;
    if (g_dl.f && m_unit == Unit::VU1 && g_vifLogFrame >= g_dl.fromFrame)
        for (uint32_t i = 0; i < g_dl.npcs; ++i)
            if (g_dl.pcs[i] == dlPc && g_dl.counts[i] < g_dl.maxPer) dlSlot = static_cast<int>(i);
    if (dlSlot >= 0)
    {
        g_dl.active = true;
        g_dl.pc = dlPc; g_dl.top = top; g_dl.itop = itop;
        g_dl.pre = m_state;
        g_dl.preData.assign(vuData, vuData + dataSize);
        g_dl.out.clear();
    }
    const uint64_t dlCycle0 = m_cycle;
    run(vuCode, codeSize, vuData, dataSize, gs, memory, maxCycles);
    if (dlSlot >= 0)
    {
        ++g_dl.counts[dlSlot];
        dlWrite(m_state, vuData, dataSize, m_cycle - dlCycle0);
        g_dl.active = false;
        static bool codeDone = false;
        if (!codeDone && std::getenv("HALOGEN_DL_REC"))
        {
            codeDone = true;
            if (FILE *cf = std::fopen((std::string(std::getenv("HALOGEN_DL_REC")) + ".code").c_str(), "wb"))
            {
                std::fwrite(vuCode, 1, codeSize, cf);
                std::fclose(cf);
            }
        }
    }
}

void VU1Interpreter::resume(uint8_t *vuCode, uint32_t codeSize,
                            uint8_t *vuData, uint32_t dataSize,
                            GS &gs, PS2Memory *memory,
                            uint32_t top, uint32_t itop, uint32_t maxCycles)
{
    m_state.top = top;
    m_state.itop = itop;
    m_state.stoppedByD = false;
    m_state.stoppedByT = false;
    g_tmpVuStatResumed = true; // [tmp] vustat
    run(vuCode, codeSize, vuData, dataSize, gs, memory, maxCycles);
}

void VU1Interpreter::run(uint8_t *vuCode, uint32_t codeSize,
                         uint8_t *vuData, uint32_t dataSize,
                         GS &gs, PS2Memory *memory, uint32_t maxCycles)
{
    m_activeVuData = vuData;
    m_activeVuDataSize = dataSize;
    m_activeGs = &gs;
    m_activeMemory = memory;

    const int previousRoundingMode = std::fegetround();
    const bool useVuRounding = std::fesetround(FE_TOWARDZERO) == 0;
    const uint64_t budgetEnd = m_cycle + maxCycles;
    const uint64_t tmpStatCycle0 = m_cycle; // [tmp] vustat
    const auto tmpStatT0 = g_tmpVuStatEvery > 0 ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    unsigned long long tmpStatPairs = 0;
    bool programEnded = false;
    while (m_cycle < budgetEnd && !m_stopRequested)
    {
        commitReadyPipelines();
        if (m_state.pc + 8u > codeSize)
            break;

        const DecodedInstructionPair decoded = getDecodedInstructionPairForPc(vuCode, codeSize, memory, m_state.pc);
        if (!g_tmpVuTraceOff && g_tmpVuPcTraceN > 0) // [tmp] r3a item 1: instruction-path trace
        {
            --g_tmpVuPcTraceN;
            // [tmp] r3z4 item 1: include the pair's two instruction words so an
            // offline pass can decode every executed step against the op tables.
            uint32_t pw0 = 0, pw1 = 0;
            if (vuCode && m_state.pc + 8u <= codeSize)
            {
                std::memcpy(&pw0, vuCode + m_state.pc, 4);
                std::memcpy(&pw1, vuCode + m_state.pc + 4, 4);
            }
            char lbuf[96];
            std::snprintf(lbuf, sizeof lbuf, "[tmp] r3a PC pc=0x%x cyc=%llu w=0x%08x 0x%08x",
                          static_cast<uint32_t>(m_state.pc),
                          static_cast<unsigned long long>(m_cycle), pw0, pw1);
            std::cerr << lbuf << '\n';
        }
        if (decoded.upperUsage.reserved || decoded.lowerUsage.reserved)
        {
            { // [tmp] Task 1: dump the raw 128-bit pair being decoded, so a
              // reserved report ties to what microcode actually holds at the PC.
                uint8_t pwbuf[8] = {0, 0, 0, 0, 0, 0, 0, 0};
                if (vuCode && m_state.pc + 8u <= codeSize)
                    std::memcpy(pwbuf, vuCode + m_state.pc, 8u);
                uint32_t pw0 = 0, pw1 = 0;
                std::memcpy(&pw0, pwbuf, 4u);
                std::memcpy(&pw1, pwbuf + 4, 4u);
                TMP_LOG("[tmp] VU1 decode-reserved f=" << g_vifLogFrame
                                << " pc=0x" << std::hex << m_state.pc
                                << " pair=0x" << pw0 << ' ' << pw1 << '\n');
            }
            reportReservedInstruction(decoded.upperUsage.reserved, decoded.upperUsage.reserved ? decoded.upper : decoded.lower);
            break;
        }

        // An XGKICK waiting on an active kick would re-evaluate every hazard once per cycle
        if (decoded.lowerUsage.pipeline == PipelineXgkick && !g_tmpVuNoFast)
            while (m_xgkick.active && m_cycle < budgetEnd)
                advanceOneCycle();
        uint64_t readyCycle = calculatePairReadyCycle(decoded);
        while (readyCycle > m_cycle)
        {
            if (readyCycle >= budgetEnd)
            {
                advanceTo(budgetEnd);
                break;
            }
            advanceTo(readyCycle);
            readyCycle = calculatePairReadyCycle(decoded);
        }
        if (m_cycle >= budgetEnd)
            break;

        ++tmpStatPairs; // [tmp] vustat
        uint8_t writtenVi = 0u;
        int32_t oldVi = 0;
        for (uint32_t reg = 1; reg < 16u; ++reg)
        {
            if ((decoded.lowerUsage.viWrite & (1u << reg)) != 0u)
            {
                writtenVi = static_cast<uint8_t>(reg);
                oldVi = m_state.vi[reg];
                break;
            }
        }

        const VfAccess upperWrite = decoded.upperUsage.vfWrite;
        const VfAccess lowerWrite = decoded.lowerUsage.vfWrite;
        const bool hasUpperWrite = upperWrite.reg != 0u;
        const bool hasLowerWrite = lowerWrite.reg != 0u && decoded.suppressedLowerVf != lowerWrite.reg;
        const bool hasDistinctLowerWrite = hasLowerWrite && (!hasUpperWrite || lowerWrite.reg != upperWrite.reg);
        float oldUpperVf[4]{};
        float newUpperVf[4]{};
        float oldLowerVf[4]{};
        float newLowerVf[4]{};
        float oldAcc[4]{};
        float newAcc[4]{};
        if (hasUpperWrite)
            std::memcpy(oldUpperVf, m_state.vf[upperWrite.reg], sizeof(oldUpperVf));
        if (hasDistinctLowerWrite)
            std::memcpy(oldLowerVf, m_state.vf[lowerWrite.reg], sizeof(oldLowerVf));
        if (decoded.upperUsage.accWrite != 0u)
            std::memcpy(oldAcc, m_state.acc, sizeof(oldAcc));

        if (decoded.iBit)
        {
            execUpper(decoded.upper);
            float immediate = 0.0f;
            std::memcpy(&immediate, &decoded.lower, sizeof(immediate));
            m_state.i = normalizeOperand(immediate);
        }
        else if (decoded.upperVfShadowReg != 0u)
        {
            float oldVf[4]{};
            float upperVf[4]{};
            std::memcpy(oldVf,
                        m_state.vf[decoded.upperVfShadowReg],
                        sizeof(oldVf));
            execUpper(decoded.upper);
            std::memcpy(upperVf,
                        m_state.vf[decoded.upperVfShadowReg],
                        sizeof(upperVf));
            std::memcpy(m_state.vf[decoded.upperVfShadowReg],
                        oldVf,
                        sizeof(oldVf));
            execLower(decoded.lower, vuData, dataSize, gs, memory, decoded.upper);
            std::memcpy(m_state.vf[decoded.upperVfShadowReg],
                        upperVf,
                        sizeof(upperVf));
        }
        else
        {
            execUpper(decoded.upper);
            // vf0 is constant. Microcode uses it as a discard destination to keep
            // only the MAC flags, so the lower instruction must still read (0,0,0,1).
            m_state.vf[0][0] = 0.0f;
            m_state.vf[0][1] = 0.0f;
            m_state.vf[0][2] = 0.0f;
            m_state.vf[0][3] = 1.0f;
            execLower(decoded.lower, vuData, dataSize, gs, memory, decoded.upper);
        }

        m_viBranchBackupValid = false;

        if (hasUpperWrite)
        {
            std::memcpy(newUpperVf, m_state.vf[upperWrite.reg], sizeof(newUpperVf));
            std::memcpy(m_state.vf[upperWrite.reg], oldUpperVf, sizeof(oldUpperVf));
            const uint32_t latency =
                decoded.upperUsage.vfLatency != 0u
                    ? decoded.upperUsage.vfLatency
                    : decoded.upperUsage.latency;
            queueVfWrite(upperWrite.reg, upperWrite.lanes, newUpperVf, latency);
        }
        if (hasDistinctLowerWrite)
        {
            std::memcpy(newLowerVf, m_state.vf[lowerWrite.reg], sizeof(newLowerVf));
            std::memcpy(m_state.vf[lowerWrite.reg], oldLowerVf, sizeof(oldLowerVf));
            const uint32_t latency = decoded.lowerUsage.vfLatency != 0u
                                         ? decoded.lowerUsage.vfLatency
                                         : decoded.lowerUsage.latency;
            queueVfWrite(lowerWrite.reg, lowerWrite.lanes, newLowerVf, latency);
        }
        if (decoded.upperUsage.accWrite != 0u)
        {
            std::memcpy(newAcc, m_state.acc, sizeof(newAcc));
            std::memcpy(m_state.acc, oldAcc, sizeof(oldAcc));
            // ACC is forwarded to the next upper instruction. Its arithmetic
            // flags still use the normal four-cycle FMAC timeline.
            queueAccWrite(decoded.upperUsage.accWrite, newAcc,
                          kAccForwardLatency);
        }
        if (writtenVi != 0u)
        {
            const int32_t newVi = m_state.vi[writtenVi];
            m_state.vi[writtenVi] = oldVi;
            const uint32_t latency =
                decoded.lowerUsage.viLatency != 0u
                    ? decoded.lowerUsage.viLatency
                    : decoded.lowerUsage.latency;
            queueViWrite(writtenVi, newVi, latency);
        }

        markPairWrites(decoded);
        if (writtenVi != 0u && decoded.lowerUsage.delaysNextBranchRead)
            recordViWriteForBranch(writtenVi, oldVi);

        m_state.vf[0][0] = 0.0f;
        m_state.vf[0][1] = 0.0f;
        m_state.vf[0][2] = 0.0f;
        m_state.vf[0][3] = 1.0f;
        m_state.vi[0] = 0;

        uint32_t nextPc = m_state.pc + 8u;
        if (nextPc >= codeSize)
            nextPc = 0u;
        m_state.pc = nextPc;

        if (m_state.branchPending)
        {
            if (m_state.branchDelay == 0u)
            {
                m_state.pc = m_state.branchTarget & microAddressMask();
                m_state.branchPending = false;
            }
            else
            {
                --m_state.branchDelay;
            }
        }

        const bool dHalt = decoded.dBit && m_state.dBitEnabled;
        const bool tHalt = decoded.tBit && m_state.tBitEnabled;
        const bool haltBit = dHalt || tHalt;
        const bool haltBranch = haltBit && decoded.lowerUsage.pipeline == PipelineBranch;

        if (m_state.haltAfterDelaySlot)
        {
            m_state.stoppedByD = m_pendingHaltD;
            m_state.stoppedByT = m_pendingHaltT;
            programEnded = true;
        }
        else if (m_state.ebit)
            programEnded = true;
        else if (haltBit && !haltBranch)
        {
            m_state.stoppedByD = dHalt;
            m_state.stoppedByT = tHalt;
            programEnded = true;
        }
        else if (decoded.eBit)
            m_state.ebit = true;
        else if (haltBranch)
        {
            m_state.haltAfterDelaySlot = true;
            m_pendingHaltD = dHalt;
            m_pendingHaltT = tHalt;
        }

        advanceOneCycle();
        if (programEnded)
            break;
    }

    if (!programEnded && m_cycle >= budgetEnd)
    { // [tmp] r3k: VU1 run ended on the 65536-cycle MSCAL slice, not on halt/E
        std::cerr << "[tmp] r3k VU1-slice-exit mscal=0x" << std::hex << g_tmpVuMscalPC
                  << " pc=0x" << m_state.pc << " cyc=" << std::dec << m_cycle
                  << " frame=" << g_vifLogFrame << '\n';
    }
    if (g_tmpVuStatEvery > 0) // [tmp] vustat
        tmpVuStatRecord(g_tmpVuStatStartPc, g_tmpVuStatResumed, m_cycle - tmpStatCycle0, tmpStatPairs,
                        !programEnded && m_cycle >= budgetEnd, programEnded, m_unit == Unit::VU1 ? 1 : 0,
                        static_cast<unsigned long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now() - tmpStatT0).count()));
    if (programEnded)
    {
        flushPipelines();
        m_state.ebit = false;
        m_state.haltAfterDelaySlot = false;
        m_pendingHaltD = false;
        m_pendingHaltT = false;
    }
    m_state.cycles = m_cycle;
    if (useVuRounding && previousRoundingMode != -1)
        std::fesetround(previousRoundingMode);
}
