#include "runtime/ps2_memory.h"
#include "runtime/ps2_address.h"
#include "runtime/gs/gs_frontend.h"
#include "runtime/ps2_vu1_thread.h"
#include "ps2_log.h"
#include <atomic>
#include <chrono>
#include <cstdio> // [tmp] r7a item 1a
#include <cstring>
#include <cstdlib> // [tmp] r3z8: getenv for HALOGEN_VUALIAS
#include <limits>
#include <stdexcept>
#include <algorithm>
#include <string>
#include <vector>
#include <sstream>   // [tmp] r9a
#include <iomanip>   // [tmp] r9a
#include <memory>
#include <mutex>
#include <unordered_map>

namespace ps2host
{
std::chrono::steady_clock::time_point now(); // Kernel/HostWait.cpp: steady_clock::now(), cheaper on Windows
}

namespace
{
std::mutex g_chainSpareMu; // DMA chain buffers for reuse: a fresh one grew and was freed per kick
std::vector<std::vector<uint8_t>> g_chainSpare;
std::vector<uint8_t> takeChainBuf()
{
    std::lock_guard<std::mutex> lk(g_chainSpareMu);
    if (g_chainSpare.empty())
        return {};
    std::vector<uint8_t> b = std::move(g_chainSpare.back());
    g_chainSpare.pop_back();
    b.clear();
    return b;
}
template <class Transfers>
void giveChainBufs(Transfers &ts)
{
    std::lock_guard<std::mutex> lk(g_chainSpareMu);
    for (auto &t : ts)
        if (t.chainData.capacity() && g_chainSpare.size() < 64u && t.chainData.capacity() <= (64u << 20))
            g_chainSpare.push_back(std::move(t.chainData));
}
} // namespace

// EE I/O registers (0x10000000-0x1000FFFF, word-aligned) in a flat table instead of the header's
// unordered_map (hash lookups were ~6% of the laptop's EE time). Same semantics: operator[] makes
// an entry (value 0), count/find see only made entries, clear drops all. Other addresses: a map.
namespace
{
struct IoRegs
{
    struct Slot { uint32_t first = 0, second = 0; };
    static constexpr uint32_t kBase = 0x10000000u, kSlots = 0x10000u / 4u;
    std::unique_ptr<Slot[]> slots{new Slot[kSlots]()};
    std::unique_ptr<uint8_t[]> made{new uint8_t[kSlots]()};
    std::unordered_map<uint32_t, Slot> other;
    static bool flat(uint32_t a) { return a - kBase < 0x10000u && !(a & 3u); }
    uint32_t &operator[](uint32_t a)
    {
        if (!flat(a))
        {
            Slot &o = other[a];
            o.first = a;
            return o.second;
        }
        const uint32_t i = (a - kBase) >> 2;
        if (!made[i]) { made[i] = 1; slots[i].first = a; slots[i].second = 0; }
        return slots[i].second;
    }
    size_t count(uint32_t a) const
    {
        return flat(a) ? made[(a - kBase) >> 2] : other.count(a);
    }
    Slot *find(uint32_t a)
    {
        if (!flat(a))
        {
            auto it = other.find(a);
            return it == other.end() ? nullptr : &it->second;
        }
        const uint32_t i = (a - kBase) >> 2;
        return made[i] ? &slots[i] : nullptr;
    }
    Slot *end() const { return nullptr; }
    void clear()
    {
        std::memset(made.get(), 0, kSlots);
        other.clear();
    }
};

std::atomic<const void *> g_ioOwner{nullptr}; // namespace scope: no static-init guard per access
std::atomic<IoRegs *> g_ioLast{nullptr};
IoRegs &ioRegsSlow(const void *owner)
{
    static std::mutex mu;
    static std::unordered_map<const void *, std::unique_ptr<IoRegs>> all;
    std::lock_guard<std::mutex> lk(mu);
    auto &r = all[owner];
    if (!r) r.reset(new IoRegs());
    g_ioOwner.store(nullptr, std::memory_order_release);
    g_ioLast.store(r.get(), std::memory_order_release);
    g_ioOwner.store(owner, std::memory_order_release);
    return *r;
}
inline IoRegs &ioRegsOf(const void *owner)
{
    if (g_ioOwner.load(std::memory_order_acquire) == owner)
        return *g_ioLast.load(std::memory_order_acquire);
    return ioRegsSlow(owner);
}
} // namespace
#define m_ioRegisters (ioRegsOf(this))

int eeHostClockMode(); // EeScheduler.cpp: HALOGEN_HOSTCLOCK mode (0 off)
// Set by a game layer whose stopwatch timer is reset each frame: past 0xFFFF it holds, not wraps
std::atomic<bool> g_eeHostTimerSaturate{false};

extern int g_vifLogFrame; // [tmp] r3z5: weak def in vendor, strong def in main_headless_render.cpp
static uint64_t s_r3z5Vif1ChainSeq = 0; // [tmp] r3z5b: one per queued VIF1 chain transfer

namespace
{
    inline void inRange(uint32_t offset, size_t bytes, size_t regionSize, const char *op, uint32_t address)
    {
        if (static_cast<uint64_t>(offset) + static_cast<uint64_t>(bytes) > static_cast<uint64_t>(regionSize))
        {
            throw std::runtime_error(std::string(op) + " out-of-bounds at address: 0x" + std::to_string(address));
        }
    }

    template <typename T>
    inline T loadScalar(const uint8_t *base, uint32_t offset, size_t regionSize, const char *op, uint32_t address)
    {
        inRange(offset, sizeof(T), regionSize, op, address);
        T value{};
        std::memcpy(&value, base + offset, sizeof(T));
        return value;
    }

    template <typename T>
    inline void storeScalar(uint8_t *base, uint32_t offset, size_t regionSize, T value, const char *op, uint32_t address)
    {
        inRange(offset, sizeof(T), regionSize, op, address);
        std::memcpy(base + offset, &value, sizeof(T));
    }

    inline bool isGsPrivReg(uint32_t addr)
    {
        return Ps2AddressInRange(addr, PS2_GS_PRIV_REG_BASE, PS2_GS_PRIV_REG_SIZE);
    }

    inline bool isIoRegister(uint32_t addr)
    {
        return Ps2AddressInRange(addr, PS2_IO_BASE, PS2_IO_SIZE);
    }

    inline uint64_t *gsRegPtr(GSRegisters &gs, uint32_t addr)
    {
        // Support both 64-bit base offsets and +4 dword aliases.
        uint32_t off = (addr - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        switch (off)
        {
        case 0x0000:
            return &gs.pmode;
        case 0x0010:
            return &gs.smode1;
        case 0x0020:
            return &gs.smode2;
        case 0x0030:
            return &gs.srfsh;
        case 0x0040:
            return &gs.synch1;
        case 0x0050:
            return &gs.synch2;
        case 0x0060:
            return &gs.syncv;
        case 0x0070:
            return &gs.dispfb1;
        case 0x0080:
            return &gs.display1;
        case 0x0090:
            return &gs.dispfb2;
        case 0x00A0:
            return &gs.display2;
        case 0x00B0:
            return &gs.extbuf;
        case 0x00C0:
            return &gs.extdata;
        case 0x00D0:
            return &gs.extwrite;
        case 0x00E0:
            return &gs.bgcolor;
        // CSR (offset 0x1000) is intentionally not handled here: it is
        // std::atomic<uint64_t> and no longer converts to uint64_t*. Callers must
        // check for offset 0x1000 themselves and go through writeCsrHalf/
        // writeCsrFull/gs.csr.load() instead of gsRegPtr().
        case 0x1010:
            return &gs.imr;
        case 0x1040:
            return &gs.busdir;
        case 0x1080:
            return &gs.siglblid;
        default:
            return nullptr;
        }
    }

// [tmp] r5j item 2 (round 3): MMIO stores to GS privileged registers bypass the
// GIF register path entirely (writeRegisterUnlocked never sees them); A23 proved
// DISPFB flips ride this path. Log every such write in the charcreate window so
// the full register-write stream (incl. extdata/extwrite usage) is visible.
static void r5jLogGsPrivWrite(uint32_t address, uint64_t value)
{
    static const char *env = std::getenv("HALOGEN_R5J");
    if (!env || env[0] != '1')
        return;
    static int r5jLines = 0;
    const int f = g_vifLogFrame;
    if (f >= 4800 && f <= 6200 && r5jLines < 4000)
    {
        ++r5jLines;
        std::cerr << "[tmp] r5j MMIO f=" << f << " addr=0x" << std::hex
                  << address << " val=0x" << value << std::dec << std::endl;
    }
}

    constexpr uint32_t kGsCsrRegOffset = 0x1000u;

    // Atomically apply a 32-bit write to one half (off=0 low dword, off=4 high
    // dword) of the GS CSR register. Bits 0..1 of the low dword (SIGNAL/FINISH) are
    // write-one-to-clear; everything else is a plain merge. Uses compare_exchange
    // so the whole read-modify-write is a single atomic step -- this register is
    // also touched by the vsync worker (FIELD bit) and the GIF (SIGNAL/FINISH) on
    // other threads, so a load-then-store here would race with them.
    inline void writeCsrHalf(std::atomic<uint64_t> &csr, uint32_t off, uint32_t value)
    {
        constexpr uint32_t kW1cMask = 0x3u;
        uint64_t expected = csr.load();
        uint64_t desired;
        do
        {
            if (off == 0u)
            {
                uint32_t oldLow = static_cast<uint32_t>(expected & 0xFFFFFFFFull);
                uint32_t mergedLow = (oldLow & kW1cMask) | (value & ~kW1cMask);
                desired = (expected & 0xFFFFFFFF00000000ull) | static_cast<uint64_t>(mergedLow);
                desired &= ~static_cast<uint64_t>(value & kW1cMask);
            }
            else
            {
                uint64_t mask = 0xFFFFFFFFull << (off * 8u);
                desired = (expected & ~mask) | (static_cast<uint64_t>(value) << (off * 8u));
            }
        } while (!csr.compare_exchange_weak(expected, desired));
    }

    // Same as writeCsrHalf but for a full 64-bit CSR write (bits 0..1 are still
    // write-one-to-clear against the current value).
    inline void writeCsrFull(std::atomic<uint64_t> &csr, uint64_t value)
    {
        constexpr uint64_t kW1cMask = 0x3ull;
        uint64_t expected = csr.load();
        uint64_t desired;
        do
        {
            desired = (expected & kW1cMask) | (value & ~kW1cMask);
            desired &= ~(value & kW1cMask);
        } while (!csr.compare_exchange_weak(expected, desired));
    }

    constexpr std::array<uint32_t, 4> kEeTimerBases = {
        0x10000000u,
        0x10000800u,
        0x10001000u,
        0x10001800u,
    };
    constexpr uint32_t kEeTimerCountOffset = 0x00u;
    constexpr uint32_t kEeTimerModeOffset = 0x10u;
    constexpr uint32_t kEeTimerCompareOffset = 0x20u;
    constexpr uint32_t kEeTimerHoldOffset = 0x30u;
    constexpr uint32_t kEeTimerModeClksMask = 0x3u;
    constexpr uint32_t kEeTimerModeConfigMask = 0x3FFu;
    constexpr uint32_t kEeTimerModeStatusMask = 0xC00u;
    constexpr uint32_t kEeTimerModeZret = 1u << 6;
    constexpr uint32_t kEeTimerModeCue = 1u << 7;
    constexpr uint32_t kEeTimerModeCmpe = 1u << 8;
    constexpr uint32_t kEeTimerModeOvfe = 1u << 9;
    constexpr uint32_t kEeTimerModeEquf = 1u << 10;
    constexpr uint32_t kEeTimerModeOvff = 1u << 11;
    constexpr uint64_t kEeClockHz = 294912000ull;
    constexpr std::array<uint64_t, 4> kEeTimerClockHz = {
        147456000ull,
        9216000ull,
        576000ull,
        15734ull,
    };

    // HALOGEN_HOSTCLOCK=1: an interrupt-less timer (CoN's T0) counts max(wall, guest) time
    struct WallTimer
    {
        bool on = false;
        std::chrono::steady_clock::time_point anchor{};
        uint32_t base = 0u; // COUNT at the anchor; the guest-clock count was equal there
        bool written = false; // anchored by a COUNT write (a stopwatch reset)
    };
    WallTimer g_wallTimers[4]; // EE thread only, like the timer registers
    // Map nodes of two registers advanceEeTimers touches on every charge (EE thread only)
    const void *g_fastRegsOwner = nullptr;
    uint32_t *g_gifStatReg = nullptr, *g_fromIpuChcr = nullptr;

    inline bool wallTimerApplies(uint32_t mode)
    {
        return eeHostClockMode() == 1 && (mode & kEeTimerModeCue) != 0u &&
               (mode & (kEeTimerModeCmpe | kEeTimerModeOvfe)) == 0u;
    }

    inline uint32_t wallTimerCount(size_t index, uint32_t mode, uint32_t count)
    {
        WallTimer &w = g_wallTimers[index];
        const auto now = ps2host::now();
        if (!w.on)
        {
            w = {true, now, count & 0xFFFFu};
            return w.base;
        }
        const uint64_t ns = uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(now - w.anchor).count());
        const uint64_t hz = kEeTimerClockHz[mode & kEeTimerModeClksMask];
        const uint64_t wall = (ns / 1000000000ull) * hz + (ns % 1000000000ull) * hz / 1000000000ull;
        const uint64_t guest = (count - w.base) & 0xFFFFu;
        const uint64_t t = w.base + std::max(wall, guest);
        if (w.written && g_eeHostTimerSaturate.load(std::memory_order_relaxed))
            return static_cast<uint32_t>(std::min<uint64_t>(t, 0xFFFFu));
        return static_cast<uint32_t>(t & 0xFFFFu);
    }

    inline bool decodeEeTimerRegister(uint32_t address, size_t &timerIndex, uint32_t &offset)
    {
        for (size_t index = 0; index < kEeTimerBases.size(); ++index)
        {
            const uint32_t candidateOffset = address - kEeTimerBases[index];
            if (candidateOffset == kEeTimerCountOffset ||
                candidateOffset == kEeTimerModeOffset ||
                candidateOffset == kEeTimerCompareOffset ||
                (index < 2u && candidateOffset == kEeTimerHoldOffset))
            {
                timerIndex = index;
                offset = candidateOffset;
                return true;
            }
        }
        return false;
    }

    constexpr uint64_t ticksUntilMatch(uint32_t count, uint32_t target)
    {
        const uint32_t distance = (target - count) & 0xFFFFu;
        return distance == 0u ? 0x10000ull : static_cast<uint64_t>(distance);
    }

    struct DmaTagView
    {
        uint16_t qwc = 0;
        uint8_t id = 0;
        bool irq = false;
        uint32_t addr = 0;
        uint32_t upper = 0;
    };

    // The inverse of ps2DmacAddressToEe, for the TADR/ASR registers a chain
    // leaves behind: a scratchpad address reads back with bit 31 set.
    inline uint32_t dmaRegisterAddress(uint32_t address)
    {
        return (address >= PS2_SCRATCHPAD_BASE && address < PS2_SCRATCHPAD_BASE + PS2_SCRATCHPAD_SIZE)
                   ? 0x80000000u | (address - PS2_SCRATCHPAD_BASE)
                   : address;
    }

    inline DmaTagView decodeDmaTag(uint64_t tag)
    {
        DmaTagView out{};
        out.qwc = static_cast<uint16_t>(tag & 0xFFFFu);
        out.id = static_cast<uint8_t>((tag >> 28u) & 0x7u);
        out.irq = ((tag >> 31u) & 0x1ull) != 0ull;
        // Bit 31 is the scratchpad select; resolveContiguous maps it.
        out.addr = static_cast<uint32_t>(tag >> 32u);
        out.upper = static_cast<uint32_t>((tag >> 16u) & 0xFFFFu);
        return out;
    }

    inline uint32_t gifTagNloop(uint64_t tagLo)
    {
        return static_cast<uint32_t>(tagLo & 0x7FFFu);
    }

    inline uint8_t gifTagFlg(uint64_t tagLo)
    {
        return static_cast<uint8_t>((tagLo >> 58u) & 0x3u);
    }

    inline uint32_t gifTagNreg(uint64_t tagLo)
    {
        uint32_t nreg = static_cast<uint32_t>((tagLo >> 60u) & 0xFu);
        return nreg == 0u ? 16u : nreg;
    }

}

// Helpers for GS VRAM addressing (PSMCT32 path).
static inline uint32_t gs_vram_offset(uint32_t basePage, uint32_t x, uint32_t y, uint32_t fbw)
{
    // basePage is in 2048-byte units; fbw is in blocks of 64 pixels.
    uint32_t strideBytes = fbw * 64 * 4;
    return basePage * 2048 + y * strideBytes + x * 4;
}

PS2Memory::PS2Memory()
    : m_rdram(nullptr), m_scratchpad(nullptr), iop_ram(nullptr), m_seenGifCopy(false), m_gsVRAM(nullptr)
{
    ps2SetScratchpadHostPtr(nullptr);
    m_ipu.setInputSource([this](uint8_t *destination, size_t maxQuadwords)
                         { return pullToIpu(destination, maxQuadwords); });
}

PS2Memory::~PS2Memory()
{
    if (m_rdram)
    {
        delete[] m_rdram;
        m_rdram = nullptr;
    }

    if (m_scratchpad)
    {
        ps2SetScratchpadHostPtr(nullptr);
        delete[] m_scratchpad;
        m_scratchpad = nullptr;
    }

    if (m_gsVRAM)
    {
        delete[] m_gsVRAM;
        m_gsVRAM = nullptr;
    }

    if (m_vu1Code)
    {
        delete[] m_vu1Code;
        m_vu1Code = nullptr;
    }
    if (m_vu1Data && !m_vu1DataAliased) // [tmp] r3z8: aliased to m_vu1Code, already freed above
    {
        delete[] m_vu1Data;
        m_vu1Data = nullptr;
    }
    if (m_vu0Code)
    {
        delete[] m_vu0Code;
        m_vu0Code = nullptr;
    }
    if (m_vu0Data)
    {
        delete[] m_vu0Data;
        m_vu0Data = nullptr;
    }

    if (iop_ram)
    {
        delete[] iop_ram;
        iop_ram = nullptr;
    }
}

bool PS2Memory::initialize(size_t ramSize)
{
    auto cleanup = [this]()
    {
        delete[] m_rdram;
        delete[] m_scratchpad;
        delete[] iop_ram;
        delete[] m_gsVRAM;
        delete[] m_vu0Code;
        delete[] m_vu0Data;
        delete[] m_vu1Code;
        if (!m_vu1DataAliased) // [tmp] r3z8: aliased to m_vu1Code, already deleted above
            delete[] m_vu1Data;
        m_rdram = nullptr;
        m_scratchpad = nullptr;
        ps2SetScratchpadHostPtr(nullptr);
        iop_ram = nullptr;
        m_gsVRAM = nullptr;
        m_vu0Code = nullptr;
        m_vu0Data = nullptr;
        m_vu1Code = nullptr;
        m_vu1Data = nullptr;
    };

    cleanup();
    m_seenGifCopy = false;
    m_dmaStartCount.store(0, std::memory_order_relaxed);
    m_gifCopyCount.store(0, std::memory_order_relaxed);
    m_gsWriteCount.store(0, std::memory_order_relaxed);
    m_vifWriteCount.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(m_completedDmacMutex);
        m_completedDmacCauses.clear();
    }
    m_codeRegions.clear();
    m_path3Masked = false;
    m_path3MaskedFifo.clear();
    m_vif1PendingPath2ImageQwc = 0u;
    m_vif1PendingPath2DirectHl = false;
    resetEeTimers();

    try
    {
        // Allocate main RAM
        m_rdram = new uint8_t[ramSize];
        std::memset(m_rdram, 0, ramSize);

        // Allocate scratchpad
        m_scratchpad = new uint8_t[PS2_SCRATCHPAD_SIZE];
        std::memset(m_scratchpad, 0, PS2_SCRATCHPAD_SIZE);
        ps2SetScratchpadHostPtr(m_scratchpad);

        // Initialize EE TLB entries (R5900 has 48 entries).
        m_tlbEntries.assign(48, TLBEntry{0, 0, 0, false});

        // Allocate IOP RAM
        iop_ram = new uint8_t[2 * 1024 * 1024]; // 2MB

        // Initialize IOP RAM with zeros
        std::memset(iop_ram, 0, 2 * 1024 * 1024);

        // Initialize I/O registers
        m_ioRegisters.clear();
        g_fastRegsOwner = nullptr; // cached map nodes below are gone

        // Initialize GS registers
        memset(&gs_regs, 0, sizeof(gs_regs));
        // memset zero-fills std::atomic<uint64_t>::csr's bytes, which is not itself
        // a guaranteed-valid atomic store; make the zero-initialization explicit.
        gs_regs.csr.store(0);
        gs_regs.dispfb1 = (0ULL << 0) | (10ULL << 9) | (0ULL << 15) | (0ULL << 32) | (0ULL << 43);
        gs_regs.display1 = (0ULL << 0) | (0ULL << 12) | (0ULL << 23) | (0ULL << 27) | (639ULL << 32) | (447ULL << 44);
        gs_regs.dispfb2 = gs_regs.dispfb1;
        gs_regs.display2 = gs_regs.display1;

        // Allocate GS VRAM (4MB)
        m_gsVRAM = new uint8_t[PS2_GS_VRAM_SIZE];
        std::memset(m_gsVRAM, 0, PS2_GS_VRAM_SIZE);

        m_vu0Code = new uint8_t[PS2_VU0_CODE_SIZE];
        m_vu0Data = new uint8_t[PS2_VU0_DATA_SIZE];
        std::memset(m_vu0Code, 0, PS2_VU0_CODE_SIZE);
        std::memset(m_vu0Data, 0, PS2_VU0_DATA_SIZE);

        m_vu1Code = new uint8_t[PS2_VU1_CODE_SIZE];
        m_vu1Data = new uint8_t[PS2_VU1_DATA_SIZE];
        std::memset(m_vu1Code, 0, PS2_VU1_CODE_SIZE);
        std::memset(m_vu1Data, 0, PS2_VU1_DATA_SIZE);
        if (std::getenv("HALOGEN_VUALIAS") && std::getenv("HALOGEN_VUALIAS")[0] == '1')
        { // [tmp] r3z8: hardware has ONE 16KB VU1 micro memory (PCSX2: VU.Micro==VU.Mem,
          // unpack dest and LQ/SQ and TPC all index it); this fork splits code/data into two
          // buffers, so unpacked data never lands on executing code and program stores never
          // clobber fetches. Alias data onto code to test the hardware semantics.
            delete[] m_vu1Data;
            m_vu1Data = m_vu1Code;
            m_vu1DataAliased = true;
        }
        markVU0CodeModified();
        markVU1CodeModified();

        // Initialize VIF registers
        memset(&vif0_regs, 0, sizeof(vif0_regs));
        memset(&vif1_regs, 0, sizeof(vif1_regs));

        // Initialize DMA registers
        memset(dma_regs, 0, sizeof(dma_regs));

        vu1thread::start(&PS2Memory::runPostedTransfers, this);
        return true;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error initializing PS2 memory: " << e.what() << std::endl;
        cleanup();
        return false;
    }
}

namespace
{
// Timer steps wait while no count can reach compare/overflow (remainder carried: same result)
uint64_t g_timerPend = 0, g_timerRoom = 0; // EE thread only, like the timer registers
const void *g_timerOwner = nullptr;      // the PS2Memory that defers (one per process)
const bool g_timerDefer = []() // HALOGEN_EE_TIMER_DEFER=0: step the timers on every advance
{
    const char *v = std::getenv("HALOGEN_EE_TIMER_DEFER");
    return !(v && std::atoi(v) == 0);
}();
// =2: a shadow copy steps on every advance and is compared at each real step
const bool g_timerCheck = std::getenv("HALOGEN_EE_TIMER_DEFER") && std::atoi(std::getenv("HALOGEN_EE_TIMER_DEFER")) == 2;
bool g_timerShadowSync = true; // the guest wrote a timer: the shadow copies the registers again

template <class Timers>
uint32_t stepEeTimers(Timers &timers, uint64_t eeCycles)
{
    uint32_t interruptMask = 0u;
    for (size_t index = 0; index < timers.size(); ++index)
    {
        auto &timer = timers[index];
        if ((timer.mode & kEeTimerModeCue) == 0u)
        {
            continue;
        }

        const uint64_t clockHz = kEeTimerClockHz[timer.mode & kEeTimerModeClksMask];
        const uint64_t wholeSeconds = eeCycles / kEeClockHz;
        const uint64_t remainingCycles = eeCycles % kEeClockHz;
        const uint64_t scaled = remainingCycles * clockHz + timer.clockRemainder;
        const uint64_t ticks = wholeSeconds * clockHz + scaled / kEeClockHz;
        timer.clockRemainder = scaled % kEeClockHz;
        if (ticks == 0u)
        {
            continue;
        }

        const uint32_t oldCount = timer.count & 0xFFFFu;
        const uint32_t compare = timer.compare & 0xFFFFu;
        const uint64_t compareDistance = ticksUntilMatch(oldCount, compare);
        const uint64_t overflowDistance = 0x10000ull - oldCount;
        const bool zeroReturn = (timer.mode & kEeTimerModeZret) != 0u;
        const bool compareReached = ticks >= compareDistance;
        bool overflowReached = false;

        if (zeroReturn)
        {
            overflowReached = ticks >= overflowDistance && overflowDistance <= compareDistance;
            if (compareReached)
            {
                const uint64_t remaining = ticks - compareDistance;
                timer.count = compare == 0u
                                  ? static_cast<uint32_t>(remaining & 0xFFFFu)
                                  : static_cast<uint32_t>(remaining % compare);
            }
            else
            {
                timer.count = static_cast<uint32_t>((oldCount + ticks) & 0xFFFFu);
            }
        }
        else
        {
            overflowReached = ticks >= overflowDistance;
            timer.count = static_cast<uint32_t>((oldCount + ticks) & 0xFFFFu);
        }

        if (compareReached && (timer.mode & kEeTimerModeCmpe) != 0u && (timer.mode & kEeTimerModeEquf) == 0u)
        {
            timer.mode |= kEeTimerModeEquf;
            interruptMask |= 1u << index;
        }
        if (overflowReached && (timer.mode & kEeTimerModeOvfe) != 0u && (timer.mode & kEeTimerModeOvff) == 0u)
        {
            timer.mode |= kEeTimerModeOvff;
            interruptMask |= 1u << index;
        }
    }
    return interruptMask;
}

template <class Timers>
uint64_t eeTimerRoom(const Timers &timers) // fewest EE cycles that can reach an event
{
    uint64_t room = 1ull << 40;
    for (const auto &timer : timers)
    {
        if ((timer.mode & kEeTimerModeCue) == 0u)
            continue;
        const uint32_t count = timer.count & 0xFFFFu;
        const uint64_t d = std::min<uint64_t>(ticksUntilMatch(count, timer.compare & 0xFFFFu), 0x10000ull - count);
        const uint64_t clockHz = kEeTimerClockHz[timer.mode & kEeTimerModeClksMask];
        room = std::min(room, (d * kEeClockHz - timer.clockRemainder + clockHz - 1u) / clockHz);
    }
    return room;
}
template <class Timers>
void flushEeTimers(const void *owner, Timers &timers) // before the timers are read or written
{
    if (g_timerOwner != owner || g_timerPend == 0u)
        return;
    const uint64_t n = g_timerPend;
    g_timerPend = 0u;
    g_timerRoom = 0u;
    stepEeTimers(timers, n); // below the room: no event
}
} // namespace

void PS2Memory::resetEeTimers() noexcept
{
    if (g_timerOwner == this)
        g_timerPend = g_timerRoom = 0u;
    m_eeTimers = {};
    for (WallTimer &w : g_wallTimers)
        w.on = false;
}

uint32_t PS2Memory::advanceEeTimers(uint64_t eeCycles) noexcept
{
    if (eeCycles == 0u)
    {
        return 0u;
    }
    try
    {
        m_ipu.advance(eeCycles);
        serviceIpuDma();
    }
    catch (...)
    {
    }

    constexpr uint32_t kGifStat = 0x10003020u;
    constexpr uint32_t kGifFqcMask = 0x1F000000u;
    // Runs on every guest charge: keep the map node (never erased after initialize), not a lookup
    if (g_fastRegsOwner != this)
        g_fastRegsOwner = this, g_gifStatReg = nullptr, g_fromIpuChcr = nullptr;
    if (!g_gifStatReg)
    {
        auto gifStatIt = m_ioRegisters.find(kGifStat);
        if (gifStatIt != m_ioRegisters.end())
            g_gifStatReg = &gifStatIt->second;
    }
    if (g_gifStatReg)
        *g_gifStatReg &= ~kGifFqcMask;

    if (g_timerDefer && (g_timerOwner == this || !g_timerOwner))
    {
        g_timerOwner = this;
        static decltype(m_eeTimers) shadow; // check mode: stepped on every advance
        uint32_t shadowMask = 0u;
        if (g_timerCheck)
        {
            if (g_timerShadowSync)
                shadow = m_eeTimers, g_timerShadowSync = false;
            shadowMask = stepEeTimers(shadow, eeCycles);
        }
        if (g_timerPend + eeCycles < g_timerRoom)
        {
            g_timerPend += eeCycles;
            if (shadowMask)
                std::fprintf(stderr, "[ee-timer-check] deferred step missed interrupt mask %x\n", shadowMask);
            return 0u;
        }
        eeCycles += g_timerPend;
        g_timerPend = 0u;
        const uint32_t mask = stepEeTimers(m_eeTimers, eeCycles);
        g_timerRoom = eeTimerRoom(m_eeTimers);
        if (g_timerCheck)
        {
            static uint64_t steps = 0, bad = 0;
            bool same = mask == shadowMask;
            for (size_t i = 0; i < shadow.size(); ++i)
                same = same && shadow[i].count == m_eeTimers[i].count && shadow[i].mode == m_eeTimers[i].mode &&
                       shadow[i].clockRemainder == m_eeTimers[i].clockRemainder;
            bad += same ? 0u : 1u;
            if ((!same && bad <= 8u) || (++steps & 0xFFFFu) == 0u)
                std::fprintf(stderr, "[ee-timer-check] steps=%llu differ=%llu room=%llu\n",
                             (unsigned long long)steps, (unsigned long long)bad, (unsigned long long)g_timerRoom);
        }
        return mask;
    }
    return stepEeTimers(m_eeTimers, eeCycles);
}

uint64_t PS2Memory::cyclesUntilNextEeTimerInterrupt() const noexcept
{
    flushEeTimers(this, const_cast<PS2Memory *>(this)->m_eeTimers);
    uint64_t nearest = std::numeric_limits<uint64_t>::max();
    for (const EeTimer &timer : m_eeTimers)
    {
        if ((timer.mode & kEeTimerModeCue) == 0u)
        {
            continue;
        }

        const uint32_t count = timer.count & 0xFFFFu;
        const uint32_t compare = timer.compare & 0xFFFFu;
        const uint64_t compareDistance = ticksUntilMatch(count, compare);
        const uint64_t overflowDistance = 0x10000ull - count;
        uint64_t eventTicks = std::numeric_limits<uint64_t>::max();

        if ((timer.mode & kEeTimerModeCmpe) != 0u &&
            (timer.mode & kEeTimerModeEquf) == 0u)
        {
            eventTicks = compareDistance;
        }
        const bool overflowCanOccur = (timer.mode & kEeTimerModeZret) == 0u ||
                                      overflowDistance <= compareDistance;
        if (overflowCanOccur &&
            (timer.mode & kEeTimerModeOvfe) != 0u &&
            (timer.mode & kEeTimerModeOvff) == 0u)
        {
            eventTicks = std::min(eventTicks, overflowDistance);
        }
        if (eventTicks == std::numeric_limits<uint64_t>::max())
        {
            continue;
        }

        const uint64_t clockHz = kEeTimerClockHz[timer.mode & kEeTimerModeClksMask];
        const uint64_t numerator = eventTicks * kEeClockHz - timer.clockRemainder;
        const uint64_t cycles = (numerator + clockHz - 1u) / clockHz;
        nearest = std::min(nearest, std::max<uint64_t>(1u, cycles));
    }
    return nearest;
}

bool PS2Memory::isScratchpad(uint32_t address) const
{
    return ps2IsScratchpadAddress(address);
}

uint8_t *PS2Memory::mapVuMemory(uint32_t physAddr, uint32_t size, uint32_t &offset, uint32_t &limit)
{
    return const_cast<uint8_t *>(static_cast<const PS2Memory *>(this)->mapVuMemory(physAddr, size, offset, limit));
}

const uint8_t *PS2Memory::mapVuMemory(uint32_t physAddr, uint32_t size, uint32_t &offset, uint32_t &limit) const
{
    auto mapRange = [&](uint32_t base, uint32_t rangeSize, const uint8_t *ptr) -> const uint8_t *
    {
        if (!ptr || physAddr < base)
        {
            return nullptr;
        }
        const uint32_t local = physAddr - base;
        if (local >= rangeSize || size > (rangeSize - local))
        {
            return nullptr;
        }
        offset = local;
        limit = rangeSize;
        return ptr;
    };

    if (const uint8_t *ptr = mapRange(PS2_VU0_CODE_BASE, PS2_VU0_CODE_SIZE, m_vu0Code))
    {
        return ptr;
    }
    if (const uint8_t *ptr = mapRange(PS2_VU0_DATA_BASE, PS2_VU0_DATA_SIZE, m_vu0Data))
    {
        return ptr;
    }
    const uint8_t *vu1 = mapRange(PS2_VU1_CODE_BASE, PS2_VU1_CODE_SIZE, m_vu1Code);
    if (!vu1)
        vu1 = mapRange(PS2_VU1_DATA_BASE, PS2_VU1_DATA_SIZE, m_vu1Data);
    if (vu1)
        vu1thread::sync(vu1thread::SyncVu1Mem); // the worker unpacks into and runs VU1 memory
    return vu1;
}

uint32_t PS2Memory::translateAddress(uint32_t virtualAddress)
{
    if (isScratchpad(virtualAddress))
    {
        return ps2ScratchpadOffset(virtualAddress);
    }

    // EE uncached aliases of main RAM (per PS2 memory map):
    //   0x20000000-0x3FFFFFFF -> 32MB mirror of RDRAM
    // This includes the accelerated window rooted at 0x30100000.
    if (Ps2IsUncachedRamMirrorAddress(virtualAddress))
    {
        return virtualAddress & PS2_RAM_MASK;
    }

    // KSEG0/KSEG1 direct-mapped window.
    if (Ps2IsKseg01Address(virtualAddress))
    {
        return Ps2DirectMappedPhysicalAddress(virtualAddress);
    }

    // In this runtime, low segments are treated as physical-style addresses already.
    if (virtualAddress < 0x80000000)
    {
        return virtualAddress;
    }

    // KSEG2/KSEG3 are TLB mapped.
    if (Ps2IsKseg23Address(virtualAddress))
    {
        for (const auto &entry : m_tlbEntries)
        {
            if (entry.valid)
            {
                // PageMask uses bits [24:13]. Build an address-level mask (plus 4KB base page bits).
                const uint32_t mask = entry.mask & 0x01FFE000u;
                const uint32_t compareMask = ~(mask | 0xFFFu);
                if ((virtualAddress & compareMask) == (entry.vpn & compareMask))
                {
                    // TLB hit
                    const uint32_t pageOffsetMask = mask | 0xFFFu;
                    const uint32_t physBase = entry.pfn << 12;
                    return physBase | (virtualAddress & pageOffsetMask);
                }
            }
        }
        throw std::runtime_error("TLB miss for address: 0x" + std::to_string(virtualAddress));
    }

    return virtualAddress;
}

bool PS2Memory::tlbRead(uint32_t index, uint32_t &vpn, uint32_t &pfn, uint32_t &mask, bool &valid) const
{
    if (index >= m_tlbEntries.size())
    {
        return false;
    }

    const TLBEntry &entry = m_tlbEntries[index];
    vpn = entry.vpn;
    pfn = entry.pfn;
    mask = entry.mask;
    valid = entry.valid;
    return true;
}

bool PS2Memory::tlbWrite(uint32_t index, uint32_t vpn, uint32_t pfn, uint32_t mask, bool valid)
{
    if (index >= m_tlbEntries.size())
    {
        return false;
    }

    TLBEntry &entry = m_tlbEntries[index];
    entry.vpn = vpn & 0xFFFFF000u;
    entry.pfn = pfn & 0x000FFFFFu;
    entry.mask = mask & 0x01FFE000u;
    entry.valid = valid;
    return true;
}

int32_t PS2Memory::tlbProbe(uint32_t vpn) const
{
    const uint32_t normalizedVpn = vpn & 0xFFFFF000u;
    for (uint32_t i = 0; i < static_cast<uint32_t>(m_tlbEntries.size()); ++i)
    {
        const TLBEntry &entry = m_tlbEntries[i];
        if (!entry.valid)
        {
            continue;
        }

        const uint32_t mask = entry.mask & 0x01FFE000u;
        const uint32_t compareMask = ~(mask | 0xFFFu);
        if ((normalizedVpn & compareMask) == (entry.vpn & compareMask))
        {
            return static_cast<int32_t>(i);
        }
    }

    return -1;
}

namespace
{
// CSR SIGNAL/FINISH as the EE would see them inline: set at the post that writes them (predicted
// from the bytes), cleared by the EE's own write; real CSR whenever the worker is idle
uint32_t g_csrShadow = 0;
uint64_t eeCsr(GSRegisters &gs)
{
    const uint64_t v = gs.csr.load();
    if (vu1thread::onWorker())
        return v;
    if (vu1thread::idle())
    {
        g_csrShadow = static_cast<uint32_t>(v & 3u);
        return v;
    }
    return (v & ~3ull) | g_csrShadow;
}

// EE write to a GS privileged register with the VU1 thread busy; true: done here. The worker
// reads IMR and SIGLBLID (wait for those) and sets CSR SIGNAL/FINISH: a CSR write merges its
// other bits now and posts its write-one-to-clear, so it runs after the kicks before it.
bool postGsPrivWrite(GSRegisters &gs, uint32_t address, uint64_t value, uint8_t width)
{
    const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
    if (regOff == 0x1010u || regOff == 0x1040u || regOff == 0x1080u)
    {
        vu1thread::sync(vu1thread::SyncGsPrivWrite);
        return false;
    }
    if (regOff != 0x1000u || vu1thread::idle() || vu1thread::onWorker())
    {
        vu1thread::count(regOff == 0x1000u ? vu1thread::SyncGsPrivWrite : vu1thread::GsDisplayWrite);
        return false;
    }
    const bool low = width == 8u || (address & 7u) == 0u;
    const uint64_t clear = low ? (value & 3u) : 0u;
    if (width == 8u)
        writeCsrFull(gs.csr, value & ~3ull);
    else
        writeCsrHalf(gs.csr, address & 7u, static_cast<uint32_t>(low ? (value & ~3ull) : value));
    g_csrShadow &= ~static_cast<uint32_t>(clear);
    if (clear)
    {
        vu1thread::count(vu1thread::PostCsr);
        vu1thread::Item it = vu1thread::takeItem();
        it.privAddr = address;
        it.privWidth = 1u;
        it.privValue = clear;
        vu1thread::post(std::move(it));
    }
    return true;
}
} // namespace

uint8_t PS2Memory::read8(uint32_t address)
{
    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        return m_scratchpad[physAddr];
    }
    if (physAddr < PS2_RAM_SIZE)
    {
        return m_rdram[physAddr];
    }
    uint32_t vuOffset = 0;
    uint32_t vuLimit = 0;
    if (const uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint8_t), vuOffset, vuLimit))
    {
        (void)vuLimit;
        return vuMem[vuOffset];
    }
    else if (isIoRegister(physAddr))
    {
        uint32_t regAddr = physAddr & ~0x3;
        uint32_t value = readIORegister(regAddr);
        uint32_t shift = (physAddr & 3) * 8;
        return static_cast<uint8_t>((value >> shift) & 0xFF);
    }

    return 0;
}

uint16_t PS2Memory::read16(uint32_t address)
{
    if (address & 1)
    {
        throw std::runtime_error("Unaligned 16-bit read at address: 0x" + std::to_string(address));
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        return loadScalar<uint16_t>(m_scratchpad, physAddr, PS2_SCRATCHPAD_SIZE, "read16 scratchpad", address);
    }
    if (physAddr < PS2_RAM_SIZE)
    {
        return loadScalar<uint16_t>(m_rdram, physAddr, PS2_RAM_SIZE, "read16 rdram", address);
    }
    uint32_t vuOffset = 0;
    uint32_t vuLimit = 0;
    if (const uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint16_t), vuOffset, vuLimit))
    {
        return loadScalar<uint16_t>(vuMem, vuOffset, vuLimit, "read16 vu", address);
    }
    else if (isIoRegister(physAddr))
    {
        uint32_t regAddr = physAddr & ~0x3;
        uint32_t value = readIORegister(regAddr);
        uint32_t shift = (physAddr & 2) * 8;
        return static_cast<uint16_t>((value >> shift) & 0xFFFF);
    }

    return 0;
}

uint32_t PS2Memory::read32(uint32_t address)
{
    if (address & 3)
    {
        throw std::runtime_error("Unaligned 32-bit read at address: 0x" + std::to_string(address));
    }

    if (isGsPrivReg(address))
    {
        uint32_t off = address & 7;
        const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        if (regOff == kGsCsrRegOffset)
        {
            vu1thread::count(vu1thread::SyncGsPrivRead);
            uint64_t val = eeCsr(gs_regs);
            return (uint32_t)(val >> (off * 8));
        }
        vu1thread::sync(vu1thread::SyncGsPrivRead);
        uint64_t *reg = gsRegPtr(gs_regs, address);
        if (!reg)
            return 0;
        uint64_t val = *reg;
        return (uint32_t)(val >> (off * 8));
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        return loadScalar<uint32_t>(m_scratchpad, physAddr, PS2_SCRATCHPAD_SIZE, "read32 scratchpad", address);
    }
    if (physAddr < PS2_RAM_SIZE)
    {
        return loadScalar<uint32_t>(m_rdram, physAddr, PS2_RAM_SIZE, "read32 rdram", address);
    }
    uint32_t vuOffset = 0;
    uint32_t vuLimit = 0;
    if (const uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint32_t), vuOffset, vuLimit))
    {
        return loadScalar<uint32_t>(vuMem, vuOffset, vuLimit, "read32 vu", address);
    }
    else if (isIoRegister(physAddr))
    {
        return readIORegister(physAddr);
    }

    return 0;
}

uint64_t PS2Memory::read64(uint32_t address)
{
    if (address & 7)
    {
        throw std::runtime_error("Unaligned 64-bit read at address: 0x" + std::to_string(address));
    }

    if (isGsPrivReg(address))
    {
        const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        if (regOff == kGsCsrRegOffset)
        {
            vu1thread::count(vu1thread::SyncGsPrivRead);
            return eeCsr(gs_regs);
        }
        vu1thread::sync(vu1thread::SyncGsPrivRead);
        uint64_t *reg = gsRegPtr(gs_regs, address);
        return reg ? *reg : 0;
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        return loadScalar<uint64_t>(m_scratchpad, physAddr, PS2_SCRATCHPAD_SIZE, "read64 scratchpad", address);
    }
    if (physAddr < PS2_RAM_SIZE)
    {
        return loadScalar<uint64_t>(m_rdram, physAddr, PS2_RAM_SIZE, "read64 rdram", address);
    }
    uint32_t vuOffset = 0;
    uint32_t vuLimit = 0;
    if (const uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint64_t), vuOffset, vuLimit))
    {
        return loadScalar<uint64_t>(vuMem, vuOffset, vuLimit, "read64 vu", address);
    }

    // libmpeg polls IPU_CMD/IPU_TOP with ld: DATA in the low word, BUSY in bit 63.
    if (address >= Ps2Ipu::kRegCmd && address < Ps2Ipu::kRegTop + 0x10u)
    {
        serviceIpuDma();
        return static_cast<uint64_t>(m_ipu.readRegister(address)) |
               (static_cast<uint64_t>(m_ipu.readRegister(address + 4u)) << 32);
    }

    // 64-bit IO read: compose from the two adjacent 32-bit IO register slots
    // to avoid any side-effects from read32 handlers.
    if (isIoRegister(address))
    {
        uint32_t lo = m_ioRegisters.count(address) ? m_ioRegisters[address] : 0u;
        uint32_t hi = m_ioRegisters.count(address + 4) ? m_ioRegisters[address + 4] : 0u;
        return static_cast<uint64_t>(lo) | (static_cast<uint64_t>(hi) << 32);
    }
    return (uint64_t)read32(address) | ((uint64_t)read32(address + 4) << 32);
}

__m128i PS2Memory::read128(uint32_t address)
{
    // EE LQ ignores the low 4 bits of the effective address (16-byte alignment
    // is forced, not faulted). Sony's libc memcpy exploits this: it loads an
    // unaligned source with LQ at src+0x00/0x10/0x20/0x30 and repairs the
    // lanes with QFSRV. Throwing here corrupted every such copy by the
    // misalignment (MOH:Vanguard stream-manager reload copied its BRGR blob
    // 8 bytes late, underflowing the reload size to -1784).
    address &= ~0xFu;

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (!scratch && physAddr == 0x10007000u) // IPU_out_FIFO
    {
        alignas(16) uint8_t fifoData[16];
        m_ipu.readOutputFifo(fifoData);
        serviceIpuDma();
        return _mm_loadu_si128(reinterpret_cast<const __m128i *>(fifoData));
    }

    if (scratch)
    {
        inRange(physAddr, sizeof(__m128i), PS2_SCRATCHPAD_SIZE, "read128 scratchpad", address);
        return _mm_loadu_si128(reinterpret_cast<__m128i *>(&m_scratchpad[physAddr]));
    }
    if (physAddr < PS2_RAM_SIZE)
    {
        inRange(physAddr, sizeof(__m128i), PS2_RAM_SIZE, "read128 rdram", address);
        return _mm_loadu_si128(reinterpret_cast<__m128i *>(&m_rdram[physAddr]));
    }
    uint32_t vuOffset = 0;
    uint32_t vuLimit = 0;
    if (const uint8_t *vuMem = mapVuMemory(physAddr, sizeof(__m128i), vuOffset, vuLimit))
    {
        inRange(vuOffset, sizeof(__m128i), vuLimit, "read128 vu", address);
        return _mm_loadu_si128(reinterpret_cast<const __m128i *>(vuMem + vuOffset));
    }

    // 128-bit reads are primarily for quad-word loads in the EE, which are only valid for RAM areas
    // Return zeroes for unsupported areas
    return _mm_setzero_si128();
}

void PS2Memory::write8(uint32_t address, uint8_t value)
{
    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        m_scratchpad[physAddr] = value;
    }
    else if (physAddr < PS2_RAM_SIZE)
    {
        m_rdram[physAddr] = value;
    }
    else
    {
        uint32_t vuOffset = 0;
        uint32_t vuLimit = 0;
        if (uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint8_t), vuOffset, vuLimit))
        {
            (void)vuLimit;
            vuMem[vuOffset] = value;
            if (vuMem == m_vu0Code)
                markVU0CodeModified();
            else if (vuMem == m_vu1Code)
                markVU1CodeModified();
            return;
        }
    }
    if (isIoRegister(physAddr))
    {
        // IO registers - handle byte writes by modifying the appropriate byte in the word
        uint32_t regAddr = physAddr & ~0x3;
        uint32_t shift = (physAddr & 3) * 8;
        uint32_t mask = ~(0xFF << shift);
        uint32_t newValue = (m_ioRegisters[regAddr] & mask) | ((uint32_t)value << shift);
        writeIORegister(regAddr, newValue);
    }
}

void PS2Memory::write16(uint32_t address, uint16_t value)
{
    if (address & 1)
    {
        throw std::runtime_error("Unaligned 16-bit write at address: 0x" + std::to_string(address));
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        storeScalar<uint16_t>(m_scratchpad, physAddr, PS2_SCRATCHPAD_SIZE, value, "write16 scratchpad", address);
    }
    else if (physAddr < PS2_RAM_SIZE)
    {
        storeScalar<uint16_t>(m_rdram, physAddr, PS2_RAM_SIZE, value, "write16 rdram", address);
    }
    else
    {
        uint32_t vuOffset = 0;
        uint32_t vuLimit = 0;
        if (uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint16_t), vuOffset, vuLimit))
        {
            storeScalar<uint16_t>(vuMem, vuOffset, vuLimit, value, "write16 vu", address);
            if (vuMem == m_vu0Code)
                markVU0CodeModified();
            else if (vuMem == m_vu1Code)
                markVU1CodeModified();
            return;
        }
    }
    if (isIoRegister(physAddr))
    {
        uint32_t regAddr = physAddr & ~0x3;
        uint32_t shift = (physAddr & 2) * 8;
        uint32_t mask = ~(0xFFFF << shift);
        uint32_t newValue = (m_ioRegisters[regAddr] & mask) | ((uint32_t)value << shift);
        writeIORegister(regAddr, newValue);
    }
}

void PS2Memory::write32(uint32_t address, uint32_t value)
{
    if (address & 3)
    {
        throw std::runtime_error("Unaligned 32-bit write at address: 0x" + std::to_string(address));
    }

    if (isGsPrivReg(address))
    {
        if (postGsPrivWrite(gs_regs, address, value, 4))
            return;
        uint32_t off = address & 7;
        const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        if (regOff == kGsCsrRegOffset)
        {
            // CSR: bits 0..1 of the low dword are write-one-to-clear status bits.
            // Done as a single atomic RMW -- see writeCsrHalf's comment.
            writeCsrHalf(gs_regs.csr, off, value);
        }
        else if (uint64_t *reg = gsRegPtr(gs_regs, address))
        {
            r5jLogGsPrivWrite(address, ((uint64_t)value << (off * 8))); // [tmp] r5j
            uint64_t mask = 0xFFFFFFFFULL << (off * 8);
            uint64_t newVal = (*reg & ~mask) | ((uint64_t)value << (off * 8));
            *reg = newVal;
        }
        return;
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        storeScalar<uint32_t>(m_scratchpad, physAddr, PS2_SCRATCHPAD_SIZE, value, "write32 scratchpad", address);
    }
    else if (physAddr < PS2_RAM_SIZE)
    {
        // Check if this might be code modification
        markModified(address, 4);

        storeScalar<uint32_t>(m_rdram, physAddr, PS2_RAM_SIZE, value, "write32 rdram", address);
    }
    else
    {
        uint32_t vuOffset = 0;
        uint32_t vuLimit = 0;
        if (uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint32_t), vuOffset, vuLimit))
        {
            storeScalar<uint32_t>(vuMem, vuOffset, vuLimit, value, "write32 vu", address);
            if (vuMem == m_vu0Code)
                markVU0CodeModified();
            else if (vuMem == m_vu1Code)
                markVU1CodeModified();
            return;
        }
    }
    if (isIoRegister(physAddr))
    {
        writeIORegister(physAddr, value);
    }
}

void PS2Memory::write64(uint32_t address, uint64_t value)
{
    if (address & 7)
    {
        throw std::runtime_error("Unaligned 64-bit write at address: 0x" + std::to_string(address));
    }

    if (isGsPrivReg(address))
    {
        if (postGsPrivWrite(gs_regs, address, value, 8))
            return;
        const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        if (regOff == kGsCsrRegOffset)
        {
            // CSR: bits 0..1 are write-one-to-clear status bits. Done as a single
            // atomic RMW -- see writeCsrFull's comment.
            writeCsrFull(gs_regs.csr, value);
        }
        else if (uint64_t *reg = gsRegPtr(gs_regs, address))
        {
            r5jLogGsPrivWrite(address, value); // [tmp] r5j
            *reg = value;
        }
        return;
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        storeScalar<uint64_t>(m_scratchpad, physAddr, PS2_SCRATCHPAD_SIZE, value, "write64 scratchpad", address);
    }
    else if (physAddr < PS2_RAM_SIZE)
    {
        markModified(address, 8);
        storeScalar<uint64_t>(m_rdram, physAddr, PS2_RAM_SIZE, value, "write64 rdram", address);
    }
    else
    {
        uint32_t vuOffset = 0;
        uint32_t vuLimit = 0;
        if (uint8_t *vuMem = mapVuMemory(physAddr, sizeof(uint64_t), vuOffset, vuLimit))
        {
            storeScalar<uint64_t>(vuMem, vuOffset, vuLimit, value, "write64 vu", address);
            if (vuMem == m_vu0Code)
                markVU0CodeModified();
            else if (vuMem == m_vu1Code)
                markVU1CodeModified();
            return;
        }
    }
    if (isIoRegister(physAddr))
    {
        write32(address, (uint32_t)value);
        write32(address + 4, (uint32_t)(value >> 32));
    }
}

void PS2Memory::write128(uint32_t address, __m128i value)
{
    // EE SQ ignores the low 4 bits of the effective address — same semantics
    // as read128 above (16-byte alignment is forced, not faulted).
    address &= ~0xFu;

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (!scratch && physAddr == 0x10004000u) // VIF0_FIFO
    {
        alignas(16) uint8_t fifoData[16];
        _mm_storeu_si128(reinterpret_cast<__m128i *>(fifoData), value);
        processVIF0Data(fifoData, sizeof(fifoData));
        return;
    }
    if (!scratch && physAddr == 0x10005000u) // VIF1_FIFO
    {
        vu1thread::sync(vu1thread::SyncVif1Fifo);
        alignas(16) uint8_t fifoData[16];
        _mm_storeu_si128(reinterpret_cast<__m128i *>(fifoData), value);
        processVIF1Data(fifoData, sizeof(fifoData));
        return;
    }
    if (!scratch && physAddr == 0x10007010u) // IPU_in_FIFO
    {
        alignas(16) uint8_t fifoData[16];
        _mm_storeu_si128(reinterpret_cast<__m128i *>(fifoData), value);
        m_ipu.writeInputFifo(fifoData);
        return;
    }

    if (scratch)
    {
        inRange(physAddr, sizeof(__m128i), PS2_SCRATCHPAD_SIZE, "write128 scratchpad", address);
        _mm_storeu_si128(reinterpret_cast<__m128i *>(&m_scratchpad[physAddr]), value);
    }
    else if (physAddr < PS2_RAM_SIZE)
    {
        markModified(address, 16);
        inRange(physAddr, sizeof(__m128i), PS2_RAM_SIZE, "write128 rdram", address);
        _mm_storeu_si128(reinterpret_cast<__m128i *>(&m_rdram[physAddr]), value);
    }
    else
    {
        uint32_t vuOffset = 0;
        uint32_t vuLimit = 0;
        if (uint8_t *vuMem = mapVuMemory(physAddr, sizeof(__m128i), vuOffset, vuLimit))
        {
            inRange(vuOffset, sizeof(__m128i), vuLimit, "write128 vu", address);
            _mm_storeu_si128(reinterpret_cast<__m128i *>(vuMem + vuOffset), value);
            if (vuMem == m_vu0Code)
                markVU0CodeModified();
            else if (vuMem == m_vu1Code)
                markVU1CodeModified();
            return;
        }
    }
    if (isIoRegister(physAddr))
    {
        // Non-RAM 128-bit stores are modeled as two 64-bit stores.
        uint64_t lo = _mm_extract_epi64(value, 0);
        uint64_t hi = _mm_extract_epi64(value, 1);

        write64(address, lo);
        write64(address + 8, hi);
    }
}

bool PS2Memory::writeIORegister(uint32_t address, uint32_t value)
{
    size_t timerIndex = 0u;
    uint32_t timerOffset = 0u;
    if (decodeEeTimerRegister(address, timerIndex, timerOffset))
    {
        flushEeTimers(this, m_eeTimers);
        g_timerRoom = 0u; // the write may move the next event
        g_timerShadowSync = true;
        EeTimer &timer = m_eeTimers[timerIndex];
        switch (timerOffset)
        {
        case kEeTimerCountOffset:
            timer.count = value & 0xFFFFu;
            timer.clockRemainder = 0u;
            g_wallTimers[timerIndex] = {true, std::chrono::steady_clock::now(), timer.count, true};
            break;
        case kEeTimerModeOffset:
        {
            if (g_wallTimers[timerIndex].on && wallTimerApplies(timer.mode))
                timer.count = wallTimerCount(timerIndex, timer.mode, timer.count);
            g_wallTimers[timerIndex] = {true, std::chrono::steady_clock::now(), timer.count & 0xFFFFu,
                                        g_wallTimers[timerIndex].written};
            const uint32_t previousMode = timer.mode;
            const uint32_t status = (previousMode & kEeTimerModeStatusMask) & ~(value & kEeTimerModeStatusMask);
            timer.mode = (value & kEeTimerModeConfigMask) | status;
            if (((previousMode ^ timer.mode) & (kEeTimerModeClksMask | kEeTimerModeCue)) != 0u)
            {
                timer.clockRemainder = 0u;
            }
            break;
        }
        case kEeTimerCompareOffset:
            timer.compare = value & 0xFFFFu;
            break;
        case kEeTimerHoldOffset:
            timer.hold = value & 0xFFFFu;
            break;
        default:
            return false;
        }
        return true;
    }

    if (isGsPrivReg(address))
    {
        // NB: unreachable from write8/16/32/64 today since those all funnel IO
        // register writes through addresses in PS2_IO_BASE's range, which is
        // disjoint from PS2_GS_PRIV_REG_BASE; kept correct for direct callers.
        vu1thread::sync(vu1thread::SyncGsPrivWrite);
        m_ioRegisters[address] = value;
        const uint32_t off = address & 7u;
        const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        if (regOff == kGsCsrRegOffset)
        {
            writeCsrHalf(gs_regs.csr, off, value);
        }
        else if (uint64_t *reg = gsRegPtr(gs_regs, address))
        {
            r5jLogGsPrivWrite(address, ((uint64_t)value << (off * 8u))); // [tmp] r5j
            const uint64_t mask = 0xFFFFFFFFull << (off * 8u);
            *reg = (*reg & ~mask) | (static_cast<uint64_t>(value) << (off * 8u));
        }
        m_gsWriteCount.fetch_add(1, std::memory_order_relaxed);
        return true;
    }

    if (address >= Ps2Ipu::kRegCmd && address < Ps2Ipu::kRegTop + 0x10u)
    {
        m_ipu.writeRegister(address, value);
        return true;
    }

    if (address == 0x1000E010u)
    {
        const uint32_t current = m_ioRegisters.count(address) ? m_ioRegisters[address] : 0u;
        uint32_t status = current & 0x3FFu;
        uint32_t mask = (current >> 16) & 0x3FFu;

        // D_STAT low bits are W1C status, high bits [16..25] toggle masks on write-one.
        status &= ~(value & 0x3FFu);
        mask ^= ((value >> 16) & 0x3FFu);

        uint32_t next = (current & ~((0x3FFu) | (0x3FFu << 16) | (1u << 31)));
        next |= status | (mask << 16);
        if ((status & mask) != 0u)
            next |= (1u << 31);
        m_ioRegisters[address] = next;
        return true;
    }

    m_ioRegisters[address] = value;

    if (address >= 0x10003C00u && address < 0x10003E00u)
    {
        vu1thread::sync(vu1thread::SyncVif1Reg); // the worker owns vif1_regs and the PATH3 mask
        m_vifWriteCount.fetch_add(1, std::memory_order_relaxed);

        switch (address)
        {
        case 0x10003C10u:     // VIF1_FBRST
            if (value & 0x1u) // RST
            {
                const bool wasPath3Masked = m_path3Masked;
                std::memset(&vif1_regs, 0, sizeof(vif1_regs));
                m_vif1PendingPath2ImageQwc = 0u;
                m_vif1PendingPath2DirectHl = false;
                m_path3Masked = false;
                if (wasPath3Masked)
                    flushMaskedPath3Packets();
            }
            if (value & 0x8u) // STC
            {
                vif1_regs.stat &= ~((1u << 8) | (1u << 9) | (1u << 10) | (1u << 11) | (1u << 12) | (1u << 13));
            }
            break;
        case 0x10003C30u:
            vif1_regs.mark = value & 0xFFFFu;
            vif1_regs.stat &= ~(1u << 6); // clear MRK flag on CPU write
            break;
        case 0x10003C40u:
            vif1_regs.cycle = value & 0xFFFFu;
            break;
        case 0x10003C50u:
            vif1_regs.mode = value & 0x3u;
            break;
        case 0x10003C60u:
            vif1_regs.num = value & 0xFFu;
            break;
        case 0x10003C70u:
            vif1_regs.mask = value;
            break;
        case 0x10003C80u:
            vif1_regs.code = value;
            break;
        case 0x10003C90u:
            vif1_regs.itops = value & 0x3FFu;
            break;
        case 0x10003CA0u:
            vif1_regs.base = value & 0x3FFu;
            break;
        case 0x10003CB0u:
            vif1_regs.ofst = value & 0x3FFu;
            break;
        case 0x10003CC0u:
            vif1_regs.tops = value & 0x3FFu;
            break;
        case 0x10003CD0u:
            vif1_regs.itop = value & 0x3FFu;
            break;
        case 0x10003CE0u:
            vif1_regs.top = value & 0x3FFu;
            break;
        default:
            break;
        }

        return true;
    }

    if (address >= 0x10003800u && address < 0x10003A00u)
    {
        m_vifWriteCount.fetch_add(1, std::memory_order_relaxed);
        return true;
    }

    if (address >= 0x10008000 && address < 0x1000F000)
    {
        if ((address & 0xFF) == 0x00 && (value & 0x100))
        {
            const auto dctrlIt = m_ioRegisters.find(0x1000E000u);
            const bool dmacEnabled = (dctrlIt == m_ioRegisters.end()) || ((dctrlIt->second & 0x1u) != 0u);
            if (!dmacEnabled)
            {
                return true;
            }

            const uint32_t channelBase = address & 0xFFFFFF00;
            const uint32_t madr = ps2DmacAddressToEe(m_ioRegisters[channelBase + 0x10]);
            const uint32_t qwc = m_ioRegisters[channelBase + 0x20];
            m_dmaStartCount.fetch_add(1, std::memory_order_relaxed);

            // [tmp] r3z6: EE-source census for VIF1 uploads (char window). Logs srcAddr+qw for
            // every mode-0 and chain-path transfer toward VIF1 and one-shot dumps each distinct
            // source buffer, to answer whether sane float bone matrices ever leave EE memory.
            static uint32_t s_r3z6Dumped[512];
            static int s_r3z6NDumped = 0;
            auto r3z6LogSrc = [&](uint32_t srcAddr, uint32_t qw) {
                if (channelBase != 0x10009000u) return;
                if (g_vifLogFrame < 5000 || g_vifLogFrame >= 5800) return;
                const uint32_t src = translateAddress(srcAddr);
                const bool scr = isScratchpad(srcAddr);
                const uint8_t *dbase = scr ? m_scratchpad : m_rdram;
                const uint32_t dmax = scr ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
                std::cerr << "[tmp] r3z6 M f=" << std::dec << g_vifLogFrame
                          << " srcAddr=0x" << std::hex << srcAddr << " qw=" << std::dec << qw;
                for (int i = 0; i < 8 && src + (uint32_t)(i * 4) < dmax; ++i) {
                    uint32_t w = 0;
                    std::memcpy(&w, dbase + src + i * 4, 4);
                    std::cerr << " w" << std::dec << i << "=0x" << std::hex << w;
                }
                std::cerr << '\n';
                bool seen = false;
                for (int i = 0; i < s_r3z6NDumped; ++i)
                    if (s_r3z6Dumped[i] == srcAddr) { seen = true; break; }
                if (!seen && s_r3z6NDumped < 512) {
                    s_r3z6Dumped[s_r3z6NDumped++] = srcAddr;
                    std::cerr << "[tmp] r3z6 DUMP src=0x" << std::hex << srcAddr << ':';
                    for (int i = 0; i < 64 && src + (uint32_t)(i * 4) < dmax; ++i) {
                        uint32_t w = 0;
                        std::memcpy(&w, dbase + src + i * 4, 4);
                        std::cerr << ' ' << std::hex << w;
                    }
                    std::cerr << '\n';
                }
            };

            if (tryProcessScratchpadDma(channelBase, value) || tryStartIpuDma(channelBase, value))
            {
                return true;
            }

            // [tmp] r4b item 2/3: log DMA starts on channels this runtime does not process, so a
            // missing display-copy (or any) channel cannot hide behind the silent swallow below.
            if (channelBase != 0x1000A000u && channelBase != 0x10009000u && channelBase != 0x10008000u)
            {
                static int s_r4bUnhandled = 0;
                if (++s_r4bUnhandled <= 4000)
                    std::cerr << "[tmp] r4b DMA f=" << g_vifLogFrame
                              << " base=0x" << std::hex << channelBase
                              << " chcr=0x" << value
                              << " madr=0x" << m_ioRegisters[channelBase + 0x10]
                              << " qwc=0x" << m_ioRegisters[channelBase + 0x20]
                              << std::dec << std::endl;
            }

            if ((channelBase == 0x1000A000u || channelBase == 0x10009000u || channelBase == 0x10008000u) && (m_gsVRAM || channelBase == 0x10008000u))
            {
                auto enqueueTransfer = [&](uint32_t srcAddr, uint32_t qwCount)
                {
                    if (qwCount == 0)
                        return;
                    const bool scratch = isScratchpad(srcAddr);
                    PendingTransfer pt;
                    pt.fromScratchpad = scratch;
                    pt.srcAddr = srcAddr;
                    pt.qwc = qwCount;
                    if (channelBase == 0x1000A000u)
                        m_pendingGifTransfers.push_back(pt);
                    else if (channelBase == 0x10009000u)
                        m_pendingVif1Transfers.push_back(pt);
                    else if (channelBase == 0x10008000u)
                        m_pendingVif0Transfers.push_back(pt);
                };

                uint32_t chcr = value;
                uint32_t mode = (chcr >> 2) & 0x3;

                if (mode == 0 && qwc > 0)
                {
                    r3z6LogSrc(madr, qwc); // [tmp] r3z6
                    enqueueTransfer(madr, qwc);
                }
                else if (mode == 1)
                {
                    uint32_t tagAddr = ps2DmacAddressToEe(m_ioRegisters[channelBase + 0x30]);
                    uint32_t asr0 = ps2DmacAddressToEe(m_ioRegisters[channelBase + 0x40]);
                    uint32_t asr1 = ps2DmacAddressToEe(m_ioRegisters[channelBase + 0x50]);
                    uint32_t asp = (chcr >> 4) & 0x3u;
                    const bool tieEnabled = (chcr & (1u << 7)) != 0u;
                    // Only bounds runaway (circular) chains: a frame's display
                    // list can hold several thousand tags.
                    const int kMaxChainTags = 1 << 20;
                    std::vector<uint8_t> chainBuf = takeChainBuf();
                    // [tmp] r3z5c: one seq per VIF1 drain, assigned up front so the TAG/CHN/PROC
                    // lines of one transfer share it (gaps are fine: drains that queue nothing
                    // simply have no CHN/TAG lines).
                    uint64_t r3z5Seq = (channelBase == 0x10009000u) ? ++s_r3z5Vif1ChainSeq : 0;

                    auto appendData = [&](uint32_t srcAddr, uint32_t qwCount)
                    {
                        const uint64_t bytes64 = static_cast<uint64_t>(qwCount) * 16ull;
                        uint32_t bytes = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
                        r3z6LogSrc(srcAddr, qwCount); // [tmp] r3z6
                        const bool scratch = isScratchpad(srcAddr);
                        uint32_t src = 0;
                        src = translateAddress(srcAddr);
                        { // [tmp] r3z5: VIF1 chain payload source trace (char window).
                          // The chain path loses the EE source address (pt.srcAddr=0), so the
                          // V1UNP log shows the 0xdead sentinel. Log the real EE tag/data here.
                          if (channelBase == 0x10009000u && g_vifLogFrame >= 5000 && g_vifLogFrame < 5800)
                          {
                              uint32_t w0 = 0u;
                              const bool scr = isScratchpad(srcAddr);
                              const uint8_t *dbase = scr ? m_scratchpad : m_rdram;
                              const uint32_t dmax = scr ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
                              if (src < dmax)
                                  std::memcpy(&w0, dbase + src, 4);
                              std::cerr << "[tmp] r3z5 CHN t=" << r3z5Seq
                                        << " f=" << std::hex << g_vifLogFrame
                                        << " srcAddr=0x" << srcAddr
                                        << " off=" << std::dec << (uint32_t)chainBuf.size()
                                        << " qw=" << qwCount
                                        << " w0=0x" << std::hex << w0 << '\n';
                          }
                        }
                        const uint8_t *base2;
                        uint32_t maxSz2;
                        if (scratch)
                        {
                            base2 = m_scratchpad;
                            maxSz2 = PS2_SCRATCHPAD_SIZE;
                        }
                        else
                        {
                            base2 = m_rdram;
                            maxSz2 = PS2_RAM_SIZE;
                        }

                        while (bytes > 0)
                        {
                            if (src >= maxSz2)
                                src = 0;
                            uint32_t chunk = bytes;
                            if (src + chunk > maxSz2)
                                chunk = maxSz2 - src;
                            if (chunk == 0)
                                break;
                            chainBuf.insert(chainBuf.end(), base2 + src, base2 + src + chunk);
                            bytes -= chunk;
                            src += chunk;
                        }
                    };

                    auto appendVifTagData = [&](uint32_t localTagAddr)
                    {
                        uint32_t tagPhys = 0u;
                        const bool tagScratch = isScratchpad(localTagAddr);
                        tagPhys = translateAddress(localTagAddr);

                        const uint8_t *localBase = tagScratch ? m_scratchpad : m_rdram;
                        const uint32_t localMax = tagScratch ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
                        if (tagPhys + 16u > localMax)
                            return;

                        // CHCR.TTE sends the DMAtag's upper 64 bits to the channel before
                        // the tag payload. VIF chains use those bytes for two VIFcodes.
                        chainBuf.insert(chainBuf.end(), localBase + tagPhys + 8u, localBase + tagPhys + 16u);
                    };

                    const bool isVifChannel =
                        channelBase == 0x10009000u || channelBase == 0x10008000u;
                    const bool transferTagData = isVifChannel && (chcr & 0x40u) != 0u;

                    int tagsProcessed = 0;
                    uint32_t lastTagUpper = (chcr >> 16) & 0xFFFFu;
                    bool stalled = false;
                    if (m_stalledDrainChannel == channelBase)
                        m_stalledDrainChannel = 0u;

                    while (tagsProcessed < kMaxChainTags)
                    {
                        const uint32_t currentTagAddr = tagAddr;
                        const bool tagInSPR = isScratchpad(tagAddr);
                        uint32_t physTag = 0;
                        try
                        {
                            physTag = translateAddress(tagAddr);
                        }
                        catch (...)
                        {
                            break;
                        }
                        const uint8_t *tagBase;
                        uint32_t tagMax;
                        if (tagInSPR)
                        {
                            tagBase = m_scratchpad;
                            tagMax = PS2_SCRATCHPAD_SIZE;
                        }
                        else
                        {
                            tagBase = m_rdram;
                            tagMax = PS2_RAM_SIZE;
                        }
                        if (physTag + 16 > tagMax)
                            break;

                        const uint8_t *tp = tagBase + physTag;
                        uint64_t tag = loadScalar<uint64_t>(tp, 0, 16, "dma chain tag", tagAddr);
                        uint16_t tagQwc = static_cast<uint16_t>(tag & 0xFFFF);
                        uint32_t id = static_cast<uint32_t>((tag >> 28) & 0x7);
                        const bool irq = ((tag >> 31) & 0x1ull) != 0ull;
                        const uint32_t rawAddr = static_cast<uint32_t>(tag >> 32);
                        uint32_t addr = ps2DmacAddressToEe(rawAddr);
                        if (addr == rawAddr)
                            addr &= 0x7FFFFFFFu;
                        lastTagUpper = static_cast<uint32_t>((tag >> 16) & 0xFFFFu);
                        ++tagsProcessed;
                        { // [tmp] r3z5c: raw chain tag dump (VIF1, char window) so the tag
                          // semantics (CNT/REF/CALL/RET/END) can be checked against PCSX2.
                          if (channelBase == 0x10009000u && g_vifLogFrame >= 5000 && g_vifLogFrame < 5800)
                              std::cerr << "[tmp] r3z5c TAG t=" << r3z5Seq
                                        << " f=" << std::hex << g_vifLogFrame
                                        << " tagAddr=0x" << tagAddr
                                        << " raw=0x" << tag
                                        << std::dec << " id=" << ((tag >> 28) & 0x7)
                                        << " qwc=" << tagQwc
                                        << " addr=0x" << std::hex << addr << '\n';
                        }

                        uint32_t dataAddr = 0;
                        bool hasPayload = (tagQwc > 0);
                        bool endChain = false;

                        switch (id)
                        {
                        case 0:
                            dataAddr = addr;
                            tagAddr = tagAddr + 16;
                            endChain = true;
                            break;
                        case 1:
                            dataAddr = tagAddr + 16;
                            tagAddr = dataAddr + static_cast<uint32_t>(tagQwc) * 16u;
                            break;
                        case 2:
                            dataAddr = tagAddr + 16;
                            tagAddr = addr;
                            break;
                        case 3:
                        case 4:
                            dataAddr = addr;
                            tagAddr = tagAddr + 16;
                            break;
                        case 5:
                            dataAddr = tagAddr + 16;
                            {
                                const uint32_t retAddr = dataAddr + static_cast<uint32_t>(tagQwc) * 16u;
                                if (asp == 0u)
                                {
                                    asr0 = retAddr;
                                    asp = 1u;
                                }
                                else if (asp == 1u)
                                {
                                    asr1 = retAddr;
                                    asp = 2u;
                                }
                            }
                            tagAddr = addr;
                            break;
                        case 6:
                            dataAddr = tagAddr + 16;
                            if (asp == 2u)
                            {
                                tagAddr = asr1;
                                asp = 1u;
                            }
                            else if (asp == 1u)
                            {
                                tagAddr = asr0;
                                asp = 0u;
                            }
                            else
                            {
                                endChain = true;
                            }
                            break;
                        case 7:
                            dataAddr = tagAddr + 16;
                            endChain = true;
                            break;
                        default:
                            hasPayload = false;
                            endChain = true;
                            break;
                        }

                        if (id == 4u && hasPayload && dmaStallBlocks(channelBase, dataAddr, tagQwc))
                        {
                            // REFS reads past what the stall source has written: park on this tag until D_STADR moves.
                            tagAddr = currentTagAddr;
                            stalled = true;
                            break;
                        }

                        if (transferTagData)
                            appendVifTagData(currentTagAddr);

                        if (hasPayload)
                            appendData(dataAddr, tagQwc);
                        if (irq && tieEnabled)
                            endChain = true;
                        if (endChain)
                            break;
                    }

                    if (stalled)
                        m_stalledDrainChannel = channelBase;
                    m_ioRegisters[channelBase + 0x30] = dmaRegisterAddress(tagAddr);
                    m_ioRegisters[channelBase + 0x40] = dmaRegisterAddress(asr0);
                    m_ioRegisters[channelBase + 0x50] = dmaRegisterAddress(asr1);
                    chcr = (chcr & ~(0x3u << 4)) | ((asp & 0x3u) << 4);
                    chcr = (chcr & 0x0000FFFFu) | (lastTagUpper << 16);
                    m_ioRegisters[channelBase + 0x00] = chcr;

                    if (!chainBuf.empty())
                    {
                        PendingTransfer pt;
                        pt.fromScratchpad = false;
                        pt.srcAddr = 0;
                        pt.qwc = 0;
                        pt.r3z5Seq = r3z5Seq; // [tmp] r3z5b
                        pt.chainData = std::move(chainBuf);
                        if (channelBase == 0x1000A000)
                        {
                            m_pendingGifTransfers.push_back(std::move(pt));
                        }
                        else if (channelBase == 0x10009000u)
                        {
                            m_pendingVif1Transfers.push_back(std::move(pt));
                        }
                        else if (channelBase == 0x10008000u)
                        {
                            m_pendingVif0Transfers.push_back(std::move(pt));
                        }
                    }
                    // else if (channelBase == 0x10009000u)
                    // {

                    // }
                }
                else if (qwc > 0)
                {
                    enqueueTransfer(madr, qwc);
                }

                const bool autoProcessTransfers =
                    (channelBase == 0x1000A000u) ? (m_gifPacketCallback || m_gifArbiter != nullptr) : true;
                if (autoProcessTransfers)
                {
                    processPendingTransfersImpl(true);
                }
            }
        }
        return true;
    }

    if (address >= 0x10000000 && address < 0x10010000)
    {
        if (address >= 0x10000200 && address < 0x10000300)
        {
            return true;
        }
        if (address >= 0x10000000 && address < 0x10000100)
        {
            return true;
        }
    }

    return false;
}

bool PS2Memory::tryProcessScratchpadDma(uint32_t channelBase, uint32_t chcr)
{
    static constexpr uint32_t kSprFromChannel = 0x1000D000u;
    static constexpr uint32_t kSprToChannel = 0x1000D400u;
    if (channelBase != kSprFromChannel && channelBase != kSprToChannel)
        return false;

    const uint32_t mode = (chcr >> 2u) & 0x3u;
    // [tmp] r7a item 1a (round 5): does CoN issue from-SPR (0x1000D000) chained DMAs
    // at all? Today mode==1 on that channel falls through to "return false" below.
    if (mode == 1u && channelBase == kSprFromChannel)
    {
        static std::atomic<unsigned long long> g_tmpR7aFromSpr{0};
        unsigned long long c = g_tmpR7aFromSpr.fetch_add(1, std::memory_order_relaxed) + 1;
        if (c <= 20 || (c & 0xFFFFu) == 0)
            std::printf("[tmp] r7a fromSPR chain DMA #%llu qwc=%u sadr=%#x madr=%#x\n", c,
                        m_ioRegisters[channelBase + 0x20u] & 0xFFFFu,
                        m_ioRegisters[channelBase + 0x80u] & 0x3FF0u,
                        m_ioRegisters[channelBase + 0x10u] & 0x7FFFFFF0u);
        std::fflush(stdout);
    }
    if (mode == 1u && channelBase == kSprToChannel)
        return processToScratchpadChain(chcr);
    if (mode != 0u)
        return false;

    const uint32_t qwc = m_ioRegisters[channelBase + 0x20u] & 0xFFFFu;
    const uint32_t byteCount = qwc * 16u;
    const uint32_t originalMadr = m_ioRegisters[channelBase + 0x10u] & 0x7FFFFFF0u;
    const uint32_t originalSadr = m_ioRegisters[channelBase + 0x80u] & 0x3FF0u;

    uint32_t mainOffset = 0u;
    try
    {
        mainOffset = translateAddress(originalMadr);
    }
    catch (const std::exception &)
    {
        return false;
    }

    if (mainOffset > PS2_RAM_SIZE || byteCount > PS2_RAM_SIZE - mainOffset)
        return false;

    const bool fromScratchpad = channelBase == kSprFromChannel;
    uint32_t scratchOffset = originalSadr;
    uint32_t bytesLeft = byteCount;
    uint32_t copied = 0u;
    while (bytesLeft != 0u)
    {
        const uint32_t scratchChunk = PS2_SCRATCHPAD_SIZE - scratchOffset;
        const uint32_t chunk = std::min(bytesLeft, scratchChunk);
        if (fromScratchpad)
        {
            std::memcpy(m_rdram + mainOffset + copied, m_scratchpad + scratchOffset, chunk);
            markModified(mainOffset + copied, chunk);
        }
        else
        {
            std::memcpy(m_scratchpad + scratchOffset, m_rdram + mainOffset + copied, chunk);
        }

        copied += chunk;
        bytesLeft -= chunk;
        scratchOffset = (scratchOffset + chunk) & (PS2_SCRATCHPAD_SIZE - 1u);
    }

    m_ioRegisters[channelBase + 0x10u] = (originalMadr + byteCount) & 0x7FFFFFF0u;
    m_ioRegisters[channelBase + 0x20u] = 0u;
    m_ioRegisters[channelBase + 0x80u] = (originalSadr + byteCount) & 0x3FF0u;
    completeDmacChannel(channelBase, fromScratchpad ? 8u : 9u);
    if (fromScratchpad)
        advanceDmaStallAddress(kStallSourceFromSpr, mainOffset + byteCount);
    return true;
}

bool PS2Memory::dmaStallBlocks(uint32_t channelBase, uint32_t dataAddr, uint32_t qwc)
{
    // D_CTRL.STD names the drain channel that honours D_STADR; REFS tags on it wait for the source.
    static constexpr uint32_t kDCtrl = 0x1000E000u;
    static constexpr uint32_t kDStadr = 0x1000E020u;
    const uint32_t dctrl = m_ioRegisters.count(kDCtrl) ? m_ioRegisters[kDCtrl] : 0u;
    const uint32_t drain = (dctrl >> 6u) & 0x3u;
    const bool isDrain = (drain == 1u && channelBase == 0x10009000u) || (drain == 2u && channelBase == 0x1000A000u) ||
                         (drain == 3u && channelBase == 0x1000C400u);
    if (!isDrain || ((dctrl >> 4u) & 0x3u) == 0u || isScratchpad(dataAddr))
        return false;
    uint32_t phys = 0u;
    try
    {
        phys = translateAddress(dataAddr);
    }
    catch (const std::exception &)
    {
        return false;
    }
    const uint32_t stadr = (m_ioRegisters.count(kDStadr) ? m_ioRegisters[kDStadr] : 0u) & 0x7FFFFFF0u;
    return phys + qwc * 16u > stadr;
}

void PS2Memory::advanceDmaStallAddress(uint32_t sourceChannel, uint32_t physicalEnd)
{
    static constexpr uint32_t kDCtrl = 0x1000E000u;
    static constexpr uint32_t kDStadr = 0x1000E020u;
    const uint32_t dctrl = m_ioRegisters.count(kDCtrl) ? m_ioRegisters[kDCtrl] : 0u;
    if (((dctrl >> 4u) & 0x3u) != sourceChannel)
        return;
    m_ioRegisters[kDStadr] = physicalEnd & 0x7FFFFFF0u;
    if (m_stalledDrainChannel == 0u)
        return;
    // Re-issue the parked chain from its TADR; it picks up from the REFS tag it stopped on.
    const uint32_t channel = m_stalledDrainChannel;
    m_stalledDrainChannel = 0u;
    if ((m_ioRegisters[channel] & 0x100u) != 0u)
        writeIORegister(channel, m_ioRegisters[channel]);
}

bool PS2Memory::processToScratchpadChain(uint32_t chcr)
{
    // libmpeg gathers motion-compensation reference blocks with a toSPR source chain, one ref tag per row.
    static constexpr uint32_t kSprToChannel = 0x1000D400u;
    uint32_t tadr = m_ioRegisters[kSprToChannel + 0x30u];
    uint32_t madr = m_ioRegisters[kSprToChannel + 0x10u];
    uint32_t sadr = m_ioRegisters[kSprToChannel + 0x80u] & 0x3FF0u;
    uint32_t asr[2] = {m_ioRegisters[kSprToChannel + 0x40u], m_ioRegisters[kSprToChannel + 0x50u]};
    uint32_t asp = (chcr >> 4u) & 0x3u;
    const bool tagInterrupts = (chcr & (1u << 7)) != 0u;

    for (int tags = 0; tags < 65536; ++tags)
    {
        std::vector<uint8_t> tagBytes;
        if (!appendDmaSource(tadr, 16u, tagBytes))
            break;
        uint64_t tag = 0;
        std::memcpy(&tag, tagBytes.data(), sizeof(tag));
        const uint32_t tagQwc = static_cast<uint32_t>(tag & 0xFFFFu);
        const uint32_t id = static_cast<uint32_t>((tag >> 28u) & 0x7u);
        const uint32_t addr = static_cast<uint32_t>(tag >> 32u);
        bool end = false;
        switch (id)
        {
        case 0: // refe
            madr = addr;
            tadr += 16u;
            end = true;
            break;
        case 1: // cnt
            madr = tadr + 16u;
            tadr = madr + tagQwc * 16u;
            break;
        case 2: // next
            madr = tadr + 16u;
            tadr = addr;
            break;
        case 3: // ref
        case 4: // refs
            madr = addr;
            tadr += 16u;
            break;
        case 5: // call
            madr = tadr + 16u;
            if (asp < 2u)
                asr[asp++] = madr + tagQwc * 16u;
            tadr = addr;
            break;
        case 6: // ret
            madr = tadr + 16u;
            if (asp > 0u)
                tadr = asr[--asp];
            else
                end = true;
            break;
        default: // end
            madr = tadr + 16u;
            end = true;
            break;
        }

        std::vector<uint8_t> data;
        if (tagQwc != 0u && !appendDmaSource(madr, tagQwc * 16u, data))
            break;
        for (size_t offset = 0; offset < data.size(); offset += 16u)
        {
            std::memcpy(m_scratchpad + sadr, data.data() + offset, 16u);
            sadr = (sadr + 16u) & (PS2_SCRATCHPAD_SIZE - 1u);
        }
        madr += tagQwc * 16u;
        if (end || (tagInterrupts && ((tag >> 31u) & 1u) != 0u))
            break;
    }

    m_ioRegisters[kSprToChannel + 0x10u] = madr;
    m_ioRegisters[kSprToChannel + 0x20u] = 0u;
    m_ioRegisters[kSprToChannel + 0x30u] = tadr;
    m_ioRegisters[kSprToChannel + 0x40u] = asr[0];
    m_ioRegisters[kSprToChannel + 0x50u] = asr[1];
    m_ioRegisters[kSprToChannel + 0x80u] = sadr;
    m_ioRegisters[kSprToChannel] = (chcr & ~0x30u) | (asp << 4u);
    completeDmacChannel(kSprToChannel, 9u);
    return true;
}

bool PS2Memory::appendDmaSource(uint32_t address, uint32_t bytes, std::vector<uint8_t> &out) const
{
    const uint32_t eeAddress = ps2DmacAddressToEe(address);
    const bool scratch = isScratchpad(eeAddress);
    uint32_t offset = 0u;
    try
    {
        offset = const_cast<PS2Memory *>(this)->translateAddress(eeAddress);
    }
    catch (const std::exception &)
    {
        return false;
    }
    const uint8_t *base = scratch ? m_scratchpad : m_rdram;
    const uint32_t limit = scratch ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
    if (offset > limit || bytes > limit - offset)
        return false;
    out.insert(out.end(), base + offset, base + offset + bytes);
    return true;
}

bool PS2Memory::tryStartIpuDma(uint32_t channelBase, uint32_t chcr)
{
    static constexpr uint32_t kFromIpu = 0x1000B000u;
    static constexpr uint32_t kToIpu = 0x1000B400u;
    if (channelBase == kFromIpu)
    {
        // Real IPU output trails the CPU, so games re-arm fromIPU before any data moves; drain lazily.
        return true;
    }
    if (channelBase != kToIpu)
        return false;

    // The channel stays live: the IPU pulls quadwords as its FIFO drains (see pullToIpu).
    m_toIpuLastTag = false;
    m_ipu.inputAvailable();
    return true;
}

size_t PS2Memory::pullToIpu(uint8_t *destination, size_t maxQuadwords)
{
    static constexpr uint32_t kToIpu = 0x1000B400u;
    size_t moved = 0;
    // Same bounds rules as appendDmaSource, without a heap buffer per quadword.
    auto source = [this](uint32_t address) -> const uint8_t *
    {
        const uint32_t eeAddress = ps2DmacAddressToEe(address);
        const bool scratch = isScratchpad(eeAddress);
        uint32_t offset = 0u;
        try
        {
            offset = translateAddress(eeAddress);
        }
        catch (const std::exception &)
        {
            return nullptr;
        }
        const uint32_t limit = scratch ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
        if (offset > limit || 16u > limit - offset)
            return nullptr;
        return (scratch ? m_scratchpad : m_rdram) + offset;
    };
    for (int guard = 0; moved < maxQuadwords && guard < 4096; ++guard)
    {
        uint32_t &chcr = m_ioRegisters[kToIpu];
        if ((chcr & 0x100u) == 0u)
            break;
        uint32_t &madr = m_ioRegisters[kToIpu + 0x10u];
        uint32_t &qwc = m_ioRegisters[kToIpu + 0x20u];
        uint32_t &tadr = m_ioRegisters[kToIpu + 0x30u];
        const bool chain = ((chcr >> 2u) & 0x3u) == 1u;

        if ((qwc & 0xFFFFu) == 0u)
        {
            if (!chain || m_toIpuLastTag)
            {
                completeDmacChannel(kToIpu, 4u);
                break;
            }
            const uint8_t *tagBytes = source(tadr);
            if (!tagBytes)
            {
                completeDmacChannel(kToIpu, 4u);
                break;
            }
            uint64_t tag = 0;
            std::memcpy(&tag, tagBytes, sizeof(tag));
            const uint32_t tagQwc = static_cast<uint32_t>(tag & 0xFFFFu);
            const uint32_t id = static_cast<uint32_t>((tag >> 28u) & 0x7u);
            const uint32_t addr = static_cast<uint32_t>(tag >> 32u);
            uint32_t asp = (chcr >> 4u) & 0x3u;
            switch (id)
            {
            case 0: // refe
                madr = addr;
                tadr += 16u;
                m_toIpuLastTag = true;
                break;
            case 1: // cnt
                madr = tadr + 16u;
                tadr = madr + tagQwc * 16u;
                break;
            case 2: // next
                madr = tadr + 16u;
                tadr = addr;
                break;
            case 3: // ref
            case 4: // refs
                madr = addr;
                tadr += 16u;
                break;
            case 5: // call
                madr = tadr + 16u;
                if (asp < 2u)
                    m_ioRegisters[kToIpu + 0x40u + asp++ * 0x10u] = madr + tagQwc * 16u;
                tadr = addr;
                break;
            case 6: // ret
                madr = tadr + 16u;
                if (asp > 0u)
                    tadr = m_ioRegisters[kToIpu + 0x40u + --asp * 0x10u];
                else
                    m_toIpuLastTag = true;
                break;
            default: // end
                madr = tadr + 16u;
                m_toIpuLastTag = true;
                break;
            }
            // The tag's upper half lands in CHCR.TAG, as on hardware.
            chcr = (chcr & 0xFFCFu) | (asp << 4u) | (static_cast<uint32_t>(tag) & 0xFFFF0000u);
            if (((tag >> 31u) & 1u) != 0u && (chcr & (1u << 7)) != 0u)
                m_toIpuLastTag = true;
            qwc = (qwc & 0xFFFF0000u) | tagQwc;
            continue;
        }

        const uint8_t *quadword = source(madr);
        if (!quadword)
        {
            completeDmacChannel(kToIpu, 4u);
            break;
        }
        std::memcpy(destination + moved * 16u, quadword, 16u);
        ++moved;
        madr += 16u;
        qwc = (qwc & 0xFFFF0000u) | ((qwc & 0xFFFFu) - 1u);
    }
    return moved;
}

void PS2Memory::serviceIpuDma()
{
    static constexpr uint32_t kFromIpu = 0x1000B000u;
    if (g_fastRegsOwner != this)
        g_fastRegsOwner = this, g_gifStatReg = nullptr, g_fromIpuChcr = nullptr;
    if (!g_fromIpuChcr)
        g_fromIpuChcr = &m_ioRegisters[kFromIpu];
    uint32_t &chcr = *g_fromIpuChcr;
    if ((chcr & 0x100u) == 0u)
        return;
    uint32_t &madr = m_ioRegisters[kFromIpu + 0x10u];
    uint32_t &qwc = m_ioRegisters[kFromIpu + 0x20u];
    // fromIPU stays active until the decoder has produced the requested quadwords.
    uint32_t drainedTo = 0u;
    while ((qwc & 0xFFFFu) != 0u && m_ipu.outputBytes() >= 16u)
    {
        alignas(16) uint8_t quadword[16];
        m_ipu.takeOutput(quadword, sizeof(quadword));
        const uint32_t eeAddress = ps2DmacAddressToEe(madr);
        const bool scratch = isScratchpad(eeAddress);
        const uint32_t offset = translateAddress(eeAddress);
        uint8_t *base = scratch ? m_scratchpad : m_rdram;
        const uint32_t limit = scratch ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
        if (offset + 16u > limit)
            break;
        std::memcpy(base + offset, quadword, sizeof(quadword));
        if (!scratch)
            markModified(offset, sizeof(quadword));
        madr += 16u;
        qwc = (qwc & 0xFFFF0000u) | ((qwc & 0xFFFFu) - 1u);
        if (!scratch)
            drainedTo = offset + 16u;
    }
    if (drainedTo != 0u)
        advanceDmaStallAddress(kStallSourceFromIpu, drainedTo);
    if ((qwc & 0xFFFFu) == 0u)
        completeDmacChannel(kFromIpu, 3u);
}

void PS2Memory::completeDmacChannel(uint32_t channelBase, uint32_t cause)
{
    static constexpr uint32_t kDStat = 0x1000E010u;
    m_ioRegisters[channelBase] &= ~0x100u;

    uint32_t dstat = m_ioRegisters.count(kDStat) ? m_ioRegisters[kDStat] : 0u;
    dstat |= 1u << cause;
    const uint32_t status = dstat & 0x3FFu;
    const uint32_t mask = (dstat >> 16u) & 0x3FFu;
    if ((status & mask) != 0u)
        dstat |= 1u << 31u;
    else
        dstat &= ~(1u << 31u);
    m_ioRegisters[kDStat] = dstat;
    queueCompletedDmacCause(cause);
}

void PS2Memory::processPendingTransfers()
{
    vu1thread::sync(vu1thread::SyncStub); // callers outside a kick expect the GS to have it all
    processPendingTransfersImpl(false);
}

// Source bytes of a normal-mode transfer, split where the inline path splits its calls
void PS2Memory::snapshotTransfer(PendingTransfer &p, std::vector<std::vector<uint8_t>> &out, bool gif)
{
    if (!p.chainData.empty())
    {
        out.push_back(std::move(p.chainData));
        return;
    }
    if (p.qwc == 0)
        return;
    vu1thread::count(vu1thread::PostNormal);
    const uint64_t bytes64 = static_cast<uint64_t>(p.qwc) * 16ull;
    uint32_t bytesLeft = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
    uint32_t srcPhys = 0;
    try
    {
        srcPhys = translateAddress(p.srcAddr);
    }
    catch (const std::exception &)
    {
        return;
    }
    const uint8_t *base = p.fromScratchpad ? m_scratchpad : m_rdram;
    const uint32_t size = p.fromScratchpad ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
    while (bytesLeft >= (gif ? 16u : 1u))
    {
        if (srcPhys >= size)
            srcPhys = 0;
        uint32_t chunk = bytesLeft;
        if (srcPhys + chunk > size)
            chunk = size - srcPhys;
        if (chunk == 0)
            break;
        std::vector<uint8_t> b = takeChainBuf();
        b.assign(base + srcPhys, base + srcPhys + chunk);
        out.push_back(std::move(b));
        bytesLeft -= chunk;
        srcPhys += chunk;
    }
}

void PS2Memory::runPostedTransfers(void *user, vu1thread::Item &item)
{
    auto *self = static_cast<PS2Memory *>(user);
    if (item.privWidth)
        self->gs_regs.csr.fetch_and(~item.privValue); // a posted CSR SIGNAL/FINISH clear
    for (auto &b : item.gif)
        self->submitGifPacketOwned(b);
    for (auto &b : item.vif1)
        self->processVIF1Data(b.data(), static_cast<uint32_t>(b.size()));
    if (self->m_gifArbiter)
        self->m_gifArbiter->drain();
    std::lock_guard<std::mutex> lk(g_chainSpareMu);
    for (auto *v : {&item.gif, &item.vif1})
        for (auto &b : *v)
            if (b.capacity() && g_chainSpare.size() < 64u && b.capacity() <= (64u << 20))
                g_chainSpare.push_back(std::move(b));
}

void PS2Memory::processPendingTransfersImpl(bool fromKick)
{
    vu1thread::report(g_vifLogFrame);
    // A kick goes to the worker: GIF then VIF1, as below; VIF0 and the DMAC completion stay here
    const bool post = fromKick && vu1thread::enabled() && !vu1thread::onWorker();
    vu1thread::Item item;
    if (post)
        item = vu1thread::takeItem();
    const bool hadGif = !m_pendingGifTransfers.empty();
    uint32_t observedGifQwc = 0u;
    for (const auto &transfer : m_pendingGifTransfers)
    {
        const uint64_t transferQwc = !transfer.chainData.empty()
                                         ? (transfer.chainData.size() / 16u)
                                         : transfer.qwc;
        observedGifQwc = static_cast<uint32_t>(std::min<uint64_t>(16u, static_cast<uint64_t>(observedGifQwc) + transferQwc));
    }
    if (observedGifQwc != 0u)
    {
        constexpr uint32_t kGifStat = 0x10003020u;
        constexpr uint32_t kGifFqcMask = 0x1F000000u;
        uint32_t &gifStat = m_ioRegisters[kGifStat];
        gifStat = (gifStat & ~kGifFqcMask) | (observedGifQwc << 24u);
    }

    for (size_t idx = 0; post && idx < m_pendingGifTransfers.size(); ++idx)
    {
        m_seenGifCopy = true;
        m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
        vu1thread::count(vu1thread::PostGif);
        snapshotTransfer(m_pendingGifTransfers[idx], item.gif, true);
    }
    for (size_t idx = 0; !post && idx < m_pendingGifTransfers.size(); ++idx)
    {
        auto &p = m_pendingGifTransfers[idx];
        if (!p.chainData.empty())
        {
            m_seenGifCopy = true;
            m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
            submitGifPacketOwned(p.chainData); // queued without a copy; giveChainBufs recycles the spare
        }
        else if (p.qwc > 0)
        {
            const uint64_t bytes64 = static_cast<uint64_t>(p.qwc) * 16ull;
            uint32_t sizeBytes = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
            uint32_t srcPhys = 0;
            try
            {
                srcPhys = translateAddress(p.srcAddr);
            }
            catch (const std::exception &)
            {
                continue;
            }
            if (p.fromScratchpad)
            {
                uint32_t bytesLeft = sizeBytes;
                while (bytesLeft >= 16)
                {
                    if (srcPhys >= PS2_SCRATCHPAD_SIZE)
                        srcPhys = 0;
                    uint32_t chunk = bytesLeft;
                    if (srcPhys + chunk > PS2_SCRATCHPAD_SIZE)
                        chunk = PS2_SCRATCHPAD_SIZE - srcPhys;
                    if (chunk == 0)
                        break;
                    m_seenGifCopy = true;
                    m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
                    submitGifPacket(GifPathId::Path3, m_scratchpad + srcPhys, chunk, false);
                    bytesLeft -= chunk;
                    srcPhys += chunk;
                }
            }
            else
            {
                uint32_t bytesLeft = sizeBytes;
                while (bytesLeft >= 16)
                {
                    if (srcPhys >= PS2_RAM_SIZE)
                        srcPhys = 0;
                    uint32_t chunk = bytesLeft;
                    if (srcPhys + chunk > PS2_RAM_SIZE)
                        chunk = PS2_RAM_SIZE - srcPhys;
                    if (chunk == 0)
                        break;
                    m_seenGifCopy = true;
                    m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
                    submitGifPacket(GifPathId::Path3, m_rdram + srcPhys, chunk, false);
                    bytesLeft -= chunk;
                    srcPhys += chunk;
                }
            }
        }
    }
    giveChainBufs(m_pendingGifTransfers);
    m_pendingGifTransfers.clear();

    const bool hadVif0 = !m_pendingVif0Transfers.empty();
    for (auto &p : m_pendingVif0Transfers)
    {
        if (!p.chainData.empty())
        {
            processVIF0Data(p.chainData.data(), static_cast<uint32_t>(p.chainData.size()));
        }
        else if (p.qwc > 0)
        {
            uint32_t srcPhys = 0;
            const uint64_t bytes64 = static_cast<uint64_t>(p.qwc) * 16ull;
            uint32_t sizeBytes = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
            try
            {
                srcPhys = translateAddress(p.srcAddr);
            }
            catch (const std::exception &)
            {
                continue;
            }
            if (p.fromScratchpad)
            {
                uint32_t bytesLeft = sizeBytes;
                while (bytesLeft > 0)
                {
                    if (srcPhys >= PS2_SCRATCHPAD_SIZE)
                        srcPhys = 0;
                    uint32_t chunk = bytesLeft;
                    if (srcPhys + chunk > PS2_SCRATCHPAD_SIZE)
                        chunk = PS2_SCRATCHPAD_SIZE - srcPhys;
                    if (chunk == 0)
                        break;
                    processVIF0Data(m_scratchpad + srcPhys, chunk);
                    bytesLeft -= chunk;
                    srcPhys += chunk;
                }
            }
            else
            {
                uint32_t bytesLeft = sizeBytes;
                while (bytesLeft > 0)
                {
                    if (srcPhys >= PS2_RAM_SIZE)
                        srcPhys = 0;
                    uint32_t chunk = bytesLeft;
                    if (srcPhys + chunk > PS2_RAM_SIZE)
                        chunk = PS2_RAM_SIZE - srcPhys;
                    if (chunk == 0)
                        break;
                    processVIF0Data(srcPhys, chunk);
                    bytesLeft -= chunk;
                    srcPhys += chunk;
                }
            }
        }
    }
    giveChainBufs(m_pendingVif0Transfers);
    m_pendingVif0Transfers.clear();

    const bool hadVif1 = !m_pendingVif1Transfers.empty();
    for (auto &p : m_pendingVif1Transfers)
    {
        if (post)
        {
            vu1thread::count(vu1thread::PostVif1);
            snapshotTransfer(p, item.vif1, false);
            continue;
        }
        if (!p.chainData.empty())
        {
            // [tmp] r3z5b: separator so V1UNP pos values join to the CHN tags (HALOGEN_R3Z5_LOG=1).
            static const bool r3z5Log = std::getenv("HALOGEN_R3Z5_LOG") != nullptr;
            if (r3z5Log)
                std::cerr << "[tmp] r3z5b PROC t=" << p.r3z5Seq
                          << " f=" << std::hex << g_vifLogFrame
                          << std::dec << " bytes=" << p.chainData.size() << '\n';
            // [tmp] r9a (round 5 item 6): dump the exact VIF1 chain bytes fed to
            // our unpack at the charcreate kick, for offline replay in the
            // vu1_harness and diff against the oracle's VU1 memory.
            static uint32_t r9aN = 0;
            if (g_vifLogFrame >= 4900u && g_vifLogFrame <= 5600u && !p.chainData.empty() && r9aN < 400u)
            {
                std::ostringstream r9;
                r9 << "/tmp/r9a_chain_" << std::setfill('0') << std::setw(4) << p.r3z5Seq
                   << ".bin";
                ++r9aN;
                if (FILE *rf = std::fopen(r9.str().c_str(), "wb"))
                {
                    std::fwrite(p.chainData.data(), 1, p.chainData.size(), rf);
                    std::fclose(rf);
                    std::cerr << "[tmp] r9a dumped " << r9.str() << " (" << p.chainData.size()
                              << " bytes)\n";
                }
            }
            processVIF1Data(p.chainData.data(), static_cast<uint32_t>(p.chainData.size()));
        }
        else if (p.qwc > 0)
        {
            uint32_t srcPhys = 0;
            const uint64_t bytes64 = static_cast<uint64_t>(p.qwc) * 16ull;
            uint32_t sizeBytes = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
            try
            {
                srcPhys = translateAddress(p.srcAddr);
            }
            catch (const std::exception &)
            {
                continue;
            }
            if (p.fromScratchpad)
            {
                uint32_t bytesLeft = sizeBytes;
                while (bytesLeft > 0)
                {
                    if (srcPhys >= PS2_SCRATCHPAD_SIZE)
                        srcPhys = 0;
                    uint32_t chunk = bytesLeft;
                    if (srcPhys + chunk > PS2_SCRATCHPAD_SIZE)
                        chunk = PS2_SCRATCHPAD_SIZE - srcPhys;
                    if (chunk == 0)
                        break;
                    processVIF1Data(m_scratchpad + srcPhys, chunk);
                    bytesLeft -= chunk;
                    srcPhys += chunk;
                }
            }
            else
            {
                uint32_t bytesLeft = sizeBytes;
                while (bytesLeft > 0)
                {
                    if (srcPhys >= PS2_RAM_SIZE)
                        srcPhys = 0;
                    uint32_t chunk = bytesLeft;
                    if (srcPhys + chunk > PS2_RAM_SIZE)
                        chunk = PS2_RAM_SIZE - srcPhys;
                    if (chunk == 0)
                        break;
                    processVIF1Data(srcPhys, chunk);
                    bytesLeft -= chunk;
                    srcPhys += chunk;
                }
            }
        }
    }
    giveChainBufs(m_pendingVif1Transfers);
    m_pendingVif1Transfers.clear();

    if (post && (!item.gif.empty() || !item.vif1.empty()))
    {
        // The EE sees FINISH interrupts at the kick, as inline: walk the bytes for them here
        static uint32_t shadowCycle = 0, shadowImg = 0; // VIF1 state at the end of the last post
        if (vu1thread::idle())
        {
            shadowCycle = vif1_regs.cycle, shadowImg = m_vif1PendingPath2ImageQwc;
            g_csrShadow = static_cast<uint32_t>(gs_regs.csr.load() & 3u);
        }
        uint32_t fin = 0, sig = 0;
        for (const auto &b : item.gif)
            fin += vu1thread::scanFinish(b.data(), b.size(), &sig);
        for (const auto &b : item.vif1)
            fin += vu1thread::vif1PredictFinish(b.data(), static_cast<uint32_t>(b.size()), shadowCycle, shadowImg, &sig);
        g_csrShadow |= (fin ? 2u : 0u) | (sig ? 1u : 0u);
        if ((gs_regs.imr & (1ull << 9)) == 0u) // FINISHMSK clear: the GS interrupts
            vu1thread::predictFinish(fin);
        vu1thread::post(std::move(item));
    }
    else if (post)
        vu1thread::recycle(item);
    else if (m_gifArbiter)
        m_gifArbiter->drain();

    static constexpr uint32_t GIF_CHANNEL = 0x1000A000;
    static constexpr uint32_t VIF0_CHANNEL = 0x10008000;
    static constexpr uint32_t VIF1_CHANNEL = 0x10009000;
    static constexpr uint32_t D_STAT = 0x1000E010u;

    auto raiseDStatChannel = [&](uint32_t channelBit)
    {
        uint32_t dstat = m_ioRegisters.count(D_STAT) ? m_ioRegisters[D_STAT] : 0u;
        dstat |= (1u << channelBit);

        const uint32_t status = dstat & 0x3FFu;
        const uint32_t mask = (dstat >> 16) & 0x3FFu;
        if ((status & mask) != 0u)
            dstat |= (1u << 31);
        else
            dstat &= ~(1u << 31);

        m_ioRegisters[D_STAT] = dstat;
    };

    if (hadGif && m_stalledDrainChannel != GIF_CHANNEL)
    {
        raiseDStatChannel(2u); // GIF channel
        queueCompletedDmacCause(2u);
        m_ioRegisters[GIF_CHANNEL + 0x00] &= ~0x100u;
        m_ioRegisters[GIF_CHANNEL + 0x20] = 0;
    }
    if (hadVif0)
    {
        raiseDStatChannel(0u); // VIF0 channel
        queueCompletedDmacCause(0u);
        m_ioRegisters[VIF0_CHANNEL + 0x00] &= ~0x100u;
        m_ioRegisters[VIF0_CHANNEL + 0x20] = 0;
    }
    if (hadVif1 && m_stalledDrainChannel != VIF1_CHANNEL)
    {
        raiseDStatChannel(1u); // VIF1 channel
        queueCompletedDmacCause(1u);
        m_ioRegisters[VIF1_CHANNEL + 0x00] &= ~0x100u;
        m_ioRegisters[VIF1_CHANNEL + 0x20] = 0;
    }
}

void PS2Memory::queueCompletedDmacCause(uint32_t cause)
{
    std::lock_guard<std::mutex> lock(m_completedDmacMutex);
    m_completedDmacCauses.push_back(cause);
}

std::vector<uint32_t> PS2Memory::consumeCompletedDmacCauses()
{
    std::lock_guard<std::mutex> lock(m_completedDmacMutex);
    std::vector<uint32_t> causes;
    causes.swap(m_completedDmacCauses);
    return causes;
}

void PS2Memory::flushMaskedPath3Packets(bool drainImmediately)
{
    if (m_path3Masked || m_path3MaskedFifo.empty())
        return;

    auto emit = [&](const uint8_t *packetData, uint32_t packetSize)
    {
        if (m_gifArbiter)
            m_gifArbiter->submit(GifPathId::Path3, packetData, packetSize, false);
        else if (m_gifPacketCallback)
            m_gifPacketCallback(packetData, packetSize);
    };

    for (const auto &packet : m_path3MaskedFifo)
    {
        if (packet.size() >= 16u)
            emit(packet.data(), static_cast<uint32_t>(packet.size()));
    }
    m_path3MaskedFifo.clear();

    if (m_gifArbiter && drainImmediately)
        m_gifArbiter->drain();
}

namespace
{
void r5hCensus(GifPathId pathId, uint32_t sizeBytes)
{
    // [tmp] r5h item 2 A21 (2026-12-23): per-frame GIF submission census by path
    // (Path1=VU1 XGKICK, Path2=VIF1, Path3=DMA chunks). A1's TRXDIR scan could not
    // see Path3 at all; this settles whether a DMA->GS copy rides post-transition.
    {
        static int r5hFrame = -1;
        static uint64_t r5hBytes[4] = {0, 0, 0, 0};
        static uint64_t r5hCnt[4] = {0, 0, 0, 0};
        const int f = g_vifLogFrame;
        if (f >= 4900 && f <= 5600)
        {
            if (f != r5hFrame)
            {
                for (int p = 0; p < 4; ++p)
                    if (r5hCnt[p])
                        std::cerr << "[tmp] R5H f=" << r5hFrame << " path=" << p
                                  << " n=" << r5hCnt[p] << " bytes=" << r5hBytes[p]
                                  << std::endl;
                for (int p = 0; p < 4; ++p)
                {
                    r5hCnt[p] = 0;
                    r5hBytes[p] = 0;
                }
                r5hFrame = f;
            }
            int pi = static_cast<int>(pathId);
            if (pi < 0 || pi > 3)
                pi = 3;
            ++r5hCnt[pi];
            r5hBytes[pi] += sizeBytes;
        }
    }
}
}

void PS2Memory::submitGifPacket(GifPathId pathId, const uint8_t *data, uint32_t sizeBytes, bool drainImmediately, bool path2DirectHl)
{
    r5hCensus(pathId, sizeBytes);
    if (!data || sizeBytes < 16)
        return;

    if (pathId == GifPathId::Path3)
    {
        if (m_path3Masked)
        {
            vu1thread::count(vu1thread::Path3Deferred);
            m_path3MaskedFifo.emplace_back(data, data + sizeBytes);
            return;
        }
        flushMaskedPath3Packets(false);
    }

    // [tmp] round-2 item 00: DMA-origin sends clear the provenance so a
    // packet drained later cannot inherit a stale VU microprogram stamp.
    extern uint32_t g_tmpGsProvenance;
    if (pathId != GifPathId::Path1)
        g_tmpGsProvenance = 0xFFFFFFFFu;
    if (m_gifArbiter && drainImmediately)
        m_gifArbiter->submitAndDrain(pathId, data, sizeBytes, path2DirectHl);
    else if (m_gifArbiter)
        m_gifArbiter->submit(pathId, data, sizeBytes, path2DirectHl);
    else if (m_gifPacketCallback)
        m_gifPacketCallback(data, sizeBytes);
}

void PS2Memory::submitGifPacketOwned(std::vector<uint8_t> &buf)
{ // submitGifPacket(Path3, .., false) with the buffer moved into the queue: same order, one copy less
    static const bool owned = [] { const char *e = std::getenv("HALOGEN_GIF_OWNED"); return !e || std::atoi(e); }();
    const uint32_t sizeBytes = static_cast<uint32_t>(buf.size());
    if (sizeBytes < 16 || !m_gifArbiter || !owned) // HALOGEN_GIF_OWNED=0: copied into the queue as before
        return submitGifPacket(GifPathId::Path3, buf.data(), sizeBytes, false);
    r5hCensus(GifPathId::Path3, sizeBytes);
    if (m_path3Masked)
    {
        vu1thread::count(vu1thread::Path3Deferred);
        m_path3MaskedFifo.emplace_back(buf.begin(), buf.end());
        return;
    }
    flushMaskedPath3Packets(false);
    extern uint32_t g_tmpGsProvenance;
    g_tmpGsProvenance = 0xFFFFFFFFu;
    m_gifArbiter->submitOwned(GifPathId::Path3, buf);
}

void PS2Memory::processGIFPacket(uint32_t srcPhysAddr, uint32_t qwCount)
{
    if (!m_rdram || qwCount == 0)
        return;
    const uint64_t bytes64 = static_cast<uint64_t>(qwCount) * 16ull;
    uint32_t sizeBytes = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
    uint32_t bytesLeft = sizeBytes;
    while (bytesLeft >= 16)
    {
        if (srcPhysAddr >= PS2_RAM_SIZE)
            srcPhysAddr = 0;
        uint32_t chunk = bytesLeft;
        if (srcPhysAddr + chunk > PS2_RAM_SIZE)
            chunk = PS2_RAM_SIZE - srcPhysAddr;
        if (chunk == 0)
            break;

        m_seenGifCopy = true;
        m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
        submitGifPacket(GifPathId::Path3, m_rdram + srcPhysAddr, chunk);

        bytesLeft -= chunk;
        srcPhysAddr += chunk;
    }
}

void PS2Memory::processGIFPacket(const uint8_t *data, uint32_t sizeBytes)
{
    if (m_gifArbiter)
        submitGifPacket(GifPathId::Path3, data, sizeBytes);
    else if (m_gifPacketCallback && data && sizeBytes >= 16)
        m_gifPacketCallback(data, sizeBytes);
}

bool PS2Memory::tryProcessNativeGifImageUploadChain(GS &gs, uint32_t tadr, uint32_t chcr)
{
    static constexpr uint32_t GIF_CHANNEL = 0x1000A000u;
    static constexpr uint32_t D_STAT = 0x1000E010u;
    static constexpr uint32_t D_CTRL = 0x1000E000u;

    if (!m_rdram || !m_gsVRAM || m_path3Masked)
        return false;
    if (m_gifArbiter && !m_gifArbiter->empty())
        return false;
    if ((chcr & 0x100u) == 0u || ((chcr >> 2u) & 0x3u) != 1u)
        return false;
    if ((chcr & (1u << 7u)) != 0u || ((chcr >> 4u) & 0x3u) != 0u)
        return false;

    const auto dctrlIt = m_ioRegisters.find(D_CTRL);
    if (dctrlIt != m_ioRegisters.end() && ((dctrlIt->second & 0x1u) == 0u))
        return false;

    auto resolveContiguous = [&](uint32_t dmaAddr, uint32_t bytes, const uint8_t *&out) -> bool
    {
        try
        {
            // Tag addresses come straight from DMA tags, where bit 31 selects scratchpad.
            const uint32_t guestAddr = ps2DmacAddressToEe(dmaAddr);
            const bool scratch = isScratchpad(guestAddr);
            const uint32_t phys = translateAddress(guestAddr);
            const uint8_t *base = scratch ? m_scratchpad : m_rdram;
            const uint32_t limit = scratch ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
            if (!base || phys > limit || bytes > limit - phys)
                return false;
            out = base + phys;
            return true;
        }
        catch (const std::exception &)
        {
            return false;
        }
    };

    auto loadDmaTagAt = [&](uint32_t guestAddr, DmaTagView &out) -> bool
    {
        const uint8_t *ptr = nullptr;
        if (!resolveContiguous(guestAddr, 16u, ptr))
            return false;
        out = decodeDmaTag(loadScalar<uint64_t>(ptr, 0u, 16u, "native gif dma tag", guestAddr));
        return true;
    };

    auto decodeSetupPayload = [&](const uint8_t *payload, uint64_t (&regs)[4]) -> bool
    {
        const uint64_t tagLo = loadScalar<uint64_t>(payload, 0u, 80u, "native gif setup tag", 0u);
        const uint64_t tagHi = loadScalar<uint64_t>(payload, 8u, 80u, "native gif setup regs", 0u);
        if (gifTagNloop(tagLo) != 4u ||
            gifTagFlg(tagLo) != GIF_FMT_PACKED ||
            gifTagNreg(tagLo) != 1u ||
            (tagHi & 0xFull) != 0x0Eull)
        {
            return false;
        }

        static constexpr uint8_t kExpectedRegs[4] = {
            GS_REG_BITBLTBUF,
            GS_REG_TRXPOS,
            GS_REG_TRXREG,
            GS_REG_TRXDIR,
        };

        uint32_t offset = 16u;
        for (uint32_t i = 0; i < 4u; ++i)
        {
            regs[i] = loadScalar<uint64_t>(payload, offset, 80u, "native gif setup value", 0u);
            const uint64_t reg = loadScalar<uint64_t>(payload, offset + 8u, 80u, "native gif setup register", 0u);
            if ((reg & 0xFFu) != kExpectedRegs[i])
                return false;
            offset += 16u;
        }

        const uint32_t trxdirMode = static_cast<uint32_t>(regs[3] & 0x3ull);
        const uint32_t rrw = static_cast<uint32_t>(regs[2] & 0xFFFull);
        const uint32_t rrh = static_cast<uint32_t>((regs[2] >> 32u) & 0xFFFull);
        return trxdirMode == 0u && rrw != 0u && rrh != 0u;
    };

    DmaTagView setupTag{};
    if (!loadDmaTagAt(tadr, setupTag) ||
        setupTag.id != 1u ||
        setupTag.qwc != 5u ||
        setupTag.irq)
    {
        return false;
    }

    const uint8_t *setupPayload = nullptr;
    const uint32_t setupPayloadAddr = tadr + 16u;
    if (!resolveContiguous(setupPayloadAddr, 5u * 16u, setupPayload))
        return false;

    uint64_t setupRegs[4] = {};
    if (!decodeSetupPayload(setupPayload, setupRegs))
        return false;

    uint32_t imageTagDmaAddr = setupPayloadAddr + 5u * 16u;
    DmaTagView imageTagDma{};
    if (!loadDmaTagAt(imageTagDmaAddr, imageTagDma) ||
        imageTagDma.id != 1u ||
        imageTagDma.qwc != 1u ||
        imageTagDma.irq)
    {
        return false;
    }

    const uint8_t *imageGifTag = nullptr;
    if (!resolveContiguous(imageTagDmaAddr + 16u, 16u, imageGifTag))
        return false;

    const uint64_t imageTagLo = loadScalar<uint64_t>(imageGifTag, 0u, 16u, "native gif image tag", imageTagDmaAddr + 16u);
    if (gifTagFlg(imageTagLo) != GIF_FMT_IMAGE)
        return false;

    const uint32_t imageQwc = gifTagNloop(imageTagLo);
    if (imageQwc == 0u)
        return false;

    const uint64_t imageBytes64 = static_cast<uint64_t>(imageQwc) * 16ull;
    if (imageBytes64 > 0xFFFFFFFFull)
        return false;
    const uint32_t imageBytes = static_cast<uint32_t>(imageBytes64);

    const uint32_t payloadTagAddr = imageTagDmaAddr + 32u;
    DmaTagView payloadTag{};
    if (!loadDmaTagAt(payloadTagAddr, payloadTag) ||
        payloadTag.qwc != imageQwc ||
        payloadTag.irq)
    {
        return false;
    }

    uint32_t imageDataAddr = 0u;
    uint32_t finalTadr = payloadTagAddr;
    uint32_t lastTagUpper = payloadTag.upper;
    if (payloadTag.id == 4u && dmaStallBlocks(GIF_CHANNEL, ps2DmacAddressToEe(payloadTag.addr), payloadTag.qwc))
        return false; // let the general chain walker park on the stall
    if (payloadTag.id == 3u || payloadTag.id == 4u)
    {
        imageDataAddr = payloadTag.addr;
        const uint32_t terminalTagAddr = payloadTagAddr + 16u;
        DmaTagView terminalTag{};
        if (!loadDmaTagAt(terminalTagAddr, terminalTag) ||
            terminalTag.qwc != 0u ||
            terminalTag.irq ||
            (terminalTag.id != 0u && terminalTag.id != 7u))
        {
            return false;
        }
        finalTadr = (terminalTag.id == 0u) ? (terminalTagAddr + 16u) : terminalTagAddr;
        lastTagUpper = terminalTag.upper;
    }
    else if (payloadTag.id == 7u)
    {
        imageDataAddr = payloadTagAddr + 16u;
        finalTadr = payloadTagAddr;
    }
    else
    {
        return false;
    }

    const uint8_t *imageData = nullptr;
    if (!resolveContiguous(imageDataAddr, imageBytes, imageData))
        return false;

    m_dmaStartCount.fetch_add(1, std::memory_order_relaxed);
    m_seenGifCopy = true;
    m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
    gs.uploadImageNative(setupRegs[0], setupRegs[1], setupRegs[2], setupRegs[3], imageData, imageBytes);

    m_ioRegisters[GIF_CHANNEL + 0x30u] = finalTadr;
    m_ioRegisters[GIF_CHANNEL + 0x40u] = 0u;
    m_ioRegisters[GIF_CHANNEL + 0x50u] = 0u;
    m_ioRegisters[GIF_CHANNEL + 0x00u] = ((chcr & 0x0000FFFFu) | (lastTagUpper << 16u)) & ~0x100u;
    m_ioRegisters[GIF_CHANNEL + 0x20u] = 0u;

    uint32_t dstat = m_ioRegisters.count(D_STAT) ? m_ioRegisters[D_STAT] : 0u;
    dstat |= (1u << 2u);
    const uint32_t status = dstat & 0x3FFu;
    const uint32_t mask = (dstat >> 16u) & 0x3FFu;
    if ((status & mask) != 0u)
        dstat |= (1u << 31u);
    else
        dstat &= ~(1u << 31u);
    m_ioRegisters[D_STAT] = dstat;
    queueCompletedDmacCause(2u);
    return true;
}

bool PS2Memory::tryProcessNativeGifPackedChain(GS &gs, uint32_t tadr, uint32_t chcr)
{
    static constexpr uint32_t GIF_CHANNEL = 0x1000A000u;
    static constexpr uint32_t D_STAT = 0x1000E010u;
    static constexpr uint32_t D_CTRL = 0x1000E000u;

    if (!m_rdram || !m_gsVRAM || m_path3Masked)
        return false;
    if (m_gifArbiter && !m_gifArbiter->empty())
        return false;
    if ((chcr & 0x100u) == 0u || ((chcr >> 2u) & 0x3u) != 1u)
        return false;
    if ((chcr & (1u << 7u)) != 0u || ((chcr >> 4u) & 0x3u) != 0u)
        return false;

    const auto dctrlIt = m_ioRegisters.find(D_CTRL);
    if (dctrlIt != m_ioRegisters.end() && ((dctrlIt->second & 0x1u) == 0u))
        return false;

    auto resolveContiguous = [&](uint32_t dmaAddr, uint32_t bytes, const uint8_t *&out) -> bool
    {
        try
        {
            // Tag addresses come straight from DMA tags, where bit 31 selects scratchpad.
            const uint32_t guestAddr = ps2DmacAddressToEe(dmaAddr);
            const bool scratch = isScratchpad(guestAddr);
            const uint32_t phys = translateAddress(guestAddr);
            const uint8_t *base = scratch ? m_scratchpad : m_rdram;
            const uint32_t limit = scratch ? PS2_SCRATCHPAD_SIZE : PS2_RAM_SIZE;
            if (!base || phys > limit || bytes > limit - phys)
                return false;
            out = base + phys;
            return true;
        }
        catch (const std::exception &)
        {
            return false;
        }
    };

    const uint8_t *tagPtr = nullptr;
    if (!resolveContiguous(tadr, 16u, tagPtr))
        return false;

    const DmaTagView tag = decodeDmaTag(loadScalar<uint64_t>(tagPtr, 0u, 16u, "native packed gif dma tag", tadr));
    if (tag.id != 7u || tag.qwc == 0u || tag.irq)
        return false;

    const uint64_t payloadBytes64 = static_cast<uint64_t>(tag.qwc) * 16ull;
    if (payloadBytes64 > 0xFFFFFFFFull)
        return false;
    const uint32_t payloadBytes = static_cast<uint32_t>(payloadBytes64);

    const uint8_t *payload = nullptr;
    if (!resolveContiguous(tadr + 16u, payloadBytes, payload))
        return false;
    if (!gs.processNativePackedGIFPacket(payload, payloadBytes))
        return false;

    m_dmaStartCount.fetch_add(1, std::memory_order_relaxed);
    m_seenGifCopy = true;
    m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);

    m_ioRegisters[GIF_CHANNEL + 0x30u] = tadr;
    m_ioRegisters[GIF_CHANNEL + 0x40u] = 0u;
    m_ioRegisters[GIF_CHANNEL + 0x50u] = 0u;
    m_ioRegisters[GIF_CHANNEL + 0x00u] = ((chcr & 0x0000FFFFu) | (tag.upper << 16u)) & ~0x100u;
    m_ioRegisters[GIF_CHANNEL + 0x20u] = 0u;

    uint32_t dstat = m_ioRegisters.count(D_STAT) ? m_ioRegisters[D_STAT] : 0u;
    dstat |= (1u << 2u);
    const uint32_t status = dstat & 0x3FFu;
    const uint32_t mask = (dstat >> 16u) & 0x3FFu;
    if ((status & mask) != 0u)
        dstat |= (1u << 31u);
    else
        dstat &= ~(1u << 31u);
    m_ioRegisters[D_STAT] = dstat;
    queueCompletedDmacCause(2u);
    return true;
}

int PS2Memory::pollDmaRegisters()
{
    return 0;
}

uint32_t PS2Memory::readIORegister(uint32_t address)
{
    size_t timerIndex = 0u;
    uint32_t timerOffset = 0u;
    if (decodeEeTimerRegister(address, timerIndex, timerOffset))
    {
        flushEeTimers(this, m_eeTimers);
        const EeTimer &timer = m_eeTimers[timerIndex];
        switch (timerOffset)
        {
        case kEeTimerCountOffset:
            if (wallTimerApplies(timer.mode))
                return wallTimerCount(timerIndex, timer.mode, timer.count);
            return timer.count & 0xFFFFu;
        case kEeTimerModeOffset:
            return timer.mode & (kEeTimerModeConfigMask | kEeTimerModeStatusMask);
        case kEeTimerCompareOffset:
            return timer.compare & 0xFFFFu;
        case kEeTimerHoldOffset:
            return timer.hold & 0xFFFFu;
        default:
            return 0u;
        }
    }

    if (isGsPrivReg(address))
    {
        // NB: unreachable from read8/16/32/64 today, same reasoning as the write
        // path above; kept correct for direct callers.
        const uint32_t off = address & 7u;
        const uint32_t regOff = (address - PS2_GS_PRIV_REG_BASE) & ~0x7u;
        if (regOff == kGsCsrRegOffset)
        {
            return static_cast<uint32_t>((eeCsr(gs_regs) >> (off * 8u)) & 0xFFFFFFFFull);
        }
        vu1thread::sync(vu1thread::SyncGsPrivRead);
        if (uint64_t *reg = gsRegPtr(gs_regs, address))
        {
            return static_cast<uint32_t>((*reg >> (off * 8u)) & 0xFFFFFFFFull);
        }
        return 0u;
    }

    if (address >= Ps2Ipu::kRegCmd && address < Ps2Ipu::kRegTop + 0x10u)
    {
        // Pollers wait for BUSY to clear, which needs fromIPU to keep draining output.
        serviceIpuDma();
        return m_ipu.readRegister(address);
    }

    if (address == 0x1000E010u || (address >= 0x1000B000u && address < 0x1000B040u))
    {
        serviceIpuDma();
    }

    if (address == 0x10003020u) // GIF_STAT
    {
        vu1thread::sync(vu1thread::SyncGifStat); // M3P is the worker's PATH3 mask
        uint32_t stat = m_ioRegisters.count(address) ? m_ioRegisters[address] : 0u;
        const uint32_t mode = m_ioRegisters.count(0x10003010u) ? m_ioRegisters[0x10003010u] : 0u;
        const uint32_t ctrl = m_ioRegisters.count(0x10003000u) ? m_ioRegisters[0x10003000u] : 0u;

        // M3R and IMT mirror GIF_MODE, PSE mirrors GIF_CTRL, and M3P is the
        // effective PATH3 mask controlled by the VIF1 MSKPATH3 command.
        stat = (stat & ~0xFu) |
               (mode & 0x1u) |
               (m_path3Masked ? 0x2u : 0u) |
               (mode & 0x4u) |
               (ctrl & 0x8u);
        return stat;
    }

    if (address >= 0x10000000 && address < 0x10010000)
    {
        if (address >= 0x10008000 && address < 0x1000F000)
        {
            // IPU channels finish only when the decoder has consumed or produced the data, so report STR as-is.
            if (address == 0x1000B000u || address == 0x1000B400u)
            {
                serviceIpuDma();
                return m_ioRegisters[address];
            }
            // A drain parked on DMAC stall control is genuinely still running.
            if (address == m_stalledDrainChannel)
                return m_ioRegisters[address];
            if ((address & 0xFF) == 0x00)
            {
                uint32_t channelStatus = m_ioRegisters[address] & ~0x100u;
                m_ioRegisters[address] = channelStatus;
                return channelStatus;
            }
        }

        if (address >= 0x10000200 && address < 0x10000300)
        {
            return 0;
        }

        if (address >= 0x1000F200 && address <= 0x1000F260)
        {
            if (address == 0x1000F230)
            {
                return 0x60000;
            }
            if (address == 0x1000F240)
            {
                return 0xF0000002;
            }
            return 0;
        }
    }

    auto it = m_ioRegisters.find(address);
    if (it != m_ioRegisters.end())
    {
        return it->second;
    }

    return 0;
}

void PS2Memory::registerCodeRegion(uint32_t start, uint32_t end)
{
    if (end <= start)
    {
        std::cerr << "Ignoring invalid code region: start=0x" << std::hex << start
                  << " end=0x" << end << std::dec << std::endl;
        return;
    }

    if ((end - start) > PS2_RAM_SIZE)
    {
        std::cerr << "Ignoring oversized code region: start=0x" << std::hex << start
                  << " end=0x" << end << std::dec << std::endl;
        return;
    }

    for (const auto &existing : m_codeRegions)
    {
        if (existing.start == start && existing.end == end)
        {
            return;
        }
    }

    CodeRegion region;
    region.start = start;
    region.end = end;

    size_t sizeInWords = (end - start + 3u) / 4u;
    region.modified.resize(sizeInWords, false);

    m_codeRegions.push_back(region);
    RUNTIME_LOG("Registered code region: " << std::hex << start << " - " << end << std::dec);
}

bool PS2Memory::isAddressInRegion(uint32_t address, const CodeRegion &region)
{
    return (address >= region.start && address < region.end);
}

bool PS2Memory::isCodeAddress(uint32_t address) const
{
    for (const auto &region : m_codeRegions)
    {
        if (address >= region.start && address < region.end)
        {
            return true;
        }
    }
    return false;
}

void PS2Memory::markModified(uint32_t address, uint32_t size)
{
    if (size == 0)
    {
        return;
    }

    const uint64_t writeEnd = static_cast<uint64_t>(address) + static_cast<uint64_t>(size);
    for (auto &region : m_codeRegions)
    {
        const uint64_t regionStart = region.start;
        const uint64_t regionEnd = region.end;
        if (writeEnd <= regionStart || static_cast<uint64_t>(address) >= regionEnd)
        {
            continue;
        }

        uint32_t overlapStart = static_cast<uint32_t>(std::max<uint64_t>(address, regionStart));
        uint32_t overlapEnd = static_cast<uint32_t>(std::min<uint64_t>(writeEnd, regionEnd));

        for (uint32_t addr = overlapStart; addr < overlapEnd; addr += 4)
        {
            size_t bitIndex = (addr - region.start) / 4;
            if (bitIndex < region.modified.size())
            {
                region.modified[bitIndex] = true;
                RUNTIME_LOG("Marked code at " << std::hex << addr << std::dec << " as modified");
            }
        }
    }
}

bool PS2Memory::isCodeModified(uint32_t address, uint32_t size)
{
    if (size == 0)
    {
        return false;
    }

    const uint64_t writeEnd = static_cast<uint64_t>(address) + static_cast<uint64_t>(size);
    for (const auto &region : m_codeRegions)
    {
        const uint64_t regionStart = region.start;
        const uint64_t regionEnd = region.end;
        if (writeEnd <= regionStart || static_cast<uint64_t>(address) >= regionEnd)
        {
            continue;
        }

        uint32_t overlapStart = static_cast<uint32_t>(std::max<uint64_t>(address, regionStart));
        uint32_t overlapEnd = static_cast<uint32_t>(std::min<uint64_t>(writeEnd, regionEnd));

        for (uint32_t addr = overlapStart; addr < overlapEnd; addr += 4)
        {
            size_t bitIndex = (addr - region.start) / 4;
            if (bitIndex < region.modified.size() && region.modified[bitIndex])
            {
                return true; // Found modified code
            }
        }
    }

    return false; // No modifications found
}

void PS2Memory::clearModifiedFlag(uint32_t address, uint32_t size)
{
    if (size == 0)
    {
        return;
    }

    const uint64_t writeEnd = static_cast<uint64_t>(address) + static_cast<uint64_t>(size);
    for (auto &region : m_codeRegions)
    {
        const uint64_t regionStart = region.start;
        const uint64_t regionEnd = region.end;
        if (writeEnd <= regionStart || static_cast<uint64_t>(address) >= regionEnd)
        {
            continue;
        }

        uint32_t overlapStart = static_cast<uint32_t>(std::max<uint64_t>(address, regionStart));
        uint32_t overlapEnd = static_cast<uint32_t>(std::min<uint64_t>(writeEnd, regionEnd));

        for (uint32_t addr = overlapStart; addr < overlapEnd; addr += 4)
        {
            size_t bitIndex = (addr - region.start) / 4;
            if (bitIndex < region.modified.size())
            {
                region.modified[bitIndex] = false;
            }
        }
    }
}
