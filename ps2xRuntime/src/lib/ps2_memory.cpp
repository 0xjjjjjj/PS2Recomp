#include "ps2_memory.h"
#include "ps2_stubs.h"
#include "vu1_interpreter.h"
#include "vif1_processor.h"
#include <iostream>
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <string>

namespace
{
    ps2xRuntime::VU1Interpreter g_vu1;
    ps2xRuntime::VIF1Processor g_vif1(&g_vu1);
    bool g_vu1_wired = false;
}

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
        return addr >= PS2_GS_PRIV_REG_BASE && addr < PS2_GS_PRIV_REG_BASE + PS2_GS_PRIV_REG_SIZE;
    }

    inline uint64_t *gsRegPtr(GSRegisters &gs, uint32_t addr)
    {
        uint32_t off = addr - PS2_GS_PRIV_REG_BASE;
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
        case 0x1000:
            return &gs.csr;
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
        m_rdram = nullptr;
        m_scratchpad = nullptr;
        ps2SetScratchpadHostPtr(nullptr);
        iop_ram = nullptr;
        m_gsVRAM = nullptr;
    };

    cleanup();
    m_seenGifCopy = false;
    m_dmaStartCount.store(0, std::memory_order_relaxed);
    m_gifCopyCount.store(0, std::memory_order_relaxed);
    m_gsWriteCount.store(0, std::memory_order_relaxed);
    m_vifWriteCount.store(0, std::memory_order_relaxed);
    m_codeRegions.clear();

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

        // Initialize GS registers
        memset(&gs_regs, 0, sizeof(gs_regs));

        // Allocate GS VRAM (4MB)
        m_gsVRAM = new uint8_t[PS2_GS_VRAM_SIZE];
        std::memset(m_gsVRAM, 0, PS2_GS_VRAM_SIZE);

        // Initialize VIF registers
        memset(&vif0_regs, 0, sizeof(vif0_regs));
        memset(&vif1_regs, 0, sizeof(vif1_regs));

        // Initialize DMA registers
        memset(dma_regs, 0, sizeof(dma_regs));

        return true;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error initializing PS2 memory: " << e.what() << std::endl;
        cleanup();
        return false;
    }
}

bool PS2Memory::isScratchpad(uint32_t address) const
{
    return address >= PS2_SCRATCHPAD_BASE &&
           address < PS2_SCRATCHPAD_BASE + PS2_SCRATCHPAD_SIZE;
}

uint32_t PS2Memory::translateAddress(uint32_t virtualAddress)
{
    if (isScratchpad(virtualAddress))
    {
        return virtualAddress - PS2_SCRATCHPAD_BASE;
    }

    // KSEG0/KSEG1 direct-mapped window.
    if (virtualAddress >= 0x80000000 && virtualAddress < 0xC0000000)
    {
        return virtualAddress & 0x1FFFFFFF;
    }

    // In this runtime, low segments are treated as physical-style addresses already.
    if (virtualAddress < 0x80000000)
    {
        return virtualAddress;
    }

    // KSEG2/KSEG3 are TLB mapped.
    if (virtualAddress >= 0xC0000000)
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
    else if (physAddr >= PS2_IO_BASE && physAddr < PS2_IO_BASE + PS2_IO_SIZE)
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
    else if (physAddr >= PS2_IO_BASE && physAddr < PS2_IO_BASE + PS2_IO_SIZE)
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
        uint64_t *reg = gsRegPtr(gs_regs, address);
        uint32_t off = address & 7;
        uint64_t val = reg ? *reg : 0;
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
    else if (physAddr >= PS2_IO_BASE && physAddr < PS2_IO_BASE + PS2_IO_SIZE)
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

    // 64-bit IO operations are not common, but who knows
    return (uint64_t)read32(address) | ((uint64_t)read32(address + 4) << 32);
}

__m128i PS2Memory::read128(uint32_t address)
{
    if (address & 15)
    {
        throw std::runtime_error("Unaligned 128-bit read at address: 0x" + std::to_string(address));
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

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
    else if (physAddr >= PS2_IO_BASE && physAddr < PS2_IO_BASE + PS2_IO_SIZE)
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
    else if (physAddr >= PS2_IO_BASE && physAddr < PS2_IO_BASE + PS2_IO_SIZE)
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
        uint64_t *reg = gsRegPtr(gs_regs, address);
        if (reg)
        {
            uint32_t off = address & 7;
            uint64_t mask = 0xFFFFFFFFULL << (off * 8);
            uint64_t newVal = (*reg & ~mask) | ((uint64_t)value << (off * 8));
            uint32_t regOff = address - PS2_GS_PRIV_REG_BASE - off;
            if ((regOff == 0x70 || regOff == 0x90) && *reg != newVal)
            {
                fprintf(stderr, "[dispfb%s] write32 lane=%u old=0x%llx new=0x%llx (FBP old=0x%llx new=0x%llx)\n",
                        (regOff == 0x70) ? "1" : "2", off,
                        (unsigned long long)*reg, (unsigned long long)newVal,
                        (unsigned long long)((*reg) & 0x1FF),
                        (unsigned long long)(newVal & 0x1FF));
            }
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
    else if (physAddr >= PS2_IO_BASE && physAddr < PS2_IO_BASE + PS2_IO_SIZE)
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
        uint64_t *reg = gsRegPtr(gs_regs, address);
        if (reg)
        {
            uint32_t off = address - PS2_GS_PRIV_REG_BASE;
            if ((off == 0x70 || off == 0x90) && *reg != value)
            {
                fprintf(stderr, "[dispfb%s] write64 old=0x%llx new=0x%llx (FBP old=0x%llx new=0x%llx)\n",
                        (off == 0x70) ? "1" : "2",
                        (unsigned long long)*reg, (unsigned long long)value,
                        (unsigned long long)((*reg) & 0x1FF),
                        (unsigned long long)(value & 0x1FF));
            }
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
        storeScalar<uint64_t>(m_rdram, physAddr, PS2_RAM_SIZE, value, "write64 rdram", address);
    }
    else
    {
        write32(address, (uint32_t)value);
        write32(address + 4, (uint32_t)(value >> 32));
    }
}

void PS2Memory::write128(uint32_t address, __m128i value)
{
    if (address & 15)
    {
        throw std::runtime_error("Unaligned 128-bit write at address: 0x" + std::to_string(address));
    }

    const bool scratch = isScratchpad(address);
    uint32_t physAddr = translateAddress(address);

    if (scratch)
    {
        inRange(physAddr, sizeof(__m128i), PS2_SCRATCHPAD_SIZE, "write128 scratchpad", address);
        _mm_storeu_si128(reinterpret_cast<__m128i *>(&m_scratchpad[physAddr]), value);
    }
    else if (physAddr < PS2_RAM_SIZE)
    {
        inRange(physAddr, sizeof(__m128i), PS2_RAM_SIZE, "write128 rdram", address);
        _mm_storeu_si128(reinterpret_cast<__m128i *>(&m_rdram[physAddr]), value);
    }
    else
    {
        // Non-RAM 128-bit stores are modeled as two 64-bit stores.
        uint64_t lo = _mm_extract_epi64(value, 0);
        uint64_t hi = _mm_extract_epi64(value, 1);

        write64(address, lo);
        write64(address + 8, hi);
    }
}

uint8_t g_gsPrivRegState[8192] = {};
std::atomic<bool> g_gsPrivRegDirty{false};

bool PS2Memory::writeIORegister(uint32_t address, uint32_t value)
{
    m_ioRegisters[address] = value;

    if (address >= 0x11008000u && address < 0x11010000u)
    {
        uint32_t off = address - 0x11008000u;
        auto *code = g_vu1.state().code;
        auto *data = g_vu1.state().data;
        if (off < 0x4000u && code)
        {
            std::memcpy(code + off, &value, 4);
        }
        else if (off < 0x8000u && data)
        {
            std::memcpy(data + (off - 0x4000u), &value, 4);
        }
        static std::atomic<uint32_t> vu1mem_log{0};
        uint32_t vl = vu1mem_log.fetch_add(1, std::memory_order_relaxed);
        if (vl < 10)
            fprintf(stderr, "[vu1-mmio] write32 addr=0x%08x val=0x%08x (%s off=0x%x)\n",
                    address, value, off < 0x4000u ? "code" : "data",
                    off < 0x4000u ? off : off - 0x4000u);
        return true;
    }

    if (address >= 0x12000000u && address < 0x12002000u)
    {
        uint32_t off = address - 0x12000000u;
        if (off + 4u <= 8192u)
        {
            std::memcpy(&g_gsPrivRegState[off], &value, 4);
            g_gsPrivRegDirty.store(true, std::memory_order_relaxed);
        }
        static std::atomic<int> privLog{0};
        int n = ++privLog;
        if (n <= 20)
            std::cerr << "[privReg] write @0x" << std::hex << address << " = 0x" << value << std::dec << std::endl;
    }

    if (address >= 0x10008000 && address < 0x1000F000)
    {
        if ((address & 0xFF) == 0x00 && (value & 0x100))
        {
            const uint32_t channelBase = address & 0xFFFFFF00;
            const uint32_t madr = m_ioRegisters[channelBase + 0x10];
            const uint32_t qwc = m_ioRegisters[channelBase + 0x20];
            m_dmaStartCount.fetch_add(1, std::memory_order_relaxed);

            if ((channelBase == 0x1000A000 || channelBase == 0x10009000) && m_gsVRAM)
            {
                auto doCopy = [&](uint32_t srcAddr, uint32_t qwCount)
                {
                    const uint64_t bytes64 = static_cast<uint64_t>(qwCount) * 16ull;
                    uint32_t bytes = (bytes64 > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(bytes64);
                    uint32_t src = 0;
                    try
                    {
                        src = translateAddress(srcAddr);
                    }
                    catch (const std::exception &)
                    {
                        return;
                    }
                    uint32_t basePage = static_cast<uint32_t>(gs_regs.dispfb1 & 0x1FF);
                    uint32_t dest = basePage * 2048;
                    if (dest >= PS2_GS_VRAM_SIZE)
                    {
                        return;
                    }
                    if (dest + bytes > PS2_GS_VRAM_SIZE)
                    {
                        bytes = std::min<uint32_t>(bytes, PS2_GS_VRAM_SIZE - dest);
                    }
                    if (src >= PS2_RAM_SIZE)
                    {
                        return;
                    }
                    if (src + bytes > PS2_RAM_SIZE)
                    {
                        bytes = std::min<uint32_t>(bytes, PS2_RAM_SIZE - src);
                    }
                    if (bytes == 0)
                    {
                        return;
                    }
                    std::memcpy(m_gsVRAM + dest, m_rdram + src, bytes);
                    m_seenGifCopy = true;
                    m_gifCopyCount.fetch_add(1, std::memory_order_relaxed);
                    if (channelBase == 0x10009000 && bytes >= 4)
                    {
                        static std::atomic<uint32_t> vifCmdCount[256]{};
                        uint32_t vifcode;
                        std::memcpy(&vifcode, m_rdram + src, 4);
                        uint8_t cmd = (vifcode >> 24) & 0x7F;
                        uint32_t prev = vifCmdCount[cmd].fetch_add(1, std::memory_order_relaxed);
                        if (prev < 3)
                        {
                            fprintf(stderr, "[vif1-dma] first-vifcode CMD=0x%02x qw0=0x%08x bytes=%u (occurrence #%u)\n",
                                    cmd, vifcode, bytes, prev + 1);
                        }
                    }
                    if (channelBase == 0x1000A000 && bytes >= 16)
                    {
                        static std::atomic<uint32_t> gifFrameSeenFBP[512]{};
                        static std::atomic<uint32_t> gifFrameTotal{0};
                        auto logFrame = [&](uint8_t regAddr, uint64_t frameVal)
                        {
                            if (regAddr == 0x4C || regAddr == 0x4D)
                            {
                                uint32_t fbp = uint32_t(frameVal & 0x1FF);
                                uint32_t fbw = uint32_t((frameVal >> 16) & 0x3F);
                                uint32_t psm = uint32_t((frameVal >> 24) & 0x3F);
                                if (psm > 0x3A) return;
                                uint32_t prev = gifFrameSeenFBP[fbp].fetch_add(1, std::memory_order_relaxed);
                                uint32_t total = gifFrameTotal.fetch_add(1, std::memory_order_relaxed);
                                if (prev < 3 || total < 40)
                                {
                                    fprintf(stderr, "[gif-FRAME%s] FBP=0x%x FBW=%u PSM=0x%x (occ#%u total=%u)\n",
                                            (regAddr == 0x4C) ? "1" : "2", fbp, fbw, psm, prev + 1, total + 1);
                                }
                                return;
                            }
                            if (regAddr == 0x50)
                            {
                                uint32_t sfbp = uint32_t(frameVal & 0x3FFF);
                                uint32_t sfbw = uint32_t((frameVal >> 16) & 0x3F);
                                uint32_t spsm = uint32_t((frameVal >> 24) & 0x3F);
                                uint32_t dfbp = uint32_t((frameVal >> 32) & 0x3FFF);
                                uint32_t dfbw = uint32_t((frameVal >> 48) & 0x3F);
                                uint32_t dpsm = uint32_t((frameVal >> 56) & 0x3F);
                                static std::atomic<uint32_t> blitCount{0};
                                uint32_t c = blitCount.fetch_add(1, std::memory_order_relaxed);
                                if (c < 20)
                                {
                                    fprintf(stderr, "[gif-BITBLTBUF] src FBP=0x%x FBW=%u PSM=0x%x -> dst FBP=0x%x FBW=%u PSM=0x%x (#%u)\n",
                                            sfbp, sfbw, spsm, dfbp, dfbw, dpsm, c + 1);
                                }
                            }
                        };
                        const uint8_t *pkt = m_rdram + src;
                        uint32_t nqw = bytes / 16;
                        uint32_t qi = 0;
                        while (qi < nqw)
                        {
                            uint64_t tagLo, tagHi;
                            std::memcpy(&tagLo, pkt + qi * 16, 8);
                            std::memcpy(&tagHi, pkt + qi * 16 + 8, 8);
                            uint32_t nloop = uint32_t(tagLo & 0x7FFF);
                            uint32_t flg = uint32_t((tagLo >> 58) & 0x3);
                            uint32_t nreg = uint32_t((tagLo >> 60) & 0xF);
                            if (nreg == 0) nreg = 16;
                            qi += 1;
                            if (flg == 0)
                            {
                                for (uint32_t loop = 0; loop < nloop && qi + nreg <= nqw; ++loop)
                                {
                                    for (uint32_t r = 0; r < nreg; ++r)
                                    {
                                        uint32_t regDesc = uint32_t((tagHi >> (r * 4)) & 0xF);
                                        if (regDesc == 0x0E)
                                        {
                                            uint64_t data;
                                            std::memcpy(&data, pkt + qi * 16, 8);
                                            uint8_t targetReg = pkt[qi * 16 + 8];
                                            logFrame(targetReg, data);
                                        }
                                        qi += 1;
                                    }
                                }
                            }
                            else if (flg == 1)
                            {
                                uint32_t qwPerLoop = (nreg + 1) / 2;
                                qi += nloop * qwPerLoop;
                            }
                            else
                            {
                                qi += nloop;
                            }
                            if ((tagLo >> 15) & 1) break;
                        }
                    }
                    if (ps2_stubs::g_halogenGsTransfer && channelBase == 0x1000A000)
                    {
                        ps2_stubs::g_halogenGsTransfer(2, m_rdram + src, bytes);
                    }
                    if (channelBase == 0x10009000)
                    {
                        static std::atomic<uint32_t> vifRunCount{0};
                        uint32_t vc = vifRunCount.fetch_add(1, std::memory_order_relaxed);
                        if (vc < 3 && bytes >= 64)
                        {
                            fprintf(stderr, "[vif1-hex#%u] bytes=%u first-64:\n  ", vc, bytes);
                            for (uint32_t i = 0; i < 64; ++i)
                            {
                                fprintf(stderr, "%02x ", (m_rdram + src)[i]);
                                if ((i & 15) == 15) fprintf(stderr, "\n  ");
                            }
                            fprintf(stderr, "\n");
                        }
                        g_vif1.process(m_rdram + src, bytes);
                        if (vc == 30)
                        {
                            fprintf(stderr, "[vif1-process] after 30 DMAs: vifcodes=%llu xgkicks=%llu\n",
                                    (unsigned long long)g_vif1.vifcodes_seen(),
                                    (unsigned long long)g_vu1.xgkicks_emitted());
                            g_vif1.dump_cmd_histogram();
                        }
                    }
                };

                if (qwc > 0)
                {
                    doCopy(madr, qwc);
                }
                else
                {
                    uint32_t tadr = m_ioRegisters[channelBase + 0x30];
                    uint32_t returnStack = 0;
                    bool haveReturn = false;
                    const uint32_t maxTags = 4096;
                    for (uint32_t iter = 0; iter < maxTags; ++iter)
                    {
                        uint32_t physTag = 0;
                        try { physTag = translateAddress(tadr); }
                        catch (const std::exception &) { break; }
                        if (physTag + 16 > PS2_RAM_SIZE) break;
                        const uint8_t *tp = m_rdram + physTag;
                        uint64_t tag = loadScalar<uint64_t>(tp, 0, 16, "dma chain tag", tadr);
                        uint16_t tagQwc = static_cast<uint16_t>(tag & 0xFFFF);
                        uint32_t id = static_cast<uint32_t>((tag >> 28) & 0x7);
                        uint32_t addr = static_cast<uint32_t>((tag >> 32) & 0x7FFFFFF);
                        if (channelBase == 0x10009000 && physTag + 16 <= PS2_RAM_SIZE)
                            g_vif1.process(tp + 8, 8);
                        uint32_t nextTadr = tadr;
                        bool done = false;
                        switch (id)
                        {
                        case 0: // REFE: transfer tagQwc from ADDR then end
                            doCopy(addr, tagQwc);
                            done = true;
                            break;
                        case 1: // CNT: transfer tagQwc from tadr+16 (inline data), next tag at tadr+16+tagQwc*16
                            doCopy(tadr + 16, tagQwc);
                            nextTadr = tadr + 16 + uint32_t(tagQwc) * 16;
                            break;
                        case 2: // NEXT: transfer tagQwc from tadr+16 (inline), next tag at ADDR
                            doCopy(tadr + 16, tagQwc);
                            nextTadr = addr;
                            break;
                        case 3: // REF: transfer tagQwc from ADDR, next tag at tadr+16
                        case 4: // REFS: like REF
                            doCopy(addr, tagQwc);
                            nextTadr = tadr + 16;
                            break;
                        case 5: // CALL: transfer inline, push (tadr+16), jump to ADDR
                            doCopy(tadr + 16, tagQwc);
                            if (!haveReturn) { returnStack = tadr + 16 + uint32_t(tagQwc) * 16; haveReturn = true; }
                            nextTadr = addr;
                            break;
                        case 6: // RET: transfer inline, pop return addr
                            doCopy(tadr + 16, tagQwc);
                            if (haveReturn) { nextTadr = returnStack; haveReturn = false; }
                            else done = true;
                            break;
                        case 7: // END: transfer inline then end
                            doCopy(tadr + 16, tagQwc);
                            done = true;
                            break;
                        default:
                            done = true;
                            break;
                        }
                        if (done) break;
                        tadr = nextTadr;
                    }
                }
                m_ioRegisters[address] &= ~0x100;
            }
        }
        return true;
    }

    if (address >= 0x10000000 && address < 0x10010000)
    {
        if (address >= 0x10003800 && address < 0x10003A00)
        {
            m_vifWriteCount.fetch_add(1, std::memory_order_relaxed);
        }
        if (address >= 0x10003C00 && address < 0x10003E00)
        {
            m_vifWriteCount.fetch_add(1, std::memory_order_relaxed);
        }
        if (address >= 0x10000200 && address < 0x10000300)
        {
            return true;
        }
        if (address >= 0x10000000 && address < 0x10000100)
        {
            return true;
        }
    }

    if (address >= 0x12000000 && address < 0x12001000)
    {
        m_gsWriteCount.fetch_add(1, std::memory_order_relaxed);
        return true;
    }

    return false;
}

uint32_t PS2Memory::readIORegister(uint32_t address)
{
    if (address >= 0x10000000 && address < 0x10010000)
    {
        if (address >= 0x10000000 && address < 0x10000100)
        {
            if ((address & 0xF) == 0x00)
            {
                return 0;
            }
        }

        if (address >= 0x10008000 && address < 0x1000F000)
        {
            if ((address & 0xFF) == 0x00)
            {
                uint32_t channelStatus = m_ioRegisters[address] & ~0x100;
                m_ioRegisters[address] = channelStatus;
                return channelStatus;
            }
        }

        if (address >= 0x10000200 && address < 0x10000300)
        {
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
    std::cout << "Registered code region: " << std::hex << start << " - " << end << std::dec << std::endl;
}

bool PS2Memory::isAddressInRegion(uint32_t address, const CodeRegion &region)
{
    return (address >= region.start && address < region.end);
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
                std::cout << "Marked code at " << std::hex << addr << std::dec << " as modified" << std::endl;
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
