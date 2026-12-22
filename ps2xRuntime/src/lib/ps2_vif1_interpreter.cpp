// Based on Blackline Interactive implementation
#include "runtime/ps2_memory.h"
#include <algorithm>
#include "runtime/ps2_vu1.h"
#include "ps2_log.h"
#include <cstring>
#include <cstdio>
#include <iomanip>

// [tmp] Task 1 (3D pipeline): current halogen display frame; defined in
// halogen's src/main_headless_render.cpp, weak so other binaries still link.
__attribute__((weak)) int g_vifLogFrame = 0;
// [tmp] item 2: enable switch for the [tmp] per-event logs below (0 = off).
// Halogen may provide a strong definition to re-enable. Remove with [tmp] logs.
__attribute__((weak)) int g_vifTmpLog = 0;
extern VU1Interpreter *g_tmpVu1; // [tmp] item 4: defined in ps2_runtime.cpp
#define TMP_LOG(x)                                                                                                     \
    do                                                                                                                 \
    {                                                                                                                  \
        if (g_vifTmpLog)                                                                                               \
            RUNTIME_ERROR(x);                                                                                          \
    } while (0)

enum VIFCmd : uint8_t
{
    VIF_NOP = 0x00,
    VIF_STCYCL = 0x01,
    VIF_OFFSET = 0x02,
    VIF_BASE = 0x03,
    VIF_ITOP = 0x04,
    VIF_STMOD = 0x05,
    VIF_MSKPATH3 = 0x06,
    VIF_MARK = 0x07,
    VIF_FLUSHE = 0x10,
    VIF_FLUSH = 0x11,
    VIF_FLUSHA = 0x13,
    VIF_MSCAL = 0x14,
    VIF_MSCALF = 0x15,
    VIF_MSCNT = 0x17,
    VIF_STMASK = 0x20,
    VIF_STROW = 0x30,
    VIF_STCOL = 0x31,
    VIF_MPG = 0x4A,
    VIF_DIRECT = 0x50,
    VIF_DIRECTHL = 0x51,
};

namespace
{
    constexpr uint8_t kGifFmtImage = 2u;

    uint32_t pendingGifImageQwc(const uint8_t *data, uint32_t sizeBytes)
    {
        if (!data || sizeBytes < 16u)
            return 0u;

        uint32_t offset = 0u;
        while (offset + 16u <= sizeBytes)
        {
            uint64_t tagLo = 0u;
            std::memcpy(&tagLo, data + offset, sizeof(tagLo));
            offset += 16u;

            const uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFFu);
            const uint8_t flg = static_cast<uint8_t>((tagLo >> 58) & 0x3u);
            uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xFu);
            if (nreg == 0u)
                nreg = 16u;

            uint64_t payloadBytes = 0u;
            if (flg == 0u) // PACKED
            {
                payloadBytes = static_cast<uint64_t>(nloop) * nreg * 16ull;
            }
            else if (flg == 1u) // REGLIST, padded to a quadword
            {
                payloadBytes = static_cast<uint64_t>(nloop) * nreg * 8ull;
                payloadBytes = (payloadBytes + 15ull) & ~15ull;
            }
            else if (flg == kGifFmtImage || flg == 3u) // FLG=3 ("disabled" in the GS manual) behaves exactly like IMAGE: NLOOP qwords of image data.
            {
                payloadBytes = static_cast<uint64_t>(nloop) * 16ull;
                const uint64_t availableBytes = sizeBytes - offset;
                if (payloadBytes > availableBytes)
                {
                    return static_cast<uint32_t>((payloadBytes - availableBytes) / 16ull);
                }
            }
            else
            {
                return 0u;
            }

            if (payloadBytes > static_cast<uint64_t>(sizeBytes - offset))
                return 0u;
            offset += static_cast<uint32_t>(payloadBytes);
        }

        return 0u;
    }

    void uploadMicroMemory(uint8_t *micro, uint32_t microSize, uint32_t address,
                           const uint8_t *data, uint32_t size)
    {
        const uint32_t firstSize = std::min(size, microSize - address);
        std::memcpy(micro + address, data, firstSize);
        if (firstSize < size)
            std::memcpy(micro, data + firstSize, size - firstSize);
    }
}

void PS2Memory::processVIF0Data(uint32_t srcPhys, uint32_t sizeBytes)
{
    if (sizeBytes == 0u || srcPhys >= PS2_RAM_SIZE)
        return;

    const uint64_t requestedEnd = static_cast<uint64_t>(srcPhys) + static_cast<uint64_t>(sizeBytes);
    if (requestedEnd > static_cast<uint64_t>(PS2_RAM_SIZE))
        sizeBytes = PS2_RAM_SIZE - srcPhys;

    processVIF0Data(m_rdram + srcPhys, sizeBytes);
}

void PS2Memory::processVIF0Data(const uint8_t *data, uint32_t sizeBytes)
{
    if (sizeBytes == 0u)
        return;

    uint32_t pos = 0;
    { // [tmp] item 4 (2026-12-17): per-chunk VIF0 source trace (charcreate window)
        const uint32_t v0f = static_cast<uint32_t>(g_vifLogFrame);
        const uint32_t v0src = (data >= m_rdram && data < m_rdram + PS2_RAM_SIZE)
                                   ? static_cast<uint32_t>(data - m_rdram)
                                   : 0xdead0000u;
        if (v0f >= 5000u && v0f < 5800u)
            std::cerr << "[tmp] V0DMA f=" << v0f << " src=0x" << std::hex << v0src
                      << " size=" << std::dec << sizeBytes << '\n';
    }
    while (pos + 4 <= sizeBytes)
    {
        uint32_t cmd = 0u;
        std::memcpy(&cmd, data + pos, sizeof(cmd));
        pos += 4u;

        const uint8_t opcode = static_cast<uint8_t>((cmd >> 24) & 0x7Fu);
        const uint16_t imm = static_cast<uint16_t>(cmd & 0xFFFFu);
        const uint8_t num = static_cast<uint8_t>((cmd >> 16) & 0xFFu);
        const bool irq = (cmd & 0x80000000u) != 0u;

        vif0_regs.code = cmd;
        vif0_regs.num = num;
        if (irq)
            vif0_regs.stat |= (1u << 11);

        if (opcode == VIF_NOP)
        {
            continue;
        }
        else if (opcode == VIF_STCYCL)
        {
            vif0_regs.cycle = imm;
            continue;
        }
        else if (opcode == VIF_ITOP)
        {
            vif0_regs.itops = imm & 0x3FFu;
            continue;
        }
        else if (opcode == VIF_STMOD)
        {
            vif0_regs.mode = imm & 3u;
            continue;
        }
        else if (opcode == VIF_MARK)
        {
            vif0_regs.mark = imm;
            vif0_regs.stat |= (1u << 6);
            continue;
        }
        else if (opcode == VIF_FLUSHE || opcode == VIF_FLUSH || opcode == VIF_FLUSHA)
        {
            continue;
        }
        else if (opcode == VIF_STMASK)
        {
            if (pos + 4u > sizeBytes)
                break;
            std::memcpy(&vif0_regs.mask, data + pos, sizeof(vif0_regs.mask));
            pos += 4u;
            continue;
        }
        else if (opcode == VIF_STROW)
        {
            if (pos + 16u > sizeBytes)
                break;
            std::memcpy(vif0_regs.row, data + pos, 16u);
            pos += 16u;
            continue;
        }
        else if (opcode == VIF_STCOL)
        {
            if (pos + 16u > sizeBytes)
                break;
            std::memcpy(vif0_regs.col, data + pos, 16u);
            pos += 16u;
            continue;
        }
        else if (opcode == VIF_MPG)
        {
            const uint32_t destAddr =
                (static_cast<uint32_t>(imm) * 8u) & (PS2_VU0_CODE_SIZE - 1u);
            const uint32_t instructionCount = (num == 0u) ? 256u : static_cast<uint32_t>(num);
            const uint32_t mpgBytes = instructionCount * 8u;
            if (sizeBytes - pos < mpgBytes)
                break;

            if (m_vu0Code)
            {
                uploadMicroMemory(m_vu0Code, PS2_VU0_CODE_SIZE, destAddr, data + pos, mpgBytes);
                markVU0CodeModified();
            }
            pos += mpgBytes;
            continue;
        }
        else if ((opcode & 0x60u) == 0x60u)
        {
            const uint8_t vn = static_cast<uint8_t>((opcode >> 2) & 0x3u);
            const uint8_t vl = static_cast<uint8_t>(opcode & 0x3u);
            const int components = static_cast<int>(vn) + 1;
            int bitsPerComponent = 32;
            switch (vl)
            {
            case 0:
                bitsPerComponent = 32;
                break;
            case 1:
                bitsPerComponent = 16;
                break;
            case 2:
                bitsPerComponent = 8;
                break;
            case 3:
                bitsPerComponent = (vn == 3u) ? 4 : 16;
                break;
            default:
                break;
            }
            const int bitsPerVector = (vl == 3u && vn == 3u) ? 16 : (components * bitsPerComponent);
            uint32_t bytesPerVector = static_cast<uint32_t>((bitsPerVector + 7) / 8);
            const uint32_t writeVectorCount = (num == 0u) ? 256u : static_cast<uint32_t>(num);
            uint32_t cl = vif0_regs.cycle & 0xFFu;
            uint32_t wl = (vif0_regs.cycle >> 8) & 0xFFu;
            if (cl == 0u)
                cl = 1u;
            if (wl == 0u)
                wl = 1u;
            uint32_t sourceVectorCount = writeVectorCount;
            if (cl < wl)
            {
                const uint32_t fullBlocks = writeVectorCount / wl;
                uint32_t remainder = writeVectorCount % wl;
                if (remainder > cl)
                    remainder = cl;
                sourceVectorCount = fullBlocks * cl + remainder;
            }
            uint32_t totalBytes = sourceVectorCount * bytesPerVector;
            totalBytes = (totalBytes + 3u) & ~3u;
            { // [tmp] item 4: VIF0 UNPACK trace (charcreate window)
                const uint32_t v0f = static_cast<uint32_t>(g_vifLogFrame);
                if (v0f >= 5000u && v0f < 5800u)
                {
                    char wbuf[96];
                    int woff = std::snprintf(wbuf, sizeof wbuf,
                                             "[tmp] V0UNP f=%u cmd=0x%x num=%u vn=%u vl=%u bytes=%u imm=0x%x:",
                                             v0f, cmd, num, vn, vl, totalBytes, imm);
                    for (uint32_t k = 0; k < 4u && pos + k * 4u <= sizeBytes; ++k)
                    {
                        uint32_t wv = 0u;
                        std::memcpy(&wv, data + pos + k * 4u, 4);
                        woff += std::snprintf(wbuf + woff, sizeof wbuf - (size_t)woff, " 0x%x", wv);
                    }
                    std::cerr << wbuf << '\n';
                }
            }

            if (m_vu0Data && pos + totalBytes <= sizeBytes && vl == 0u)
            {
                uint32_t vuAddr = static_cast<uint32_t>(imm & 0x3FFu);
                if ((imm & 0x8000u) != 0u)
                    vuAddr = (vuAddr + (vif0_regs.tops & 0x3FFu)) & 0x3FFu;
                const uint8_t *srcBase = data + pos;
                uint32_t srcIndex = 0u;
                for (uint32_t writeIndex = 0; writeIndex < writeVectorCount; ++writeIndex)
                {
                    const uint32_t cyclePos = writeIndex % wl;
                    const bool sourceAvailable = (cl >= wl) || (cyclePos < cl);
                    uint32_t destVec = (cl >= wl) ? ((vuAddr + (writeIndex / wl) * cl + cyclePos) & 0x3FFu)
                                                  : ((vuAddr + writeIndex) & 0x3FFu);
                    const uint32_t destOff = destVec * 16u;
                    if (destOff + 16u > PS2_VU0_DATA_SIZE)
                    {
                        if (sourceAvailable && srcIndex < sourceVectorCount)
                            ++srcIndex;
                        continue;
                    }
                    if (!sourceAvailable || srcIndex >= sourceVectorCount)
                        continue;
                    const uint8_t *srcVec = srcBase + srcIndex * bytesPerVector;
                    ++srcIndex;
                    uint32_t lanes[4] = {0u, 0u, 0u, 0u};
                    std::memcpy(lanes, m_vu0Data + destOff, sizeof(lanes));
                    const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                    for (uint32_t c = 0; c < limit; ++c)
                    {
                        uint32_t scalar = 0u;
                        std::memcpy(&scalar, srcVec + c * 4u, sizeof(scalar));
                        lanes[c] = scalar;
                    }
                    _mm_storeu_si128(reinterpret_cast<__m128i *>(m_vu0Data + destOff), _mm_loadu_si128(reinterpret_cast<const __m128i *>(lanes)));
                }
            }
            pos += totalBytes;
            if (pos > sizeBytes)
                break;
            continue;
        }
        else
        {
            break;
        }
    }
}

void PS2Memory::processVIF1Data(uint32_t srcPhys, uint32_t sizeBytes)
{
    if (sizeBytes == 0u || srcPhys >= PS2_RAM_SIZE)
        return;

    const uint64_t requestedEnd = static_cast<uint64_t>(srcPhys) + static_cast<uint64_t>(sizeBytes);
    if (requestedEnd > static_cast<uint64_t>(PS2_RAM_SIZE))
        sizeBytes = PS2_RAM_SIZE - srcPhys;

    processVIF1Data(m_rdram + srcPhys, sizeBytes);
}

void PS2Memory::processVIF1Data(const uint8_t *data, uint32_t sizeBytes)
{
    if (sizeBytes == 0u)
        return;

    uint32_t pos = 0;

    // [tmp] item 4 (2026-12-17): per-chunk VIF1 source trace; feeds the
    // UNPACK payload log below. charcreate window only, logging only.
    const uint32_t v1f = static_cast<uint32_t>(g_vifLogFrame);
    const bool v1win = v1f >= 5000u && v1f < 5800u;
    const uint32_t v1src = (data >= m_rdram && data < m_rdram + PS2_RAM_SIZE)
                               ? static_cast<uint32_t>(data - m_rdram)
                               : 0xdead0000u;
    if (v1win)
        std::cerr << "[tmp] V1DMA f=" << v1f << " src=0x" << std::hex << v1src
                  << " size=" << std::dec << sizeBytes << '\n';

    while (pos + 4 <= sizeBytes)
    {
        if (m_vif1PendingPath2ImageQwc != 0u)
        {
            const uint32_t availableQw = (sizeBytes - pos) / 16u;
            if (availableQw == 0u)
            {
                break;
            }

            const uint32_t chunkQw = std::min<uint32_t>(m_vif1PendingPath2ImageQwc, availableQw);
            std::vector<uint8_t> imagePacket(16u + static_cast<size_t>(chunkQw) * 16u, 0u);
            const uint64_t imageTag =
                static_cast<uint64_t>(chunkQw & 0x7FFFu) |
                ((m_vif1PendingPath2ImageQwc == chunkQw) ? (1ull << 15) : 0ull) |
                (static_cast<uint64_t>(kGifFmtImage) << 58);
            std::memcpy(imagePacket.data(), &imageTag, sizeof(imageTag));
            std::memcpy(imagePacket.data() + 16u, data + pos, static_cast<size_t>(chunkQw) * 16u);
            submitGifPacket(GifPathId::Path2, imagePacket.data(), static_cast<uint32_t>(imagePacket.size()), true, m_vif1PendingPath2DirectHl);

            pos += chunkQw * 16u;
            m_vif1PendingPath2ImageQwc -= chunkQw;
            if (m_vif1PendingPath2ImageQwc == 0u)
            {
                m_vif1PendingPath2DirectHl = false;
            }
            continue;
        }

        uint32_t cmd;
        memcpy(&cmd, data + pos, 4);
        pos += 4;

        uint8_t opcode = (cmd >> 24) & 0x7F;
        uint16_t imm = cmd & 0xFFFF;
        uint8_t num = (cmd >> 16) & 0xFF;
        const bool irq = (cmd & 0x80000000u) != 0u;

        // Track most-recent command for VIFn_CODE emulation.
        vif1_regs.code = cmd;
        vif1_regs.num = num;
        if (irq)
            vif1_regs.stat |= (1u << 11); // INT

        if (opcode == VIF_NOP)
        {
            continue;
        }
        else if (opcode == VIF_STCYCL)
        {
            vif1_regs.cycle = imm;
            continue;
        }
        else if (opcode == VIF_OFFSET)
        {
            // VIF double-buffer setup. OFFSET clears DBF and resets TOPS to BASE.
            // Do not rewrite BASE from the previous TOPS value.
            vif1_regs.ofst = imm & 0x3FFu;
            vif1_regs.tops = vif1_regs.base & 0x3FFu;
            vif1_regs.stat &= ~(1u << 7); // clear DBF
            continue;
        }
        else if (opcode == VIF_BASE)
        {
            // BASE only updates the base register. TOPS changes on OFFSET/MSCAL.
            vif1_regs.base = imm & 0x3FFu;
            continue;
        }
        else if (opcode == VIF_ITOP)
        {
            // ITOP VIFcode writes pending ITOPS; VU XITOP observes it after MSCAL/MSCNT.
            vif1_regs.itops = imm & 0x3FFu;
            continue;
        }
        else if (opcode == VIF_STMOD)
        {
            vif1_regs.mode = imm & 3u;
            continue;
        }
        else if (opcode == VIF_MSKPATH3)
        {
            // VIF command docs: MSKPATH3 uses IMMEDIATE bit 15.
            const bool wasMasked = m_path3Masked;
            m_path3Masked = (imm & 0x8000u) != 0u;
            if (wasMasked && !m_path3Masked)
                flushMaskedPath3Packets();
            continue;
        }
        else if (opcode == VIF_MARK)
        {
            vif1_regs.mark = imm;
            vif1_regs.stat |= (1u << 6); // MRK
            continue;
        }
        else if (opcode == VIF_FLUSHE || opcode == VIF_FLUSH || opcode == VIF_FLUSHA)
        {
            continue;
        }
        else if (opcode == VIF_MSCAL || opcode == VIF_MSCALF)
        {
            uint32_t startPC = (uint32_t)imm * 8u;
            // [tmp] round-2 item 00: remember which microprogram is executing;
            // the XGKICK it feeds stamps its GIF packets with this entry.
            extern uint32_t g_tmpGsProvenance;
            g_tmpGsProvenance = startPC;

            const uint32_t runTop = vif1_regs.tops & 0x3FFu;
            const uint32_t runItop = vif1_regs.itops & 0x3FFu;
            vif1_regs.top = runTop;
            vif1_regs.itop = runItop;

            const bool dbf = (vif1_regs.stat & (1u << 7)) != 0u;
            if (dbf)
                vif1_regs.tops = vif1_regs.base & 0x3FFu;
            else
                vif1_regs.tops = (vif1_regs.base + vif1_regs.ofst) & 0x3FFu;
            vif1_regs.stat ^= (1u << 7); // toggle DBF

            { // [tmp] Task 1: log every VU1 program start (remove with [tmp] logs)
                uint8_t cpbuf[8] = {0, 0, 0, 0, 0, 0, 0, 0};
                if (m_vu1Code && startPC + 8u <= PS2_VU1_CODE_SIZE)
                    std::memcpy(cpbuf, m_vu1Code + startPC, 8u);
                uint32_t cp0 = 0, cp1 = 0;
                std::memcpy(&cp0, cpbuf, 4u);
                std::memcpy(&cp1, cpbuf + 4, 4u);
                TMP_LOG("[tmp] VIF1 MSCAL" << (opcode == VIF_MSCALF ? "F" : "")
                                << " f=" << g_vifLogFrame << " cmd=0x" << std::hex << cmd
                                << " imm=0x" << std::setw(4) << std::setfill('0') << imm
                                << " startPC=0x" << startPC
                                << " top=0x" << runTop << " itop=0x" << runItop
                                << " dbf=" << std::dec << static_cast<int>(dbf)
                                << " codeAtStart=0x" << std::hex << cp0 << ' ' << cp1 << '\n');
            }
            { // [tmp] item 4: one-shot VU1 snapshot at each first-seen kick
                // startPC (charcreate window): full VU1 data + code memory
                // and the VIF1 registers, so the matrix and the unpacked
                // vertices can be located in VU1 memory at kick time.
                static uint32_t v1dSeen[3] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
                static int v1dSeenN = 0;
                bool v1dKnown = false;
                for (int i = 0; i < v1dSeenN; ++i)
                    v1dKnown = v1dKnown || v1dSeen[i] == startPC;
                const uint32_t v1df = static_cast<uint32_t>(g_vifLogFrame);
                if (v1df >= 5000u && v1df < 5800u && !v1dKnown && v1dSeenN < 3)
                {
                    v1dSeen[v1dSeenN++] = startPC;
                    const VIFRegisters &vr = vif1_regs;
                    std::cerr << "[tmp] VU1D f=" << v1df << " kick startPC=0x" << std::hex << startPC
                              << " top=0x" << runTop << " itop=0x" << runItop
                              << " stat=0x" << vr.stat << " cycle=0x" << vr.cycle
                              << " base=0x" << (vr.base & 0x3FFu) << " ofst=0x" << (vr.ofst & 0x3FFu)
                              << " tops=0x" << (vr.tops & 0x3FFu) << " code=0x" << vr.code
                              << std::dec << '\n';
                    std::cerr << "[tmp] VU1D row=";
                    for (int i = 0; i < 4; ++i)
                        std::cerr << ' ' << std::hex << vr.row[i];
                    std::cerr << std::dec << '\n';
                    std::cerr << "[tmp] VU1D col=";
                    for (int i = 0; i < 4; ++i)
                        std::cerr << ' ' << std::hex << vr.col[i];
                    std::cerr << std::dec << '\n';
                    if (m_vu1Data)
                    {
                        const uint32_t *d32 = reinterpret_cast<const uint32_t *>(m_vu1Data);
                        for (uint32_t i3 = 0; i3 + 16u <= PS2_VU1_DATA_SIZE / 4u; i3 += 16u)
                        {
                            char lbuf[256] = {0}; // [tmp] 160 overflowed: 19 + 16*9 bytes
                            int lo = std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1D d %04x:", i3 * 4u);
                            for (int k = 0; k < 16; ++k)
                                lo += std::snprintf(lbuf + lo, sizeof lbuf - (size_t)lo, " %08x", d32[i3 + (uint32_t)k]);
                            std::cerr << lbuf << '\n';
                        }
                    }
                    if (m_vu1Code)
                    {
                        const uint32_t *c32 = reinterpret_cast<const uint32_t *>(m_vu1Code);
                        for (uint32_t i3 = 0; i3 + 16u <= PS2_VU1_CODE_SIZE / 4u; i3 += 16u)
                        {
                            char lbuf[256] = {0}; // [tmp] 160 overflowed: 19 + 16*9 bytes
                            int lo = std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1D c %04x:", i3 * 4u);
                            for (int k = 0; k < 16; ++k)
                                lo += std::snprintf(lbuf + lo, sizeof lbuf - (size_t)lo, " %08x", c32[i3 + (uint32_t)k]);
                            std::cerr << lbuf << '\n';
                        }
                    }
                }
            }
            // [tmp] i4b/i4e one-shot VU1 snapshot at the world-mesh kick
            // (MSCAL startPC 0x230, from the per-mesh stream at 0xffd500):
            // program code + full VU1 data memory at kick time, so the
            // matrix source, its value and the vertex scaling can be read.
            static bool v1dwDone = false;
            static bool v1dwPost = false; // [tmp] 2026-12-18: post-run VF/VI dump
            const uint32_t f = static_cast<uint32_t>(g_vifLogFrame);
            {
              if (!v1dwDone && startPC == 0x230u && f >= 5000u && f < 5800u)
              {
                  v1dwDone = true;
                  v1dwPost = true; // [tmp]
                  const VIFRegisters &vr = vif1_regs;
                  std::cerr << "[tmp] VU1DW f=" << f << " kick startPC=0x" << std::hex << startPC
                            << " top=0x" << runTop << " itop=0x" << runItop
                            << " stat=0x" << vr.stat << " cycle=0x" << vr.cycle
                            << " base=0x" << (vr.base & 0x3FFu) << " ofst=0x" << (vr.ofst & 0x3FFu)
                            << " tops=0x" << (vr.tops & 0x3FFu) << std::dec << '\n';
                  if (m_vu1Code)
                  {
                      const uint32_t *c32 = reinterpret_cast<const uint32_t *>(m_vu1Code);
                      for (uint32_t i3 = 0; i3 + 16u <= PS2_VU1_CODE_SIZE / 4u; i3 += 16u)
                      {
                          char lbuf[256] = {0}; // [tmp] 160 overflowed: 19 + 16*9 bytes
                          int lo = std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1DW c %04x:", i3 * 4u);
                          for (int k = 0; k < 16; ++k)
                              lo += std::snprintf(lbuf + lo, sizeof lbuf - (size_t)lo, " %08x",
                                                  c32[i3 + (uint32_t)k]);
                          std::cerr << lbuf << '\n';
                      }
                  }
                  if (m_vu1Data)
                  {
                      const uint32_t *d32 = reinterpret_cast<const uint32_t *>(m_vu1Data);
                      for (uint32_t i3 = 0; i3 + 16u <= PS2_VU1_DATA_SIZE / 4u; i3 += 16u)
                      {
                          char lbuf[256] = {0}; // [tmp] 160 overflowed: 19 + 16*9 bytes
                          int lo = std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1DW d %04x:", i3 * 4u);
                          for (int k = 0; k < 16; ++k)
                              lo += std::snprintf(lbuf + lo, sizeof lbuf - (size_t)lo, " %08x",
                                                  d32[i3 + (uint32_t)k]);
                          std::cerr << lbuf << '\n';
                      }
                  }
                  // [tmp] item 4 (2026-12-18): VU1 VI/VF registers at kick
                  // time (= the 0x230 program's entry state; the callback
                  // below runs the program synchronously). vi1 locates the
                  // constant block the LQI chain reads.
                  if (g_tmpVu1)
                  {
                      VU1State &vs = g_tmpVu1->state();
                      for (int v = 0; v < 16; v += 4)
                      {
                          char lbuf[128] = {0};
                          int lo = std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1DW vi");
                          lo += std::snprintf(lbuf + lo, sizeof lbuf - (size_t)lo,
                                              "%02d = 0x%04x  vi%02d = 0x%04x  vi%02d = 0x%04x  vi%02d = 0x%04x",
                                              v, static_cast<uint32_t>(vs.vi[v]) & 0xFFFFu,
                                              v + 1, static_cast<uint32_t>(vs.vi[v + 1]) & 0xFFFFu,
                                              v + 2, static_cast<uint32_t>(vs.vi[v + 2]) & 0xFFFFu,
                                              v + 3, static_cast<uint32_t>(vs.vi[v + 3]) & 0xFFFFu);
                          std::cerr << lbuf << '\n';
                      }
                      for (int v = 0; v < 32; ++v)
                      {
                          uint32_t fw[4] = {0, 0, 0, 0};
                          for (int c = 0; c < 4; ++c)
                              std::memcpy(&fw[c], &vs.vf[v][c], 4);
                          char lbuf[96] = {0};
                          std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1DW vf%02d = 0x%08x 0x%08x 0x%08x 0x%08x",
                                        v, fw[0], fw[1], fw[2], fw[3]);
                          std::cerr << lbuf << '\n';
                      }
                  }
              }
            }
            if (m_vu1MscalCallback)
                m_vu1MscalCallback(startPC, runTop, runItop);
            // [tmp] item 4 (2026-12-18): post-run VF/VI dump for the i4dw kick.
            // The 0x230 program's LQPCs load the 16 constant vectors into
            // VF1..VF8, VF11, VF28-31; if this kick executed the load prologue
            // those registers now hold the matrix directly.
            if (v1dwPost)
            {
                v1dwPost = false;
                if (g_tmpVu1)
                {
                    VU1State &vs = g_tmpVu1->state();
                    for (int v = 0; v < 32; ++v)
                    {
                        uint32_t fw[4] = {0, 0, 0, 0};
                        for (int c = 0; c < 4; ++c)
                            std::memcpy(&fw[c], &vs.vf[v][c], 4);
                        char lbuf[96] = {0};
                        std::snprintf(lbuf, sizeof lbuf,
                                      "[tmp] VU1DW post vf%02d = 0x%08x 0x%08x 0x%08x 0x%08x",
                                      v, fw[0], fw[1], fw[2], fw[3]);
                        std::cerr << lbuf << '\n';
                    }
                    for (int v = 0; v < 16; ++v)
                    {
                        char lbuf[48] = {0};
                        std::snprintf(lbuf, sizeof lbuf, "[tmp] VU1DW post vi%02d = 0x%04x",
                                      v, static_cast<uint32_t>(vs.vi[v]) & 0xFFFFu);
                        std::cerr << lbuf << '\n';
                    }
                }
            }
            continue;
        }
        else if (opcode == VIF_MSCNT)
        {
            const uint32_t runTop = vif1_regs.tops & 0x3FFu;
            const uint32_t runItop = vif1_regs.itops & 0x3FFu;
            vif1_regs.top = runTop;
            vif1_regs.itop = runItop;

            const bool dbf = (vif1_regs.stat & (1u << 7)) != 0u;
            if (dbf)
                vif1_regs.tops = vif1_regs.base & 0x3FFu;
            else
                vif1_regs.tops = (vif1_regs.base + vif1_regs.ofst) & 0x3FFu;
            vif1_regs.stat ^= (1u << 7); // toggle DBF

            { // [tmp] Task 1: log every VU1 continuation (remove with [tmp] logs)
                TMP_LOG("[tmp] VIF1 MSCNT f=" << g_vifLogFrame
                                << " cmd=0x" << std::hex << cmd
                                << " top=0x" << runTop << " itop=0x" << runItop
                                << " dbf=" << std::dec << static_cast<int>(dbf) << '\n');
            }
            if (m_vu1MscntCallback)
                m_vu1MscntCallback(runTop, runItop);
            continue;
        }
        else if (opcode == VIF_STMASK)
        {
            if (pos + 4 > sizeBytes)
                break;
            uint32_t maskValue = 0;
            std::memcpy(&maskValue, data + pos, sizeof(maskValue));
            vif1_regs.mask = maskValue;
            pos += 4;
            continue;
        }
        else if (opcode == VIF_STROW)
        {
            if (pos + 16 > sizeBytes)
                break;
            std::memcpy(vif1_regs.row, data + pos, 16);
            pos += 16;
            continue;
        }
        else if (opcode == VIF_STCOL)
        {
            if (pos + 16 > sizeBytes)
                break;
            std::memcpy(vif1_regs.col, data + pos, 16);
            pos += 16;
            continue;
        }
        else if (opcode == VIF_MPG)
        {
            const uint32_t destAddr =
                (static_cast<uint32_t>(imm) * 8u) & (PS2_VU1_CODE_SIZE - 1u);
            const uint32_t instructionCount = (num == 0u) ? 256u : static_cast<uint32_t>(num);
            const uint32_t mpgBytes = instructionCount * 8u;
            if (sizeBytes - pos < mpgBytes)
                break;

            if (m_vu1Code)
            {
                uploadMicroMemory(m_vu1Code, PS2_VU1_CODE_SIZE, destAddr, data + pos, mpgBytes);
                markVU1CodeModified();
            }
            pos += mpgBytes;
            continue;
        }
        else if (opcode == VIF_DIRECT || opcode == VIF_DIRECTHL)
        {
            uint32_t qwCount = imm;
            if (qwCount == 0)
                qwCount = 65536;
            const uint32_t availableQw = (sizeBytes - pos) / 16u;
            const bool truncated = qwCount > availableQw;
            if (qwCount > availableQw)
                qwCount = availableQw;

            { // [tmp] item 4 (2026-12-18): raw DIRECT qwords in the charcreate
              // window. The per-mesh stream's GS-setup words (the viewport /
              // clip registers needed to project the chunk's vertices) are
              // decoded offline from these. Capped at 64 lines.
                static int s_directLines = 0;
                if (v1win && s_directLines < 64)
                {
                    char lbuf[512] = {0};
                    int lo = std::snprintf(lbuf, sizeof lbuf,
                                           "[tmp] V1DIR f=%u hl=%d imm=%u n=%u src=0x%x:",
                                           v1f, (opcode == VIF_DIRECTHL) ? 1 : 0, imm, qwCount,
                                           v1src + pos);
                    for (uint32_t k = 0; k < 8u && k < qwCount; ++k)
                    {
                        uint32_t wv[4] = {0, 0, 0, 0};
                        std::memcpy(wv, data + pos + k * 16u, 16u);
                        lo += std::snprintf(lbuf + lo, sizeof lbuf - (size_t)lo,
                                            " %08x %08x %08x %08x", wv[0], wv[1], wv[2], wv[3]);
                        if (lo >= (int)sizeof lbuf)
                            break;
                    }
                    std::cerr << lbuf << '\n';
                    ++s_directLines;
                }
            }

            if (qwCount > 0)
            {
                const bool directHl = (opcode == VIF_DIRECTHL);
                submitGifPacket(GifPathId::Path2, data + pos, qwCount * 16, true, directHl);

                const uint32_t pendingImageQw = pendingGifImageQwc(data + pos, qwCount * 16u);
                if (pendingImageQw != 0u)
                {
                    m_vif1PendingPath2ImageQwc = pendingImageQw;
                    m_vif1PendingPath2DirectHl = directHl;
                }
            }

            pos += qwCount * 16;
            if (truncated)
            {
                pos = sizeBytes;
                break;
            }
            continue;
        }
        else if ((opcode & 0x60) == 0x60)
        {
            uint8_t vn = (opcode >> 2) & 0x3;
            uint8_t vl = opcode & 0x3;
            const bool maskEnable = (opcode & 0x10u) != 0u;
            int components = vn + 1;
            int bitsPerComponent = 32;
            switch (vl)
            {
            case 0:
                bitsPerComponent = 32;
                break;
            case 1:
                bitsPerComponent = 16;
                break;
            case 2:
                bitsPerComponent = 8;
                break;
            case 3:
                bitsPerComponent = (vn == 3) ? 4 : 16;
                break;
            default:
                break;
            }
            int bitsPerVector = (vl == 3 && vn == 3) ? 16 : (components * bitsPerComponent);
            uint32_t bytesPerVector = (bitsPerVector + 7) / 8;
            // UNPACK semantics: NUM is 8-bit and NUM==0 means 256 vectors (writes).
            const uint32_t writeVectorCount = (num == 0u) ? 256u : static_cast<uint32_t>(num);

            // STCYCL controls write cycles for UNPACK.
            uint32_t cl = vif1_regs.cycle & 0xFFu;
            uint32_t wl = (vif1_regs.cycle >> 8) & 0xFFu;
            if (cl == 0u)
                cl = 1u;
            if (wl == 0u)
                wl = 1u;

            uint32_t sourceVectorCount = writeVectorCount;
            if (cl < wl)
            {
                const uint32_t fullBlocks = writeVectorCount / wl;
                uint32_t remainder = writeVectorCount % wl;
                if (remainder > cl)
                    remainder = cl;
                sourceVectorCount = fullBlocks * cl + remainder;
            }

            uint32_t totalBytes = sourceVectorCount * bytesPerVector;
            totalBytes = (totalBytes + 3) & ~3u;
            { // [tmp] item 4: VIF1 UNPACK trace (charcreate window)
                if (v1win)
                {
                    char wbuf[160];
                    int woff = std::snprintf(wbuf, sizeof wbuf,
                                             "[tmp] V1UNP f=%u cmd=0x%x num=%u vn=%u vl=%u mask=%u bytes=%u imm=0x%x tops=0x%x src=0x%x:",
                                             v1f, cmd, num, vn, vl, maskEnable ? 1u : 0u, totalBytes, imm,
                                             (vif1_regs.tops & 0x3FFu), v1src + pos);
                    for (uint32_t k = 0; k < 4u && pos + k * 4u <= sizeBytes; ++k)
                    {
                        uint32_t wv = 0u;
                        std::memcpy(&wv, data + pos + k * 4u, 4);
                        woff += std::snprintf(wbuf + woff, sizeof wbuf - (size_t)woff, " 0x%x", wv);
                    }
                    std::cerr << wbuf << '\n';
                }
            }

            uint32_t vuAddr = (uint32_t)imm & 0x3FFu;
            if ((imm & 0x8000u) != 0u)
                vuAddr = (vuAddr + (vif1_regs.tops & 0x3FFu)) & 0x3FFu;

            const bool zeroExtend = (imm & 0x4000u) != 0u;

            if (m_vu1Data && totalBytes > 0 && pos + totalBytes <= sizeBytes)
            {
                const uint8_t *srcBase = data + pos;
                uint32_t srcIndex = 0u;
                for (uint32_t writeIndex = 0; writeIndex < writeVectorCount; ++writeIndex)
                {
                    const uint32_t cyclePos = writeIndex % wl;
                    const bool sourceAvailable = (cl >= wl) || (cyclePos < cl);

                    uint32_t destVec = 0;
                    if (cl >= wl)
                    {
                        destVec = (vuAddr + (writeIndex / wl) * cl + cyclePos) & 0x3FFu;
                    }
                    else
                    {
                        destVec = (vuAddr + writeIndex) & 0x3FFu;
                    }

                    uint32_t destOff = destVec * 16u;
                    if (destOff + 16u > PS2_VU1_DATA_SIZE)
                    {
                        if (sourceAvailable && srcIndex < sourceVectorCount)
                            ++srcIndex;
                        continue;
                    }

                    uint32_t lanes[4] = {0u, 0u, 0u, 0u};
                    std::memcpy(lanes, m_vu1Data + destOff, sizeof(lanes));
                    uint32_t decompressed[4] = {lanes[0], lanes[1], lanes[2], lanes[3]};
                    bool decoded = false;

                    const uint8_t *srcVec = nullptr;
                    if (sourceAvailable && srcIndex < sourceVectorCount)
                    {
                        srcVec = srcBase + srcIndex * bytesPerVector;
                        ++srcIndex;
                        decoded = true;
                    }

                    auto extend16 = [&](uint16_t raw) -> uint32_t
                    {
                        if (zeroExtend)
                            return static_cast<uint32_t>(raw);
                        return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(raw)));
                    };

                    auto extend8 = [&](uint8_t raw) -> uint32_t
                    {
                        if (zeroExtend)
                            return static_cast<uint32_t>(raw);
                        return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(raw)));
                    };

                    bool handledFormat = true;
                    if (!decoded)
                    {
                        handledFormat = false;
                    }
                    else if (vl == 0u)
                    {
                        if (components == 1)
                        {
                            uint32_t scalar = 0;
                            std::memcpy(&scalar, srcVec, sizeof(scalar));
                            decompressed[0] = scalar;
                            decompressed[1] = scalar;
                            decompressed[2] = scalar;
                            decompressed[3] = scalar;
                        }
                        else
                        {
                            const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                            for (uint32_t c = 0; c < limit; ++c)
                            {
                                uint32_t scalar = 0;
                                std::memcpy(&scalar, srcVec + c * 4u, sizeof(scalar));
                                decompressed[c] = scalar;
                            }
                        }
                    }
                    else if (vl == 1u)
                    {
                        if (components == 1)
                        {
                            uint16_t raw = 0;
                            std::memcpy(&raw, srcVec, sizeof(raw));
                            const uint32_t scalar = extend16(raw);
                            decompressed[0] = scalar;
                            decompressed[1] = scalar;
                            decompressed[2] = scalar;
                            decompressed[3] = scalar;
                        }
                        else
                        {
                            const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                            for (uint32_t c = 0; c < limit; ++c)
                            {
                                uint16_t raw = 0;
                                std::memcpy(&raw, srcVec + c * 2u, sizeof(raw));
                                decompressed[c] = extend16(raw);
                            }
                        }
                    }
                    else if (vl == 2u)
                    {
                        if (components == 1)
                        {
                            const uint32_t scalar = extend8(srcVec[0]);
                            decompressed[0] = scalar;
                            decompressed[1] = scalar;
                            decompressed[2] = scalar;
                            decompressed[3] = scalar;
                        }
                        else
                        {
                            const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                            for (uint32_t c = 0; c < limit; ++c)
                            {
                                decompressed[c] = extend8(srcVec[c]);
                            }
                        }
                    }
                    else if (vl == 3u && vn == 3u)
                    {
                        // V4-5: packed color-like format in a single 16-bit value.
                        uint16_t packed = 0;
                        std::memcpy(&packed, srcVec, sizeof(packed));
                        decompressed[0] = packed & 0x1Fu;
                        decompressed[1] = (packed >> 5) & 0x1Fu;
                        decompressed[2] = (packed >> 10) & 0x1Fu;
                        decompressed[3] = (packed >> 15) & 0x01u;
                    }
                    else
                    {
                        handledFormat = false;
                    }

                    // Unknown compressed format fallback: preserve legacy raw-copy behavior.
                    if (!handledFormat && decoded && !maskEnable && (vif1_regs.mode == 0u || vif1_regs.mode == 3u))
                    {
                        uint32_t copyBytes = (bytesPerVector < 16u) ? bytesPerVector : 16u;
                        std::memcpy(m_vu1Data + destOff, srcVec, copyBytes);
                        continue;
                    }

                    const bool canAdd = (vl != 3u || vn != 3u);
                    const uint32_t mode = vif1_regs.mode & 3u;
                    const uint32_t colIdx = (cyclePos > 3u) ? 3u : cyclePos;
                    const uint32_t maskCycle = (cyclePos > 3u) ? 3u : cyclePos;

                    for (uint32_t field = 0u; field < 4u; ++field)
                    {
                        uint32_t maskSpec = 0u;
                        if (maskEnable)
                        {
                            const uint32_t shift = ((maskCycle * 4u) + field) * 2u;
                            maskSpec = (vif1_regs.mask >> shift) & 0x3u;
                        }

                        // In fill-write cycles with suspended source reads, treat raw-data selections as row-fill.
                        if (!decoded && maskSpec == 0u)
                            maskSpec = 1u;

                        uint32_t writeVal = lanes[field];
                        if (maskSpec == 0u)
                        {
                            if (handledFormat)
                            {
                                writeVal = decompressed[field];
                                if (canAdd && (mode == 1u || mode == 2u))
                                {
                                    writeVal = writeVal + vif1_regs.row[field];
                                    if (mode == 2u)
                                        vif1_regs.row[field] = writeVal;
                                }
                            }
                        }
                        else if (maskSpec == 1u)
                        {
                            writeVal = vif1_regs.row[field];
                        }
                        else if (maskSpec == 2u)
                        {
                            writeVal = vif1_regs.col[colIdx];
                        }
                        else
                        {
                            continue; // write-protect
                        }

                        lanes[field] = writeVal;
                    }

                    std::memcpy(m_vu1Data + destOff, lanes, sizeof(lanes));
                }
            }
            pos += totalBytes;

            if (pos > sizeBytes)
                break;
            continue;
        }
        else
        {
            continue;
        }
    }
}
