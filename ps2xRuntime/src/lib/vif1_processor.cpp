#include "vif1_processor.h"
#include "vu1_interpreter.h"
#include "ps2_stubs.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ps2xRuntime {

VIF1Processor::VIF1Processor(VU1Interpreter *vu1) : m_vu1(vu1) { reset(); }

void VIF1Processor::reset()
{
    m_state = VIF1ProcessorState{};
}

void VIF1Processor::process(const uint8_t *data, uint32_t bytes)
{
    if (!data || bytes < 4) return;
    uint32_t pos = 0;
    while (pos + 4 <= bytes)
    {
        uint32_t vifcode;
        std::memcpy(&vifcode, data + pos, 4);
        pos += 4;

        uint8_t cmd = (vifcode >> 24) & 0x7F;
        m_vifcodes_seen.fetch_add(1, std::memory_order_relaxed);
        m_cmd_hist[cmd].fetch_add(1, std::memory_order_relaxed);

        uint32_t consumed = handle_vifcode(vifcode, data + pos, bytes - pos);
        pos += consumed;

        uint32_t align_pad = (4u - (pos & 3u)) & 3u;
        if (pos + align_pad > bytes) break;
        pos += align_pad;
    }
}

uint32_t VIF1Processor::handle_vifcode(uint32_t vifcode, const uint8_t *payload, uint32_t remaining)
{
    uint16_t immediate = uint16_t(vifcode & 0xFFFF);
    uint16_t num = uint16_t((vifcode >> 16) & 0xFF);
    uint8_t cmd = (vifcode >> 24) & 0x7F;
    if (num == 0) num = 256;

    switch (cmd)
    {
    case 0x00: // NOP
        return 0;
    case 0x01: // STCYCL
        m_state.cycle_cl = immediate & 0xFF;
        m_state.cycle_wl = (immediate >> 8) & 0xFF;
        return 0;
    case 0x02: // OFFSET
        m_state.ofst = immediate & 0x3FF;
        return 0;
    case 0x03: // BASE
        m_state.base = immediate & 0x3FF;
        return 0;
    case 0x04: // ITOP
        m_state.itops = immediate & 0x3FF;
        return 0;
    case 0x05: // STMOD
        m_state.mode = immediate & 0x3;
        return 0;
    case 0x06: // MSKPATH3
        return 0;
    case 0x07: // MARK
        m_state.mark = immediate;
        return 0;
    case 0x10: case 0x11: case 0x13: // FLUSHE / FLUSH / FLUSHA
        return 0;
    case 0x14: // MSCAL
    {
        static std::atomic<uint32_t> mscal_raw_log{0};
        uint32_t ml = mscal_raw_log.fetch_add(1, std::memory_order_relaxed);
        if (ml < 5)
            fprintf(stderr, "[vif1-mscal-raw] vifcode=0x%08x immediate=%u\n", vifcode, immediate);
        handle_mscal(immediate);
        return 0;
    }
    case 0x15: // MSCALF
        handle_mscal(immediate);
        return 0;
    case 0x17: // MSCNT
        return 0;
    case 0x20: // STMASK
    {
        if (remaining < 4) return remaining;
        uint32_t m;
        std::memcpy(&m, payload, 4);
        m_state.mask = m;
        return 4;
    }
    case 0x30: // STROW
    {
        if (remaining < 16) return remaining;
        std::memcpy(m_state.row, payload, 16);
        return 16;
    }
    case 0x31: // STCOL
    {
        if (remaining < 16) return remaining;
        std::memcpy(m_state.col, payload, 16);
        return 16;
    }
    case 0x4A: // MPG
        return handle_mpg(immediate, num, payload, remaining);
    case 0x50: // DIRECT
        return handle_direct(immediate, payload, remaining, false);
    case 0x51: // DIRECTHL
        return handle_direct(immediate, payload, remaining, true);
    default:
        if ((cmd & 0x60) >= 0x40)
            return handle_unpack(cmd, immediate, num, payload, remaining);
        return 0;
    }
}

uint32_t VIF1Processor::handle_mpg(uint16_t immediate, uint16_t num, const uint8_t *payload, uint32_t remaining)
{
    uint32_t bytes = uint32_t(num) * 8u;
    if (bytes > remaining) bytes = remaining & ~3u;
    if (m_vu1)
    {
        auto *code = m_vu1->state().code;
        if (code)
        {
            uint32_t dest_qw = immediate;
            uint32_t dest_off = (dest_qw * 8u) & 0x3FFFu;
            uint32_t copy = bytes;
            if (dest_off + copy > 0x4000u) copy = 0x4000u - dest_off;
            std::memcpy(code + dest_off, payload, copy);
            static std::atomic<uint32_t> mpg_log{0};
            uint32_t ml = mpg_log.fetch_add(1, std::memory_order_relaxed);
            if (ml < 30)
                fprintf(stderr, "[vif1-mpg] dest_qw=%u bytes=%u num=%u\n", dest_qw, copy, num);
        }
    }
    return bytes;
}

uint32_t VIF1Processor::handle_unpack(uint8_t cmd, uint16_t immediate, uint16_t num, const uint8_t *payload, uint32_t remaining)
{
    static const uint8_t gsize_table[16] = {
        4, 2, 1, 2,
        8, 4, 2, 2,
        12, 6, 3, 2,
        16, 8, 4, 2,
    };
    uint32_t vn = (cmd >> 2) & 0x3;
    uint32_t vl = cmd & 0x3;
    uint32_t bytes_per_elem = gsize_table[cmd & 0x0F];
    uint32_t comps = vn + 1;
    uint32_t bytes_per_comp = bytes_per_elem / comps;
    if (vl == 3) { comps = 1; bytes_per_comp = 2; }

    uint32_t wl = m_state.cycle_wl ? m_state.cycle_wl : 4;
    uint32_t cl = m_state.cycle_cl ? m_state.cycle_cl : 4;
    uint32_t source_elems;
    if (cl >= wl)
        source_elems = num;
    else
    {
        uint32_t full_cycles = num / wl;
        uint32_t rem = num % wl;
        source_elems = full_cycles * cl + (rem < cl ? rem : cl);
    }
    uint32_t total_bytes = source_elems * bytes_per_elem;
    total_bytes = (total_bytes + 3u) & ~3u;
    if (total_bytes > remaining) total_bytes = remaining & ~3u;

    if (m_vu1)
    {
        auto *dmem = m_vu1->state().data;
        if (dmem)
        {
            uint16_t addr = immediate & 0x3FF;
            bool flag = (immediate & 0x8000) != 0;
            uint32_t base_qw = flag ? (m_state.tops + addr) & 0x3FF : addr;
            uint32_t dest_off = (base_qw * 16u) & 0x3FFFu;

            static std::atomic<uint32_t> unpack_log{0};
            uint32_t ul = unpack_log.fetch_add(1, std::memory_order_relaxed);
            if (ul < 60 && (base_qw & 0x3FF) < 100)
            {
                fprintf(stderr, "[vif1-UNPACK] cmd=0x%02x num=%u vn=%u vl=%u -> qw=%u first-pl:",
                        cmd, num, vn, vl, (base_qw & 0x3FF));
                for (int i = 0; i < 16 && uint32_t(i) < total_bytes; ++i)
                    fprintf(stderr, " %02x", payload[i]);
                fprintf(stderr, "\n");
            }
            for (uint32_t i = 0; i < num; ++i)
            {
                uint8_t elem_bytes[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
                uint32_t src_off = i * bytes_per_elem;
                if (src_off + bytes_per_elem > total_bytes) break;
                if (vl == 3)
                {
                    uint16_t px;
                    std::memcpy(&px, payload + src_off, 2);
                    uint32_t r = (px & 0x1F) << 3;
                    uint32_t g = ((px >> 5) & 0x1F) << 3;
                    uint32_t b = ((px >> 10) & 0x1F) << 3;
                    uint32_t a = ((px >> 15) & 0x1) << 7;
                    std::memcpy(elem_bytes + 0, &r, 4);
                    std::memcpy(elem_bytes + 4, &g, 4);
                    std::memcpy(elem_bytes + 8, &b, 4);
                    std::memcpy(elem_bytes + 12, &a, 4);
                }
                else for (uint32_t c = 0; c < comps; ++c)
                {
                    const uint8_t *sp = payload + src_off + c * bytes_per_comp;
                    if (vl == 0)
                    {
                        std::memcpy(elem_bytes + c * 4, sp, 4);
                    }
                    else if (vl == 1)
                    {
                        int16_t v;
                        std::memcpy(&v, sp, 2);
                        int32_t ext = int32_t(v);
                        std::memcpy(elem_bytes + c * 4, &ext, 4);
                    }
                    else if (vl == 2)
                    {
                        int8_t v = int8_t(*sp);
                        int32_t ext = int32_t(v);
                        std::memcpy(elem_bytes + c * 4, &ext, 4);
                    }
                }
                uint32_t off = (dest_off + i * 16u) & 0x3FF0u;
                std::memcpy(dmem + off, elem_bytes, 16);
            }
        }
    }
    return total_bytes;
}

uint32_t VIF1Processor::handle_direct(uint16_t immediate, const uint8_t *payload, uint32_t remaining, bool /*hl*/)
{
    uint32_t qwc = immediate;
    if (qwc == 0) qwc = 65536;
    uint32_t bytes = qwc * 16u;
    if (bytes > remaining) bytes = remaining & ~15u;
    if (bytes > 0 && ps2_stubs::g_halogenGsTransfer)
        ps2_stubs::g_halogenGsTransfer(1, payload, bytes);
    return bytes;
}

void VIF1Processor::handle_mscal(uint16_t immediate)
{
    if (!m_vu1) return;
    uint32_t old_tops = m_state.tops;
    if (m_state.double_buffer_toggle)
    {
        m_state.tops = m_state.base;
        m_state.double_buffer_toggle = false;
    }
    else
    {
        m_state.tops = m_state.base + m_state.ofst;
        m_state.double_buffer_toggle = true;
    }
    if (m_vu1)
    {
        m_vu1->state().vif1_tops = old_tops;
        m_vu1->state().vif1_itops = m_state.itops;
        m_vu1->state().vif1_base = m_state.base;
        m_vu1->state().vif1_ofst = m_state.ofst;
    }
    static std::atomic<uint32_t> mscal_log{0};
    uint32_t ml = mscal_log.fetch_add(1, std::memory_order_relaxed);
    uint16_t final_pc = immediate;
    if (const char *ov = getenv("HALOGEN_VU1_MSCAL_OFFSET"))
        final_pc = uint16_t(immediate + uint16_t(atoi(ov)));
    if (ml < 5)
        fprintf(stderr, "[vif1-mscal] kick_qw=%u (final=%u) top=%u tops=%u base=%u ofst=%u\n",
                immediate, final_pc, old_tops, m_state.tops, m_state.base, m_state.ofst);
    m_vu1->kick(final_pc);
}

void VIF1Processor::dump_cmd_histogram() const
{
    const char *names[128] = {};
    names[0x00] = "NOP";  names[0x01] = "STCYCL"; names[0x02] = "OFFSET"; names[0x03] = "BASE";
    names[0x04] = "ITOP"; names[0x05] = "STMOD";  names[0x06] = "MSKPATH3"; names[0x07] = "MARK";
    names[0x10] = "FLUSHE"; names[0x11] = "FLUSH"; names[0x13] = "FLUSHA";
    names[0x14] = "MSCAL"; names[0x15] = "MSCALF"; names[0x17] = "MSCNT";
    names[0x20] = "STMASK"; names[0x30] = "STROW"; names[0x31] = "STCOL";
    names[0x4A] = "MPG";  names[0x50] = "DIRECT"; names[0x51] = "DIRECTHL";
    for (uint32_t c = 0; c < 128; ++c)
    {
        uint64_t n = m_cmd_hist[c].load(std::memory_order_relaxed);
        if (n == 0) continue;
        const char *nm = names[c];
        if (!nm && (c & 0x60) >= 0x40) nm = "UNPACK";
        if (!nm) nm = "???";
        fprintf(stderr, "[vif1-hist] CMD=0x%02x %-10s count=%llu\n", c, nm, (unsigned long long)n);
    }
}

}
