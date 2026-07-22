#include "vu1_interpreter.h"
#include "ps2_memory.h"
#include "ps2_stubs.h"

#include <cstring>
#include <cstdio>

namespace ps2xRuntime {

VU1Interpreter::VU1Interpreter()
{
    m_code_mem = new uint8_t[16384]();
    m_data_mem = new uint8_t[16384]();
    reset();
    attach_memory(m_code_mem, m_data_mem);
}

VU1Interpreter::~VU1Interpreter()
{
    delete[] m_code_mem;
    delete[] m_data_mem;
}

void VU1Interpreter::reset()
{
    m_state = VU1State{};
    m_state.r_reg = 0.5f;
}

void VU1Interpreter::attach_memory(uint8_t *code_mem, uint8_t *data_mem)
{
    m_state.code = code_mem;
    m_state.data = data_mem;
}

void VU1Interpreter::kick(uint32_t start_addr_qw)
{
    if (!m_state.code || !m_state.data) return;

    {
        static std::atomic<uint32_t> kick_dump{0};
        uint32_t kd = kick_dump.fetch_add(1, std::memory_order_relaxed);
        if (kd < 3)
        {
            fprintf(stderr, "[vu1-kick#%u] data-mem @qw=1: ", kd);
            for (int i = 0; i < 32; ++i) fprintf(stderr, "%02x ", m_state.data[16 + i]);
            fprintf(stderr, "\n[vu1-kick#%u] data-mem @qw=75: ", kd);
            for (int i = 0; i < 16; ++i) fprintf(stderr, "%02x ", m_state.data[75 * 16 + i]);
            fprintf(stderr, "\n");
        }
    }

    static const char *hack_env = std::getenv("HALOGEN_VU1_AUTOXGKICK");
    if (hack_env && *hack_env != '0')
    {
        for (uint32_t base = 0; base < 0x3F00; base += 16)
        {
            uint64_t tagLo;
            std::memcpy(&tagLo, m_state.data + base, 8);
            uint32_t nloop = uint32_t(tagLo & 0x7FFF);
            uint32_t flg = uint32_t((tagLo >> 58) & 0x3);
            uint32_t nreg = uint32_t((tagLo >> 60) & 0xF);
            bool eop = (tagLo >> 15) & 1;
            if (nloop == 0 || nloop > 1024 || flg == 3) continue;
            uint32_t qwPerLoop = (flg == 0) ? (nreg == 0 ? 16 : nreg)
                               : (flg == 1) ? ((nreg == 0 ? 16 : nreg) + 1) / 2
                               : 1;
            uint32_t payload_qw = nloop * qwPerLoop;
            uint32_t total_bytes = (1 + payload_qw) * 16;
            if (base + total_bytes > 0x4000) continue;
            do_xgkick(base / 16);
            if (eop) break;
        }
        return;
    }

    m_state.pc_qw = start_addr_qw;
    m_state.next_pc_qw = start_addr_qw + 1;
    m_state.branch_pending = false;
    m_state.running = true;
    run_until_halt();
}

void VU1Interpreter::run_until_halt()
{
    if (!m_state.code) return;
    const uint32_t max_iters = 200000;
    uint32_t iter = 0;
    while (m_state.running && iter < max_iters)
    {
        uint32_t off = (m_state.pc_qw * 8u) & 0x3FFFu;
        uint32_t lower, upper;
        std::memcpy(&lower, m_state.code + off, 4);
        std::memcpy(&upper, m_state.code + off + 4, 4);

        bool i_bit = (upper & 0x80000000u) != 0;
        bool e_bit = (upper & 0x40000000u) != 0;

        if (i_bit)
        {
            std::memcpy(&m_state.i_reg, &lower, 4);
            execute_upper(upper);
        }
        else
        {
            execute_pair(upper, lower);
        }

        m_executed.fetch_add(1, std::memory_order_relaxed);

        if (m_state.branch_pending)
        {
            uint32_t after_delay = m_state.next_pc_qw;
            m_state.pc_qw = after_delay;
            m_state.next_pc_qw = after_delay + 1;
        }
        else
        {
            m_state.pc_qw = m_state.next_pc_qw;
            m_state.next_pc_qw = m_state.pc_qw + 1;
        }

        if (e_bit)
        {
            uint32_t post_off = (m_state.pc_qw * 8u) & 0x3FFFu;
            uint32_t plow, pup;
            std::memcpy(&plow, m_state.code + post_off, 4);
            std::memcpy(&pup, m_state.code + post_off + 4, 4);
            execute_pair(pup, plow);
            m_state.running = false;
            break;
        }

        if (m_state.branch_pending)
        {
            m_state.pc_qw = m_state.branch_target_qw;
            m_state.next_pc_qw = m_state.branch_target_qw + 1;
            m_state.branch_pending = false;
        }
        ++iter;
    }
    if (iter >= max_iters)
    {
        static std::atomic<uint32_t> runaway_log{0};
        uint32_t rl = runaway_log.fetch_add(1, std::memory_order_relaxed);
        if (rl < 3)
        {
            fprintf(stderr, "[vu1] runaway pc=0x%x — last 8 insn pairs (pc:upper/lower):\n", m_state.pc_qw);
            for (int i = -4; i <= 3; ++i)
            {
                int32_t p = int32_t(m_state.pc_qw) + i;
                if (p < 0 || p >= 0x800) continue;
                uint32_t off = uint32_t(p * 8) & 0x3FFFu;
                uint32_t lo, up;
                std::memcpy(&lo, m_state.code + off, 4);
                std::memcpy(&up, m_state.code + off + 4, 4);
                uint32_t l_top = (lo >> 25) & 0x7F;
                uint32_t u_top = (up >> 26) & 0x3F;
                fprintf(stderr, "  pc=0x%03x  U=0x%08x[op=0x%02x]  L=0x%08x[top=0x%02x]\n",
                        p, up, u_top, lo, l_top);
            }
        }
        m_state.running = false;
    }
}

void VU1Interpreter::execute_pair(uint32_t upper, uint32_t lower)
{
    execute_upper(upper);
    execute_lower(lower);
}

void VU1Interpreter::do_xgkick(uint32_t src_qw_addr)
{
    if (!m_state.data) return;
    uint32_t off = (src_qw_addr * 16u) & 0x3FFFu;
    const uint8_t *pkt = m_state.data + off;
    uint32_t remaining = 0x4000u - off;
    uint32_t scan = 0;
    while (scan + 16 <= remaining)
    {
        uint64_t tagLo;
        std::memcpy(&tagLo, pkt + scan, 8);
        uint32_t nloop = uint32_t(tagLo & 0x7FFF);
        uint32_t flg = uint32_t((tagLo >> 58) & 0x3);
        uint32_t nreg = uint32_t((tagLo >> 60) & 0xF);
        if (nreg == 0) nreg = 16;
        scan += 16;
        uint32_t payload_qw = 0;
        if (flg == 0) payload_qw = nloop * nreg;
        else if (flg == 1) payload_qw = nloop * ((nreg + 1) / 2);
        else payload_qw = nloop;
        scan += payload_qw * 16;
        bool eop = (tagLo >> 15) & 1;
        if (eop) break;
    }
    if (scan > remaining) scan = remaining;
    if (ps2_stubs::g_halogenGsTransfer && scan > 0)
        ps2_stubs::g_halogenGsTransfer(1, pkt, scan);
    uint64_t n = m_xgkicks.fetch_add(1, std::memory_order_relaxed);
    if (n < 5)
    {
        fprintf(stderr, "[vu1-xgkick#%llu] src=0x%x bytes=%u first-32:\n  ", (unsigned long long)n, src_qw_addr, scan);
        uint32_t show = scan < 32 ? scan : 32;
        for (uint32_t i = 0; i < show; ++i)
        {
            fprintf(stderr, "%02x ", pkt[i]);
            if ((i & 15) == 15) fprintf(stderr, "\n  ");
        }
        fprintf(stderr, "\n");
    }
}

}
