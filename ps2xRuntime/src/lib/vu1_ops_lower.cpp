#include "vu1_interpreter.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <atomic>

namespace ps2xRuntime {

namespace {

inline uint32_t f(uint32_t insn, uint32_t hi, uint32_t lo)
{
    uint32_t w = hi - lo + 1;
    return (insn >> lo) & ((1u << w) - 1u);
}

inline int32_t sext11(uint32_t v)
{
    v &= 0x7FF;
    return (v & 0x400) ? int32_t(v | 0xFFFFF800u) : int32_t(v);
}

}

void VU1Interpreter::execute_lower(uint32_t insn)
{
    uint32_t top = f(insn, 31, 25);
    uint32_t Ft = f(insn, 20, 16);
    uint32_t Fs = f(insn, 15, 11);
    uint32_t Fd = f(insn, 10, 6);
    uint32_t It = Ft & 0xF;
    uint32_t Is = Fs & 0xF;
    uint32_t Id = Fd & 0xF;
    uint32_t dest = f(insn, 24, 21);
    (void)dest;

    auto branch = [&](int32_t off_qw) {
        m_state.branch_pending = true;
        m_state.branch_target_qw = m_state.pc_qw + off_qw;
    };
    auto imm11 = [&]() { return sext11(insn & 0x7FF); };

    switch (top)
    {
    case 0x00:
    {
        int32_t imm = imm11();
        uint32_t addr = uint32_t(int32_t(int16_t(m_state.vi[Is])) + imm);
        uint32_t off = (addr * 16u) & 0x3FF0u;
        std::memcpy(&m_state.vf[Ft], m_state.data + off, 16);
        static std::atomic<uint32_t> lq_log{0};
        if (m_state.pc_qw >= 768 && Ft != 0)
        {
            uint32_t ll = lq_log.fetch_add(1, std::memory_order_relaxed);
            if (ll < 20)
                fprintf(stderr, "[vu1-LQ] pc=0x%x read qw=%u -> vf%u.xyzw=%.3f,%.3f,%.3f,%.3f\n",
                        m_state.pc_qw, (addr & 0x3FF), Ft,
                        m_state.vf[Ft].f[0], m_state.vf[Ft].f[1],
                        m_state.vf[Ft].f[2], m_state.vf[Ft].f[3]);
        }
        return;
    }
    case 0x01:
    {
        int32_t imm = imm11();
        uint32_t addr = uint32_t(int32_t(int16_t(m_state.vi[It])) + imm);
        uint32_t off = (addr * 16u) & 0x3FF0u;
        std::memcpy(m_state.data + off, &m_state.vf[Fs], 16);
        static std::atomic<uint32_t> sq_log{0};
        if (m_state.pc_qw >= 768)
        {
            uint32_t sl = sq_log.fetch_add(1, std::memory_order_relaxed);
            if (sl < 20)
                fprintf(stderr, "[vu1-SQ] pc=0x%x wrote qw=%u vf%u.xyzw=%.3f,%.3f,%.3f,%.3f\n",
                        m_state.pc_qw, (addr & 0x3FF), Fs,
                        m_state.vf[Fs].f[0], m_state.vf[Fs].f[1],
                        m_state.vf[Fs].f[2], m_state.vf[Fs].f[3]);
        }
        return;
    }
    case 0x04:
    {
        int32_t imm = imm11();
        uint32_t addr = uint32_t(int32_t(int16_t(m_state.vi[Is])) + imm);
        uint32_t off = (addr * 16u) & 0x3FF0u;
        uint32_t word;
        std::memcpy(&word, m_state.data + off, 4);
        m_state.vi[It] = uint16_t(word);
        return;
    }
    case 0x05:
    {
        int32_t imm = imm11();
        uint32_t addr = uint32_t(int32_t(int16_t(m_state.vi[It])) + imm);
        uint32_t off = (addr * 16u) & 0x3FF0u;
        uint32_t data = uint32_t(m_state.vi[Is]);
        std::memcpy(m_state.data + off, &data, 4);
        return;
    }
    case 0x08:
    {
        uint32_t imm = ((insn >> 10) & 0x7800) | (insn & 0x7FF);
        m_state.vi[It] = uint16_t(int32_t(int16_t(m_state.vi[Is])) + int32_t(imm));
        return;
    }
    case 0x09:
    {
        uint32_t imm = ((insn >> 10) & 0x7800) | (insn & 0x7FF);
        m_state.vi[It] = uint16_t(int32_t(int16_t(m_state.vi[Is])) - int32_t(imm));
        return;
    }
    case 0x10:
        m_state.vi[1] = (m_state.status_flags & 0xFFF) & (((insn >> 21) & 1) << 11 | (insn & 0x7FF));
        return;
    case 0x11:
    {
        uint16_t imm = uint16_t(((insn >> 21) & 1) << 11 | (insn & 0x7FF));
        m_state.status_flags = uint32_t((imm & 0xFC0) | (m_state.status_flags & 0x3F));
        return;
    }
    case 0x12:
    {
        uint32_t imm = insn & 0xFFFFFF;
        uint32_t combined = (m_state.clip_flags & 0xFFFFFF);
        if (getenv("HALOGEN_VU1_FCAND_HACK"))
            m_state.vi[1] = 1;
        else
            m_state.vi[1] = (combined & imm) ? 1 : 0;
        return;
    }
    case 0x13:
    {
        uint32_t imm = insn & 0xFFFFFF;
        uint32_t hold = (m_state.clip_flags & 0xFFFFFF) | imm;
        m_state.vi[1] = (hold == 0xFFFFFF) ? 1 : 0;
        return;
    }
    case 0x14:
    {
        uint16_t imm = uint16_t(((insn >> 21) & 1) << 11 | (insn & 0x7FF));
        m_state.vi[It] = (uint16_t(m_state.status_flags & 0xFFF) == imm) ? 1 : 0;
        return;
    }
    case 0x15:
    {
        uint16_t imm = uint16_t(((insn >> 21) & 1) << 11 | (insn & 0x7FF));
        m_state.status_flags = uint32_t((imm & 0xFC0) | (m_state.status_flags & 0x3F));
        return;
    }
    case 0x16:
    {
        uint16_t imm = uint16_t(((insn >> 21) & 1) << 11 | (insn & 0x7FF));
        m_state.vi[It] = uint16_t(m_state.status_flags & 0xFFF) & imm;
        return;
    }
    case 0x17:
    {
        uint16_t imm = uint16_t(((insn >> 21) & 1) << 11 | (insn & 0x7FF));
        m_state.vi[It] = uint16_t(m_state.status_flags & 0xFFF) | imm;
        return;
    }
    case 0x18: m_state.vi[It] = ((m_state.mac_flags & 0xFFFF) == m_state.vi[Is]) ? 1 : 0; return;
    case 0x1A: m_state.vi[It] = m_state.vi[Is] & uint16_t(m_state.mac_flags & 0xFFFF); return;
    case 0x1B: m_state.vi[It] = m_state.vi[Is] | uint16_t(m_state.mac_flags & 0xFFFF); return;
    case 0x1C: m_state.vi[It] = uint16_t(m_state.clip_flags & 0xFFF); return;

    case 0x20: branch(imm11()); return;
    case 0x21: m_state.vi[It] = uint16_t(m_state.pc_qw + 2); branch(imm11()); return;
    case 0x24: m_state.branch_pending = true; m_state.branch_target_qw = m_state.vi[Is]; return;
    case 0x25: m_state.vi[It] = uint16_t(m_state.pc_qw + 2);
               m_state.branch_pending = true; m_state.branch_target_qw = m_state.vi[Is]; return;
    case 0x28: if (m_state.vi[Is] == m_state.vi[It]) branch(imm11()); return;
    case 0x29: if (m_state.vi[Is] != m_state.vi[It]) branch(imm11()); return;
    case 0x2C: if (int16_t(m_state.vi[Is]) < 0) branch(imm11()); return;
    case 0x2D: if (int16_t(m_state.vi[Is]) > 0) branch(imm11()); return;
    case 0x2E: if (int16_t(m_state.vi[Is]) <= 0) branch(imm11()); return;
    case 0x2F: if (int16_t(m_state.vi[Is]) >= 0) branch(imm11()); return;
    default: break;
    }

    if (top != 0x40) return;

    uint32_t sub = f(insn, 5, 0);
    uint32_t sub10 = f(insn, 10, 6);

    if (sub == 0x30) { m_state.vi[Id] = uint16_t(int16_t(m_state.vi[Is]) + int16_t(m_state.vi[It])); return; }
    if (sub == 0x31) { m_state.vi[Id] = uint16_t(int16_t(m_state.vi[Is]) - int16_t(m_state.vi[It])); return; }
    if (sub == 0x32) { m_state.vi[It] = uint16_t(int16_t(m_state.vi[Is]) + sext11(insn & 0x7FF)); return; }
    if (sub == 0x34) { m_state.vi[Id] = m_state.vi[Is] & m_state.vi[It]; return; }
    if (sub == 0x35) { m_state.vi[Id] = m_state.vi[Is] | m_state.vi[It]; return; }

    uint32_t Fsf = f(insn, 22, 21);
    uint32_t Ftf = f(insn, 24, 23);
    uint32_t xyzw = dest;
    auto write_xyzw = [&](uint32_t reg, uint32_t val_bits) {
        if (xyzw & 8) m_state.vf[reg].u[0] = val_bits;
        if (xyzw & 4) m_state.vf[reg].u[1] = val_bits;
        if (xyzw & 2) m_state.vf[reg].u[2] = val_bits;
        if (xyzw & 1) m_state.vf[reg].u[3] = val_bits;
    };

    if (sub == 0x3C)
    {
        switch (sub10)
        {
        case 0x0C: m_state.vf[Ft] = m_state.vf[Fs]; return;
        case 0x0D:
        {
            uint32_t addr = m_state.vi[Is];
            std::memcpy(&m_state.vf[Ft], m_state.data + ((addr * 16u) & 0x3FF0u), 16);
            m_state.vi[Is] = uint16_t(addr + 1);
            return;
        }
        case 0x0E:
        {
            float fs_v = m_state.vf[Fs].f[Fsf];
            float ft_v = m_state.vf[Ft].f[Ftf];
            if (ft_v == 0.0f)
                m_state.q_reg = (fs_v == 0.0f) ? 0.0f : (fs_v < 0.0f ? -1e30f : 1e30f);
            else
                m_state.q_reg = fs_v / ft_v;
            return;
        }
        case 0x0F: m_state.vi[It] = uint16_t(m_state.vf[Fs].u[Fsf] & 0xFFFF); return;
        case 0x10:
        {
            uint32_t r_bits;
            std::memcpy(&r_bits, &m_state.r_reg, 4);
            uint32_t cur = 0x3F800000u | (r_bits & 0x007FFFFFu);
            uint32_t lfsr = (r_bits >> 22) ^ (r_bits >> 25);
            r_bits = ((r_bits << 1) & 0x007FFFFEu) | (lfsr & 1);
            std::memcpy(&m_state.r_reg, &r_bits, 4);
            write_xyzw(Ft, cur);
            return;
        }
        case 0x19: m_state.vf[Ft].f[0] = m_state.p_reg; return;
        case 0x1A: m_state.vi[It] = uint16_t(m_state.vif1_tops); return;
        case 0x1B: do_xgkick(m_state.vi[Is]); return;
        default: return;
        }
    }
    if (sub == 0x3D)
    {
        switch (sub10)
        {
        case 0x0C:
        {
            VUVec r;
            r.f[0] = m_state.vf[Fs].f[3];
            r.f[1] = m_state.vf[Fs].f[0];
            r.f[2] = m_state.vf[Fs].f[1];
            r.f[3] = m_state.vf[Fs].f[2];
            m_state.vf[Ft] = r;
            return;
        }
        case 0x0D:
        {
            uint32_t addr = m_state.vi[It];
            std::memcpy(m_state.data + ((addr * 16u) & 0x3FF0u), &m_state.vf[Fs], 16);
            m_state.vi[It] = uint16_t(addr + 1);
            static std::atomic<uint32_t> sqi_log{0};
            uint32_t sl = sqi_log.fetch_add(1, std::memory_order_relaxed);
            if (sl < 20)
                fprintf(stderr, "[vu1-SQI] wrote qw=%u vf%u.xyzw=%.3f,%.3f,%.3f,%.3f  vi%u->qw%u\n",
                        (addr & 0x3FF), Fs,
                        m_state.vf[Fs].f[0], m_state.vf[Fs].f[1],
                        m_state.vf[Fs].f[2], m_state.vf[Fs].f[3],
                        It, (uint16_t(addr + 1) & 0x3FF));
            return;
        }
        case 0x0E:
        {
            float ft_v = m_state.vf[Ft].f[Ftf];
            m_state.q_reg = std::sqrt(std::fabs(ft_v));
            return;
        }
        case 0x0F: m_state.vf[Ft].u[0] = uint32_t(int16_t(m_state.vi[Is])); return;
        case 0x10:
        {
            uint32_t r_bits;
            std::memcpy(&r_bits, &m_state.r_reg, 4);
            uint32_t val = 0x3F800000u | (r_bits & 0x007FFFFFu);
            write_xyzw(Ft, val);
            return;
        }
        case 0x1A: m_state.vi[It] = uint16_t(m_state.vif1_itops); return;
        default: return;
        }
    }
    if (sub == 0x3E)
    {
        switch (sub10)
        {
        case 0x0D:
        {
            uint32_t addr = m_state.vi[Is] - 1;
            std::memcpy(&m_state.vf[Ft], m_state.data + ((addr * 16u) & 0x3FF0u), 16);
            m_state.vi[Is] = uint16_t(addr);
            return;
        }
        case 0x0E:
        {
            float fs_v = m_state.vf[Fs].f[Fsf];
            float ft_v = m_state.vf[Ft].f[Ftf];
            float sq = std::sqrt(std::fabs(ft_v));
            m_state.q_reg = (sq == 0.0f) ? (fs_v < 0.0f ? -1e30f : 1e30f) : fs_v / sq;
            return;
        }
        case 0x0F:
        {
            uint32_t addr = m_state.vi[Is];
            uint32_t word;
            std::memcpy(&word, m_state.data + ((addr * 16u) & 0x3FF0u), 4);
            m_state.vi[It] = uint16_t(word);
            return;
        }
        case 0x10:
        {
            uint32_t fs_u = m_state.vf[Fs].u[Fsf];
            uint32_t r_bits = 0x3F800000u | (fs_u & 0x007FFFFFu);
            std::memcpy(&m_state.r_reg, &r_bits, 4);
            return;
        }
        default: return;
        }
    }
    if (sub == 0x3F)
    {
        switch (sub10)
        {
        case 0x0D:
        {
            uint32_t addr = m_state.vi[It] - 1;
            std::memcpy(m_state.data + ((addr * 16u) & 0x3FF0u), &m_state.vf[Fs], 16);
            m_state.vi[It] = uint16_t(addr);
            return;
        }
        case 0x0E: return;
        case 0x0F:
        {
            uint32_t addr = m_state.vi[It];
            uint32_t data = uint32_t(m_state.vi[Is]);
            std::memcpy(m_state.data + ((addr * 16u) & 0x3FF0u), &data, 4);
            return;
        }
        case 0x10:
        {
            uint32_t fs_u = m_state.vf[Fs].u[Fsf];
            uint32_t r_bits;
            std::memcpy(&r_bits, &m_state.r_reg, 4);
            r_bits = 0x3F800000u | ((r_bits ^ fs_u) & 0x007FFFFFu);
            std::memcpy(&m_state.r_reg, &r_bits, 4);
            return;
        }
        case 0x1E: return;
        default: return;
        }
    }
}

}
