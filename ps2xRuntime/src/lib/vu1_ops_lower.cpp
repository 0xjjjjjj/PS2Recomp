#include "vu1_interpreter.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <atomic>

namespace ps2xRuntime {

namespace {

inline uint32_t lfield(uint32_t insn, uint32_t hi, uint32_t lo)
{
    uint32_t width = hi - lo + 1;
    return (insn >> lo) & ((1u << width) - 1u);
}

inline int16_t sext11(uint32_t v)
{
    v &= 0x7FF;
    if (v & 0x400) v |= ~0x7FFu;
    return int16_t(v);
}

inline int16_t sext5(uint32_t v)
{
    v &= 0x1F;
    if (v & 0x10) v |= ~0x1Fu;
    return int16_t(v);
}

}

void VU1Interpreter::execute_lower(uint32_t insn)
{
    uint32_t top = lfield(insn, 31, 25);
    uint32_t sub = lfield(insn, 5, 0);
    uint32_t sub11 = lfield(insn, 10, 0);
    uint32_t it = lfield(insn, 20, 16);
    uint32_t is = lfield(insn, 15, 11);
    uint32_t id = lfield(insn, 10, 6);
    uint32_t dest = lfield(insn, 24, 21);
    (void)dest;
    (void)sub;

    if (top == 0x00 && sub11 == 0 && it == 0 && is == 0 && id == 0)
        return;

    if (top == 0x02)
    {
        int16_t imm = sext5(lfield(insn, 25, 21) | (lfield(insn, 20, 16) & 0));
        int16_t simm = sext11((insn >> 6) & 0x7FF);
        uint16_t new_val = uint16_t(int32_t(m_state.vi[is & 0xF]) + int32_t(simm));
        m_state.vi[it & 0xF] = new_val;
        (void)imm;
        return;
    }

    if (top == 0x04)
    {
        uint32_t addr = m_state.vi[is & 0xF];
        uint32_t off = (addr * 16u) & 0x3FF0u;
        VUVec v{};
        std::memcpy(&v, m_state.data + off, 16);
        m_state.vf[it] = v;
        return;
    }
    if (top == 0x05)
    {
        uint32_t addr = m_state.vi[it & 0xF];
        uint32_t off = (addr * 16u) & 0x3FF0u;
        std::memcpy(m_state.data + off, &m_state.vf[is], 16);
        return;
    }

    if (top == 0x08)
    {
        int16_t imm = sext11((insn >> 6) & 0x7FF);
        uint32_t addr = m_state.vi[is & 0xF] + uint32_t(int32_t(imm));
        uint32_t off = (addr * 16u) & 0x3FF0u;
        std::memcpy(&m_state.vf[it], m_state.data + off, 16);
        return;
    }
    if (top == 0x09)
    {
        int16_t imm = sext11((insn >> 6) & 0x7FF);
        uint32_t addr = m_state.vi[it & 0xF] + uint32_t(int32_t(imm));
        uint32_t off = (addr * 16u) & 0x3FF0u;
        std::memcpy(m_state.data + off, &m_state.vf[is], 16);
        return;
    }
    if (top == 0x0A)
    {
        int16_t imm = sext11((insn >> 6) & 0x7FF);
        uint32_t addr = m_state.vi[is & 0xF] + uint32_t(int32_t(imm));
        uint32_t off = (addr * 4u) & 0x3FFCu;
        uint32_t data;
        std::memcpy(&data, m_state.data + off, 4);
        m_state.vi[it & 0xF] = uint16_t(data);
        return;
    }
    if (top == 0x0B)
    {
        int16_t imm = sext11((insn >> 6) & 0x7FF);
        uint32_t addr = m_state.vi[it & 0xF] + uint32_t(int32_t(imm));
        uint32_t off = (addr * 4u) & 0x3FFCu;
        uint32_t data = uint32_t(m_state.vi[is & 0xF]);
        std::memcpy(m_state.data + off, &data, 4);
        return;
    }

    if (top == 0x10)
    {
        int32_t off = int32_t(int16_t((insn & 0x7FF) << 5)) >> 5;
        m_state.branch_pending = true;
        m_state.branch_target_qw = m_state.pc_qw + 1 + off;
        return;
    }
    if (top == 0x11)
    {
        int32_t off = int32_t(int16_t((insn & 0x7FF) << 5)) >> 5;
        m_state.vi[1] = uint16_t(m_state.pc_qw + 2);
        m_state.branch_pending = true;
        m_state.branch_target_qw = m_state.pc_qw + 1 + off;
        return;
    }

    if (top == 0x14 || top == 0x15 || top == 0x16 || top == 0x17 ||
        top == 0x18 || top == 0x19)
    {
        int32_t off = int32_t(int16_t((insn & 0x7FF) << 5)) >> 5;
        int32_t a = int32_t(int16_t(m_state.vi[is & 0xF]));
        int32_t b = int32_t(int16_t(m_state.vi[it & 0xF]));
        bool take = false;
        switch (top)
        {
        case 0x14: take = (a == 0); break;
        case 0x15: take = (a >= 0); break;
        case 0x16: take = (a > 0);  break;
        case 0x17: take = (a != 0); break;
        case 0x18: take = (a <= 0); break;
        case 0x19: take = (a < 0);  break;
        }
        (void)b;
        if (take)
        {
            m_state.branch_pending = true;
            m_state.branch_target_qw = m_state.pc_qw + 1 + off;
        }
        return;
    }
    if (top == 0x1A || top == 0x1B)
    {
        int32_t off = int32_t(int16_t((insn & 0x7FF) << 5)) >> 5;
        int32_t a = int32_t(int16_t(m_state.vi[is & 0xF]));
        int32_t b = int32_t(int16_t(m_state.vi[it & 0xF]));
        bool take = (top == 0x1A) ? (a == b) : (a != b);
        if (take)
        {
            m_state.branch_pending = true;
            m_state.branch_target_qw = m_state.pc_qw + 1 + off;
        }
        return;
    }

    if (top == 0x40)
    {
        if (sub11 == 0x6FC)
        {
            do_xgkick(m_state.vi[is & 0xF]);
            return;
        }
        uint32_t sub_op = insn & 0x3F;
        uint32_t sub10 = (insn >> 6) & 0x1F;
        if (sub_op == 0x30 && sub10 == 0x1F)
        {
            do_xgkick(m_state.vi[is & 0xF]);
            return;
        }
        if (sub_op == 0x30 && sub10 == 0x0C)
        {
            uint32_t addr = m_state.vi[is & 0xF];
            uint32_t off = (addr * 16u) & 0x3FF0u;
            std::memcpy(&m_state.vf[it], m_state.data + off, 16);
            m_state.vi[is & 0xF] = uint16_t(addr + 1);
            return;
        }
        if (sub_op == 0x30 && sub10 == 0x0D)
        {
            uint32_t addr = m_state.vi[is & 0xF] - 1;
            uint32_t off = (addr * 16u) & 0x3FF0u;
            std::memcpy(&m_state.vf[it], m_state.data + off, 16);
            m_state.vi[is & 0xF] = uint16_t(addr);
            return;
        }
        if (sub_op == 0x31 && sub10 == 0x0C)
        {
            uint32_t addr = m_state.vi[it & 0xF];
            uint32_t off = (addr * 16u) & 0x3FF0u;
            std::memcpy(m_state.data + off, &m_state.vf[is], 16);
            m_state.vi[it & 0xF] = uint16_t(addr + 1);
            return;
        }
        if (sub_op == 0x31 && sub10 == 0x0D)
        {
            uint32_t addr = m_state.vi[it & 0xF] - 1;
            uint32_t off = (addr * 16u) & 0x3FF0u;
            std::memcpy(m_state.data + off, &m_state.vf[is], 16);
            m_state.vi[it & 0xF] = uint16_t(addr);
            return;
        }
        if (sub_op == 0x00) { m_state.vi[it & 0xF] = uint16_t(int32_t(m_state.vi[is & 0xF]) + int32_t(m_state.vi[id & 0xF])); return; }
        if (sub_op == 0x02) { m_state.vi[it & 0xF] = uint16_t(int32_t(m_state.vi[is & 0xF]) - int32_t(m_state.vi[id & 0xF])); return; }
        if (sub_op == 0x04) { m_state.vi[it & 0xF] = m_state.vi[is & 0xF] & m_state.vi[id & 0xF]; return; }
        if (sub_op == 0x05) { m_state.vi[it & 0xF] = m_state.vi[is & 0xF] | m_state.vi[id & 0xF]; return; }
        if (sub_op == 0x2E)
        {
            m_state.branch_pending = true;
            m_state.branch_target_qw = m_state.vi[is & 0xF];
            return;
        }
        if (sub_op == 0x2F)
        {
            m_state.vi[it & 0xF] = uint16_t(m_state.pc_qw + 2);
            m_state.branch_pending = true;
            m_state.branch_target_qw = m_state.vi[is & 0xF];
            return;
        }
    }
}

}
