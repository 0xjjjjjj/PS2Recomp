#include "vu1_interpreter.h"

#include <cmath>
#include <cstring>

namespace ps2xRuntime {

namespace {

inline float vu_norm(float f)
{
    uint32_t u;
    std::memcpy(&u, &f, 4);
    uint32_t exp = u & 0x7F800000u;
    if (exp == 0)
    {
        u &= 0x80000000u;
        std::memcpy(&f, &u, 4);
    }
    else if (exp == 0x7F800000u)
    {
        u = (u & 0x80000000u) | 0x7F7FFFFFu;
        std::memcpy(&f, &u, 4);
    }
    return f;
}

inline float bc_src(const VUVec &v, uint32_t bc)
{
    return vu_norm(v.f[bc & 3]);
}

inline void write_dest(VUVec &dst, uint32_t dest_mask, const VUVec &result)
{
    if (dest_mask & 8) dst.f[0] = result.f[0];
    if (dest_mask & 4) dst.f[1] = result.f[1];
    if (dest_mask & 2) dst.f[2] = result.f[2];
    if (dest_mask & 1) dst.f[3] = result.f[3];
}

inline void update_mac_lane(uint32_t &macflag, int shift, float f)
{
    uint32_t v;
    std::memcpy(&v, &f, 4);
    int exp = (v >> 23) & 0xFF;
    uint32_t s = v & 0x80000000u;
    if (s) macflag |= (0x0010u << shift);
    else macflag &= ~(0x0010u << shift);
    if (f == 0.0f)
    {
        macflag = (macflag & ~(0x1100u << shift)) | (0x0001u << shift);
        return;
    }
    if (exp == 0)
        macflag = (macflag & ~(0x1000u << shift)) | (0x0101u << shift);
    else if (exp == 0xFF)
        macflag = (macflag & ~(0x0101u << shift)) | (0x1000u << shift);
    else
        macflag = macflag & ~(0x1101u << shift);
}

inline uint32_t field(uint32_t insn, uint32_t hi, uint32_t lo)
{
    uint32_t width = hi - lo + 1;
    return (insn >> lo) & ((1u << width) - 1u);
}

}

bool VU1Interpreter::execute_upper(uint32_t insn)
{
    uint32_t opcode = field(insn, 5, 0);
    uint32_t dest_mask = field(insn, 24, 21);
    uint32_t ft = field(insn, 20, 16);
    uint32_t fs = field(insn, 15, 11);
    uint32_t fd = field(insn, 10, 6);
    uint32_t subop = field(insn, 10, 6);
    uint32_t bc = field(insn, 1, 0);
    (void)subop;

    if (opcode == 0x3F) return true;

    const VUVec &vfs_raw = m_state.vf[fs];
    const VUVec &vft_raw = m_state.vf[ft];
    VUVec &vfd = m_state.vf[fd];
    VUVec result = vfd;
    VUVec vfs, vft;
    for (int c = 0; c < 4; ++c) { vfs.f[c] = vu_norm(vfs_raw.f[c]); vft.f[c] = vu_norm(vft_raw.f[c]); }
    float i_n = vu_norm(m_state.i_reg);
    float q_n = vu_norm(m_state.q_reg);
    (void)i_n; (void)q_n;

    auto do_bc_add = [&](float sign_scale) {
        float b = bc_src(vft, bc);
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] + sign_scale * b;
    };
    auto do_bc_mul = [&]() {
        float b = bc_src(vft, bc);
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] * b;
    };
    auto do_bc_madd = [&](float sign) {
        float b = bc_src(vft, bc);
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] + sign * (vfs.f[c] * b);
    };

    switch (opcode)
    {
    case 0x00:
    case 0x01:
    case 0x02:
    case 0x03:
        do_bc_add(1.0f);
        break;
    case 0x04:
    case 0x05:
    case 0x06:
    case 0x07:
        do_bc_add(-1.0f);
        break;
    case 0x08:
    case 0x09:
    case 0x0A:
    case 0x0B:
        do_bc_madd(1.0f);
        break;
    case 0x0C:
    case 0x0D:
    case 0x0E:
    case 0x0F:
        do_bc_madd(-1.0f);
        break;
    case 0x10:
    case 0x11:
    case 0x12:
    case 0x13:
    {
        float b = bc_src(vft, bc);
        for (int c = 0; c < 4; ++c) result.f[c] = std::fmax(vfs.f[c], b);
        break;
    }
    case 0x14:
    case 0x15:
    case 0x16:
    case 0x17:
    {
        float b = bc_src(vft, bc);
        for (int c = 0; c < 4; ++c) result.f[c] = std::fmin(vfs.f[c], b);
        break;
    }
    case 0x18:
    case 0x19:
    case 0x1A:
    case 0x1B:
        do_bc_mul();
        break;
    case 0x1C:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] * q_n;
        break;
    }
    case 0x1D:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = std::fmax(vfs.f[c], i_n);
        break;
    }
    case 0x1E:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] * i_n;
        break;
    }
    case 0x1F:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = std::fmin(vfs.f[c], i_n);
        break;
    }
    case 0x20:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] + q_n;
        break;
    }
    case 0x21:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] + vfs.f[c] * q_n;
        break;
    }
    case 0x22:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] + i_n;
        break;
    }
    case 0x23:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] + vfs.f[c] * i_n;
        break;
    }
    case 0x24:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] - q_n;
        break;
    }
    case 0x25:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] - vfs.f[c] * q_n;
        break;
    }
    case 0x26:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] - i_n;
        break;
    }
    case 0x27:
    {
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] - vfs.f[c] * i_n;
        break;
    }
    case 0x28:
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] + vft.f[c];
        break;
    case 0x29:
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] + vfs.f[c] * vft.f[c];
        break;
    case 0x2A:
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] * vft.f[c];
        break;
    case 0x2B:
        for (int c = 0; c < 4; ++c) result.f[c] = std::fmax(vfs.f[c], vft.f[c]);
        break;
    case 0x2C:
        for (int c = 0; c < 4; ++c) result.f[c] = vfs.f[c] - vft.f[c];
        break;
    case 0x2D:
        for (int c = 0; c < 4; ++c) result.f[c] = m_state.acc.f[c] - vfs.f[c] * vft.f[c];
        break;
    case 0x2E:
    {
        result.f[0] = vfs.f[1] * vft.f[2];
        result.f[1] = vfs.f[2] * vft.f[0];
        result.f[2] = vfs.f[0] * vft.f[1];
        break;
    }
    case 0x2F:
        for (int c = 0; c < 4; ++c) result.f[c] = std::fmin(vfs.f[c], vft.f[c]);
        break;
    case 0x3C:
    case 0x3D:
    case 0x3E:
    case 0x3F:
    {
        uint32_t sub10 = field(insn, 10, 6);
        uint32_t bcbc = uint32_t(opcode - 0x3C);
        float bc_val = vft.f[bcbc];
        VUVec acc_new = m_state.acc;
        VUVec fs_res = vfs;
        bool wrote_acc = false;
        bool wrote_fd = false;

        auto acc_add = [&](float b_val) { for (int c = 0; c < 4; ++c) acc_new.f[c] = vfs.f[c] + b_val; wrote_acc = true; };
        auto acc_sub = [&](float b_val) { for (int c = 0; c < 4; ++c) acc_new.f[c] = vfs.f[c] - b_val; wrote_acc = true; };
        auto acc_mul = [&](float b_val) { for (int c = 0; c < 4; ++c) acc_new.f[c] = vfs.f[c] * b_val; wrote_acc = true; };
        auto acc_madd = [&](float b_val) { for (int c = 0; c < 4; ++c) acc_new.f[c] = m_state.acc.f[c] + vfs.f[c] * b_val; wrote_acc = true; };
        auto acc_msub = [&](float b_val) { for (int c = 0; c < 4; ++c) acc_new.f[c] = m_state.acc.f[c] - vfs.f[c] * b_val; wrote_acc = true; };
        auto acc_add_vec = [&]() { for (int c = 0; c < 4; ++c) acc_new.f[c] = vfs.f[c] + vft.f[c]; wrote_acc = true; };
        auto acc_sub_vec = [&]() { for (int c = 0; c < 4; ++c) acc_new.f[c] = vfs.f[c] - vft.f[c]; wrote_acc = true; };
        auto acc_mul_vec = [&]() { for (int c = 0; c < 4; ++c) acc_new.f[c] = vfs.f[c] * vft.f[c]; wrote_acc = true; };
        auto acc_madd_vec = [&]() { for (int c = 0; c < 4; ++c) acc_new.f[c] = m_state.acc.f[c] + vfs.f[c] * vft.f[c]; wrote_acc = true; };
        auto acc_msub_vec = [&]() { for (int c = 0; c < 4; ++c) acc_new.f[c] = m_state.acc.f[c] - vfs.f[c] * vft.f[c]; wrote_acc = true; };

        switch (sub10)
        {
        case 0x00: acc_add(bc_val); break;
        case 0x01: acc_sub(bc_val); break;
        case 0x02: acc_madd(bc_val); break;
        case 0x03: acc_msub(bc_val); break;
        case 0x04:
        {
            int shift = (opcode == 0x3C) ? 0 : (opcode == 0x3D) ? 4 : (opcode == 0x3E) ? 12 : 15;
            float scale = 1.0f / float(1u << shift);
            for (int c = 0; c < 4; ++c)
            {
                int32_t iv;
                std::memcpy(&iv, &vfs.u[c], 4);
                fs_res.f[c] = float(iv) * scale;
            }
            wrote_fd = true;
            break;
        }
        case 0x05:
        {
            int shift = (opcode == 0x3C) ? 0 : (opcode == 0x3D) ? 4 : (opcode == 0x3E) ? 12 : 15;
            float scale = float(1u << shift);
            for (int c = 0; c < 4; ++c)
            {
                float v = vfs.f[c] * scale;
                if (v > 2147483520.0f) v = 2147483520.0f;
                if (v < -2147483648.0f) v = -2147483648.0f;
                int32_t iv = int32_t(v);
                std::memcpy(&fs_res.u[c], &iv, 4);
            }
            wrote_fd = true;
            break;
        }
        case 0x06: acc_mul(bc_val); break;
        case 0x07:
            if (opcode == 0x3C) acc_mul(q_n);
            else if (opcode == 0x3D) { for (int c = 0; c < 4; ++c) fs_res.f[c] = std::fabs(vfs.f[c]); wrote_fd = true; }
            else if (opcode == 0x3E) acc_mul(i_n);
            else
            {
                float w = std::fabs(vft.f[3]);
                m_state.clip_flags = (m_state.clip_flags << 6) & 0xFFFFFF;
                if (vfs.f[0] > w) m_state.clip_flags |= 0x01;
                if (vfs.f[0] < -w) m_state.clip_flags |= 0x02;
                if (vfs.f[1] > w) m_state.clip_flags |= 0x04;
                if (vfs.f[1] < -w) m_state.clip_flags |= 0x08;
                if (vfs.f[2] > w) m_state.clip_flags |= 0x10;
                if (vfs.f[2] < -w) m_state.clip_flags |= 0x20;
                m_state.clip_flags &= 0xFFFFFF;
                return true;
            }
            break;
        case 0x08:
            if (opcode == 0x3C) acc_add(q_n);
            else if (opcode == 0x3D) acc_madd(q_n);
            else if (opcode == 0x3E) acc_add(i_n);
            else acc_madd(i_n);
            break;
        case 0x09:
            if (opcode == 0x3C) acc_sub(q_n);
            else if (opcode == 0x3D) acc_msub(q_n);
            else if (opcode == 0x3E) acc_sub(i_n);
            else acc_msub(i_n);
            break;
        case 0x0A:
            if (opcode == 0x3C) acc_add_vec();
            else if (opcode == 0x3D) acc_madd_vec();
            else acc_mul_vec();
            break;
        case 0x0B:
            if (opcode == 0x3C) acc_sub_vec();
            else if (opcode == 0x3D) acc_msub_vec();
            else if (opcode == 0x3E)
            {
                acc_new.f[0] = vfs.f[1] * vft.f[2] - vfs.f[2] * vft.f[1];
                acc_new.f[1] = vfs.f[2] * vft.f[0] - vfs.f[0] * vft.f[2];
                acc_new.f[2] = vfs.f[0] * vft.f[1] - vfs.f[1] * vft.f[0];
                wrote_acc = true;
            }
            else return true;
            break;
        default:
            return true;
        }

        if (wrote_acc)
        {
            const int lane_shift[4] = {3, 2, 1, 0};
            const uint32_t lane_mask[4] = {8, 4, 2, 1};
            uint32_t &mac = m_state.mac_flags;
            for (int c = 0; c < 4; ++c)
            {
                if (dest_mask & lane_mask[c])
                {
                    update_mac_lane(mac, lane_shift[c], acc_new.f[c]);
                    m_state.acc.f[c] = acc_new.f[c];
                }
                else mac &= ~(0x1111u << lane_shift[c]);
            }
            return true;
        }
        if (wrote_fd)
        {
            result = fs_res;
            break;
        }
        return true;
    }
    default:
        return false;
    }

    const int lane_shift[4] = {3, 2, 1, 0};
    const uint32_t lane_mask[4] = {8, 4, 2, 1};
    uint32_t &mac = m_state.mac_flags;
    for (int c = 0; c < 4; ++c)
    {
        if (dest_mask & lane_mask[c])
        {
            float v = vu_norm(result.f[c]);
            update_mac_lane(mac, lane_shift[c], v);
            vfd.f[c] = v;
        }
        else
        {
            mac &= ~(0x1111u << lane_shift[c]);
        }
    }
    return true;
}

}
