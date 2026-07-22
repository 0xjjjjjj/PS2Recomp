#pragma once

#include <cstdint>
#include <array>
#include <atomic>

namespace ps2xRuntime {

union VUVec {
    float f[4];
    uint32_t u[4];
    int32_t s[4];
};

struct VU1State {
    std::array<VUVec, 32> vf{};
    std::array<uint16_t, 16> vi{};
    VUVec acc{};

    uint32_t mac_flags = 0;
    uint32_t status_flags = 0;
    uint32_t clip_flags = 0;

    float i_reg = 0.0f;
    float q_reg = 0.0f;
    float p_reg = 0.0f;
    float r_reg = 0.5f;

    uint32_t pc_qw = 0;
    uint32_t next_pc_qw = 0;
    bool branch_pending = false;
    uint32_t branch_target_qw = 0;

    bool running = false;

    uint8_t *code = nullptr;
    uint8_t *data = nullptr;

    uint32_t vif1_tops = 0;
    uint32_t vif1_itops = 0;
    uint32_t vif1_base = 0;
    uint32_t vif1_ofst = 0;
    bool vif1_dbf = false;
};

class VU1Interpreter {
public:
    VU1Interpreter();
    ~VU1Interpreter();

    void reset();

    void attach_memory(uint8_t *code_mem, uint8_t *data_mem);

    void kick(uint32_t start_addr_qw);

    void run_until_halt();

    VU1State &state() { return m_state; }

    uint64_t executed_instructions() const {
        return m_executed.load(std::memory_order_relaxed);
    }
    uint64_t xgkicks_emitted() const {
        return m_xgkicks.load(std::memory_order_relaxed);
    }

private:
    VU1State m_state;
    uint8_t *m_code_mem = nullptr;
    uint8_t *m_data_mem = nullptr;
    std::atomic<uint64_t> m_executed{0};
    std::atomic<uint64_t> m_xgkicks{0};

    void execute_pair(uint32_t upper, uint32_t lower);
    bool execute_upper(uint32_t insn);
    void execute_lower(uint32_t insn);
    void do_xgkick(uint32_t src_qw_addr);
};

}
