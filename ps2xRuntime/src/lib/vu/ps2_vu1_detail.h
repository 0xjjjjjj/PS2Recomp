#ifndef PS2_VU1_DETAIL_H
#define PS2_VU1_DETAIL_H

// [tmp] r3a item 1: LSU trace budget, armed from the VIF1 MSCAL handler.
extern int g_tmpVuLsuTraceN;
extern int g_tmpVuPcTraceN;
extern int g_tmpVuWatchN;
extern int g_tmpVuVfTraceN; // [tmp] r3z3 item 1: VF/ACC write trace budget
extern uint32_t g_tmpVuMscalPC; // [tmp] r3g
extern int g_tmpVuTraceOff; // [tmp] r4d: kill switch for all armed VU traces
// [tmp] r3a item 1: defined in ps2_vu1_lower.cpp; also called from the VIF1 interpreter.
void r3aWatch(const char *tag, uint32_t pc, uint64_t cyc, uint32_t addr, uint32_t w0);

#include <cstdint>

// Instruction field extraction helpers
static inline uint8_t DEST(uint32_t i) { return (uint8_t)((i >> 21) & 0xF); }
static inline uint8_t FT(uint32_t i) { return (uint8_t)((i >> 16) & 0x1F); }
static inline uint8_t FS(uint32_t i) { return (uint8_t)((i >> 11) & 0x1F); }
static inline uint8_t FD(uint32_t i) { return (uint8_t)((i >> 6) & 0x1F); }
static inline uint8_t BC(uint32_t i) { return (uint8_t)(i & 0x3); }

// Lower instruction field helpers
static inline uint8_t LIT(uint32_t i) { return (uint8_t)((i >> 16) & 0x1F); }
static inline uint8_t LIS(uint32_t i) { return (uint8_t)((i >> 11) & 0x1F); }
static inline uint8_t LID(uint32_t i) { return (uint8_t)((i >> 6) & 0x1F); }
static inline uint8_t VIT(uint32_t i) { return (uint8_t)((i >> 16) & 0xF); }
static inline uint8_t VIS(uint32_t i) { return (uint8_t)((i >> 11) & 0xF); }
static inline uint8_t VID(uint32_t i) { return (uint8_t)((i >> 6) & 0xF); }
// [fix r3z] PCSX2 _Imm11_ is a 10-bit signed immediate (sign bit 0x400); the old
// 11-bit decode aliased LQ/SQ/ILW/ISW and branch addresses by +-0x400 vectors
// (== 0 mod VU data size) when bit 9/10 was set - the char skinning case.
static inline int16_t IMM11(uint32_t i) { return (i & 0x400u) ? (int16_t)((i & 0x3ffu) | 0xfc00u) : (int16_t)(i & 0x3ffu); }
static inline int16_t IMM15(uint32_t i)
{
    uint32_t lo11 = i & 0x7FF;
    uint32_t hi4 = (i >> 21) & 0xF;
    uint32_t raw = (hi4 << 11) | lo11;
    return (int16_t)(int32_t)((int32_t)(raw << 17) >> 17);
}

#endif
