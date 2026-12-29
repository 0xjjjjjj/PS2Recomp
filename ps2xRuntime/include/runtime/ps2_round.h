// VU rounding mode: mingw's fesetround runs CPUID per call (~9% of the EE thread), so set CW+MXCSR
#pragma once
#include <cfenv>

namespace ps2round
{
#if (defined(__x86_64__) || defined(_M_X64)) && defined(__GNUC__) // glibc fesetround: ~2% of the EE too
    inline int get()
    {
        unsigned short cw;
        __asm__ __volatile__("fnstcw %0" : "=m"(cw));
        return int(cw & 0xc00u); // as mingw's fegetround: the x87 control word's RC bits
    }
    inline int set(int mode)
    {
        if (mode & ~0xc00) return 1;
        unsigned short cw;
        __asm__ __volatile__("fnstcw %0" : "=m"(cw));
        cw = static_cast<unsigned short>((cw & ~0xc00u) | unsigned(mode));
        __asm__ __volatile__("fldcw %0" : : "m"(cw));
        unsigned int csr;
        __asm__ __volatile__("stmxcsr %0" : "=m"(csr));
        csr = (csr & ~0x6000u) | (unsigned(mode) << 3);
        __asm__ __volatile__("ldmxcsr %0" : : "m"(csr));
        return 0;
    }
#else
    inline int get() { return std::fegetround(); }
    inline int set(int mode) { return std::fesetround(mode); }
#endif
}
