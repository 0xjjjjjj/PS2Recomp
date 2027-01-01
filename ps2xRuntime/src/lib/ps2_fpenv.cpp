#include "runtime/ps2_fpenv.h"

#include <atomic>
#include <mutex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>

#if defined(__x86_64__) || defined(_M_X64)
#include <xmmintrin.h>
#define PS2FPENV_X86 1
#endif

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#include <signal.h>
#if PS2FPENV_X86
#include <ucontext.h> // the x86 trap handlers only; macOS rejects it without _XOPEN_SOURCE
#endif
#endif

namespace ps2fpenv
{
namespace
{
    constexpr int kSlots = 32;
    constexpr uint32_t kPcs = 1024; // open addressing per slot; one writer (the trapping thread)
    constexpr uint32_t kMxFlags = 0x3Fu, kMxDE = 0x02u, kMxUE = 0x10u;
    constexpr uint32_t kMxDM = 0x100u, kMxUM = 0x800u, kMxFTZ = 0x8000u, kMxDAZ = 0x40u;

    struct Slot
    {
        char name[16] = {};
        std::atomic<uint64_t> de{0}, ue{0};
        uint64_t deSeen = 0, ueSeen = 0; // the reporter's last values
        std::atomic<uint64_t> pc[kPcs] = {}, n[kPcs] = {};
    };
    Slot g_slot[kSlots];
    std::atomic<int> g_slots{0};
    thread_local int t_slot = -1;
    thread_local bool t_step = false;

    bool envFlag(const char *name, bool dflt)
    {
        const char *v = std::getenv(name);
        if (!v || !*v) return dflt;
        return std::strcmp(v, "0") != 0 && std::strcmp(v, "off") != 0;
    }
    bool probeEnv()
    {
        static const bool v = [] {
            const char *f = std::getenv("HALOGEN_FPLOG");
            return envFlag("HALOGEN_DENORM", false) || (f && std::strstr(f, "denorm"));
        }();
        return v;
    }
    // On by default: det frames identical with and without it; HALOGEN_FTZ=0 or token noftz: IEEE
    bool ftzEnv()
    {
        static const bool v = [] {
            const char *f = std::getenv("HALOGEN_FPLOG"); // tokens ftz/noftz: winbridge passes FPLOG only
            bool on = envFlag("HALOGEN_FTZ", true);
            if (f && std::strstr(f, "noftz")) on = false;
            else if (f && std::strstr(f, "ftz")) on = true;
            return on && !probeEnv();
        }();
        return v;
    }

    int newSlot(const char *name) // signal safe: an atomic increment and a bounded copy
    {
        const int s = g_slots.fetch_add(1, std::memory_order_relaxed);
        if (s >= kSlots) return kSlots - 1;
        for (int i = 0; i < 15 && name[i]; ++i) g_slot[s].name[i] = name[i];
        return s;
    }

    void count(uint32_t mxcsr, uint64_t pc)
    {
        if (t_slot < 0) t_slot = newSlot("other"); // a thread that copied an armed MXCSR
        Slot &s = g_slot[t_slot];
        if (mxcsr & kMxDE) s.de.fetch_add(1, std::memory_order_relaxed);
        if (mxcsr & kMxUE) s.ue.fetch_add(1, std::memory_order_relaxed);
        uint32_t h = uint32_t((pc * 0x9E3779B97F4A7C15ull) >> 54) & (kPcs - 1u);
        for (uint32_t k = 0; k < 64; ++k, h = (h + 1u) & (kPcs - 1u))
        {
            const uint64_t cur = s.pc[h].load(std::memory_order_relaxed);
            if (cur == pc || cur == 0)
            {
                if (cur == 0) s.pc[h].store(pc, std::memory_order_relaxed);
                s.n[h].fetch_add(1, std::memory_order_relaxed);
                return;
            }
        }
    }

    uintptr_t moduleBase()
    {
#ifdef _WIN32
        return reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
#else
        Dl_info info{};
        if (dladdr(reinterpret_cast<void *>(&moduleBase), &info)) return reinterpret_cast<uintptr_t>(info.dli_fbase);
        return 0;
#endif
    }

#if PS2FPENV_X86
#ifdef _WIN32
    LONG CALLBACK onException(EXCEPTION_POINTERS *ep)
    {
        const DWORD code = ep->ExceptionRecord->ExceptionCode;
        CONTEXT *c = ep->ContextRecord;
        if (code == EXCEPTION_SINGLE_STEP && t_step)
        {
            t_step = false;
            c->EFlags &= ~0x100u;
            c->MxCsr = (c->MxCsr & ~(kMxDM | kMxUM | kMxFlags));
            c->FltSave.MxCsr = c->MxCsr;
            return EXCEPTION_CONTINUE_EXECUTION;
        }
        // Any EXCEPTION_FLT_* or FLOAT_MULTIPLE_*: Windows reports an SSE DE as FLT_INVALID_OPERATION
        const bool simd = (code >= 0xC000008Du && code <= 0xC0000093u) || code == 0xC00002B4u || code == 0xC00002B5u;
        if (!simd || !(c->MxCsr & (kMxDE | kMxUE)) || (c->MxCsr & (kMxDM | kMxUM)) == (kMxDM | kMxUM))
        {
            if (code >= 0xC0000000u && code != 0xC0000005u) // access violations: the runtime's own guards
                std::fprintf(stderr, "[fpenv] exception 0x%lx at off=0x%llx mxcsr=0x%lx step=%d\n",
                             (unsigned long)code, (unsigned long long)(c->Rip - moduleBase()),
                             (unsigned long)c->MxCsr, int(t_step));
            return EXCEPTION_CONTINUE_SEARCH;
        }
        count(c->MxCsr, c->Rip);
        c->MxCsr = (c->MxCsr | kMxDM | kMxUM) & ~kMxFlags; // re-run the op masked, then re-arm
        c->FltSave.MxCsr = c->MxCsr;
        c->EFlags |= 0x100u;
        t_step = true;
        return EXCEPTION_CONTINUE_EXECUTION;
    }
#else
    struct sigaction g_oldFpe{}, g_oldTrap{};
    void chain(const struct sigaction &old, int sig, siginfo_t *si, void *uc)
    {
        if (old.sa_flags & SA_SIGINFO)
        {
            if (old.sa_sigaction) old.sa_sigaction(sig, si, uc);
            return;
        }
        if (old.sa_handler != SIG_IGN && old.sa_handler != SIG_DFL && old.sa_handler)
        {
            old.sa_handler(sig);
            return;
        }
        signal(sig, SIG_DFL);
        raise(sig);
    }
    void onFpe(int sig, siginfo_t *si, void *ucv)
    {
        auto *uc = static_cast<ucontext_t *>(ucv);
        const bool simd = uc->uc_mcontext.gregs[REG_TRAPNO] == 19; // #XM
        uint32_t &mx = uc->uc_mcontext.fpregs->mxcsr;
        if (!simd || !(mx & (kMxDE | kMxUE)))
            return chain(g_oldFpe, sig, si, ucv);
        count(mx, uint64_t(uc->uc_mcontext.gregs[REG_RIP]));
        mx = (mx | kMxDM | kMxUM) & ~kMxFlags; // re-run the op masked, then re-arm
        uc->uc_mcontext.gregs[REG_EFL] |= 0x100;
        t_step = true;
    }
    void onTrap(int sig, siginfo_t *si, void *ucv)
    {
        if (!t_step) return chain(g_oldTrap, sig, si, ucv);
        auto *uc = static_cast<ucontext_t *>(ucv);
        t_step = false;
        uc->uc_mcontext.gregs[REG_EFL] &= ~0x100;
        uint32_t &mx = uc->uc_mcontext.fpregs->mxcsr;
        mx &= ~(kMxDM | kMxUM | kMxFlags);
    }
#endif
    void installHandlers() // again at each thread start: a host crash handler may have replaced ours
    {
        static std::atomic<bool> said{false};
#ifdef _WIN32
        static std::atomic<bool> done{false};
        if (!done.exchange(true)) AddVectoredExceptionHandler(1, onException);
#else
        static std::mutex mu;
        std::lock_guard<std::mutex> lk(mu);
        struct sigaction cur{}, sa{};
        sa.sa_flags = SA_SIGINFO;
        sigemptyset(&sa.sa_mask);
        sigaction(SIGFPE, nullptr, &cur);
        if (!(cur.sa_flags & SA_SIGINFO) || cur.sa_sigaction != onFpe)
        {
            sa.sa_sigaction = onFpe;
            sigaction(SIGFPE, &sa, &g_oldFpe);
        }
        sigaction(SIGTRAP, nullptr, &cur);
        if (!(cur.sa_flags & SA_SIGINFO) || cur.sa_sigaction != onTrap)
        {
            sa.sa_sigaction = onTrap;
            sigaction(SIGTRAP, &sa, &g_oldTrap);
        }
#endif
        if (!said.exchange(true))
            std::fprintf(stderr, "[fpenv] denormal probe armed: SSE DE/UE trap once per op (FTZ off)\n");
    }
#endif
} // namespace

bool ftzOn() { return ftzEnv(); }
bool probeOn() { return probeEnv(); }

void threadStart(const char *name)
{
#if PS2FPENV_X86
    if (probeEnv())
    {
        installHandlers();
        if (t_slot < 0) t_slot = newSlot(name);
        _mm_setcsr(_mm_getcsr() & ~(kMxDM | kMxUM | kMxFlags | kMxFTZ | kMxDAZ));
        return;
    }
    if (ftzEnv()) _mm_setcsr(_mm_getcsr() | kMxFTZ | kMxDAZ);
#elif defined(__aarch64__)
    if (ftzEnv())
    {
        uint64_t fpcr;
        __asm__ __volatile__("mrs %0, fpcr" : "=r"(fpcr));
        fpcr |= uint64_t(1) << 24; // FZ: inputs and results
        __asm__ __volatile__("msr fpcr, %0" : : "r"(fpcr));
    }
#endif
    static std::atomic<bool> said{false};
    if (!said.exchange(true))
        std::fprintf(stderr, "[fpenv] %s: FTZ+DAZ %s (HALOGEN_FTZ)\n", name, ftzEnv() ? "on" : "off");
}

void report(const char *label, int top)
{
    if (!probeEnv()) return;
    const int n = std::min(g_slots.load(std::memory_order_relaxed), kSlots);
    std::string line;
    char b[96];
    for (int i = 0; i < n; ++i)
    {
        Slot &s = g_slot[i];
        const uint64_t de = s.de.load(std::memory_order_relaxed), ue = s.ue.load(std::memory_order_relaxed);
        std::snprintf(b, sizeof(b), " %s de=%llu ue=%llu", s.name, (unsigned long long)(de - s.deSeen),
                      (unsigned long long)(ue - s.ueSeen));
        line += b;
        s.deSeen = de, s.ueSeen = ue;
    }
    std::fprintf(stderr, "[fpenv] denorm %s%s\n", label, line.c_str());
    if (top <= 0) return;
    const uintptr_t base = moduleBase();
    for (int i = 0; i < n; ++i)
    {
        Slot &s = g_slot[i];
        std::vector<std::pair<uint64_t, uint64_t>> v;
        for (uint32_t k = 0; k < kPcs; ++k)
            if (const uint64_t pc = s.pc[k].load(std::memory_order_relaxed))
                v.emplace_back(s.n[k].load(std::memory_order_relaxed), pc);
        std::sort(v.rbegin(), v.rend());
        for (size_t k = 0; k < v.size() && k < size_t(top); ++k)
            std::fprintf(stderr, "[fpenv] top %s #%zu n=%llu off=0x%llx\n", s.name, k,
                         (unsigned long long)v[k].first, (unsigned long long)(v[k].second - base));
    }
}

} // namespace ps2fpenv
