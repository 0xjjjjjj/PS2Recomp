#include "runtime/ps2_prefault.h"

#include <atomic>
#include <chrono>
#include <new>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#include <mach-o/getsect.h>
#include <sys/mman.h>
#include <sys/resource.h>
#else
#include <link.h>
#include <sys/mman.h>
#include <sys/resource.h>
#endif

namespace
{
    // FPLOG token bignew: operator new calls of 256 KB or more, the usual source of fresh-page faults
    constexpr size_t kBig = 256u * 1024u;
    constexpr int kSites = 256;
    std::atomic<int> g_bigOn{-1};
    std::atomic<uint64_t> g_bigN{0}, g_bigBytes{0};
    std::atomic<uintptr_t> g_siteRa[kSites];
    std::atomic<uint64_t> g_siteN[kSites], g_siteBytes[kSites];

    bool bigOn()
    {
#ifndef PS2X_BIGNEW
        return false; // the counting operator new is only built with -DPS2X_BIGNEW=ON
#endif
        int v = g_bigOn.load(std::memory_order_relaxed);
        if (v < 0)
        {
            const char *f = std::getenv("HALOGEN_FPLOG");
            v = f && std::strstr(f, "bignew") ? 1 : 0;
            g_bigOn.store(v, std::memory_order_relaxed);
        }
        return v != 0;
    }

    [[maybe_unused]] __attribute__((noinline)) void noteBig(size_t n, uintptr_t ra)
    {
        g_bigN.fetch_add(1, std::memory_order_relaxed);
        g_bigBytes.fetch_add(n, std::memory_order_relaxed);
        uint32_t h = uint32_t((ra * 0x9E3779B97F4A7C15ull) >> 56) & (kSites - 1u);
        for (int k = 0; k < kSites; ++k, h = (h + 1u) & (kSites - 1u))
        {
            uintptr_t cur = g_siteRa[h].load(std::memory_order_relaxed);
            if (cur == 0 && g_siteRa[h].compare_exchange_strong(cur, ra)) cur = ra;
            if (cur == ra)
            {
                g_siteN[h].fetch_add(1, std::memory_order_relaxed);
                g_siteBytes[h].fetch_add(n, std::memory_order_relaxed);
                return;
            }
        }
    }
}

#ifdef PS2X_BIGNEW
void *operator new(size_t n)
{
    void *p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    if (n >= kBig && bigOn()) noteBig(n, reinterpret_cast<uintptr_t>(__builtin_return_address(0)));
    return p;
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }
#endif

namespace ps2prefault
{
namespace
{
    struct Range
    {
        uintptr_t lo, hi;
    };

#if !defined(_WIN32) && !defined(__APPLE__)
    int onPhdr(dl_phdr_info *info, size_t, void *user)
    {
        if (info->dlpi_name && info->dlpi_name[0]) return 1; // the main program comes first, unnamed
        auto *out = static_cast<std::vector<Range> *>(user);
        for (int i = 0; i < info->dlpi_phnum; ++i)
        {
            const ElfW(Phdr) &p = info->dlpi_phdr[i];
            if (p.p_type == PT_LOAD && (p.p_flags & PF_X))
                out->push_back({info->dlpi_addr + p.p_vaddr, info->dlpi_addr + p.p_vaddr + p.p_memsz});
        }
        return 1;
    }
#endif

    std::vector<Range> codeRanges()
    {
        std::vector<Range> out;
#ifdef _WIN32
        auto *base = reinterpret_cast<const uint8_t *>(GetModuleHandleA(nullptr));
        const auto *dos = reinterpret_cast<const IMAGE_DOS_HEADER *>(base);
        const auto *nt = reinterpret_cast<const IMAGE_NT_HEADERS *>(base + dos->e_lfanew);
        const IMAGE_SECTION_HEADER *sec = IMAGE_FIRST_SECTION(nt);
        for (unsigned i = 0; i < nt->FileHeader.NumberOfSections; ++i)
            if (sec[i].Characteristics & IMAGE_SCN_MEM_EXECUTE)
            {
                const uintptr_t lo = reinterpret_cast<uintptr_t>(base) + sec[i].VirtualAddress;
                out.push_back({lo, lo + sec[i].Misc.VirtualSize});
            }
#elif defined(__APPLE__)
        unsigned long size = 0; // image 0 is the main executable; getsegmentdata applies the slide
        auto *mh = reinterpret_cast<const mach_header_64 *>(_dyld_get_image_header(0));
        if (uint8_t *text = mh ? getsegmentdata(mh, "__TEXT", &size) : nullptr)
            out.push_back({reinterpret_cast<uintptr_t>(text), reinterpret_cast<uintptr_t>(text) + size});
#else
        dl_iterate_phdr(onPhdr, &out);
#endif
        return out;
    }
}

uint64_t pageFaults(uint64_t *major)
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS pm{};
    pm.cb = sizeof(pm);
    using Pmi = BOOL(WINAPI *)(HANDLE, PROCESS_MEMORY_COUNTERS *, DWORD); // kernel32 since Windows 7
    static const auto pmi = reinterpret_cast<Pmi>(
        reinterpret_cast<void *>(GetProcAddress(GetModuleHandleA("kernel32.dll"), "K32GetProcessMemoryInfo")));
    if (major) *major = 0;
    if (pmi && pmi(GetCurrentProcess(), &pm, sizeof(pm))) return pm.PageFaultCount;
    return 0;
#else
    rusage ru{};
    getrusage(RUSAGE_SELF, &ru);
    if (major) *major = uint64_t(ru.ru_majflt);
    return uint64_t(ru.ru_minflt) + uint64_t(ru.ru_majflt);
#endif
}

void runIfEnabled()
{
    const char *v = std::getenv("HALOGEN_PREFAULT");
    if (!v || !*v || std::strcmp(v, "0") == 0) return;
    const auto t0 = std::chrono::steady_clock::now();
    const uint64_t f0 = pageFaults();
    const std::vector<Range> ranges = codeRanges();
    size_t bytes = 0;
#ifdef _WIN32
    struct Entry // WIN32_MEMORY_RANGE_ENTRY, which mingw hides below _WIN32_WINNT 0x0602
    {
        void *va;
        size_t bytes;
    };
    using Pvm = BOOL(WINAPI *)(HANDLE, ULONG_PTR, Entry *, ULONG); // Windows 8+
    const auto pvm = reinterpret_cast<Pvm>(
        reinterpret_cast<void *>(GetProcAddress(GetModuleHandleA("kernel32.dll"), "PrefetchVirtualMemory")));
    if (pvm && !ranges.empty())
    {
        std::vector<Entry> e;
        for (const Range &r : ranges) e.push_back({reinterpret_cast<void *>(r.lo), r.hi - r.lo});
        pvm(GetCurrentProcess(), e.size(), e.data(), 0);
    }
#endif
    unsigned sum = 0;
    for (const Range &r : ranges)
    {
#ifndef _WIN32
        const uintptr_t a = r.lo & ~uintptr_t(4095);
        madvise(reinterpret_cast<void *>(a), r.hi - a, MADV_WILLNEED);
#endif
        for (uintptr_t p = r.lo; p < r.hi; p += 4096) sum += *reinterpret_cast<const volatile uint8_t *>(p);
        bytes += r.hi - r.lo;
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "[prefault] %zu code ranges, %.1f MB touched in %.1f ms, faults +%llu (sum %u)\n",
                 ranges.size(), bytes / 1048576.0, ms, (unsigned long long)(pageFaults() - f0), sum & 1u);
}
void reportBigNew(const char *label, int top)
{
#ifndef PS2X_BIGNEW
    static bool told = false;
    const char *f = std::getenv("HALOGEN_FPLOG");
    if (!told && f && std::strstr(f, "bignew"))
        std::fprintf(stderr, "[bignew] not built in (configure with -DPS2X_BIGNEW=ON)\n");
    told = true;
#endif
    if (!bigOn()) return;
    static uint64_t lastN = 0, lastB = 0;
    const uint64_t n = g_bigN.load(std::memory_order_relaxed), b = g_bigBytes.load(std::memory_order_relaxed);
    std::fprintf(stderr, "[bignew] %s calls=%llu MB=%.1f\n", label, (unsigned long long)(n - lastN),
                 double(b - lastB) / 1048576.0);
    lastN = n, lastB = b;
    if (top <= 0) return;
#ifdef _WIN32
    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
#else
    const uintptr_t base = 0;
#endif
    std::vector<std::pair<uint64_t, int>> v;
    for (int i = 0; i < kSites; ++i)
        if (g_siteRa[i].load(std::memory_order_relaxed)) v.emplace_back(g_siteBytes[i].load(), i);
    std::sort(v.rbegin(), v.rend());
    for (size_t k = 0; k < v.size() && k < size_t(top); ++k)
    {
        const int i = v[k].second;
        std::fprintf(stderr, "[bignew] top #%zu calls=%llu MB=%.1f off=0x%llx\n", k,
                     (unsigned long long)g_siteN[i].load(), double(v[k].first) / 1048576.0,
                     (unsigned long long)(g_siteRa[i].load() - base));
    }
}
} // namespace ps2prefault
