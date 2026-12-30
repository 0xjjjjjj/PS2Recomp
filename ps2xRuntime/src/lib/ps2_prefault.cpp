#include "runtime/ps2_prefault.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#else
#include <link.h>
#include <sys/mman.h>
#include <sys/resource.h>
#endif

namespace ps2prefault
{
namespace
{
    struct Range
    {
        uintptr_t lo, hi;
    };

#ifndef _WIN32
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
} // namespace ps2prefault
