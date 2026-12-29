// Short host sleeps with sub-millisecond accuracy for the EE scheduler's wall-clock waits.
#include <chrono>
#include <cstdint>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

namespace ps2host
{
// steady_clock::now() without mingw's clock_gettime (two 64-bit divides): QPC times 1e9/f when exact
std::chrono::steady_clock::time_point now()
{
#ifdef _WIN32
    static const int64_t mul = []
    {
        LARGE_INTEGER f, c;
        if (!QueryPerformanceFrequency(&f) || f.QuadPart <= 0 || 1000000000LL % f.QuadPart != 0) return int64_t(0);
        const int64_t m = 1000000000LL / f.QuadPart;
        const auto a = std::chrono::steady_clock::now();
        QueryPerformanceCounter(&c);
        const auto b = std::chrono::steady_clock::now();
        const auto mine = std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(c.QuadPart * m));
        return mine >= a && mine <= b ? m : int64_t(0); // same clock and epoch, else keep the library's
    }();
    if (mul)
    {
        LARGE_INTEGER c;
        QueryPerformanceCounter(&c);
        return std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(c.QuadPart * mul));
    }
#endif
    return std::chrono::steady_clock::now();
}

void sleepPrecise(std::chrono::nanoseconds d)
{
    if (d.count() <= 0) return;
#ifdef _WIN32
    // High-resolution waitable timer (Windows 10 1803+): no timeBeginPeriod needed
    thread_local HANDLE timer = []
    {
        HANDLE h = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
        return h ? h : CreateWaitableTimerExW(nullptr, nullptr, 0, TIMER_ALL_ACCESS);
    }();
    LARGE_INTEGER due;
    due.QuadPart = -static_cast<LONGLONG>((d.count() + 99) / 100); // relative, 100 ns units
    if (timer && SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE))
        WaitForSingleObject(timer, INFINITE);
    else
        std::this_thread::sleep_for(d);
#else
    std::this_thread::sleep_for(d);
#endif
}
}
