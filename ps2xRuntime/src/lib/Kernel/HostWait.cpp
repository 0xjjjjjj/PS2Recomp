// Short host sleeps with sub-millisecond accuracy for the EE scheduler's wall-clock waits.
#include <chrono>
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
