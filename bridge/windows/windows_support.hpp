#pragma once
#include <windows.h>
#include <objbase.h>
#include <chrono>
#include <string>
#include <stdexcept>
#include <utility>

namespace bridge {
struct Handle {
    HANDLE h=nullptr;
    explicit Handle(HANDLE value=nullptr):h(value==INVALID_HANDLE_VALUE?nullptr:value) {}
    Handle(const Handle&)=delete;
    ~Handle(){if(h) CloseHandle(h);}
};
inline std::string uuid_string() {
    GUID value{};if(FAILED(CoCreateGuid(&value))) throw std::runtime_error("Cannot create session ID");
    wchar_t text[40];StringFromGUID2(value,text,40);char ascii[40];
    if(!WideCharToMultiByte(CP_UTF8,0,text,-1,ascii,sizeof(ascii),nullptr,nullptr)) throw std::runtime_error("Cannot encode session ID");
    return ascii;
}
// A short sleep for polling shared memory the game fills without an event to wait on. sleep_for
// and timed waits round up to the system timer resolution (15.6 ms by default, and nothing in the
// relay, rclcpp or Fast DDS raises it); a high-resolution waitable timer keeps the period
// without timeBeginPeriod.
class PollTimer {
    Handle timer_;
    static HANDLE create() {
        HANDLE raw=CreateWaitableTimerExW(nullptr,nullptr,CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,TIMER_ALL_ACCESS);
        if(!raw) raw=CreateWaitableTimerExW(nullptr,nullptr,0,TIMER_ALL_ACCESS); // before Windows 10 1803
        if(!raw) throw std::runtime_error("Cannot create a poll timer");
        return raw;
    }
public:
    PollTimer():timer_(create()) {}
    void sleep(std::chrono::microseconds period) {
        LARGE_INTEGER due{};due.QuadPart=-static_cast<LONGLONG>(period.count())*10; // relative, in 100 ns
        if(!SetWaitableTimer(timer_.h,&due,0,nullptr,nullptr,FALSE) || WaitForSingleObject(timer_.h,INFINITE)!=WAIT_OBJECT_0)
            throw std::runtime_error("Poll timer failed");
    }
};
inline uint64_t ticks() {return GetTickCount64();}
inline uint64_t microseconds() {return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
}
