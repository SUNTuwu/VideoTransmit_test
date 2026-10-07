#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace demo {
// Deadlines are on the same steady-clock epoch as camera/IMU timestamps.
// Missed slots are discarded: a delayed frame never builds a catch-up queue.
class FrameSchedule {
public:
    FrameSchedule(double now, double hz) { reset(now, hz); }
    void reset(double now, double hz) {
        if (!std::isfinite(hz) || hz < 1 || hz > 500 || !std::isfinite(now))
            throw std::invalid_argument("Invalid render schedule");
        period_ = 1.0 / hz;
        deadline_ = now;
    }
    double deadline() const { return deadline_; }
    std::uint64_t skipped() const { return skipped_; }
    void advance(double wake) {
        deadline_ += period_;
        if (deadline_ <= wake) {
            auto missed = std::uint64_t(std::floor((wake - deadline_) / period_)) + 1;
            deadline_ += double(missed) * period_;
            skipped_ += missed;
        }
    }
private:
    double deadline_ = 0, period_ = 1.0 / 60;
    std::uint64_t skipped_ = 0;
};

class FrameDeadlineWaiter {
public:
    FrameDeadlineWaiter() {
#ifdef _WIN32
        // HIGH_RESOLUTION (Win10 1803+), with normal timer / sleep fallback.
        timer_ = CreateWaitableTimerExW(nullptr, nullptr, 0x00000002,
                                      TIMER_MODIFY_STATE | SYNCHRONIZE);
        highResolution_ = timer_ != nullptr;
        if (!timer_) timer_ = CreateWaitableTimerW(nullptr, FALSE, nullptr);
#endif
    }
    ~FrameDeadlineWaiter() {
#ifdef _WIN32
        if (timer_) CloseHandle(timer_);
#endif
    }
    FrameDeadlineWaiter(const FrameDeadlineWaiter&) = delete;
    FrameDeadlineWaiter& operator=(const FrameDeadlineWaiter&) = delete;
    bool highResolution() const { return highResolution_; }
    void wait(double deadline) {
        for (;;) {
            const double now = std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const double remaining = deadline - now;
            if (remaining <= 0) return;
#ifdef _WIN32
            if (timer_) {
                LARGE_INTEGER due{};
                due.QuadPart = -std::max<LONGLONG>(1, LONGLONG(std::ceil(remaining * 1e7)));
                if (SetWaitableTimer(timer_, &due, 0, nullptr, nullptr, FALSE) &&
                    WaitForSingleObject(timer_, INFINITE) == WAIT_OBJECT_0) continue;
            }
#endif
            std::this_thread::sleep_for(std::chrono::duration<double>(remaining));
        }
    }
private:
    bool highResolution_ = false;
#ifdef _WIN32
    HANDLE timer_ = nullptr;
#endif
};
} // namespace demo
