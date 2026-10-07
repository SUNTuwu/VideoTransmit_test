#include "pacing.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace demo;
static void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
int main() { try {
    FrameSchedule schedule(10, 120);
    // Normal slightly late OS wakes must not accumulate drift.
    for (int i = 0; i < 12000; ++i) {
        require(std::abs(schedule.deadline() - (10.0 + i / 120.0)) < 1e-8,
                "steady deadlines drift");
        schedule.advance(schedule.deadline() + 0.0002);
    }
    require(schedule.skipped() == 0, "normal wakes skipped slots");
    // A 55 ms driver stall cannot cause six old frames to be resubmitted.
    schedule.reset(200, 120);
    schedule.advance(200.055);
    require(schedule.skipped() == 6, "stall missed-slot count");
    require(schedule.deadline() > 200.055 && schedule.deadline() <= 200.055 + 1.0 / 120,
            "stall leaves an expired or too distant deadline");
    schedule.reset(300, 60);
    require(schedule.deadline() == 300, "rate switch should render immediately");
    schedule.advance(300);
    require(std::abs(schedule.deadline() - (300 + 1.0 / 60)) < 1e-10,
            "rate switch does not use new period");
    require(schedule.skipped() == 6, "rate switch must retain cumulative metrics");
    bool rejected = false;
    try { schedule.reset(0, std::numeric_limits<double>::quiet_NaN()); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "nonfinite rate accepted");
    std::cout << "PASS pacing drift, stall discard, rate switch, invalid rate\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << "FAIL " << error.what() << '\n'; return 1;
} }
