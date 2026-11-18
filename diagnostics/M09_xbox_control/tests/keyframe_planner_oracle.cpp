// Read-only oracle: exercise the actual firmware planner from Python fixtures.
#include "../src/keyframe_math.h"
#include <iostream>
int main() {
    int32_t delta, acceleration;
    uint32_t duration, speed;
    while (std::cin >> delta >> duration >> speed >> acceleration) {
        m09::keyframes::AxisPlan plan;
        std::cout << m09::keyframes::planAxis(0, delta, duration, speed, acceleration, plan) << '\n';
    }
}
