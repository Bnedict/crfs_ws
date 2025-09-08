#include <iostream>
#include "DubinsManeuver2d.hpp"

int main() {
    State2d start(0, 0, 0);
    State2d end(10, 10, 3.14 / 2);
    double rhoMin = 1.0;

    DubinsManeuver2d maneuver(start, end, rhoMin);

    std::cout << "Maneuver type: " << maneuver.maneuver().caseType << std::endl;
    std::cout << "Maneuver length: " << maneuver.maneuver().length << std::endl;

    auto points = maneuver.getSamplingPoints(1.0);
    for (const auto& point : points) {
        std::cout << "Point: (" << point.x << ", " << point.y << ", " << point.theta << ")" << std::endl;
    }

    return 0;
}
