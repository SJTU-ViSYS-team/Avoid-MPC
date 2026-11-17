#pragma once
#include <algorithm>
#include <string>
#include <vector>

inline std::vector<double> MpcTerminalReference(
    const std::vector<double> &lastReference, const std::string &task,
    double speed, double horizon, double positionX) {
    auto target = lastReference;
    // External references already specify the full terminal P/V/A state.
    if (task != "reference") {
        target[0] += std::max(0.0, speed * horizon -
                                   std::max(0.0, target[0] - positionX));
        target[1] = 0.0;
    }
    return target;
}
