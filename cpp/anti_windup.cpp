/**
 * @file anti_windup.cpp
 * @brief Implementation of anti-windup logic
 */

#include "anti_windup.h"

double anti_windup(double Dui, WindupMode windup) {
    // Prevent increase, decrease, or both
    if (windup == WindupMode::BOTH || windup == WindupMode::LOWER) {
        // Same as std::max(Dui, 0.0), so a NaN passes through
        Dui = (Dui < 0.0) ? 0.0 : Dui;
    }

    if (windup == WindupMode::BOTH || windup == WindupMode::UPPER) {
        // Same as std::min(Dui, 0.0), so a NaN passes through
        Dui = (0.0 < Dui) ? 0.0 : Dui;
    }

    return Dui;
}
