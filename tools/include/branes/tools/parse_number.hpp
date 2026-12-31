// SPDX-License-Identifier: MIT
//
// branes/tools/parse_number.hpp — strict numbers for command lines: the whole
// text must be one finite number (std::stod alone takes "2junk", "nan" and
// "inf"), and an integer must be whole and in range before it is converted,
// since converting an out-of-range double to an integer is undefined.

#ifndef BRANES_TOOLS_PARSE_NUMBER_HPP
#define BRANES_TOOLS_PARSE_NUMBER_HPP

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace branes::tools {

/// The finite number `text` spells; throws std::invalid_argument naming `what`.
[[nodiscard]] inline double parse_number(const std::string& what, const std::string& text) {
    std::size_t used = 0;
    double v = 0.0;
    try {
        v = std::stod(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used == 0 || used != text.size() || !std::isfinite(v))
        throw std::invalid_argument(what + ": '" + text + "' is not a finite number");
    return v;
}

/// `v` as an integer in [lo, hi]; throws std::invalid_argument naming `what`.
[[nodiscard]] inline int to_integer(const std::string& what, double v, int lo, int hi = 1000000) {
    if (!(v >= lo && v <= hi) || v != std::floor(v))
        throw std::invalid_argument(what + ": needs a whole number from " + std::to_string(lo) + " to " +
                                    std::to_string(hi));
    return static_cast<int>(v);
}

}  // namespace branes::tools

#endif  // BRANES_TOOLS_PARSE_NUMBER_HPP
