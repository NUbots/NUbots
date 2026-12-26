/*
 * MIT License
 *
 * Copyright (c) 2026 NUbots
 *
 * This file is part of the NUbots codebase.
 * See https://github.com/NUbots/NUbots for further info.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef UTILITY_SUPPORT_TIME_HPP
#define UTILITY_SUPPORT_TIME_HPP

#include <chrono>
#include <nuclear>

namespace utility::support {

    /// @brief Converts a duration in seconds, such as a value from a configuration file, to a clock duration
    /// @param seconds The duration in seconds
    /// @return The same duration as a clock duration
    inline NUClear::clock::duration from_seconds(const double seconds) {
        return std::chrono::duration_cast<NUClear::clock::duration>(std::chrono::duration<double>(seconds));
    }

    /// @brief Converts a duration to seconds, such as for a log message
    /// @tparam Rep The representation of the duration's ticks
    /// @tparam Period The length of one of the duration's ticks
    /// @param duration The duration
    /// @return The same duration in seconds
    template <typename Rep, typename Period>
    double to_seconds(const std::chrono::duration<Rep, Period>& duration) {
        return std::chrono::duration<double>(duration).count();
    }

}  // namespace utility::support

#endif  // UTILITY_SUPPORT_TIME_HPP
