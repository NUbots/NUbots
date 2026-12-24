/*
 * MIT License
 *
 * Copyright (c) 2018 NUbots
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
#ifndef TIMER_HPP
#define TIMER_HPP

#include <chrono>
#include <iostream>

/// @brief Simple stopwatch for timing sections of code, printing each lap to stdout
class Timer {
public:
    /// @brief When the current lap started
    std::chrono::steady_clock::time_point t;

    /// @brief Creates a timer and starts the first lap
    Timer() : t(std::chrono::steady_clock::now()) {}

    /// @brief Prints the time since the lap started, in microseconds, then starts a new lap
    /// @param c Label printed before the time
    template <size_t N>
    inline void measure(const char (&c)[N]) {
        auto end = std::chrono::steady_clock::now();

        auto val = end - t;

        auto v = std::chrono::duration_cast<std::chrono::duration<uint64_t, std::micro>>(val).count();

        std::cout << c << " " << v << "µs" << std::endl;

        t = std::chrono::steady_clock::now();
    }

    /// @brief Starts a new lap without printing
    inline void reset() {
        t = std::chrono::steady_clock::now();
    }
};

#endif  // TIMER_HPP
