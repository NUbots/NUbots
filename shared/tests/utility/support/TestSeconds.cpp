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

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>

#include "utility/support/seconds.hpp"

using Catch::Matchers::WithinAbs;
using utility::support::from_seconds;
using utility::support::to_seconds;

SCENARIO("Seconds convert to clock durations", "[utility][support][seconds]") {
    REQUIRE(from_seconds(0.5) == std::chrono::milliseconds(500));
    REQUIRE(from_seconds(0.001) == std::chrono::milliseconds(1));
    REQUIRE(from_seconds(5.0) == std::chrono::seconds(5));
    REQUIRE(from_seconds(0.0) == NUClear::clock::duration::zero());
}

SCENARIO("Durations convert to seconds", "[utility][support][seconds]") {
    REQUIRE_THAT(to_seconds(std::chrono::milliseconds(500)), WithinAbs(0.5, 1e-12));
    REQUIRE_THAT(to_seconds(std::chrono::seconds(5)), WithinAbs(5.0, 1e-12));
    REQUIRE_THAT(to_seconds(from_seconds(0.25)), WithinAbs(0.25, 1e-12));
}
