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
#include <chrono>

#include "utility/input/PoseHistory.hpp"

using utility::input::PoseHistory;
using namespace std::chrono_literals;

namespace {
    /// A pose whose x translation identifies it
    Eigen::Isometry3d pose(const double x) {
        Eigen::Isometry3d H = Eigen::Isometry3d::Identity();
        H.translation().x() = x;
        return H;
    }

    double x_of(const std::optional<Eigen::Isometry3d>& H) {
        return H->translation().x();
    }
}  // namespace

SCENARIO("PoseHistory finds the pose nearest in time", "[utility][input][PoseHistory]") {
    const NUClear::clock::time_point t0{};
    PoseHistory history;
    history.set_duration(1s);

    WHEN("the history is empty") {
        THEN("there is no pose") {
            REQUIRE_FALSE(history.nearest(t0).has_value());
        }
    }

    WHEN("poses are added at 0, 100 and 200 ms") {
        history.add(t0, pose(0));
        history.add(t0 + 100ms, pose(1));
        history.add(t0 + 200ms, pose(2));

        THEN("a time before the first sample gives the first pose") {
            REQUIRE(x_of(history.nearest(t0 - 50ms)) == 0);
        }
        THEN("a time after the last sample gives the last pose") {
            REQUIRE(x_of(history.nearest(t0 + 500ms)) == 2);
        }
        THEN("an exact time gives that pose") {
            REQUIRE(x_of(history.nearest(t0 + 100ms)) == 1);
        }
        THEN("a time between two samples gives the closer one") {
            REQUIRE(x_of(history.nearest(t0 + 40ms)) == 0);
            REQUIRE(x_of(history.nearest(t0 + 60ms)) == 1);
            REQUIRE(x_of(history.nearest(t0 + 160ms)) == 2);
        }
    }

    WHEN("a sample is older than the duration when a new one is added") {
        history.add(t0, pose(0));
        history.add(t0 + 500ms, pose(1));
        history.add(t0 + 1500ms, pose(2));

        THEN("it is dropped and the oldest remaining sample is used for early times") {
            REQUIRE(x_of(history.nearest(t0)) == 1);
        }
    }
}
