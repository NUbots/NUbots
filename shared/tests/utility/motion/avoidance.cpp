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
#include "utility/motion/avoidance.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using utility::motion::avoidance::lead;
using utility::motion::avoidance::limit_closing_speed;

TEST_CASE("A moving robot is led, by no more than the fastest one can go", "[Avoidance]") {
    REQUIRE((lead({2.0, 0.0}, {-0.5, 0.0}, 0.4, 1.0) - Eigen::Vector2d(1.8, 0.0)).norm() == Approx(0.0).margin(1e-9));
    REQUIRE((lead({2.0, 0.0}, {-9.0, 0.0}, 0.4, 1.0) - Eigen::Vector2d(1.6, 0.0)).norm() == Approx(0.0).margin(1e-9));
    REQUIRE(lead({2.0, 1.0}, {0.0, 0.0}, 0.4, 1.0) == Eigen::Vector2d(2.0, 1.0));
}

TEST_CASE("Walking at another robot at a ball beside it slows with the distance, but not to a stop", "[Avoidance]") {
    const Eigen::Vector2d ahead(1.5, 0.0);
    const auto to = [&](double x) {
        return limit_closing_speed(ahead, {{x, 0.0}}, {x, 0.3}, 0.6, 1.0, 0.3, 1.0, 0.45).x();
    };
    REQUIRE(to(3.0) == Approx(1.5));
    REQUIRE(to(1.4) == Approx(0.8));
    REQUIRE(to(0.5) == Approx(0.3));
}

TEST_CASE("Walking away from or past another robot is not slowed", "[Avoidance]") {
    const Eigen::Vector2d ahead(1.5, 0.0);
    const Eigen::Vector2d far(4.0, 0.0);
    REQUIRE(limit_closing_speed(ahead, {{-0.5, 0.0}}, far, 0.6, 1.0, 0.3, 1.0, 0.45) == ahead);
    REQUIRE(limit_closing_speed(ahead, {{0.1, 0.7}}, far, 0.6, 1.0, 0.3, 1.0, 0.45) == ahead);
}

TEST_CASE("A robot in the way of somewhere else is not walked into, but stepped round", "[Avoidance]") {
    const Eigen::Vector2d v =
        limit_closing_speed({1.0, 0.0}, {{0.5, 0.0}}, Eigen::Vector2d(4.0, 0.0), 0.5, 1.5, 0.45, 1.0, 0.45);
    REQUIRE(v.x() == Approx(0.0).margin(1e-9));
    REQUIRE(v.y() == Approx(-0.45));
    // On the way round it to the left already, it carries on that way
    const Eigen::Vector2d left =
        limit_closing_speed({1.0, 0.3}, {{0.5, 0.0}}, Eigen::Vector2d(4.0, 0.0), 0.5, 1.5, 0.45, 1.0, 0.45);
    REQUIRE(left.y() == Approx(0.45));
}

TEST_CASE("Two robots walking the same way don't drift into each other", "[Avoidance]") {
    // Ahead and a little towards the one beside us
    const Eigen::Vector2d v =
        limit_closing_speed({1.0, 0.3}, {{0.0, 0.55}}, Eigen::Vector2d(4.0, 0.0), 0.5, 1.5, 0.45, 1.0, 0.45);
    REQUIRE(v.x() == Approx(1.0));
    REQUIRE(v.y() == Approx(0.075));
    // Further off it is only passing
    const Eigen::Vector2d past =
        limit_closing_speed({1.0, 0.3}, {{0.0, 0.75}}, Eigen::Vector2d(4.0, 0.0), 0.5, 0.1, 0.45, 1.0, 0.45);
    REQUIRE(past.y() == Approx(0.3));
}

TEST_CASE("A robot that comes too near is backed away from, unless we are going there", "[Avoidance]") {
    const Eigen::Vector2d still(0.0, 0.0), near(0.5, 0.0);
    // Standing where we are
    REQUIRE(limit_closing_speed(still, {near}, still, 0.75, 1.5, 0.45, 0.0, 0.45, 0.4).x() == Approx(-0.375));
    REQUIRE(limit_closing_speed(still, {{0.3, 0.0}}, still, 0.75, 1.5, 0.45, 0.0, 0.45, 0.4).x() == Approx(-0.4));
    // At a ball beside it
    REQUIRE(limit_closing_speed({0.4, 0.0}, {near}, {0.4, 0.2}, 0.75, 1.5, 0.45, 0.8, 0.45, 0.4).x() == Approx(0.4));
}

TEST_CASE("Making way backs off from a robot beside the target, and going to the target does not", "[Avoidance]") {
    const utility::motion::avoidance::Config cfg{};
    const std::vector<Eigen::Vector2d> robots{{0.6, 0.0}};
    const Eigen::Vector2d ahead(1.0, 0.0);
    const Eigen::Vector2d target(0.6, 0.3);
    CHECK(utility::motion::avoidance::walk_carefully(ahead, robots, target, false, cfg).x()
          == Approx(cfg.min_closing_speed));
    CHECK(utility::motion::avoidance::walk_carefully(ahead, robots, target, true, cfg).x() < 0.0);
}
