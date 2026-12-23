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
#include "ball_skill/Camera.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using Catch::Approx;
using namespace module::skill::ball_skill;

TEST_CASE("A world point lands in the policies' camera frame", "[BallSkill]") {
    Camera camera;
    camera.Hpc    = Eigen::Isometry3d::Identity();
    camera.offset = Eigen::Vector3d(0.06, 0.0, 0.07);

    // The camera {c} sits 0.5 m above the world origin, axes aligned with the world
    Eigen::Isometry3d Hwc   = Eigen::Isometry3d::Identity();
    Hwc.translation()       = Eigen::Vector3d(0.0, 0.0, 0.5);
    const Eigen::Vector3d r = camera.to_policy(Eigen::Vector3d(1.0, 0.2, 0.0), Hwc.inverse());
    REQUIRE(r.x() == Approx(0.94));
    REQUIRE(r.y() == Approx(0.2));
    REQUIRE(r.z() == Approx(-0.57));

    // With the camera mounted pitched down on the head pitch link, Hpc rotates it back into {p}
    camera.Hpc.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d rBCc(1.0, 0.0, 0.0);
    const Eigen::Vector3d expected = camera.Hpc.linear() * rBCc - camera.offset;
    REQUIRE((camera.to_policy(rBCc, Eigen::Isometry3d::Identity()) - expected).norm() < 1e-12);
}

TEST_CASE("The field of view and range cut the ball observation", "[BallSkill]") {
    Camera camera;
    camera.hfov  = 106.2 * M_PI / 180.0;
    camera.vfov  = 95.0 * M_PI / 180.0;
    camera.range = 9.0;
    REQUIRE(camera.in_view(Eigen::Vector3d(1.0, 0.0, -0.5)));
    REQUIRE_FALSE(camera.in_view(Eigen::Vector3d(-1.0, 0.0, 0.0)));
    // 106.2 degrees wide: 60 degrees off axis is out
    REQUIRE_FALSE(camera.in_view(Eigen::Vector3d(std::cos(1.05), std::sin(1.05), 0.0)));
    REQUIRE(camera.in_view(Eigen::Vector3d(std::cos(0.9), std::sin(0.9), 0.0)));
    // 95 degrees tall: 50 degrees down is out
    REQUIRE_FALSE(camera.in_view(Eigen::Vector3d(1.0, 0.0, -std::tan(0.873))));
    REQUIRE_FALSE(camera.in_view(Eigen::Vector3d(9.5, 0.0, 0.0)));
}

TEST_CASE("A detection ray is put on the ball centre", "[BallSkill]") {
    Eigen::Isometry3d Hwc       = Eigen::Isometry3d::Identity();
    Hwc.translation()           = Eigen::Vector3d(0.0, 0.0, 1.0);
    const Eigen::Isometry3d Hcw = Hwc.inverse();

    const auto rBWw = ray_to_ball_centre(Eigen::Vector3d(1.0, 0.0, -1.0), Hcw, 0.1);
    REQUIRE(rBWw.has_value());
    REQUIRE(rBWw->x() == Approx(0.9));
    REQUIRE(rBWw->y() == Approx(0.0).margin(1e-12));
    REQUIRE(rBWw->z() == Approx(0.1));

    // Above the horizon the ray never reaches the ball's plane
    REQUIRE_FALSE(ray_to_ball_centre(Eigen::Vector3d(1.0, 0.0, 0.1), Hcw, 0.1).has_value());
}
