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
#include <cmath>
#include <numbers>

#include "utility/localisation/ground_truth.hpp"

using Catch::Matchers::WithinAbs;
using utility::localisation::field_pose_error;
using utility::localisation::planar_Hfw;

namespace {
    /// A pose at (x, y, z) with the given roll, pitch and yaw, from the world to an unnamed frame {x}
    Eigen::Isometry3d pose(const Eigen::Vector3d& translation,
                           const double roll,
                           const double pitch,
                           const double yaw) {
        Eigen::Isometry3d Hxw = Eigen::Isometry3d::Identity();
        Hxw.translation()     = translation;
        Hxw.linear() =
            (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
             * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                .toRotationMatrix();
        return Hxw;
    }
}  // namespace

SCENARIO("planar_Hfw keeps only the ground plane part of Hft * Htw", "[utility][localisation][ground_truth]") {
    GIVEN("a torso that is tilted and above the ground") {
        const Eigen::Isometry3d Hfw_true = pose({1.0, -2.0, 0.0}, 0.0, 0.0, 0.5);
        const Eigen::Isometry3d Hwt      = pose({0.3, 0.4, 0.5}, 0.05, -0.1, 0.2);
        const Eigen::Isometry3d Hft      = Hfw_true * Hwt;

        WHEN("Hfw is recovered from the torso's field pose and the odometry") {
            const Eigen::Isometry3d Hfw = planar_Hfw(Hft, Hwt.inverse());

            THEN("it matches the true world to field transform") {
                CHECK(Hfw.isApprox(Hfw_true, 1e-9));
            }
            THEN("it is flat on the ground plane") {
                CHECK_THAT(Hfw.translation().z(), WithinAbs(0.0, 1e-12));
                CHECK(Hfw.linear().col(2).isApprox(Eigen::Vector3d::UnitZ(), 1e-12));
            }
        }
    }
}

SCENARIO("field_pose_error compares an estimate against ground truth", "[utility][localisation][ground_truth]") {
    const Eigen::Isometry3d truth = pose({1.0, 2.0, 0.5}, 0.0, 0.0, 0.1);

    WHEN("the estimate is exact") {
        THEN("the error is zero") {
            CHECK(field_pose_error(truth, truth).isZero(1e-12));
        }
    }

    WHEN("the estimate is offset in position and yaw") {
        const Eigen::Isometry3d estimate = pose({1.2, 1.7, 0.4}, 0.0, 0.0, 0.3);
        const Eigen::Vector3d error      = field_pose_error(estimate, truth);

        THEN("the error is estimate minus truth") {
            CHECK_THAT(error.x(), WithinAbs(0.2, 1e-12));
            CHECK_THAT(error.y(), WithinAbs(-0.3, 1e-12));
            CHECK_THAT(error.z(), WithinAbs(0.2, 1e-12));
        }
    }

    WHEN("the yaws are either side of ±pi") {
        const Eigen::Isometry3d near_pi       = pose({0.0, 0.0, 0.0}, 0.0, 0.0, std::numbers::pi - 0.05);
        const Eigen::Isometry3d near_minus_pi = pose({0.0, 0.0, 0.0}, 0.0, 0.0, -std::numbers::pi + 0.05);

        THEN("the yaw error is the short way round") {
            CHECK_THAT(field_pose_error(near_minus_pi, near_pi).z(), WithinAbs(0.1, 1e-9));
        }
    }
}
