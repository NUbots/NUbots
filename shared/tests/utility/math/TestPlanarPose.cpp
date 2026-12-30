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

#include "utility/math/euler.hpp"

using Catch::Matchers::WithinAbs;
using utility::math::euler::flatten_transform;
using utility::math::euler::planar_pose_error;
using utility::math::euler::planar_pose_to_transform;
using utility::math::euler::transform_to_planar_pose;

namespace {
    /// A transform at (x, y, z) with the given roll, pitch and yaw, from {b} to an unnamed frame {a}
    Eigen::Isometry3d pose(const Eigen::Vector3d& translation,
                           const double roll,
                           const double pitch,
                           const double yaw) {
        Eigen::Isometry3d Hab = Eigen::Isometry3d::Identity();
        Hab.translation()     = translation;
        Hab.linear() =
            (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
             * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                .toRotationMatrix();
        return Hab;
    }
}  // namespace

SCENARIO("transform_to_planar_pose keeps the xy translation and the yaw", "[utility][math][euler][planar_pose]") {
    GIVEN("a transform that is tilted and raised off the xy plane") {
        const Eigen::Isometry3d H = pose({1.0, -2.0, 0.5}, 0.05, -0.1, 0.4);

        WHEN("it is converted to a planar pose") {
            const Eigen::Vector3d planar = transform_to_planar_pose(H);

            THEN("x and y are its translation and yaw is its rotation about z") {
                CHECK_THAT(planar.x(), WithinAbs(1.0, 1e-12));
                CHECK_THAT(planar.y(), WithinAbs(-2.0, 1e-12));
                CHECK_THAT(planar.z(), WithinAbs(0.4, 1e-12));
            }
        }
    }
}

SCENARIO("planar_pose_to_transform builds a transform flat on the xy plane", "[utility][math][euler][planar_pose]") {
    const Eigen::Vector3d planar(1.0, -2.0, 0.5);
    const Eigen::Isometry3d H = planar_pose_to_transform(planar);

    THEN("it matches a transform built directly from x, y and yaw") {
        CHECK(H.isApprox(pose({1.0, -2.0, 0.0}, 0.0, 0.0, 0.5), 1e-12));
    }
    THEN("converting it back gives the same planar pose") {
        CHECK(transform_to_planar_pose(H).isApprox(planar, 1e-12));
    }
}

SCENARIO("flatten_transform recovers the planar part of a composed transform", "[utility][math][euler][planar_pose]") {
    GIVEN("a frame {w} flat on the field {f}, and a torso {t} that is tilted and above the ground") {
        const Eigen::Isometry3d Hfw_true = pose({1.0, -2.0, 0.0}, 0.0, 0.0, 0.5);
        const Eigen::Isometry3d Hwt      = pose({0.3, 0.4, 0.5}, 0.05, -0.1, 0.2);
        const Eigen::Isometry3d Hft      = Hfw_true * Hwt;

        WHEN("Hfw is found by flattening Hft * Htw") {
            const Eigen::Isometry3d Hfw = flatten_transform(Hft * Hwt.inverse());

            THEN("it matches the true Hfw") {
                CHECK(Hfw.isApprox(Hfw_true, 1e-9));
            }
            THEN("it is flat on the ground plane") {
                CHECK_THAT(Hfw.translation().z(), WithinAbs(0.0, 1e-12));
                CHECK(Hfw.linear().col(2).isApprox(Eigen::Vector3d::UnitZ(), 1e-12));
            }
        }
    }
}

SCENARIO("planar_pose_error compares two transforms in the same frame", "[utility][math][euler][planar_pose]") {
    const Eigen::Isometry3d b = pose({1.0, 2.0, 0.5}, 0.0, 0.0, 0.1);

    WHEN("the transforms are the same") {
        THEN("the error is zero") {
            CHECK(planar_pose_error(b, b).isZero(1e-12));
        }
    }

    WHEN("they differ in position and yaw") {
        const Eigen::Isometry3d a   = pose({1.2, 1.7, 0.4}, 0.0, 0.0, 0.3);
        const Eigen::Vector3d error = planar_pose_error(a, b);

        THEN("the error is a minus b") {
            CHECK_THAT(error.x(), WithinAbs(0.2, 1e-12));
            CHECK_THAT(error.y(), WithinAbs(-0.3, 1e-12));
            CHECK_THAT(error.z(), WithinAbs(0.2, 1e-12));
        }
    }

    WHEN("the yaws are either side of ±pi") {
        const Eigen::Isometry3d near_pi       = pose({0.0, 0.0, 0.0}, 0.0, 0.0, std::numbers::pi - 0.05);
        const Eigen::Isometry3d near_minus_pi = pose({0.0, 0.0, 0.0}, 0.0, 0.0, -std::numbers::pi + 0.05);

        THEN("the yaw error is the short way round") {
            CHECK_THAT(planar_pose_error(near_minus_pi, near_pi).z(), WithinAbs(0.1, 1e-9));
        }
    }
}
