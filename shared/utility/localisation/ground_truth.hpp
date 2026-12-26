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

#ifndef UTILITY_LOCALISATION_GROUND_TRUTH_HPP
#define UTILITY_LOCALISATION_GROUND_TRUTH_HPP

#include <Eigen/Geometry>
#include <memory>

#include "message/localisation/Field.hpp"

namespace utility::localisation {

    /// @brief Variance reported with ground truth, in m² for positions, rad² for yaw and (m/s)² for velocity.
    /// Near zero because the source knows the true state, but above zero so the covariance stays invertible.
    inline constexpr double GROUND_TRUTH_VARIANCE = 1e-6;

    /// @brief Finds where the odometry world {w} sits on the field from a field pose of the torso.
    /// {w} and {f} share the ground plane, so only the planar part (x, y, yaw) of Hft * Htw is kept.
    /// @param Hft Torso {t} to field {f}
    /// @param Htw World {w} to torso {t}, from odometry at the same time as Hft
    /// @return World {w} to field {f}, flat on the ground plane
    [[nodiscard]] Eigen::Isometry3d planar_Hfw(const Eigen::Isometry3d& Hft, const Eigen::Isometry3d& Htw);

    /// @brief Compares an estimated torso pose on the field against ground truth
    /// @param Hft_estimate Estimated torso {t} to field {f}
    /// @param Hft_truth True torso {t} to field {f}
    /// @return Estimate minus truth as (x, y) in metres and yaw in radians, with yaw wrapped to [-pi, pi]
    [[nodiscard]] Eigen::Vector3d field_pose_error(const Eigen::Isometry3d& Hft_estimate,
                                                   const Eigen::Isometry3d& Hft_truth);

    /// @brief Builds the Field a field localisation module emits when it uses ground truth in place of its estimate
    /// @param Hft True torso {t} to field {f}
    /// @param Htw World {w} to torso {t}, from odometry at the same time as Hft
    /// @return A localised Field at the true pose, with GROUND_TRUTH_VARIANCE as its covariance
    [[nodiscard]] std::unique_ptr<message::localisation::Field> ground_truth_field(const Eigen::Isometry3d& Hft,
                                                                                   const Eigen::Isometry3d& Htw);

}  // namespace utility::localisation

#endif  // UTILITY_LOCALISATION_GROUND_TRUTH_HPP
