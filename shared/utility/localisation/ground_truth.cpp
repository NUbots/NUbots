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
#include "ground_truth.hpp"

#include <cmath>

namespace utility::localisation {

    namespace {
        /// @brief The yaw of a rotation about the field's z axis
        double yaw_of(const Eigen::Isometry3d& transform) {
            return std::atan2(transform(1, 0), transform(0, 0));
        }
    }  // namespace

    Eigen::Isometry3d planar_Hfw(const Eigen::Isometry3d& Hft, const Eigen::Isometry3d& Htw) {
        const Eigen::Isometry3d Hfw_full = Hft * Htw;
        Eigen::Isometry3d Hfw            = Eigen::Isometry3d::Identity();
        Hfw.linear()      = Eigen::AngleAxisd(yaw_of(Hfw_full), Eigen::Vector3d::UnitZ()).toRotationMatrix();
        Hfw.translation() = Eigen::Vector3d(Hfw_full.translation().x(), Hfw_full.translation().y(), 0.0);
        return Hfw;
    }

    Eigen::Vector3d field_pose_error(const Eigen::Isometry3d& Hft_estimate, const Eigen::Isometry3d& Hft_truth) {
        const Eigen::Vector3d position_error = Hft_estimate.translation() - Hft_truth.translation();
        const double yaw_error               = yaw_of(Hft_estimate) - yaw_of(Hft_truth);
        // Wrap to [-pi, pi] so a small error across the ±pi boundary stays small
        const double wrapped_yaw_error = std::atan2(std::sin(yaw_error), std::cos(yaw_error));
        return {position_error.x(), position_error.y(), wrapped_yaw_error};
    }

    std::unique_ptr<message::localisation::Field> ground_truth_field(const Eigen::Isometry3d& Hft,
                                                                     const Eigen::Isometry3d& Htw) {
        auto field         = std::make_unique<message::localisation::Field>();
        field->Hfw         = planar_Hfw(Hft, Htw);
        field->covariance  = Eigen::Matrix3d::Identity() * GROUND_TRUTH_VARIANCE;
        field->uncertainty = field->covariance.trace();
        field->cost        = 0.0;
        field->hypotheses.emplace_back(Hft.translation().x(), Hft.translation().y(), yaw_of(Hft));
        field->localised = true;
        return field;
    }

}  // namespace utility::localisation
