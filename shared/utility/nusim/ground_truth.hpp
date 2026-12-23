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
#ifndef UTILITY_NUSIM_GROUND_TRUTH_HPP
#define UTILITY_NUSIM_GROUND_TRUTH_HPP

#include <Eigen/Geometry>
#include <nuclear>

namespace utility::nusim {

    /// @brief NUSim's true robot torso and ball, in the simulator's world frame {s}. Emitted in-process by
    /// input::NUSimGroundTruth whenever both feeds are fresh, whether or not ground truth is used for
    /// localisation. For tests and benchmarks that score the robot, never for the robot's own decisions.
    struct GroundTruthState {
        /// @brief Transform from the torso to NUSim's world {s}
        Eigen::Isometry3d Hst = Eigen::Isometry3d::Identity();
        /// @brief Position of the ball in {s} (m)
        Eigen::Vector3d rBSs = Eigen::Vector3d::Zero();
        /// @brief Velocity of the ball in {s} (m/s)
        Eigen::Vector3d vBs = Eigen::Vector3d::Zero();
        /// @brief When it was true
        NUClear::clock::time_point time{};
    };

}  // namespace utility::nusim

#endif  // UTILITY_NUSIM_GROUND_TRUTH_HPP
