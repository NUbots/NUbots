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
#ifndef MODULE_SUPPORT_DYNAMICSRECORDER_HPP
#define MODULE_SUPPORT_DYNAMICSRECORDER_HPP

#include <Eigen/Geometry>
#include <deque>
#include <nuclear>

namespace module::support {

    /// @brief DEBUG(dynamics alignment): logs a DYNREC line for every joint command sent to the robot, with the sensor
    /// sample it followed and NUSim's true torso and ball at that sample's time.
    class DynamicsRecorder : public NUClear::Reactor {
    public:
        explicit DynamicsRecorder(std::unique_ptr<NUClear::Environment> environment);

    private:
        /// @brief NUSim's ground truth at a time
        struct Truth {
            /// @brief When it was true
            NUClear::clock::time_point time;
            /// @brief Transform from the torso to the simulator's world {s}
            Eigen::Isometry3d Hst;
            /// @brief Position of the ball in {s} (m)
            Eigen::Vector3d rBSs;
            /// @brief Velocity of the ball in {s} (m/s)
            Eigen::Vector3d vBs;
        };
        /// @brief Recent ground truth, oldest first
        std::deque<Truth> truth;
    };

}  // namespace module::support

#endif  // MODULE_SUPPORT_DYNAMICSRECORDER_HPP
