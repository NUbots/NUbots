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
#ifndef MODULE_SUPPORT_PERCEPTIONRECORDER_HPP
#define MODULE_SUPPORT_PERCEPTIONRECORDER_HPP

#include <Eigen/Geometry>
#include <deque>
#include <nuclear>

namespace module::support {

    /// @brief DEBUG(perception model): logs one PAMREC line per Yolo frame with the detection (as skill::RLSkills' ball
    /// skills would see it), NUSim's true ball in the same frame at the image time, and the robot's motion.
    class PerceptionRecorder : public NUClear::Reactor {
    public:
        explicit PerceptionRecorder(std::unique_ptr<NUClear::Environment> environment);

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
        /// @brief The robot's motion at a time
        struct Motion {
            /// @brief When it was measured
            NUClear::clock::time_point time;
            /// @brief Transform from the world to the torso
            Eigen::Isometry3d Htw;
            /// @brief Transform from the world to the camera
            Eigen::Isometry3d Hcw;
            /// @brief Angular velocity of the torso (rad/s)
            Eigen::Vector3d gyro;
            /// @brief Head yaw velocity (rad/s)
            double head_yaw_vel = 0.0;
            /// @brief Head pitch velocity (rad/s)
            double head_pitch_vel = 0.0;
            /// @brief Head yaw (rad)
            double head_yaw = 0.0;
            /// @brief Head pitch (rad)
            double head_pitch = 0.0;
        };
        /// @brief Recent ground truth, oldest first
        std::deque<Truth> truth;
        /// @brief The robot's recent motion, oldest first
        std::deque<Motion> motion;
        /// @brief Transform from the camera to the head pitch link
        Eigen::Isometry3d Hpc = Eigen::Isometry3d::Identity();
        /// @brief Position of the policies' camera in the head pitch link's frame (m)
        Eigen::Vector3d offset{0.06, 0.0, 0.07};
        /// @brief Radius of the ball (m)
        double ball_radius = 0.0785;
    };

}  // namespace module::support

#endif  // MODULE_SUPPORT_PERCEPTIONRECORDER_HPP
