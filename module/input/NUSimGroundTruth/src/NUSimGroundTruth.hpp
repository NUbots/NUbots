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
#ifndef MODULE_INPUT_NUSIMGROUNDTRUTH_HPP
#define MODULE_INPUT_NUSIMGROUNDTRUTH_HPP

#include <Eigen/Geometry>
#include <booster/idl/nav_msgs/Odometry.h>
#include <nuclear>
#include <string>

namespace module::input {

    /// @brief Publishes NUSim's ground truth (rt/nusim/gt/robot and rt/nusim/gt/ball) as RobotPoseGroundTruth and
    /// BallGroundTruth. It only publishes; whether ground truth is used is up to the subscribers.
    class NUSimGroundTruth : public NUClear::Reactor {
    private:
        struct Config {
            /// @brief Yaw from NUSim's world frame {s} to this robot's field frame {f}
            double world_to_field_yaw = 0.0;
            /// @brief How long a feed may go without a message before it is reported missing
            NUClear::clock::duration timeout{};
            /// @brief How often a missing feed is reported again
            NUClear::clock::duration warning_period{};
        } cfg;

        /// @brief Tracks whether one of the ground truth topics is arriving, so dropouts are reported once when they
        /// happen and then every warning_period, rather than on every check
        struct Feed {
            /// @brief What this feed carries, for the log messages
            std::string name;
            /// @brief The DDS topic the feed is read from
            std::string topic;
            /// @brief When the last message arrived, or the epoch if none ever has
            NUClear::clock::time_point last_received{};
            /// @brief Whether the feed was arriving the last time it was checked
            bool fresh = false;
            /// @brief Whether a warning has been logged since the feed was last arriving
            bool warned = false;
            /// @brief When the last warning was logged. Starts at construction so a feed that never arrives gets one
            /// warning_period to show up before it is reported
            NUClear::clock::time_point last_warning = NUClear::clock::now();
        };

        /// @brief NUSim's ground truth topics (nav_msgs/Odometry, simulator world frame), see NUSim's
        /// SdkBridge/PROTOCOL.md
        static constexpr const char* ROBOT_TOPIC = "rt/nusim/gt/robot";
        static constexpr const char* BALL_TOPIC  = "rt/nusim/gt/ball";

        Feed robot_feed{"robot pose", ROBOT_TOPIC};
        Feed ball_feed{"ball", BALL_TOPIC};

        /// @brief NUSim's world {s} to this robot's field {f}: a yaw about the centre mark, which both share
        [[nodiscard]] Eigen::Isometry3d Hfs() const;

        /// @brief Logs a warning when a ground truth feed drops out or never arrives, and when it comes back
        /// @param feed The feed to check
        void check_feed(Feed& feed);

    public:
        /// @brief Called by the powerplant to build and setup the NUSimGroundTruth reactor.
        explicit NUSimGroundTruth(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::input

#endif  // MODULE_INPUT_NUSIMGROUNDTRUTH_HPP
