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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_BALL_TRACK_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_BALL_TRACK_HPP

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <deque>
#include <optional>

namespace module::skill::ball_skill {

    /// @brief Length of BallTrack's input, which some policies take after the observation
    inline constexpr std::size_t TRACK_DIM = 12;

    /// @brief Where the ball is and how it moves, from its detections over the last while. A straight line is fitted
    /// through the detections (from the torso at their image, world axes: see TorsoTrack) of the last 0.4 s and of the
    /// last 1.2 s, carried on to now and put in the robot's yaw frame. It gives the same numbers as mjlab's
    /// mdp.ball_track, which the policies were trained with.
    class BallTrack {
    public:
        /// @brief Adds a detection
        /// @param image_time When its image was taken, in seconds
        /// @param rBTw The ball from the torso, x and y in the world's axes (m)
        void add(const double& image_time, const Eigen::Vector2d& rBTw);

        /// @brief Forgets the detections if the robot's heading in the world jumped since the last step: odometry
        /// starts again from zero at a mode change, and the points no longer have the same axes
        /// @param now Time in seconds
        /// @param yaw The robot's heading in the world (rad)
        void check_jump(const double& now, const double& yaw);

        /// @brief Gets the policies' input
        /// @param now Time in seconds
        /// @param yaw The robot's heading in the world (rad)
        /// @return For each window: x, y (m), vx, vy (m/s), all / 3 and within +-4; detections / 10; age of the newest
        /// (s)
        [[nodiscard]] std::array<float, TRACK_DIM> input(const double& now, const double& yaw) const;

    private:
        /// @brief A sighting of the ball
        struct Detection {
            /// @brief When its image was taken, in seconds
            double time = 0.0;
            /// @brief The ball from the torso, x and y in the world's axes (m)
            Eigen::Vector2d rBTw = Eigen::Vector2d::Zero();
        };
        /// @brief The robot's heading at a time
        struct Heading {
            /// @brief Time in seconds
            double time = 0.0;
            /// @brief Heading in the world (rad)
            double yaw = 0.0;
        };

        /// @brief Most detections kept, as trained
        static constexpr std::size_t CAPACITY = 24;
        /// @brief Lengths of the windows a line is fitted over, as trained (s)
        static constexpr std::array<double, 2> WINDOWS = {0.4, 1.2};
        /// @brief Fastest the ball can have come from an older detection, as trained (m/s)
        static constexpr double MAX_BALL_SPEED = 6.0;
        /// @brief Added to the spread of the times, so that few detections give a low speed, as trained (s^2)
        static constexpr double RIDGE = 0.005;
        /// @brief Shortest time between two detections, as trained (s)
        static constexpr double MIN_INTERVAL = 0.025;

        /// @brief The detections, oldest first
        std::deque<Detection> detections{};
        /// @brief The robot's heading at the last step
        std::optional<Heading> last_heading{};
    };

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_BALL_TRACK_HPP
