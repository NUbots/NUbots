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
#ifndef UTILITY_MOTION_AVOIDANCE_HPP
#define UTILITY_MOTION_AVOIDANCE_HPP

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace utility::motion::avoidance {

    /// @brief How carefully to walk near other robots
    struct Config {
        /// @brief Robots are taken to be where they will be this much later (s)
        double lead_time = 0.4;
        /// @brief The fastest a robot is taken to move (m/s)
        double max_robot_speed = 1.0;
        /// @brief Distance between robot centres at which no speed towards a robot is left (m)
        double stop_distance = 0.75;
        /// @brief Speed towards a robot allowed per metre beyond stop_distance (1/s)
        double closing_gain = 1.5;
        /// @brief Speed always allowed towards a robot that the target is within beside_distance of (m/s)
        double min_closing_speed = 0.45;
        /// @brief How near a robot the target is for that (m)
        double beside_distance = 0.8;
        /// @brief Speed round a robot straight in the way (m/s)
        double sidestep_speed = 0.45;
        /// @brief Speed away from a robot nearer than stop_distance that the target is not beside (m/s)
        double back_off_speed = 0.4;
    };

    /// @brief Where a robot will be shortly, from where it is and how fast it is going
    /// @param position Where it is
    /// @param velocity How fast it is going, as tracked. Tracked velocities can jump, so it is taken as at most
    /// max_speed
    /// @param lead_time How far ahead to look (s)
    /// @param max_speed The fastest a robot is taken to move (m/s)
    inline Eigen::Vector2d lead(const Eigen::Vector2d& position,
                                const Eigen::Vector2d& velocity,
                                double lead_time,
                                double max_speed) {
        const double speed = velocity.norm();
        if (speed < 1e-6) {
            return position;
        }
        return position + velocity * (std::min(speed, max_speed) / speed) * lead_time;
    }

    /// @brief Slows the part of a walk command that goes towards other robots, more the closer they are, and steps
    /// round the ones in the way. Moving away from or past them is left alone.
    /// @param velocity Commanded translational velocity in the robot frame (m/s)
    /// @param robots Other robots' positions in the robot frame (m)
    /// @param target Where we are walking to, in the robot frame (m)
    /// @param stop_distance Distance between robot centres at which only min_speed towards a robot is left (m)
    /// @param gain Speed towards a robot allowed per metre beyond stop_distance (1/s)
    /// @param min_speed Speed always allowed towards a robot that the target is beside, so a ball next to one can still
    /// be reached (m/s). There is no need to get that near any other.
    /// @param beside How near a robot the target is for that (m)
    /// @param sidestep Speed round a robot straight in the way (m/s), always to the right, so two of ours that meet
    /// pass each other
    /// @param back_off Speed away from a robot nearer than stop_distance that the target is not beside (m/s)
    inline Eigen::Vector2d limit_closing_speed(Eigen::Vector2d velocity,
                                               const std::vector<Eigen::Vector2d>& robots,
                                               const Eigen::Vector2d& target,
                                               double stop_distance,
                                               double gain,
                                               double min_speed,
                                               double beside,
                                               double sidestep,
                                               double back_off = 0.0) {
        for (const auto& robot : robots) {
            const double distance = robot.norm();
            if (distance < 1e-3) {
                continue;
            }
            const Eigen::Vector2d towards = robot / distance;
            const double closing          = velocity.dot(towards);
            const bool at_target          = (target - robot).norm() < beside;
            const double allowed = std::max(at_target ? min_speed : -back_off, gain * (distance - stop_distance));
            // Only for robots in the way: passing beside one is not closing on it for long. Unless it is right next to
            // us, when two that walk the same way drift into each other
            constexpr double NEXT_TO = 0.1;  // m beyond stop_distance
            const bool in_the_way    = closing > 0.5 * velocity.norm();
            if (closing > allowed && (in_the_way || distance < stop_distance + NEXT_TO)) {
                velocity -= (closing - allowed) * towards;
                const Eigen::Vector2d right(towards.y(), -towards.x());
                if (in_the_way && !at_target && std::abs(velocity.dot(right)) < sidestep) {
                    velocity += (std::copysign(sidestep, velocity.dot(right) + 0.1) - velocity.dot(right)) * right;
                }
            }
        }
        return velocity;
    }

    /// @brief limit_closing_speed with the settings in cfg
    /// @param velocity Commanded translational velocity in the robot frame (m/s)
    /// @param robots Other robots' positions in the robot frame (m), led by lead()
    /// @param target Where we are walking to, in the robot frame (m)
    /// @param make_way Whether we are going nowhere in particular, so back away even from a robot beside the target
    /// @param cfg How carefully to walk
    /// @return The velocity to walk at instead (m/s)
    [[nodiscard]] inline Eigen::Vector2d walk_carefully(const Eigen::Vector2d& velocity,
                                                        const std::vector<Eigen::Vector2d>& robots,
                                                        const Eigen::Vector2d& target,
                                                        bool make_way,
                                                        const Config& cfg) {
        return limit_closing_speed(velocity,
                                   robots,
                                   target,
                                   cfg.stop_distance,
                                   cfg.closing_gain,
                                   cfg.min_closing_speed,
                                   make_way ? 0.0 : cfg.beside_distance,
                                   cfg.sidestep_speed,
                                   cfg.back_off_speed);
    }

}  // namespace utility::motion::avoidance

#endif  // UTILITY_MOTION_AVOIDANCE_HPP
