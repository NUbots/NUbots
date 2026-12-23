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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_OBSERVATION_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_OBSERVATION_HPP

#include <array>
#include <cstddef>
#include <vector>

#include "utility/platform/Booster/k1_joints.hpp"

namespace module::skill::ball_skill {

    /// @brief Number of joints the policies observe and move, in JointIndexK1 order
    inline constexpr std::size_t JOINT_COUNT = utility::platform::Booster::k1::JOINT_COUNT;
    /// @brief Every term is observed over the last three control steps, oldest first
    inline constexpr std::size_t HISTORY = 3;
    /// @brief Length of the ball velocity command (vx, vy)
    inline constexpr std::size_t COMMAND_DIM = 2;
    /// @brief Length of the ball in the head camera (x, y, z, visible)
    inline constexpr std::size_t BALL_DIM = 4;
    /// @brief Length of one step of the observation
    inline constexpr std::size_t FRAME_DIM = 3 + 3 + 3 * JOINT_COUNT + COMMAND_DIM + BALL_DIM;
    /// @brief Length of the whole observation
    inline constexpr std::size_t INPUT_SIZE = HISTORY * FRAME_DIM;

    /// @brief The ball observation before the first sighting
    inline constexpr std::array<float, BALL_DIM> NO_BALL = {0.5f, 0.0f, -0.8f, 0.0f};

    /// @brief One control step of the seven observation terms
    struct Frame {
        /// @brief Angular velocity of the torso (rad/s)
        std::array<float, 3> gyro{};
        /// @brief Direction of gravity in the torso's frame
        std::array<float, 3> gravity{};
        /// @brief Joint positions less the policy's default pose (rad)
        std::array<float, JOINT_COUNT> q{};
        /// @brief Joint velocities (rad/s)
        std::array<float, JOINT_COUNT> dq{};
        /// @brief The previous raw output of the policy
        std::array<float, JOINT_COUNT> action{};
        /// @brief Ball velocity command in the robot's yaw frame (m/s)
        std::array<float, COMMAND_DIM> command{};
        /// @brief The ball in the policies' camera frame (m), and whether it is seen
        std::array<float, BALL_DIM> ball{};
    };

    /// @brief The last control steps of the observation. Every ball skill takes the same one, so it carries over from
    /// one skill to the next.
    class Observation {
    public:
        /// @brief Adds the newest step. The first step after a reset fills the whole history, as in training.
        void push(const Frame& frame);

        /// @brief Forgets the history
        void reset();

        /// @brief Gets the policies' input
        /// @return The terms one after the other, each as its steps oldest first
        [[nodiscard]] std::vector<float> input() const;

    private:
        /// @brief The steps, oldest first
        std::array<Frame, HISTORY> frames{};
        /// @brief Whether there has been a step since the last reset
        bool primed = false;
    };

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_OBSERVATION_HPP
