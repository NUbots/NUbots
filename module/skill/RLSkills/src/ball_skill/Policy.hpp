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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_POLICY_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_POLICY_HPP

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "Observation.hpp"

#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill::ball_skill {

    /// @brief Puts a joint name from mjlab in lower case without the A or AA that mjlab starts some with, which puts
    /// MuJoCo's joints in order ("AAHead_yaw", "ALeft_Shoulder_Pitch")
    [[nodiscard]] std::string canonical(std::string name);

    /// @brief One exported mjlab ball-skill policy. The joint order, default pose, action scale and gains are read from
    /// the file's metadata, so a retrained policy with the same layout needs no configuration change.
    class Policy {
    public:
        /// @brief Loads a policy
        /// @param path Path to the ONNX file
        /// @param device "cpu", or "gpu" for TensorRT
        /// @throws std::runtime_error if the file cannot be loaded or does not have the ball skills' layout
        Policy(const std::string& path, const std::string& device);

        /// @brief Runs the policy
        /// @param input The observation, followed by the ball track if the policy takes it
        /// @return The raw action, kept within the limit it was in training
        [[nodiscard]] std::array<float, JOINT_COUNT> infer(const std::vector<float>& input);

        /// @brief Joint positions the actions are offsets from (rad)
        [[nodiscard]] const std::array<double, JOINT_COUNT>& default_pose() const;
        /// @brief Size of each joint's action (rad)
        [[nodiscard]] const std::array<double, JOINT_COUNT>& action_scale() const;
        /// @brief Position gains
        [[nodiscard]] const std::array<double, JOINT_COUNT>& kp() const;
        /// @brief Velocity gains
        [[nodiscard]] const std::array<double, JOINT_COUNT>& kd() const;
        /// @brief Whether the policy takes the ball track after the observation
        [[nodiscard]] bool takes_track() const;

    private:
        /// @brief Raw actions are kept within this, as in training: the policies see their own last output, and in rare
        /// episodes it grew without limit
        static constexpr float ACTION_LIMIT = 30.0f;

        /// @brief Path to the ONNX file, for errors
        std::string path;
        /// @brief The loaded network
        std::unique_ptr<utility::onnx::ONNXRuntime> runtime;
        /// @brief Joint positions the actions are offsets from (rad)
        std::array<double, JOINT_COUNT> pose{};
        /// @brief Size of each joint's action (rad)
        std::array<double, JOINT_COUNT> scale{};
        /// @brief Position gains
        std::array<double, JOINT_COUNT> stiffness{};
        /// @brief Velocity gains
        std::array<double, JOINT_COUNT> damping{};
        /// @brief Whether the policy takes the ball track after the observation
        bool track = false;

        /// @brief Throws an error about this file
        [[noreturn]] void fail(const std::string& what) const;
        /// @brief Gets a metadata property the file must have
        [[nodiscard]] std::vector<std::string> list(const std::string& key) const;
        /// @brief Gets a metadata property with a number for each joint
        [[nodiscard]] std::array<double, JOINT_COUNT> numbers(const std::string& key) const;
    };

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_POLICY_HPP
