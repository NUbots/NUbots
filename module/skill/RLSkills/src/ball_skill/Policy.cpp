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
#include "Policy.hpp"

#include <algorithm>
#include <cctype>
#include <fmt/format.h>
#include <sstream>
#include <stdexcept>

#include "BallTrack.hpp"

namespace module::skill::ball_skill {

    namespace {
        /// @brief The K1's joints in JointIndexK1 order, as the metadata names them once canonical() is applied
        const std::array<std::string, JOINT_COUNT> JOINT_NAMES = {
            "head_yaw",          "head_pitch",      "left_shoulder_pitch",  "left_shoulder_roll",
            "left_elbow_pitch",  "left_elbow_yaw",  "right_shoulder_pitch", "right_shoulder_roll",
            "right_elbow_pitch", "right_elbow_yaw", "left_hip_pitch",       "left_hip_roll",
            "left_hip_yaw",      "left_knee_pitch", "left_ankle_pitch",     "left_ankle_roll",
            "right_hip_pitch",   "right_hip_roll",  "right_hip_yaw",        "right_knee_pitch",
            "right_ankle_pitch", "right_ankle_roll"};
    }  // namespace

    std::string canonical(std::string name) {
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return std::tolower(c); });
        const auto start = name.find_first_not_of('a');
        return start == std::string::npos ? name : name.substr(start);
    }

    Policy::Policy(const std::string& path, const std::string& device)
        : path(path), runtime(std::make_unique<utility::onnx::ONNXRuntime>(path, device)) {

        track = runtime->input_size() == INPUT_SIZE + TRACK_DIM;
        if ((runtime->input_size() != INPUT_SIZE && !track) || runtime->output_size() != JOINT_COUNT) {
            fail(fmt::format("the network is {} -> {}, the ball skills are {} or {} -> {}",
                             runtime->input_size(),
                             runtime->output_size(),
                             INPUT_SIZE,
                             INPUT_SIZE + TRACK_DIM,
                             JOINT_COUNT));
        }

        const auto names = list("joint_names");
        for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
            if (canonical(names[j]) != JOINT_NAMES[j]) {
                fail(fmt::format("joint {} is '{}', the K1's is '{}'", j, names[j], JOINT_NAMES[j]));
            }
        }

        const std::string layout =
            std::string("base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command,ball")
            + (track ? ",ball_track" : "");
        if (const auto observed = runtime->metadata("observation_names"); observed && *observed != layout) {
            fail(fmt::format("the observation is '{}', not '{}'", *observed, layout));
        }

        pose      = numbers("default_joint_pos");
        scale     = numbers("action_scale");
        stiffness = numbers("joint_stiffness");
        damping   = numbers("joint_damping");

        // mjlab's exporter can write placeholder gains, kp 1 and kd 0, which the robot could not stand up with
        if (std::any_of(stiffness.begin(), stiffness.end(), [](const double& kp) { return kp <= 1.0; })) {
            fail("the gains in its metadata are placeholders");
        }
    }

    std::array<float, JOINT_COUNT> Policy::infer(const std::vector<float>& input) {
        const std::vector<float> output = runtime->infer(input);
        std::array<float, JOINT_COUNT> action{};
        std::transform(output.begin(), output.end(), action.begin(), [](const float& a) {
            return std::clamp(a, -ACTION_LIMIT, ACTION_LIMIT);
        });
        return action;
    }

    const std::array<double, JOINT_COUNT>& Policy::default_pose() const {
        return pose;
    }

    const std::array<double, JOINT_COUNT>& Policy::action_scale() const {
        return scale;
    }

    const std::array<double, JOINT_COUNT>& Policy::kp() const {
        return stiffness;
    }

    const std::array<double, JOINT_COUNT>& Policy::kd() const {
        return damping;
    }

    bool Policy::takes_track() const {
        return track;
    }

    void Policy::fail(const std::string& what) const {
        throw std::runtime_error(fmt::format("Ball-skill policy {}: {}", path, what));
    }

    std::vector<std::string> Policy::list(const std::string& key) const {
        const auto value = runtime->metadata(key);
        if (!value) {
            fail(fmt::format("no '{}' in its metadata", key));
        }
        std::vector<std::string> parts{};
        std::stringstream stream(*value);
        for (std::string part; std::getline(stream, part, ',');) {
            parts.push_back(part);
        }
        if (parts.size() != JOINT_COUNT) {
            fail(fmt::format("'{}' has {} values, not {}", key, parts.size(), JOINT_COUNT));
        }
        return parts;
    }

    std::array<double, JOINT_COUNT> Policy::numbers(const std::string& key) const {
        const auto parts = list(key);
        std::array<double, JOINT_COUNT> values{};
        std::transform(parts.begin(), parts.end(), values.begin(), [](const std::string& v) { return std::stod(v); });
        return values;
    }

}  // namespace module::skill::ball_skill
