/*
 * MIT License
 *
 * Copyright (c) 2009 NUbots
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
#ifndef MODULE_SKILL_RLGETUP_HPP
#define MODULE_SKILL_RLGETUP_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <nuclear>
#include <string>
#include <vector>

#include "extension/Behaviour.hpp"

#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill {

    /// Runs the mjlab K1 get-up-from-front policy at 50 Hz and emits the joint targets as a
    /// Director-arbitrated Servos subtask (honoured in CUSTOM mode).
    ///
    /// One observation frame, with no history, over the `policy_joints` joints:
    ///
    ///     gyro(3) | projected gravity(3) | q - default(N) | dq(N) | last action(N)
    ///
    /// The policy was only trained face down. Falls in any other orientation go to the firmware
    /// get-up when `firmware_fallback` is set. See README.md.
    class RLGetUp : public ::extension::behaviour::BehaviourReactor {
    public:
        /// All K1 joints, in the Booster SDK JointIndexK1 serial order
        static constexpr std::size_t JOINT_COUNT = 22;
        /// Head joints in JointIndexK1 order
        static constexpr std::size_t HEAD_YAW   = 0;
        static constexpr std::size_t HEAD_PITCH = 1;

        explicit RLGetUp(std::unique_ptr<NUClear::Environment> environment);

    private:
        struct Config {
            std::string model_path;
            /// Inference device: "cpu", or "gpu" for TensorRT with a CPU fallback
            std::string device = "cpu";
            /// JointIndexK1 indices the policy observes and acts on, in policy order
            std::vector<std::size_t> policy_joints{};
            /// Projected gravity x above which the robot counts as face down
            double face_down_gravity_x = 0.7;
            /// Hand falls the policy was not trained on to the firmware get-up
            bool firmware_fallback = true;
            /// Restart the policy from a fresh state after this long without standing (s)
            double episode_timeout = 10.0;
            /// Standing check: tilt (rad), knee flexion (rad) and gyro norm (rad/s) limits, held
            /// for upright_time (s)
            double upright_angle       = 0.35;
            double knee_extended_angle = 1.0;
            double settled_gyro        = 0.5;
            double upright_time        = 1.0;
            /// Training-time actuation, in JointIndexK1 order. Joints outside policy_joints are
            /// held at default_pose with their kp and kd.
            std::array<double, JOINT_COUNT> kp{};
            std::array<double, JOINT_COUNT> kd{};
            std::array<double, JOINT_COUNT> action_scale_joint{};
            std::array<double, JOINT_COUNT> default_pose{};
            /// Joint ranges the commanded position is clamped to, in JointIndexK1 order
            std::array<double, JOINT_COUNT> joint_lower{};
            std::array<double, JOINT_COUNT> joint_upper{};
        } cfg;

        /// Which get-up is running for the current task
        enum class Mode { NONE, POLICY, FIRMWARE };

        /// Length of the observation
        [[nodiscard]] std::size_t obs_dim() const {
            return 6 + 3 * cfg.policy_joints.size();
        }

        /// Loads the ONNX and checks its input and output sizes against the configured contract
        void load_model();

        /// Starts a fresh policy episode: zero last action, restart the episode clock
        void reset_policy_state();

        /// Reports the robot as standing and finishes the GetUp task
        void finish();

        /// ONNX Runtime session for the policy, nullptr until a model loads
        std::unique_ptr<utility::onnx::ONNXRuntime> onnx_rt{};
        bool model_loaded = false;

        Mode mode = Mode::NONE;

        /// Previous raw policy output, in policy order
        std::vector<float> last_action{};

        /// When the current policy episode started, for episode_timeout
        NUClear::clock::time_point episode_start{};
        /// Standing check state
        bool was_upright = false;
        NUClear::clock::time_point upright_since{};

        /// The robot's last reported mode (-1 before any report), and when CUSTOM was last requested
        int last_mode = -1;
        NUClear::clock::time_point last_mode_request{};

        /// Tick counter, logged with every observation at TRACE
        std::uint64_t tick = 0;
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_RLGETUP_HPP
