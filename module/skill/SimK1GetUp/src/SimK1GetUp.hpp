/*
 * MIT License
 *
 * Copyright (c) 2023 NUbots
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
#ifndef MODULE_SKILL_SIMK1GETUP_HPP
#define MODULE_SKILL_SIMK1GETUP_HPP

#include <Eigen/Core>
#include <array>
#include <memory>
#include <nuclear>
#include <random>
#include <string>

#include "extension/Behaviour.hpp"

#include "utility/actuation/K1Joints.hpp"
#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill {

    /// Runs the mujoco_playground K1Getup fall-recovery policy (72-obs / 22-action ONNX)
    /// at 50 Hz and emits its joint targets as a Body task. NUSim's counterpart to skill::GetUp, whose
    /// GetUpWithMode() RPC NUSim ignores. Unlike the walk policy, actions are offsets on the
    /// *current* joint configuration (the Go1Getup convention the task was trained with), and
    /// the policy owns the head.
    class SimK1GetUp : public ::extension::behaviour::BehaviourReactor {
    public:
        static constexpr std::size_t JOINT_COUNT = utility::actuation::k1::JOINT_COUNT;
        static constexpr std::size_t OBS_DIM     = 72;  // gyro+gravity+q+dq+last_action

        explicit SimK1GetUp(std::unique_ptr<NUClear::Environment> environment);

    private:
        struct Config {
            std::string model_path;
            /// Inference device: "cpu", or "gpu" for ONNX Runtime's TensorRT EP (fp16). gpu falls
            /// back to cpu when it cannot load (no CUDA device, driver mismatch, ...).
            std::string device = "cpu";
            /// @brief |roll| and |pitch| below this count as upright (rad)
            double upright_angle = 0.35;
            /// @brief how long the robot must stay upright before the get-up is Done (s)
            double upright_time = 1.0;
            /// @brief both knees must be flexed less than this to count as standing (rad)
            double knee_extended_angle = 0.9;
            /// @brief gyro norm must stay below this for the robot to count as settled (rad/s)
            double settled_gyro = 0.5;
            /// @brief lying still (gyro below stall_gyro, rad/s) for stall_time (s), the policy is stuck: the joints
            /// are sent somewhere random within stall_range (rad) of default_pose for stall_push_time (s), and it tries
            /// again
            double stall_gyro      = 0.6;
            double stall_time      = 0.6;
            double stall_push_time = 0.5;
            double stall_range     = 1.0;
            /// @brief PD gains + per-joint action scale (training-time values, shared
            /// with the walk policy since both train against the same model)
            std::array<double, JOINT_COUNT> kp{};
            std::array<double, JOINT_COUNT> kd{};
            std::array<double, JOINT_COUNT> action_scale_joint{};
            std::array<double, JOINT_COUNT> default_pose{};
        } cfg;

        /// ONNX Runtime inference backend
        std::unique_ptr<utility::onnx::ONNXRuntime> policy{};
        bool model_loaded = false;

        std::array<float, JOINT_COUNT> last_action{};

        /// Time we first observed the robot upright (reset when it tips again)
        NUClear::clock::time_point upright_since{};
        bool was_upright = false;

        /// How many steps we have lain still for, how many are left of a push out of that, and where it sends the
        /// joints
        int still_steps = 0;
        int push_steps  = 0;
        std::array<double, JOINT_COUNT> push_pose{};
        std::mt19937 random{std::random_device{}()};
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_SIMK1GETUP_HPP
