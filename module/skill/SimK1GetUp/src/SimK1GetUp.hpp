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
#include <string>

#include "extension/Behaviour.hpp"

#include "utility/actuation/K1Joints.hpp"
#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill {

    /// @brief Runs the mujoco_playground K1Getup fall-recovery policy (72-obs / 22-action ONNX)
    /// at 50 Hz and emits its joint targets as a Body task. NUSim's counterpart to skill::GetUp, whose
    /// GetUpWithMode() RPC NUSim ignores. Unlike the walk policy, actions are offsets on the
    /// *current* joint configuration (the Go1Getup convention the task was trained with), and
    /// the policy owns the head.
    class SimK1GetUp : public ::extension::behaviour::BehaviourReactor {
    public:
        /// @brief Number of joints, in the SDK JointIndexK1 serial order
        static constexpr std::size_t JOINT_COUNT = utility::actuation::k1::JOINT_COUNT;
        /// @brief Size of the policy observation: gyro, gravity, q, dq, last_action
        static constexpr std::size_t OBS_DIM     = 72;  // gyro+gravity+q+dq+last_action

        /// @brief Called by the powerplant to build and setup the SimK1GetUp reactor.
        explicit SimK1GetUp(std::unique_ptr<NUClear::Environment> environment);

    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief Path to the ONNX policy model
            std::string model_path;
            /// @brief Inference device: "cpu", or "gpu" for ONNX Runtime's TensorRT EP (fp16). gpu falls
            /// back to cpu when it cannot load (no CUDA device, driver mismatch, ...).
            std::string device;
            /// @brief |roll| and |pitch| below this count as upright (rad)
            double upright_angle = 0.0;
            /// @brief how long the robot must stay upright before the get-up is Done (s)
            double upright_time = 0.0;
            /// @brief both knees must be flexed less than this to count as standing (rad)
            double knee_extended_angle = 0.0;
            /// @brief gyro norm must stay below this for the robot to count as settled (rad/s)
            double settled_gyro = 0.0;
            /// @brief PD gains + per-joint action scale (training-time values, shared
            /// with the walk policy since both train against the same model)
            std::array<double, JOINT_COUNT> kp{};
            /// @brief Derivative gains for each joint, JointIndexK1 order
            std::array<double, JOINT_COUNT> kd{};
            /// @brief Scale applied to the policy's action for each joint, JointIndexK1 order
            std::array<double, JOINT_COUNT> action_scale_joint{};
            /// @brief Joint positions the scaled actions are offset from, JointIndexK1 order [rad]
            std::array<double, JOINT_COUNT> default_pose{};
        } cfg;

        /// @brief ONNX Runtime inference backend
        std::unique_ptr<utility::onnx::ONNXRuntime> policy;
        /// @brief Whether the policy model loaded, so the policy can run
        bool model_loaded = false;

        /// @brief Previous raw network output, part of the observation
        std::array<float, JOINT_COUNT> last_action{};

        /// @brief Time we first observed the robot upright (reset when it tips again)
        NUClear::clock::time_point upright_since;
        /// @brief Whether the robot was upright on the last control step, to notice when it first stands up
        bool was_upright = false;
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_SIMK1GETUP_HPP
