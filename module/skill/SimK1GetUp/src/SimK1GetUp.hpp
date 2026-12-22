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
#ifndef MODULE_SKILL_SIMK1GETUP_HPP
#define MODULE_SKILL_SIMK1GETUP_HPP

#include <Eigen/Core>
#include <array>
#include <memory>
#include <nuclear>
#include <string>

#include "extension/Behaviour.hpp"

#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill {

    /// Serial K1 recovery provider for CUSTOM mode. The original module name is retained
    /// for existing NUSim roles. The match roles use the same DDS inputs and servo output.
    class SimK1GetUp : public ::extension::behaviour::BehaviourReactor {
    public:
        static constexpr std::size_t JOINT_COUNT = 22;  // SDK JointIndexK1 serial order
        static constexpr std::size_t OBS_DIM     = 72;  // gyro+gravity+q+dq+last_action

        explicit SimK1GetUp(std::unique_ptr<NUClear::Environment> environment);

    private:
        struct Config {
            std::string model_path;
            std::chrono::duration<double> recovery_timeout{12.0};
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
        std::unique_ptr<utility::onnx::ONNXRuntime> forward_model;
        using Joints = std::array<double, JOINT_COUNT>;
        void send_targets(const Joints& targets, const Joints& kp, const Joints& kd);
        void damp(const char* reason);
        Joints forward_kp{}, forward_kd{}, lower{}, upper{}, last_sent{}, anchor{}, previous_target{};
        NUClear::clock::time_point last_sent_at{}, phase_start{};
        bool have_command = false;
        bool first_tick   = true;
        bool holding      = false;
        bool completed    = false;
        /// Update the bounded serial targets and policy action feedback for the next tick.
        void update_targets(const Joints& q,
                            const Joints& dq,
                            const Eigen::Vector3d& gravity,
                            const Eigen::Vector3d& gyro,
                            bool forward,
                            double elapsed);

        std::array<float, JOINT_COUNT> last_action{};

        /// Time we first observed the robot upright (reset when it tips again)
        NUClear::clock::time_point upright_since{};
        bool was_upright = false;
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_SIMK1GETUP_HPP
