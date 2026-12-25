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
#ifndef MODULE_SKILL_SIMK1KICK_HPP
#define MODULE_SKILL_SIMK1KICK_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <memory>
#include <nuclear>
#include <string>

#include "extension/Behaviour.hpp"

#include "utility/actuation/K1Joints.hpp"
#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill {

    /// @brief Runs the mujoco_playground K1Kick policy (v5 side-sweep, 80-obs / 22-action ONNX) at
    /// 50 Hz and emits its joint targets as a Body task. Like the walk policy (and unlike SimK1GetUp),
    /// actions are offsets on the *default* pose, not the current configuration. The policy
    /// uses all joints, including the head.
    ///
    /// v5 obs layout (80): gyro(3), projected gravity(3), commanded kick direction in the
    /// torso frame (2), ball xy in the torso frame (2), gait phase [cos_L,cos_R,sin_L,sin_R]
    /// (4), q - default_pose(22), dq(22), last_action(22). The gait phase is a self-run clock
    /// (same convention as SimK1Walk) so the walk<->kick handoff shares a phase. The kick
    /// direction is a lateral (±robot-left) sweep vector: the policy sweeps the ball sideways
    /// with the inside foot. The incoming Kick task's target/direction/leg fields are ignored
    /// (the task acts as a trigger); the sweep side is chosen from the ball's lateral offset.
    class SimK1Kick : public ::extension::behaviour::BehaviourReactor {
    public:
        /// @brief Number of joints, in the SDK JointIndexK1 serial order
        static constexpr std::size_t JOINT_COUNT = utility::actuation::k1::JOINT_COUNT;
        /// @brief Size of the policy observation: gyro, grav, kick_dir, ball, phase, q, dq, last_action
        static constexpr std::size_t OBS_DIM     = 80;  // gyro+grav+kick_dir+ball+phase+q+dq+last_action

        /// @brief Called by the powerplant to build and setup the SimK1Kick reactor.
        explicit SimK1Kick(std::unique_ptr<NUClear::Environment> environment);

    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief Path to the ONNX policy model
            std::string model_path;
            /// @brief Inference device: "cpu", or "gpu" for ONNX Runtime's TensorRT EP (fp16). gpu falls
            /// back to cpu when it cannot load (no CUDA device, driver mismatch, ...).
            std::string device;
            /// @brief how long to run the policy before the Kick Task reports Done (s)
            double kick_duration = 0.0;
            /// @brief ignore ball estimates below this localisation confidence
            double ball_confidence_threshold = 0.0;
            /// @brief treat the ball obs as absent if the last estimate is older than this (s)
            double ball_stale_timeout = 0.0;
            /// @brief gait-phase advance rate (Hz), shared with the walk policy for a
            /// phase-continuous walk<->kick handoff
            double gait_frequency = 0.0;
            /// @brief walk->kick handoff cross-fade duration (s): the commanded pose is
            /// blended from the robot's current stance into the policy output over this
            /// window so the kick does not snap the mid-walk robot to the default crouch
            /// (training always starts from the default pose; deployment does not)
            double handoff_blend = 0.0;
            /// @brief default commanded lateral sweep direction in the torso frame (unit xy),
            /// used when no ball is visible to pick a side
            std::array<double, 2> kick_direction{};
            /// @brief PD gains + per-joint action scale + home pose (training-time values,
            /// shared with the walk policy since both train against the same model)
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

        /// @brief Gait-phase clock [phase_L, phase_R], advanced each control step (init {0, pi}).
        std::array<double, 2> phase{0.0, M_PI};
        /// @brief Commanded lateral sweep direction in the torso frame (unit xy), fixed for the
        /// duration of a kick once a fresh ball fixes the side.
        std::array<double, 2> kick_dir_robot{0.0, 1.0};
        /// @brief Whether the sweep side has been chosen for the current kick
        bool kick_dir_set = false;

        /// @brief Latest ball estimate in world space {W}, refreshed from localisation::Ball
        Eigen::Vector3d ball_rBWw = Eigen::Vector3d::Zero();
        /// @brief Whether a ball estimate has been received
        bool ball_seen = false;
        /// @brief Confidence of the latest ball estimate
        double ball_confidence = 0.0;
        /// @brief When the latest ball estimate was received
        NUClear::clock::time_point ball_time;

        /// @brief When the current Kick Task started (used to end after cfg.kick_duration)
        NUClear::clock::time_point kick_since;
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_SIMK1KICK_HPP
