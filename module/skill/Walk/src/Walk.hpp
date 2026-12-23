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
#ifndef MODULE_SKILL_WALK_HPP
#define MODULE_SKILL_WALK_HPP

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <nuclear>
#include <string>
#include <vector>

#include "extension/Behaviour.hpp"

#include "utility/onnx/ONNXRuntime.hpp"
#include "utility/platform/Booster/k1_joints.hpp"

namespace module::skill {

    /// @brief Runs an mjlab K1 velocity-tracking walk policy at 50 Hz and emits the joint targets as a
    /// Director-arbitrated Servos subtask (honoured in CUSTOM mode).
    ///
    /// The observation contract is configured. One frame is
    ///
    ///     gyro(3) | projected gravity(3) | q - default(N) | dq(N) | last action(N) | command(3)
    ///
    /// over the `policy_joints` joints, and the ONNX input is the last `history_window` frames,
    /// oldest first. Observation normalisation is baked into the graph. See README.md.
    class Walk : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Number of joints commanded, in the Booster SDK's JointIndexK1 order
        static constexpr std::size_t JOINT_COUNT = utility::platform::Booster::k1::JOINT_COUNT;
        /// @brief Velocity command length: [vx, vy, wz]
        static constexpr std::size_t COMMAND_DIM = 3;
        /// @brief Rate the policy was trained to run at (Hz)
        static constexpr int POLICY_RATE = 50;
        /// @brief Time between two steps of the policy in training (s)
        static constexpr double TICK_DT = 1.0 / POLICY_RATE;

        /// @brief Stores configuration values
        struct Config {
            /// @brief Path to the ONNX file
            std::string model_path = "";
            /// @brief Inference device: "cpu", or "gpu" for TensorRT with a CPU fallback
            std::string device = "cpu";
            /// @brief Number of frames in the observation window (1 = no history)
            std::size_t history_window = 1;
            /// @brief JointIndexK1 indices the policy observes and acts on, in policy order
            std::vector<std::size_t> policy_joints{};
            /// @brief Time to blend from the measured pose into the policy target after a walk starts (s)
            double handoff_blend = 0.0;
            /// @brief How recent the last servo command must be for the walk to continue from it
            NUClear::clock::duration handover_window{};
            /// @brief Head position gain for tracking BoosterHeadRot
            double head_kp = 0.0;
            /// @brief Head velocity gain for tracking BoosterHeadRot
            double head_kd = 0.0;
            /// @brief Velocity command applied while performing an in-walk kick
            Eigen::Vector3d kick_velocity = Eigen::Vector3d::Zero();
            /// @brief How long to drive the kick velocity before reporting the kick as done
            NUClear::clock::duration kick_duration{};
            /// @brief Error in the control period past which a tick counts as off rate (s)
            double tick_tolerance = 0.0;
            /// @brief How often ticks that were off rate are reported
            NUClear::clock::duration loop_rate_period{};
            /// @brief Position gain of each joint in training, in JointIndexK1 order
            std::array<double, JOINT_COUNT> kp{};
            /// @brief Velocity gain of each joint in training, in JointIndexK1 order
            std::array<double, JOINT_COUNT> kd{};
            /// @brief Size of each joint's action (rad), in JointIndexK1 order
            std::array<double, JOINT_COUNT> action_scale_joint{};
            /// @brief Joint positions the actions are offsets from (rad), in JointIndexK1 order
            std::array<double, JOINT_COUNT> default_pose{};
        } cfg;

        /// @brief Length of one observation frame
        [[nodiscard]] std::size_t frame_dim() const {
            return 6 + 3 * cfg.policy_joints.size() + COMMAND_DIM;
        }

        /// @brief Loads the ONNX and checks its input and output sizes against the configured contract
        void load_model();

        /// @brief Clears the observation history and the last action, for when the next tick does not continue the
        /// previous one
        void reset_policy_state();

        /// @brief ONNX Runtime session for the policy, nullptr until a model loads
        std::unique_ptr<utility::onnx::ONNXRuntime> onnx_rt{};
        /// @brief Whether a model is loaded and fits the configured contract
        bool model_loaded = false;

        /// @brief Previous raw policy output, in policy order
        std::vector<float> last_action{};
        /// @brief Observation window, oldest frame first
        std::deque<std::vector<float>> history{};

        /// @brief Whether there was a previous policy tick, and so last_tick_time is set
        bool have_last_tick = false;
        /// @brief Time of the previous policy tick
        NUClear::clock::time_point last_tick_time{};

        /// @brief Ticks off the trained rate since the last report
        std::uint64_t off_rate_ticks = 0;
        /// @brief The tick of the last report
        std::uint64_t timing_report_tick = 0;
        /// @brief Shortest control period since the last report (s)
        double min_tick_dt = std::numeric_limits<double>::infinity();
        /// @brief Longest control period since the last report (s)
        double max_tick_dt = 0.0;
        /// @brief Times the Director ran the Provider between ticks since the last report
        std::uint64_t director_runs = 0;
        /// @brief When ticks off the trained rate were last reported
        NUClear::clock::time_point last_timing_report{};

        /// @brief When the current walk task started, for the hand-off blend
        NUClear::clock::time_point walk_since{};
        /// @brief Whether the current walk task continued from another skill, and so does not blend in
        bool taking_over = false;

        /// @brief Tick counter, logged with every observation
        std::uint64_t tick = 0;

        /// @brief Latest head target (yaw, pitch) from BoosterHeadRot, within the head's limits
        Eigen::Vector2d head_target = Eigen::Vector2d::Zero();

        /// @brief Time the current in-walk kick started
        NUClear::clock::time_point kick_start_time{};

        /// @brief Last emitted walk state, so WalkState is only emitted on a change
        int last_walk_state = -1;
        /// @brief Last emitted walk command, so WalkState is only emitted on a change
        Eigen::Vector3d last_walk_command = Eigen::Vector3d::Zero();

    public:
        explicit Walk(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_WALK_HPP
