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
#ifndef MODULE_SKILL_KEEP_HPP
#define MODULE_SKILL_KEEP_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <memory>
#include <nuclear>
#include <string>
#include <vector>

#include "extension/Behaviour.hpp"

#include "utility/onnx/ONNXRuntime.hpp"

namespace module::skill {

    /// Runs the booster_mjlab goalkeeper policy (task Mjlab-Goalkeeper-Flat-DA-Booster-K1) at 50 Hz
    /// and emits the joint targets as a Director-arbitrated Servos subtask, honoured in CUSTOM mode.
    ///
    /// The observation is the walk's 75-float frame with the velocity command fixed at zero,
    /// followed by the goalkeeper terms (see README.md):
    ///
    ///     gyro(3) | gravity(3) | q - default(22) | dq(22) | last action(22) | zero command(3)
    ///     | ball now and 0.1/0.2/0.3 s ago, robot heading frame / 3 m (8) | goal pose (5)
    class Keep : public ::extension::behaviour::BehaviourReactor {
    public:
        /// All K1 joints, in the Booster SDK JointIndexK1 serial order
        static constexpr std::size_t JOINT_COUNT = 22;
        static constexpr std::size_t HEAD_YAW    = 0;
        static constexpr std::size_t HEAD_PITCH  = 1;
        /// The walk frame: gyro, gravity, q, dq, last action, command
        static constexpr std::size_t WALK_FRAME_DIM = 6 + 3 * JOINT_COUNT + 3;
        /// Robot pose in the goal frame: x, y, sin yaw, cos yaw, valid
        static constexpr std::size_t GOAL_POSE_DIM = 5;

        explicit Keep(std::unique_ptr<NUClear::Environment> environment);

    private:
        struct Config {
            std::string model_path;
            std::string device = "cpu";
            bool operator_controls_mode = false;
            /// Time (s) to blend from the measured pose into the policy target after the task starts
            double handoff_blend = 0.3;
            double head_kp       = 10.0;
            double head_kd       = 0.5;
            /// Projected gravity from the IMU attitude (RawSensors.imu_rpy) rather than Sensors.Htw
            bool gravity_from_imu = true;
            /// Ball term: xy / scale, clipped to +-clip, plus the held ball this many ticks ago
            double ball_scale = 3.0;
            double ball_clip  = 2.0;
            std::vector<std::size_t> ball_history_ticks{5, 10, 15};
            /// Ignore Ball messages with confidence <= 0 (BallLocalisation's teammate fallback)
            bool ignore_team_ball = true;
            /// Take the ball from the detector (vision::Balls), as the training sensor model does, instead of
            /// BallLocalisation's filtered estimate. Falls back to localisation::Ball while no detections arrive
            /// (e.g. NUSim ground truth)
            bool use_vision_balls = false;
            /// Maximum time (s) to extrapolate the filtered velocity from message receipt
            double prediction_horizon = 0.1;
            /// A detection farther than this (m) from the held ball is only taken once the held ball is older than
            /// vision_switch_time (s); guards against single false positives
            double vision_gate         = 1.5;
            double vision_switch_time  = 0.3;
            double vision_fallback_time = 1.0;
            /// Where to assume the ball is (robot frame, m) until one is seen
            Eigen::Vector2d default_ball = Eigen::Vector2d(3.0, 0.0);
            /// Goal pose: a Field older than this counts as not localised (s)
            double field_timeout = 1.0;
            /// Use Field.localised as the valid flag; otherwise any fresh Field is valid
            bool require_localised = true;
            /// Training-time actuation, in JointIndexK1 order
            std::array<double, JOINT_COUNT> kp{};
            std::array<double, JOINT_COUNT> kd{};
            std::array<double, JOINT_COUNT> action_scale_joint{};
            std::array<double, JOINT_COUNT> default_pose{};
            std::array<double, JOINT_COUNT> joint_lower{};
            std::array<double, JOINT_COUNT> joint_upper{};
        } cfg;

        [[nodiscard]] std::size_t ball_dim() const {
            return 2 * (1 + cfg.ball_history_ticks.size());
        }
        [[nodiscard]] std::size_t obs_dim() const {
            return WALK_FRAME_DIM + ball_dim() + GOAL_POSE_DIM;
        }

        void load_model();
        void reset_policy_state();

        std::unique_ptr<utility::onnx::ONNXRuntime> onnx_rt{};
        bool model_loaded = false;

        /// Previous raw policy output
        std::vector<float> last_action{};

        /// Latest own ball measurement in world {w}, and when it was taken
        Eigen::Vector3d filtered_velocity = Eigen::Vector3d::Zero();
        NUClear::clock::time_point ball_received{};
        bool have_ball       = false;
        Eigen::Vector3d rBWw = Eigen::Vector3d::Zero();
        NUClear::clock::time_point ball_measurement_time{};
        /// When the last vision::Balls detection arrived (for the localisation::Ball fallback)
        NUClear::clock::time_point last_vision_ball{};
        /// Detector rate statistics (logged every few seconds)
        int n_vision_frames = 0, n_vision_with_ball = 0;
        NUClear::clock::time_point vision_stats_since{};
        /// The held world ball, one entry per policy tick (ring buffer)
        std::vector<Eigen::Vector3d> ball_ring{};
        std::size_t ball_ring_head = 0;
        bool ball_ring_seeded      = false;

        /// Latest field localisation
        bool have_field       = false;
        Eigen::Isometry3d Hfw = Eigen::Isometry3d::Identity();
        bool field_localised  = false;
        NUClear::clock::time_point field_time{};
        double field_length = 0.0;

        /// When the current task started, for the hand-off blend
        NUClear::clock::time_point keep_since{};
        /// True once another task (get-up) has taken the servos from us; we re-blend when they come back
        bool lost_servos   = false;
        std::uint64_t tick = 0;
        int last_mode      = -1;
        NUClear::clock::time_point mode_report_time{};
        NUClear::clock::time_point last_mode_request{};
        Eigen::Vector2d head_target = Eigen::Vector2d::Zero();
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_KEEP_HPP
