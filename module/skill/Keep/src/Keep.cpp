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
#include "Keep.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <fmt/format.h>
#include <numeric>
#include <sstream>
#include <stdexcept>

#include "extension/Configuration.hpp"

#include "message/actuation/Servos.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/booster/BoosterFallDownState.hpp"
#include "message/booster/BoosterHeadRot.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/booster/BoosterModeState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/vision/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/platform/RawSensors.hpp"
#include "message/skill/Keep.hpp"
#include "message/support/FieldDescription.hpp"

#include "utility/input/ServoID.hpp"
#include "utility/math/euler.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::skill {

    using extension::Configuration;
    using extension::behaviour::RunState;

    using message::actuation::Servos;
    using message::behaviour::state::Stability;
    using message::booster::BoosterHeadRot;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::BoosterModeState;
    using message::booster::K1Mode;
    using message::input::Sensors;
    using message::localisation::Ball;
    using VisionBalls = message::vision::Balls;
    using message::localisation::Field;
    using message::platform::RawSensors;
    using message::support::FieldDescription;
    using KeepTask = message::skill::Keep;

    using utility::input::ServoID;
    using utility::math::euler::rpy_intrinsic_to_mat;
    using utility::support::Expression;

    namespace {

        // Booster SDK RotateHead limits, as in skill::Walk
        constexpr double HEAD_PITCH_MIN = -0.3;
        constexpr double HEAD_PITCH_MAX = 1.0;
        constexpr double HEAD_YAW_LIMIT = 0.785;

        constexpr std::chrono::seconds MODE_RETRY_PERIOD{1};

        template <std::size_t N>
        std::array<double, N> load_joint_array(const Configuration& config, const char* key) {
            const auto values = config[key].as<std::vector<double>>();
            if (values.size() != N) {
                throw std::runtime_error(std::string("Keep.yaml: ") + key + " must have " + std::to_string(N)
                                         + " entries (JointIndexK1 order), got " + std::to_string(values.size()));
            }
            std::array<double, N> out{};
            std::copy(values.begin(), values.end(), out.begin());
            return out;
        }

        /// ServoID of each joint, in JointIndexK1 order
        constexpr std::array<ServoID::Value, Keep::JOINT_COUNT> K1_SERVO_IDS = {
            ServoID::HEAD_YAW,      ServoID::HEAD_PITCH,  ServoID::L_SHOULDER_PITCH, ServoID::L_SHOULDER_ROLL,
            ServoID::L_ELBOW,       ServoID::L_ELBOW_YAW, ServoID::R_SHOULDER_PITCH, ServoID::R_SHOULDER_ROLL,
            ServoID::R_ELBOW,       ServoID::R_ELBOW_YAW, ServoID::L_HIP_PITCH,      ServoID::L_HIP_ROLL,
            ServoID::L_HIP_YAW,     ServoID::L_KNEE,      ServoID::L_ANKLE_PITCH,    ServoID::L_ANKLE_ROLL,
            ServoID::R_HIP_PITCH,   ServoID::R_HIP_ROLL,  ServoID::R_HIP_YAW,        ServoID::R_KNEE,
            ServoID::R_ANKLE_PITCH, ServoID::R_ANKLE_ROLL};

        template <typename Shape>
        std::size_t numel(const Shape& shape) {
            return std::accumulate(shape.begin(), shape.end(), std::size_t{1}, [](std::size_t n, auto d) {
                return n * static_cast<std::size_t>(d);
            });
        }

        double wrap_angle(double a) {
            return std::atan2(std::sin(a), std::cos(a));
        }

    }  // namespace

    void Keep::reset_policy_state() {
        std::fill(last_action.begin(), last_action.end(), 0.0f);
        ball_ring_seeded = false;
    }

    Keep::Keep(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<Keep>>("Keep.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.operator_controls_mode = config["operator_controls_mode"].as<bool>(false);
            cfg.model_path         = config["model_path"].as<std::string>();
            cfg.device             = config["device"].as<std::string>();
            cfg.handoff_blend      = config["handoff_blend"].as<double>();
            cfg.head_kp            = config["head"]["kp"].as<double>();
            cfg.head_kd            = config["head"]["kd"].as<double>();
            cfg.gravity_from_imu   = config["gravity_from_imu"].as<bool>();
            cfg.ball_scale         = config["ball"]["scale"].as<double>();
            cfg.ball_clip          = config["ball"]["clip"].as<double>();
            cfg.ball_history_ticks = config["ball"]["history_ticks"].as<std::vector<std::size_t>>();
            cfg.use_vision_balls     = config["ball"]["use_vision_balls"].as<bool>();
            cfg.prediction_horizon   = std::max(0.0, config["ball"]["prediction_horizon"].as<double>(0.1));
            cfg.vision_gate          = config["ball"]["vision_gate"].as<double>();
            cfg.vision_switch_time   = config["ball"]["vision_switch_time"].as<double>();
            cfg.vision_fallback_time = config["ball"]["vision_fallback_time"].as<double>();
            cfg.ignore_team_ball   = config["ball"]["ignore_team_ball"].as<bool>();
            cfg.default_ball       = Eigen::Vector2d(config["ball"]["default"].as<Expression>());
            cfg.field_timeout      = config["goal_pose"]["field_timeout"].as<double>();
            cfg.require_localised  = config["goal_pose"]["require_localised"].as<bool>();

            cfg.kp                    = load_joint_array<JOINT_COUNT>(config, "kp");
            cfg.kd                    = load_joint_array<JOINT_COUNT>(config, "kd");
            cfg.action_scale_joint    = load_joint_array<JOINT_COUNT>(config, "action_scale_joint");
            cfg.default_pose          = load_joint_array<JOINT_COUNT>(config, "default_pose");
            cfg.joint_lower           = load_joint_array<JOINT_COUNT>(config, "joint_lower");
            cfg.joint_upper           = load_joint_array<JOINT_COUNT>(config, "joint_upper");
            const double action_scale = config["action_scale"].as<double>();
            for (double& s : cfg.action_scale_joint) {
                s *= action_scale;
            }

            std::size_t max_lag = 0;
            for (const std::size_t lag : cfg.ball_history_ticks) {
                max_lag = std::max(max_lag, lag);
            }
            ball_ring.assign(max_lag + 1, Eigen::Vector3d::Zero());
            ball_ring_head = 0;

            last_action.assign(JOINT_COUNT, 0.0f);
            reset_policy_state();
            load_model();
        });

        on<Trigger<BoosterModeState>, Sync<Keep>>().then([this](const BoosterModeState& state) {  //
            last_mode        = int(state.mode);
            mode_report_time = NUClear::clock::now();
        });

        on<Trigger<BoosterHeadRot>, Sync<Keep>>().then([this](const BoosterHeadRot& head) {
            head_target.x() = std::clamp(head.rot.x(), -HEAD_YAW_LIMIT, HEAD_YAW_LIMIT);
            head_target.y() = std::clamp(head.rot.y(), HEAD_PITCH_MIN, HEAD_PITCH_MAX);
        });

        // A new ball measurement replaces the held one; in between it is held (as in training)
        on<Trigger<VisionBalls>, Sync<Keep>>().then([this](const VisionBalls& balls) {
            {
                ++n_vision_frames;
                n_vision_with_ball += balls.balls.empty() ? 0 : 1;
                const auto now = NUClear::clock::now();
                const double window = std::chrono::duration<double>(now - vision_stats_since).count();
                if (window > 10.0) {
                    if (vision_stats_since != NUClear::clock::time_point{}) {
                        log<INFO>(fmt::format("Vision: {:.1f} frames/s, {:.1f} with a ball/s, latency {:.0f} ms",
                                              n_vision_frames / window,
                                              n_vision_with_ball / window,
                                              1e3 * std::chrono::duration<double>(now - balls.timestamp).count()));
                    }
                    n_vision_frames = n_vision_with_ball = 0;
                    vision_stats_since                   = now;
                }
            }
            if (!cfg.use_vision_balls) {
                return;
            }
            const Eigen::Isometry3d Hwc = Eigen::Isometry3d(balls.Hcw).inverse();
            const double held_age = std::chrono::duration<double>(balls.timestamp - ball_measurement_time).count();
            bool found            = false;
            double best           = std::numeric_limits<double>::infinity();
            Eigen::Vector3d best_rBWw{};
            for (const auto& b : balls.balls) {
                if (b.is_invalid || b.measurements.empty()) {
                    continue;
                }
                const Eigen::Vector3d r = Hwc * Eigen::Vector3d(b.measurements[0].rBCc);
                const double d          = have_ball ? (r - rBWw).head<2>().norm() : 0.0;
                if (d < best) {
                    best      = d;
                    best_rBWw = r;
                    found     = true;
                }
            }
            if (!found || (have_ball && best > cfg.vision_gate && held_age < cfg.vision_switch_time)) {
                return;
            }
            filtered_velocity.setZero();
            rBWw                  = best_rBWw;
            ball_measurement_time = balls.timestamp;
            last_vision_ball      = NUClear::clock::now();
            have_ball             = true;
        });

        on<Trigger<Ball>, Sync<Keep>>().then([this](const Ball& ball) {
            if (cfg.ignore_team_ball && ball.confidence <= 0.0) {
                return;
            }
            // With the detector feeding the held ball, the filtered estimate is only a fallback
            if (cfg.use_vision_balls
                && std::chrono::duration<double>(NUClear::clock::now() - last_vision_ball).count()
                       < cfg.vision_fallback_time) {
                return;
            }
            // The UKF already compensates capture latency before publishing. Coast only from receipt.
            ball_received         = NUClear::clock::now();
            filtered_velocity     = ball.vBw;
            rBWw                  = ball.rBWw;
            ball_measurement_time = ball.time_of_measurement;
            have_ball             = true;
        });

        on<Trigger<Field>, Sync<Keep>>().then([this](const Field& field) {
            Hfw             = field.Hfw;
            field_localised = field.localised;
            field_time      = NUClear::clock::now();
            have_field      = true;
        });

        on<Start<KeepTask>, Sync<Keep>>().then([this]() {
            if (!model_loaded) {
                log<ERROR>("Keep task started but no goalkeeper policy is loaded; staying out of CUSTOM mode");
                return;
            }
            tick = 0;
            reset_policy_state();
            keep_since  = NUClear::clock::now();
            lost_servos = cfg.operator_controls_mode;
            if (cfg.operator_controls_mode) {
                log<INFO>("Keeper waiting for operator CUSTOM mode, ready firmware and fresh sensors");
                return;
            }

            auto mode  = std::make_unique<BoosterMode>();
            mode->mode = K1Mode::CUSTOM;
            emit(std::move(mode));
        });

        on<Provide<KeepTask>,
           Every<50, Per<std::chrono::seconds>>,
           With<Sensors>,
           With<RawSensors>,
           Optional<With<Stability>>,
           Optional<With<message::booster::BoosterFallDownState>>,
           Optional<With<FieldDescription>>,
           Uses<Servos>,
           Single,
           Sync<Keep>,
           Priority::HIGH>()
            .then([this](const RunReason& run_reason,
                         const Sensors& sensors,
                         const RawSensors& raw,
                         const std::shared_ptr<const Stability>& stability,
                         const std::shared_ptr<const message::booster::BoosterFallDownState>& fall_state,
                         const std::shared_ptr<const FieldDescription>& field_description,
                         const Uses<Servos>& servos_use) {
                if (!model_loaded) {
                    return;
                }
                // FieldDescription is emitted once at startup, often before this module installs: read it cached
                if (field_description != nullptr) {
                    field_length = field_description->dimensions.field_length;
                }
                if (sensors.servo.size() < ServoID::NUMBER_OF_SERVOS) {
                    log<WARN>("Sensors has", sensors.servo.size(), "servos, expected", int(ServoID::NUMBER_OF_SERVOS));
                    return;
                }
                // Step only on the timer, to keep the trained 50 Hz period
                if (run_reason != RunReason::OTHER_TRIGGER) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                const auto now = NUClear::clock::now();
                // HardwareIO polls mode at 2 Hz. Drop the test role's Servos task while feedback is stale,
                // the firmware is recovering, or the operator has selected a different mode.
                if (cfg.operator_controls_mode
                    && (last_mode != int(K1Mode::CUSTOM) || now - mode_report_time > std::chrono::seconds(1)
                        || !fall_state || fall_state->fall_down_state != message::booster::FallDownStateType::IS_READY
                        || now - sensors.timestamp > std::chrono::milliseconds(100)
                        || now - raw.timestamp > std::chrono::milliseconds(100))) {
                    if (!lost_servos) {
                        log<INFO>("Keeper paused; check mode, firmware fall state and sensor timestamps");
                        reset_policy_state();
                    }
                    lost_servos = true;
                    return;
                }
                if (stability && *stability == Stability::FALLEN) {
                    reset_policy_state();
                    lost_servos = true;
                    return;
                }
                // While a higher-priority task (FallRecovery's get-up) holds the servos, the policy's commands go
                // nowhere: don't step it on a body it isn't driving. When the servos come back, restart from rest
                // (zero last action, fresh ball history) and blend from the measured pose, as on Start<Keep>.
                if (servos_use.run_state == RunState::QUEUED) {
                    if (!lost_servos) {
                        log<INFO>("Servos taken by another task; pausing the keeper policy");
                    }
                    lost_servos = true;
                    reset_policy_state();
                }
                else if (lost_servos && (cfg.operator_controls_mode || servos_use.run_state == RunState::RUNNING)) {
                    log<INFO>("Servos back; resuming the keeper policy with a blend");
                    lost_servos = false;
                    reset_policy_state();
                    keep_since = NUClear::clock::now();
                }
                if (!cfg.operator_controls_mode && last_mode != int(K1Mode::CUSTOM)
                    && now - last_mode_request > MODE_RETRY_PERIOD) {
                    last_mode_request = NUClear::clock::now();
                    auto mode         = std::make_unique<BoosterMode>();
                    mode->mode        = K1Mode::CUSTOM;
                    emit(std::move(mode));
                }

                std::array<const Sensors::Servo*, JOINT_COUNT> servos{};
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    servos[j] = &sensors.servo[K1_SERVO_IDS[j]];
                }

                std::vector<float> obs;
                obs.reserve(obs_dim());

                // [0:3] gyro, body frame
                for (int i = 0; i < 3; ++i) {
                    obs.push_back(static_cast<float>(sensors.gyroscope[i]));
                }
                // [3:6] projected gravity: world (0, 0, -1) in the torso frame
                Eigen::Vector3d gravity;
                if (cfg.gravity_from_imu) {
                    const Eigen::Matrix3d Rwt = rpy_intrinsic_to_mat(raw.imu_rpy.cast<double>().eval());
                    gravity                   = Rwt.transpose() * Eigen::Vector3d(0.0, 0.0, -1.0);
                }
                else {
                    gravity = sensors.Htw.linear() * Eigen::Vector3d(0.0, 0.0, -1.0);
                }
                for (int i = 0; i < 3; ++i) {
                    obs.push_back(static_cast<float>(gravity[i]));
                }
                // [6:28] q - default, [28:50] dq
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    obs.push_back(static_cast<float>(servos[j]->present_position - cfg.default_pose[j]));
                }
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    obs.push_back(static_cast<float>(servos[j]->present_velocity));
                }
                // [50:72] last action, [72:75] zero velocity command
                obs.insert(obs.end(), last_action.begin(), last_action.end());
                obs.insert(obs.end(), {0.0f, 0.0f, 0.0f});

                // [75:83] the held world ball now and history_ticks ago, in the current robot frame
                const Eigen::Isometry3d Hrw = sensors.Hrw;
                if (!have_ball) {
                    // No ball yet: assume one straight ahead, as training starts with the ball in view
                    rBWw      = Hrw.inverse() * Eigen::Vector3d(cfg.default_ball.x(), cfg.default_ball.y(), 0.0);
                    have_ball = true;
                }
                const double dt =
                    std::clamp(std::chrono::duration<double>(now - ball_received).count(), 0.0, cfg.prediction_horizon);
                const Eigen::Vector3d ball_now = rBWw + filtered_velocity * dt;
                if (!ball_ring_seeded) {
                    std::fill(ball_ring.begin(), ball_ring.end(), ball_now);
                    ball_ring_seeded = true;
                }
                ball_ring_head            = (ball_ring_head + 1) % ball_ring.size();
                ball_ring[ball_ring_head] = ball_now;
                auto push_ball            = [&](const Eigen::Vector3d& ball_w) {
                    const Eigen::Vector3d rBRr = Hrw * ball_w;
                    for (int i = 0; i < 2; ++i) {
                        obs.push_back(
                            static_cast<float>(std::clamp(rBRr[i] / cfg.ball_scale, -cfg.ball_clip, cfg.ball_clip)));
                    }
                };
                push_ball(ball_now);
                for (const std::size_t lag : cfg.ball_history_ticks) {
                    push_ball(ball_ring[(ball_ring_head + ball_ring.size() - lag) % ball_ring.size()]);
                }

                // [83:88] robot pose in the goal frame: origin at our goal-line centre, +x into the field.
                // NUbots' field frame has +x towards our own goal, which sits at x = field_length / 2.
                const bool field_fresh = have_field && field_length > 0.0
                                         && std::chrono::duration<double>(now - field_time).count() < cfg.field_timeout;
                const bool pose_valid = field_fresh && (field_localised || !cfg.require_localised);
                if (pose_valid) {
                    const Eigen::Isometry3d Hfr = Hfw * Hrw.inverse();
                    const Eigen::Vector3d rRFf  = Hfr.translation();
                    const double yaw_f          = std::atan2(Hfr.linear()(1, 0), Hfr.linear()(0, 0));
                    const double yaw_g          = wrap_angle(yaw_f + M_PI);
                    obs.push_back(static_cast<float>(field_length / 2.0 - rRFf.x()));
                    obs.push_back(static_cast<float>(-rRFf.y()));
                    obs.push_back(static_cast<float>(std::sin(yaw_g)));
                    obs.push_back(static_cast<float>(std::cos(yaw_g)));
                    obs.push_back(1.0f);
                }
                else {
                    obs.insert(obs.end(), GOAL_POSE_DIM, 0.0f);
                }

                if (obs.size() != obs_dim()) {
                    log<ERROR>("Built", obs.size(), "observations, expected", obs_dim());
                    return;
                }

                const std::vector<float> action = onnx_rt->infer(obs);
                std::copy_n(action.begin(), last_action.size(), last_action.begin());

                if (log_level <= TRACE) {
                    std::ostringstream line;
                    line << "KEEPOBS " << tick
                         << " t=" << std::chrono::duration<double>(now.time_since_epoch()).count();
                    for (const float v : obs) {
                        line << ' ' << v;
                    }
                    log<TRACE>(line.str());
                }
                if (log_level <= DEBUG && tick % 50 == 0) {
                    log<DEBUG>("ball r =",
                               obs[75] * cfg.ball_scale,
                               obs[76] * cfg.ball_scale,
                               "goal pose =",
                               obs[83],
                               obs[84],
                               std::atan2(obs[85], obs[86]),
                               "valid",
                               obs[87]);
                }
                ++tick;

                // Joint targets: action offsets on the default pose; the look skills own the head
                std::array<double, JOINT_COUNT> target = cfg.default_pose;
                std::array<double, JOINT_COUNT> kp     = cfg.kp;
                std::array<double, JOINT_COUNT> kd     = cfg.kd;
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    target[j] = cfg.default_pose[j] + cfg.action_scale_joint[j] * last_action[j];
                }
                target[HEAD_YAW]   = head_target.x();
                target[HEAD_PITCH] = head_target.y();
                kp[HEAD_YAW] = kp[HEAD_PITCH] = cfg.head_kp;
                kd[HEAD_YAW] = kd[HEAD_PITCH] = cfg.head_kd;

                const double blend_age = std::chrono::duration<double>(now - keep_since).count();
                const double alpha     = cfg.handoff_blend > 0.0 ? std::min(1.0, blend_age / cfg.handoff_blend) : 1.0;

                auto low      = std::make_unique<BoosterLowCmd>();
                low->cmd_type = BoosterLowCmd::CmdType::SERIAL;
                low->motor_cmd.resize(JOINT_COUNT);
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    const double blended = (1.0 - alpha) * servos[j]->present_position + alpha * target[j];
                    const double q       = std::clamp(blended, cfg.joint_lower[j], cfg.joint_upper[j]);
                    auto& motor          = low->motor_cmd[j];
                    motor.mode           = 1;
                    motor.q              = static_cast<float>(q);
                    motor.dq             = 0.0f;
                    motor.tau            = 0.0f;
                    motor.kp             = static_cast<float>(kp[j]);
                    motor.kd             = static_cast<float>(kd[j]);
                    motor.weight         = 0.0f;
                }
                auto servos_task     = std::make_unique<Servos>();
                servos_task->command = *low;
                emit<Task>(std::move(servos_task));
            });
    }

    void Keep::load_model() {
        model_loaded = false;
        onnx_rt.reset();
        try {
            std::string device = cfg.device;
            try {
                onnx_rt = std::make_unique<utility::onnx::ONNXRuntime>(cfg.model_path, device);
            }
            catch (const std::exception& e) {
                if (device != "gpu") {
                    throw;
                }
                log<INFO>("TensorRT unavailable, falling back to the CPU:", e.what());
                device  = "cpu";
                onnx_rt = std::make_unique<utility::onnx::ONNXRuntime>(cfg.model_path, device);
            }
            const std::size_t in  = numel(onnx_rt->input_shape());
            const std::size_t out = numel(onnx_rt->output_shape());
            if (in != obs_dim() || out != JOINT_COUNT) {
                throw std::runtime_error("ONNX I/O is " + std::to_string(in) + " -> " + std::to_string(out)
                                         + " but Keep builds " + std::to_string(obs_dim()) + " -> "
                                         + std::to_string(JOINT_COUNT));
            }
            model_loaded = true;
            log<INFO>("Loaded goalkeeper policy on", device, cfg.model_path);
        }
        catch (const std::exception& e) {
            onnx_rt.reset();
            log<ERROR>("Failed to load goalkeeper policy", cfg.model_path, e.what());
        }
    }

}  // namespace module::skill
