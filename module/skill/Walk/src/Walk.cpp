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
#include "Walk.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fmt/format.h>
#include <fmt/ranges.h>
#include <limits>
#include <set>
#include <stdexcept>
#include <vector>

#include "extension/Configuration.hpp"

#include "message/actuation/Servos.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/behaviour/state/WalkState.hpp"
#include "message/booster/BoosterHeadRot.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterModeState.hpp"
#include "message/input/Sensors.hpp"
#include "message/platform/JointLimits.hpp"
#include "message/skill/Walk.hpp"

#include "utility/input/ServoID.hpp"
#include "utility/nusight/NUhelpers.hpp"
#include "utility/platform/Booster/k1_joints.hpp"
#include "utility/skill/policy.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::skill {

    using extension::Configuration;

    using message::actuation::Servos;
    using message::behaviour::state::Stability;
    using message::behaviour::state::WalkState;
    using message::booster::BoosterHeadRot;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterModeState;
    using message::input::Sensors;
    using message::platform::JointLimits;
    using WalkTask = message::skill::Walk;

    using utility::input::ServoID;
    using utility::nusight::graph;
    using utility::platform::Booster::k1::HEAD_PITCH;
    using utility::platform::Booster::k1::HEAD_YAW;
    using utility::platform::Booster::k1::servos_of;
    using utility::skill::to_action;
    using utility::support::Expression;

    namespace {

        /// @brief Converts a configured number of seconds
        NUClear::clock::duration to_duration(const double& seconds) {
            return std::chrono::duration_cast<NUClear::clock::duration>(std::chrono::duration<double>(seconds));
        }

    }  // namespace

    void Walk::reset_policy_state() {
        std::fill(last_action.begin(), last_action.end(), 0.0f);
        history.clear();
        have_last_tick = false;

        off_rate_ticks     = 0;
        director_runs      = 0;
        min_tick_dt        = std::numeric_limits<double>::infinity();
        max_tick_dt        = 0.0;
        timing_report_tick = tick;
        last_timing_report = NUClear::clock::now();
    }

    Walk::Walk(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<Walk>>("Walk.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.model_path       = config["model_path"].as<std::string>();
            cfg.device           = config["device"].as<std::string>();
            cfg.history_window   = config["history_window"].as<std::size_t>();
            cfg.handoff_blend    = config["handoff_blend"].as<double>();
            cfg.head_kp          = config["head"]["kp"].as<double>();
            cfg.head_kd          = config["head"]["kd"].as<double>();
            cfg.kick_velocity    = Eigen::Vector3d(config["kick"]["velocity"].as<Expression>());
            cfg.kick_duration    = to_duration(config["kick"]["duration"].as<double>());
            cfg.handover_window  = to_duration(config["handover_window"].as<double>());
            cfg.tick_tolerance   = config["loop_rate"]["tolerance"].as<double>();
            cfg.loop_rate_period = to_duration(config["loop_rate"]["report_period"].as<double>());

            if (cfg.history_window < 1) {
                throw std::runtime_error("Walk.yaml: history_window must be >= 1");
            }

            // The policy joints must be distinct and in range
            cfg.policy_joints = config["policy_joints"].as<std::vector<std::size_t>>();
            std::set<std::size_t> seen{};
            for (const std::size_t j : cfg.policy_joints) {
                if (j >= JOINT_COUNT || !seen.insert(j).second) {
                    throw std::runtime_error(
                        fmt::format("Walk.yaml: policy_joints must be distinct JointIndexK1 indices in [0, {}), got {}",
                                    JOINT_COUNT,
                                    j));
                }
            }

            cfg.kp                    = config["kp"].as<std::array<double, JOINT_COUNT>>();
            cfg.kd                    = config["kd"].as<std::array<double, JOINT_COUNT>>();
            cfg.action_scale_joint    = config["action_scale_joint"].as<std::array<double, JOINT_COUNT>>();
            cfg.default_pose          = config["default_pose"].as<std::array<double, JOINT_COUNT>>();
            const double action_scale = config["action_scale"].as<double>();
            for (double& s : cfg.action_scale_joint) {
                s *= action_scale;
            }

            last_action.assign(cfg.policy_joints.size(), 0.0f);
            reset_policy_state();
            load_model();

            emit(std::make_unique<Stability>(Stability::UNKNOWN));
        });

        // Cache the head target the look skills last asked for
        on<Trigger<BoosterHeadRot>, With<JointLimits>, Sync<Walk>>().then(
            [this](const BoosterHeadRot& head, const JointLimits& limits) {
                head_target = head.rot.cwiseMax(limits.head_lower).cwiseMin(limits.head_upper);
            });

        on<Start<WalkTask>, Optional<With<BoosterLowCmd>>, Sync<Walk>>().then(
            [this](const std::shared_ptr<const BoosterLowCmd>& last_command) {
                if (!model_loaded) {
                    log<ERROR>("Walk task started but no walk policy is loaded");
                    return;
                }
                tick = 0;
                reset_policy_state();
                walk_since = NUClear::clock::now();

                // Straight on from another skill: no blend, and the previous action is what that skill last asked of
                // the joints, as this policy would have written it
                taking_over = last_command != nullptr && last_command->motor_cmd.size() == JOINT_COUNT
                              && walk_since - last_command->timestamp < cfg.handover_window;
                if (taking_over) {
                    for (std::size_t k = 0; k < cfg.policy_joints.size(); ++k) {
                        const std::size_t j = cfg.policy_joints[k];
                        last_action[k] =
                            to_action(last_command->motor_cmd[j].q, cfg.default_pose[j], cfg.action_scale_joint[j]);
                    }
                    log<DEBUG>("Walk continuing from the last servo command");
                }

                emit(std::make_unique<WalkState>(WalkState::State::STOPPED, Eigen::Vector3d::Zero()));
                last_walk_state   = static_cast<int>(WalkState::State::STOPPED);
                last_walk_command = Eigen::Vector3d::Zero();
            });

        on<Stop<WalkTask>, Sync<Walk>>().then([this] {
            emit(std::make_unique<WalkState>(WalkState::State::STOPPED, Eigen::Vector3d::Zero()));
            last_walk_state   = static_cast<int>(WalkState::State::STOPPED);
            last_walk_command = Eigen::Vector3d::Zero();
        });

        // Inference loop at the training control rate. Only while the Director gives the walk the servos, so that it
        // never steps alongside a kick, ball skill or get-up. High priority so a busy thread pool does not run the tick
        // late. Single drops a tick that comes while one is still running, where Sync alone would queue it and then
        // step the policy twice in quick succession.
        on<Provide<WalkTask>,
           Needs<Servos>,
           Every<POLICY_RATE, Per<std::chrono::seconds>>,
           With<Sensors>,
           With<Stability>,
           With<JointLimits>,
           Optional<With<BoosterModeState>>,
           Single,
           Sync<Walk>,
           Priority::HIGH>()
            .then([this](const WalkTask& walk,
                         const RunReason& run_reason,
                         const Sensors& sensors,
                         const Stability& stability,
                         const JointLimits& limits,
                         const std::shared_ptr<const BoosterModeState>& mode_state) {
                if (!model_loaded) {
                    return;
                }
                if (sensors.servo.size() < ServoID::NUMBER_OF_SERVOS) {
                    log<WARN>("Sensors has",
                              sensors.servo.size(),
                              "servos, expected",
                              static_cast<int>(ServoID::NUMBER_OF_SERVOS));
                    return;
                }

                // Step the policy only on the timer. The Director also runs this provider when the Walk
                // task is re-emitted, and stepping then would break the trained 50 Hz period.
                if (run_reason != RunReason::OTHER_TRIGGER) {
                    if (walk.kick && run_reason == RunReason::NEW_TASK) {
                        kick_start_time = NUClear::clock::now();
                        log<INFO>("Walk starting in-walk kick");
                    }
                    ++director_runs;
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                // The get-up skill owns the servos while fallen, and the history must not span a fall
                if (stability == Stability::FALLEN) {
                    reset_policy_state();
                    return;
                }

                // The policy has no kick, so emulate one as a velocity burst held for kick_duration
                Eigen::Vector3d cmd = walk.velocity_target;
                if (walk.kick) {
                    if (NUClear::clock::now() - kick_start_time > cfg.kick_duration) {
                        log<INFO>("Walk in-walk kick complete");
                        emit<Task>(std::make_unique<Done>());
                        return;
                    }
                    cmd = cfg.kick_velocity;
                    emit<Task>(std::make_unique<Continue>());
                }

                // Measured control period
                const auto now = NUClear::clock::now();
                double tick_dt = TICK_DT;
                if (have_last_tick) {
                    tick_dt = std::chrono::duration<double>(now - last_tick_time).count();
                    off_rate_ticks += std::abs(tick_dt - TICK_DT) > cfg.tick_tolerance ? 1 : 0;
                    min_tick_dt = std::min(min_tick_dt, tick_dt);
                    max_tick_dt = std::max(max_tick_dt, tick_dt);
                }
                last_tick_time = now;
                have_last_tick = true;

                // Report ticks that missed the trained period
                if (now - last_timing_report > cfg.loop_rate_period) {
                    if (off_rate_ticks > 0) {
                        log<DEBUG>(
                            fmt::format("Walk missed the trained 50 Hz on {} of the last {} ticks "
                                        "(period {:.1f}-{:.1f} ms, {} Director runs skipped); the policy is "
                                        "seeing the wrong dynamics",
                                        off_rate_ticks,
                                        tick - timing_report_tick,
                                        min_tick_dt * 1e3,
                                        max_tick_dt * 1e3,
                                        director_runs));
                    }
                    off_rate_ticks     = 0;
                    director_runs      = 0;
                    min_tick_dt        = std::numeric_limits<double>::infinity();
                    max_tick_dt        = 0.0;
                    timing_report_tick = tick;
                    last_timing_report = now;
                }

                if (log_level <= DEBUG) {
                    emit(graph("Policy command", cmd.x(), cmd.y(), cmd.z()));
                    emit(graph("Policy loop period (s)", tick_dt));
                }

                const auto servos = servos_of(sensors);

                // Observation frame, see README.md
                const std::size_t n_joints = cfg.policy_joints.size();
                Eigen::VectorXf obs(frame_dim());
                std::size_t idx = 0;

                // Gyro, body frame
                obs.segment<3>(idx) = sensors.gyroscope.cast<float>();
                idx += 3;

                // Projected gravity: world (0, 0, -1) in the torso frame
                const Eigen::Vector3d g_world(0.0, 0.0, -1.0);
                obs.segment<3>(idx) = (sensors.Htw.linear() * g_world).cast<float>();
                idx += 3;

                // q - default_pose, then dq, over the policy joints
                for (std::size_t k = 0; k < n_joints; ++k) {
                    const std::size_t j     = cfg.policy_joints[k];
                    obs[idx + k]            = static_cast<float>(servos[j]->present_position - cfg.default_pose[j]);
                    obs[idx + n_joints + k] = static_cast<float>(servos[j]->present_velocity);
                }
                idx += 2 * n_joints;

                // Previous raw network output
                obs.segment(idx, n_joints) = Eigen::Map<const Eigen::VectorXf>(last_action.data(), n_joints);
                idx += n_joints;

                // Command [vx, vy, wz]
                obs.segment<3>(idx) = cmd.cast<float>();

                const std::vector<float> frame(obs.data(), obs.data() + obs.size());

                // Observation window, seeded by repeating the first frame as in training
                if (history.empty()) {
                    history.assign(cfg.history_window, frame);
                }
                else {
                    history.push_back(frame);
                    while (history.size() > cfg.history_window) {
                        history.pop_front();
                    }
                }
                std::vector<float> input{};
                input.reserve(cfg.history_window * frame_dim());
                for (const auto& f : history) {
                    input.insert(input.end(), f.begin(), f.end());
                }

                // Inference
                const std::vector<float> action = onnx_rt->infer(input);
                std::copy_n(action.begin(), last_action.size(), last_action.begin());

                // Observation trace, with the tick, mode and time to segment a capture on
                if (log_level <= TRACE) {
                    log<TRACE>(fmt::format("WALKOBS {} mode={} t={:.6f} dt={:.6f} {}",
                                           tick,
                                           mode_state != nullptr ? std::string(mode_state->mode) : "UNKNOWN",
                                           std::chrono::duration<double>(now.time_since_epoch()).count(),
                                           tick_dt,
                                           fmt::join(frame, " ")));
                }
                ++tick;

                // Joint targets: action offsets on the default pose for the policy joints
                std::array<double, JOINT_COUNT> target = cfg.default_pose;
                std::array<double, JOINT_COUNT> kp     = cfg.kp;
                std::array<double, JOINT_COUNT> kd     = cfg.kd;
                for (std::size_t k = 0; k < cfg.policy_joints.size(); ++k) {
                    const std::size_t j = cfg.policy_joints[k];
                    target[j]           = cfg.default_pose[j] + cfg.action_scale_joint[j] * last_action[k];
                }
                // The look skills always supply the head targets.
                target[HEAD_YAW]   = head_target.x();
                target[HEAD_PITCH] = head_target.y();
                kp[HEAD_YAW] = kp[HEAD_PITCH] = cfg.head_kp;
                kd[HEAD_YAW] = kd[HEAD_PITCH] = cfg.head_kd;

                // Blend from the measured pose into the policy target after a walk starts
                const double blend_age = std::chrono::duration<double>(now - walk_since).count();
                const double alpha =
                    !taking_over && cfg.handoff_blend > 0.0 ? std::min(1.0, blend_age / cfg.handoff_blend) : 1.0;

                auto low      = std::make_unique<BoosterLowCmd>();
                low->cmd_type = BoosterLowCmd::CmdType::SERIAL;
                low->motor_cmd.resize(JOINT_COUNT);
                // Number of targets the joint-range clamp moved this tick
                int clamped = 0;
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    const double blended = (1.0 - alpha) * servos[j]->present_position + alpha * target[j];
                    const double q       = std::clamp(blended, limits.lower[j], limits.upper[j]);
                    clamped += q != blended ? 1 : 0;

                    auto& motor  = low->motor_cmd[j];
                    motor.mode   = 1;
                    motor.q      = static_cast<float>(q);
                    motor.dq     = 0.0f;
                    motor.tau    = 0.0f;
                    motor.kp     = static_cast<float>(kp[j]);
                    motor.kd     = static_cast<float>(kd[j]);
                    motor.weight = 0.0f;
                }
                if (clamped > 0) {
                    log<DEBUG>("Clamped", clamped, "joint targets to the joint limits");
                }

                // A Servos subtask rather than a raw BoosterLowCmd, so the Director can give the
                // servos to a higher priority kick or get-up
                auto servos_task     = std::make_unique<Servos>();
                servos_task->command = *low;
                emit<Task>(std::move(servos_task));

                const auto state = cmd.isZero() ? WalkState::State::STOPPED : WalkState::State::WALKING;

                // Emit on a command change too, as others report WalkState's velocity as the walk command
                if (static_cast<int>(state) != last_walk_state || cmd != last_walk_command) {
                    emit(std::make_unique<WalkState>(state, cmd));
                    last_walk_state   = static_cast<int>(state);
                    last_walk_command = cmd;
                }
            });
    }

    void Walk::load_model() {
        model_loaded = false;
        onnx_rt.reset();

        const std::size_t expected_in  = cfg.history_window * frame_dim();
        const std::size_t expected_out = cfg.policy_joints.size();
        // Only a failure to set up the GPU falls back to the CPU.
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
            if (onnx_rt->input_size() != expected_in || onnx_rt->output_size() != expected_out) {
                throw std::runtime_error(
                    fmt::format("ONNX I/O is {} -> {} but the configured contract is {} x {} = {} -> {}",
                                onnx_rt->input_size(),
                                onnx_rt->output_size(),
                                cfg.history_window,
                                frame_dim(),
                                expected_in,
                                expected_out));
            }
            model_loaded = true;
            log<INFO>("Loaded walk policy on", device, cfg.model_path);
        }
        catch (const std::exception& e) {
            onnx_rt.reset();
            log<ERROR>("Failed to load walk policy", cfg.model_path, e.what());
        }
    }

}  // namespace module::skill
