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
#include "RLGetUp.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <set>
#include <sstream>
#include <stdexcept>

#include "extension/Configuration.hpp"

#include "message/actuation/Servos.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/booster/BoosterFallDownState.hpp"
#include "message/booster/BoosterGetUp.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/booster/BoosterModeState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Field.hpp"
#include "message/skill/GetUp.hpp"

#include "utility/input/ServoID.hpp"
#include "utility/nusight/NUhelpers.hpp"

namespace module::skill {

    using extension::Configuration;

    using message::actuation::Servos;
    using message::behaviour::state::Stability;
    using message::booster::BoosterFallDownState;
    using message::booster::BoosterGetUp;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::BoosterModeState;
    using message::booster::FallDownStateType;
    using message::booster::K1Mode;
    using message::input::Sensors;
    using message::localisation::ResetFieldLocalisation;
    using GetUpTask = message::skill::GetUp;

    using utility::input::ServoID;
    using utility::nusight::graph;

    namespace {

        // How often to re-ask for CUSTOM while the robot is not in it
        constexpr std::chrono::seconds MODE_RETRY_PERIOD{1};

        template <std::size_t N>
        std::array<double, N> load_joint_array(const Configuration& config, const char* key) {
            const auto values = config[key].as<std::vector<double>>();
            if (values.size() != N) {
                throw std::runtime_error(std::string("RLGetUp.yaml: ") + key + " must have " + std::to_string(N)
                                         + " entries (JointIndexK1 order), got " + std::to_string(values.size()));
            }
            std::array<double, N> out{};
            std::copy(values.begin(), values.end(), out.begin());
            return out;
        }

        /// ServoID of each joint, in JointIndexK1 order
        constexpr std::array<ServoID::Value, RLGetUp::JOINT_COUNT> K1_SERVO_IDS = {
            ServoID::HEAD_YAW,      ServoID::HEAD_PITCH,  ServoID::L_SHOULDER_PITCH, ServoID::L_SHOULDER_ROLL,
            ServoID::L_ELBOW,       ServoID::L_ELBOW_YAW, ServoID::R_SHOULDER_PITCH, ServoID::R_SHOULDER_ROLL,
            ServoID::R_ELBOW,       ServoID::R_ELBOW_YAW, ServoID::L_HIP_PITCH,      ServoID::L_HIP_ROLL,
            ServoID::L_HIP_YAW,     ServoID::L_KNEE,      ServoID::L_ANKLE_PITCH,    ServoID::L_ANKLE_ROLL,
            ServoID::R_HIP_PITCH,   ServoID::R_HIP_ROLL,  ServoID::R_HIP_YAW,        ServoID::R_KNEE,
            ServoID::R_ANKLE_PITCH, ServoID::R_ANKLE_ROLL};

        constexpr std::size_t L_KNEE = 13;
        constexpr std::size_t R_KNEE = 19;

        /// Gravity direction in the torso frame: world (0, 0, -1) rotated by Htw
        Eigen::Vector3d projected_gravity(const Sensors& sensors) {
            return sensors.Htw.linear() * Eigen::Vector3d(0.0, 0.0, -1.0);
        }

        template <typename Shape>
        std::size_t numel(const Shape& shape) {
            return std::accumulate(shape.begin(), shape.end(), std::size_t{1}, [](std::size_t n, auto d) {
                return n * static_cast<std::size_t>(d);
            });
        }

    }  // namespace

    void RLGetUp::reset_policy_state() {
        std::fill(last_action.begin(), last_action.end(), 0.0f);
        episode_start = NUClear::clock::now();
        was_upright   = false;
    }

    void RLGetUp::finish() {
        log<INFO>("Finished getting up", mode == Mode::POLICY ? "(policy)" : "(firmware)");
        mode = Mode::NONE;
        emit(std::make_unique<Stability>(Stability::STANDING));
        emit(std::make_unique<ResetFieldLocalisation>());
        emit<Task>(std::make_unique<Done>());
    }

    RLGetUp::RLGetUp(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<RLGetUp>>("RLGetUp.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.model_path          = config["model_path"].as<std::string>();
            cfg.device              = config["device"].as<std::string>();
            cfg.firmware_fallback   = config["firmware_fallback"].as<bool>();
            cfg.episode_timeout     = config["episode_timeout"].as<double>();
            cfg.upright_angle       = config["standing"]["upright_angle"].as<double>();
            cfg.knee_extended_angle = config["standing"]["knee_extended_angle"].as<double>();
            cfg.settled_gyro        = config["standing"]["settled_gyro"].as<double>();
            cfg.upright_time        = config["standing"]["upright_time"].as<double>();

            // The policy joints must be distinct and in range
            cfg.policy_joints = config["policy_joints"].as<std::vector<std::size_t>>();
            std::set<std::size_t> seen{};
            for (const std::size_t j : cfg.policy_joints) {
                if (j >= JOINT_COUNT || !seen.insert(j).second) {
                    throw std::runtime_error("RLGetUp.yaml: policy_joints must be distinct JointIndexK1 indices in [0, "
                                             + std::to_string(JOINT_COUNT) + "), got " + std::to_string(j));
                }
            }

            cfg.kp                 = load_joint_array<JOINT_COUNT>(config, "kp");
            cfg.kd                 = load_joint_array<JOINT_COUNT>(config, "kd");
            cfg.action_scale_joint = load_joint_array<JOINT_COUNT>(config, "action_scale_joint");
            cfg.default_pose       = load_joint_array<JOINT_COUNT>(config, "default_pose");
            cfg.joint_lower        = load_joint_array<JOINT_COUNT>(config, "joint_lower");
            cfg.joint_upper        = load_joint_array<JOINT_COUNT>(config, "joint_upper");

            last_action.assign(cfg.policy_joints.size(), 0.0f);
            reset_policy_state();
            load_model();
        });

        // Cached rather than a With<>, as BoosterModeState is not emitted in NUSim
        on<Trigger<BoosterModeState>, Sync<RLGetUp>>().then([this](const BoosterModeState& state) {  //
            last_mode = int(state.mode);
        });

        on<Stop<GetUpTask>, Sync<RLGetUp>>().then([this] { mode = Mode::NONE; });

        // 50 Hz inference loop, matching the training control rate
        on<Provide<GetUpTask>,
           Every<50, Per<std::chrono::seconds>>,
           With<Sensors>,
           Optional<With<BoosterFallDownState>>,
           Single,
           Sync<RLGetUp>,
           Priority::HIGH>()
            .then([this](const RunReason& run_reason,
                         const Sensors& sensors,
                         const std::shared_ptr<const BoosterFallDownState>& fall_state) {
                if (sensors.servo.size() < ServoID::NUMBER_OF_SERVOS) {
                    log<WARN>("Sensors has", sensors.servo.size(), "servos, expected", int(ServoID::NUMBER_OF_SERVOS));
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

                const Eigen::Vector3d gravity = projected_gravity(sensors);

                // The policy handles every fall, the firmware get-up only covers a policy that failed to load
                if (run_reason == RunReason::NEW_TASK) {
                    if (model_loaded) {
                        log<INFO>("Getting up (policy)...");
                        mode = Mode::POLICY;
                        tick = 0;
                        reset_policy_state();
                        // Walk policies yield the servos while FALLEN
                        emit(std::make_unique<Stability>(Stability::FALLEN));
                        auto custom  = std::make_unique<BoosterMode>();
                        custom->mode = K1Mode::CUSTOM;
                        emit(std::move(custom));
                        last_mode_request = NUClear::clock::now();
                    }
                    else if (cfg.firmware_fallback) {
                        log<ERROR>("No get-up policy is loaded, using the firmware get-up");
                        log<INFO>("Getting up (firmware)...");
                        mode = Mode::FIRMWARE;
                        if (fall_state != nullptr && fall_state->fall_down_state == FallDownStateType::HAS_FALLEN
                            && fall_state->is_recovery_available) {
                            emit(std::make_unique<BoosterGetUp>());
                        }
                    }
                    else {
                        // Never take the robot into CUSTOM with nothing to stream
                        log<ERROR>("GetUp task started but no get-up policy is loaded and firmware_fallback is off");
                        mode = Mode::NONE;
                    }
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

                // The firmware get-up runs on the robot, so only wait for it to report standing
                if (mode == Mode::FIRMWARE) {
                    if (fall_state != nullptr && fall_state->fall_down_state == FallDownStateType::IS_READY) {
                        finish();
                    }
                    else {
                        emit<Task>(std::make_unique<Continue>());
                    }
                    return;
                }
                if (mode != Mode::POLICY) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

                // Step the policy only on the timer. The Director also runs this provider when the GetUp
                // task is re-emitted, and stepping then would break the trained 50 Hz period.
                if (run_reason != RunReason::OTHER_TRIGGER) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

                const auto now = NUClear::clock::now();

                // Re-request CUSTOM until the robot reports it
                if (last_mode >= 0 && last_mode != int(K1Mode::CUSTOM) && now - last_mode_request > MODE_RETRY_PERIOD) {
                    last_mode_request = now;
                    auto custom       = std::make_unique<BoosterMode>();
                    custom->mode      = K1Mode::CUSTOM;
                    emit(std::move(custom));
                }

                // Training episodes are episode_timeout long, so start a fresh one rather than run past it
                if (std::chrono::duration<double>(now - episode_start).count() > cfg.episode_timeout) {
                    log<WARN>("Not standing after", cfg.episode_timeout, "s, restarting the get-up policy");
                    reset_policy_state();
                }

                std::array<const Sensors::Servo*, JOINT_COUNT> servos{};
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    servos[j] = &sensors.servo[K1_SERVO_IDS[j]];
                }

                // Observation, see README.md
                const std::size_t n_joints = cfg.policy_joints.size();
                std::vector<float> obs(obs_dim());
                std::size_t idx = 0;
                for (int i = 0; i < 3; ++i) {
                    obs[idx++] = static_cast<float>(sensors.gyroscope[i]);
                }
                for (int i = 0; i < 3; ++i) {
                    obs[idx++] = static_cast<float>(gravity[i]);
                }
                for (std::size_t k = 0; k < n_joints; ++k) {
                    const std::size_t j         = cfg.policy_joints[k];
                    obs[idx + k]                = static_cast<float>(servos[j]->present_position - cfg.default_pose[j]);
                    obs[idx + n_joints + k]     = static_cast<float>(servos[j]->present_velocity);
                    obs[idx + 2 * n_joints + k] = last_action[k];
                }

                const std::vector<float> action = onnx_rt->infer(obs);
                std::copy_n(action.begin(), last_action.size(), last_action.begin());

                if (log_level <= TRACE) {
                    std::ostringstream line;
                    line << "GETUPOBS " << tick;
                    for (const float v : obs) {
                        line << ' ' << v;
                    }
                    log<TRACE>(line.str());
                }
                ++tick;

                // Joint targets: action offsets on the default pose for the policy joints, the rest
                // (the head) held at the default pose as in training
                std::array<double, JOINT_COUNT> target = cfg.default_pose;
                for (std::size_t k = 0; k < n_joints; ++k) {
                    const std::size_t j = cfg.policy_joints[k];
                    target[j]           = cfg.default_pose[j] + cfg.action_scale_joint[j] * last_action[k];
                }

                auto low      = std::make_unique<BoosterLowCmd>();
                low->cmd_type = BoosterLowCmd::CmdType::SERIAL;
                low->motor_cmd.resize(JOINT_COUNT);
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    auto& motor  = low->motor_cmd[j];
                    motor.mode   = 1;
                    motor.q      = static_cast<float>(std::clamp(target[j], cfg.joint_lower[j], cfg.joint_upper[j]));
                    motor.dq     = 0.0f;
                    motor.tau    = 0.0f;
                    motor.kp     = static_cast<float>(cfg.kp[j]);
                    motor.kd     = static_cast<float>(cfg.kd[j]);
                    motor.weight = 0.0f;
                }

                // Standing: upright, knees near the standing pose and the body still, held for upright_time.
                // The torso is already upright mid-rise, so attitude alone would hand over too early.
                const bool upright = -gravity.z() > std::cos(cfg.upright_angle)
                                     && servos[L_KNEE]->present_position < cfg.knee_extended_angle
                                     && servos[R_KNEE]->present_position < cfg.knee_extended_angle
                                     && sensors.gyroscope.norm() < cfg.settled_gyro;
                if (upright && !was_upright) {
                    upright_since = now;
                }
                was_upright = upright;

                if (log_level <= DEBUG) {
                    emit(graph("RLGetUp projected gravity", gravity.x(), gravity.y(), gravity.z()));
                    emit(graph("RLGetUp upright", upright ? 1.0 : 0.0));
                    // present_torque carries the SDK's estimated joint torque (tau_est) on the K1
                    emit(graph("RLGetUp torque/left leg",
                               servos[10]->present_torque,    // hip pitch
                               servos[11]->present_torque,    // hip roll
                               servos[12]->present_torque,    // hip yaw
                               servos[13]->present_torque,    // knee
                               servos[14]->present_torque,    // ankle pitch
                               servos[15]->present_torque));  // ankle roll
                    emit(graph("RLGetUp torque/right leg",
                               servos[16]->present_torque,    // hip pitch
                               servos[17]->present_torque,    // hip roll
                               servos[18]->present_torque,    // hip yaw
                               servos[19]->present_torque,    // knee
                               servos[20]->present_torque,    // ankle pitch
                               servos[21]->present_torque));  // ankle roll
                }

                if (upright && std::chrono::duration<double>(now - upright_since).count() > cfg.upright_time) {
                    finish();
                    return;
                }

                // A Servos subtask rather than a raw BoosterLowCmd, so the Director arbitrates the servos.
                // The subtask keeps the GetUp task alive.
                auto servos_task     = std::make_unique<Servos>();
                servos_task->command = *low;
                emit<Task>(std::move(servos_task));
            });
    }

    void RLGetUp::load_model() {
        model_loaded = false;
        onnx_rt.reset();

        // Only a failure to set up the GPU falls back to the CPU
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
            if (in != obs_dim() || out != cfg.policy_joints.size()) {
                throw std::runtime_error("ONNX I/O is " + std::to_string(in) + " -> " + std::to_string(out)
                                         + " but the configured contract is " + std::to_string(obs_dim()) + " -> "
                                         + std::to_string(cfg.policy_joints.size()));
            }
            model_loaded = true;
            log<INFO>("Loaded get-up policy on", device, cfg.model_path);
        }
        catch (const std::exception& e) {
            onnx_rt.reset();
            log<ERROR>("Failed to load get-up policy", cfg.model_path, e.what());
        }
    }

}  // namespace module::skill
