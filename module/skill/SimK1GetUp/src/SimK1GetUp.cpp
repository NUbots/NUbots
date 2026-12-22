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
#include "SimK1GetUp.hpp"

#include <cmath>
#include <vector>

#include "extension/Configuration.hpp"

#include "message/actuation/Servos.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/platform/RawSensors.hpp"
#include "message/skill/GetUp.hpp"

#include "utility/math/euler.hpp"

namespace module::skill {

    using extension::Configuration;

    using message::behaviour::state::Stability;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::K1Mode;
    using message::platform::RawSensors;
    using GetUpTask = message::skill::GetUp;

    using utility::math::euler::rpy_intrinsic_to_mat;

    namespace {

        template <std::size_t N>
        std::array<double, N> load_joint_array(const Configuration& config, const char* key) {
            const auto values = config[key].as<std::vector<double>>();
            if (values.size() != N) {
                throw std::runtime_error(std::string("SimK1GetUp.yaml: ") + key + " must have " + std::to_string(N)
                                         + " entries (JointIndexK1 order), got " + std::to_string(values.size()));
            }
            std::array<double, N> out{};
            std::copy(values.begin(), values.end(), out.begin());
            return out;
        }

    }  // namespace

    SimK1GetUp::Joints SimK1GetUp::forward_targets(const Joints& q,
                                                   const Joints& dq,
                                                   const Eigen::Vector3d& gravity,
                                                   const Eigen::Vector3d& gyro,
                                                   double acceleration,
                                                   NUClear::clock::time_point now) {
        auto smooth = [](double t) {
            t = std::clamp(t, 0.0, 1.0);
            return t * t * (3.0 - 2.0 * t);
        };
        if (first_forward_tick) {
            first_forward_tick = false;
            phase_start        = now;
            previous_target    = have_command && now - last_sent_at < std::chrono::milliseconds(120) ? last_sent : q;
            anchor             = previous_target;
            hold               = q;
            constexpr std::array<double, 4> arm{-1.54126441, -1.74, 1.4118638, -1.0550375};
            for (int i = 0; i < 4; ++i) {
                hold[2 + i] = arm[i];
                hold[6 + i] = (i == 1 || i == 3) ? -arm[i] : arm[i];
            }
            for (const int hip : {10, 16}) {
                hold[hip]     = -0.11168085;
                hold[hip + 3] = 1.45872962;
                hold[hip + 4] = -0.648734927;
            }
            hold[0] = anchor[0];
            hold[1] = anchor[1];
            log<INFO>("Forward recovery: hand brace",
                      std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count());
        }
        // The DDS stream carries an IMU, without head/hand load cells. Use a tilted,
        // quiet torso under approximately one g as the settled-support estimate.
        const bool grounded = gravity.z() > -0.78 && gyro.norm() < 1.6 && acceleration > 7.0 && acceleration < 13.0;
        if (bracing && grounded && !settling)
            settled_since = now;
        settling = bracing && grounded;
        if (settling && now - settled_since >= std::chrono::milliseconds(120)) {
            bracing     = false;
            phase_start = now;
            anchor      = previous_target;
            log<INFO>("Forward recovery: B-Human get-up",
                      std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count());
        }
        const double elapsed = std::chrono::duration<double>(now - phase_start).count();
        Joints goal          = hold;
        if (!bracing) {
            std::vector<float> readings;
            readings.reserve(OBS_DIM);
            for (const auto& v : {gyro, gravity})
                for (int i = 0; i < 3; ++i)
                    readings.push_back(v[i]);
            readings.insert(readings.end(), q.begin(), q.end());
            readings.insert(readings.end(), dq.begin(), dq.end());
            readings.insert(readings.end(), last_action.begin(), last_action.end());
            auto result = forward_model->infer(readings);
            if (result.size() != 2 * JOINT_COUNT
                || !std::all_of(result.begin(), result.end(), [](float v) { return std::isfinite(v); })) {
                throw std::runtime_error("Invalid B-Human motor targets or feedback");
            }
            std::copy_n(result.begin(), JOINT_COUNT, goal.begin());
            std::copy_n(result.begin() + JOINT_COUNT, JOINT_COUNT, last_action.begin());
        }
        for (std::size_t j = 2; j < JOINT_COUNT; ++j) {
            const double mix    = bracing ? smooth((elapsed + 0.02) / 0.0877547786)
                                          : smooth((elapsed - (j < 10 ? 0.197751731 : 0.0)) / 0.16);
            const double bound  = (bracing ? 18.0 : 16.0) * std::acos(-1.0) / 180.0;
            const double target = std::clamp(anchor[j] + mix * (goal[j] - anchor[j]), lower[j], upper[j]);
            previous_target[j] += std::clamp(target - previous_target[j], -bound, bound);
        }
        return previous_target;
    }

    SimK1GetUp::SimK1GetUp(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<SimK1GetUp>>("SimK1GetUp.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.model_path          = config["model_path"].as<std::string>();
            cfg.device              = config["device"].as<std::string>();
            cfg.upright_angle       = config["upright_angle"].as<double>();
            cfg.upright_time        = config["upright_time"].as<double>();
            cfg.knee_extended_angle = config["knee_extended_angle"].as<double>();
            cfg.settled_gyro        = config["settled_gyro"].as<double>();

            cfg.kp                    = load_joint_array<JOINT_COUNT>(config, "kp");
            cfg.kd                    = load_joint_array<JOINT_COUNT>(config, "kd");
            cfg.action_scale_joint    = load_joint_array<JOINT_COUNT>(config, "action_scale_joint");
            cfg.default_pose          = load_joint_array<JOINT_COUNT>(config, "default_pose");
            const double action_scale = config["action_scale"].as<double>();
            for (double& s : cfg.action_scale_joint) {
                s *= action_scale;
            }

            forward_model.reset();
            const auto adapter_path = config["forward_model"].as<std::string>("");
            if (!adapter_path.empty()) {
                forward_kp   = load_joint_array<JOINT_COUNT>(config, "forward_kp");
                forward_kd   = load_joint_array<JOINT_COUNT>(config, "forward_kd");
                lower        = load_joint_array<JOINT_COUNT>(config, "forward_joint_lower");
                upper        = load_joint_array<JOINT_COUNT>(config, "forward_joint_upper");
                auto adapter = std::make_unique<utility::onnx::ONNXRuntime>(adapter_path, "cpu");
                if (adapter->input_shape().back() != OBS_DIM || adapter->output_shape().back() != 2 * JOINT_COUNT)
                    throw std::runtime_error("Invalid B-Human adapter shape");
                forward_model = std::move(adapter);
                log<INFO>("Loaded forward recovery adapter");
            }
            // CPU by default: the net is a small MLP, so there is no speed to win on the GPU, and
            // gpu runs TensorRT in fp16 while the actions drive the servos directly
            try {
                try {
                    policy = std::make_unique<utility::onnx::ONNXRuntime>(cfg.model_path, cfg.device);
                }
                catch (const std::exception& device_error) {
                    if (cfg.device == "cpu") {
                        throw;
                    }
                    log<WARN>("Could not load get-up policy on",
                              cfg.device,
                              "- falling back to cpu:",
                              device_error.what());
                    policy = std::make_unique<utility::onnx::ONNXRuntime>(cfg.model_path, "cpu");
                }
                model_loaded = true;
                log<INFO>("Loaded get-up policy", cfg.model_path);
            }
            catch (const std::exception& e) {
                policy.reset();
                model_loaded = false;
                log<ERROR>("Failed to load get-up policy", cfg.model_path, e.what());
            }
        });

        on<Trigger<BoosterLowCmd>, Sync<SimK1GetUp>>().then([this](const BoosterLowCmd& cmd) {
            if (cmd.cmd_type != BoosterLowCmd::CmdType::SERIAL || cmd.motor_cmd.size() != JOINT_COUNT)
                return;
            for (std::size_t j = 0; j < JOINT_COUNT; ++j)
                last_sent[j] = cmd.motor_cmd[j].q;
            have_command = true;
            last_sent_at = NUClear::clock::now();
        });

        on<Start<GetUpTask>, Sync<SimK1GetUp>>().then([this]() {
            // Never take the robot into CUSTOM with nothing to stream (see SimK1Walk)
            if (!model_loaded) {
                log<ERROR>("GetUp task started but no get-up policy is loaded; staying out of CUSTOM mode");
                return;
            }
            log<INFO>("Getting up (policy)...");
            first_forward_tick = true;
            bracing            = true;
            settling           = false;
            last_action.fill(0.0f);
            was_upright = false;
            // Make sure other policy skills yield the low-level channel until we finish
            emit(std::make_unique<Stability>(Stability::FALLEN));
            auto mode  = std::make_unique<BoosterMode>();
            mode->mode = K1Mode::CUSTOM;
            emit(std::move(mode));
        });

        // 50 Hz inference loop, matching the training control rate (ctrl_dt = 0.02 s)
        on<Provide<GetUpTask>, Every<50, Per<std::chrono::seconds>>, With<RawSensors>, Single, Sync<SimK1GetUp>>().then(
            [this](const GetUpTask& task, const RunReason& reason, const RawSensors& raw) {
                if (task.forward_brace && reason != RunReason::OTHER_TRIGGER) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                if (!model_loaded) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

                // Servo feedback in JointIndexK1 order (ankles pre-converted to serial)
                const RawSensors::Servo* servos[JOINT_COUNT] = {
                    &raw.servo.head_pan,         &raw.servo.head_tilt,       &raw.servo.l_shoulder_pitch,
                    &raw.servo.l_shoulder_roll,  &raw.servo.l_elbow,         &raw.servo.l_elbow_yaw,
                    &raw.servo.r_shoulder_pitch, &raw.servo.r_shoulder_roll, &raw.servo.r_elbow,
                    &raw.servo.r_elbow_yaw,      &raw.servo.l_hip_pitch,     &raw.servo.l_hip_roll,
                    &raw.servo.l_hip_yaw,        &raw.servo.l_knee,          &raw.servo.l_ankle_pitch,
                    &raw.servo.l_ankle_roll,     &raw.servo.r_hip_pitch,     &raw.servo.r_hip_roll,
                    &raw.servo.r_hip_yaw,        &raw.servo.r_knee,          &raw.servo.r_ankle_pitch,
                    &raw.servo.r_ankle_roll,
                };

                // --- observation: gyro(3), gravity(3), q-default(22), dq(22), last_action(22) ---
                std::array<float, OBS_DIM> obs{};
                std::size_t idx = 0;

                obs[idx++] = raw.gyroscope.x();
                obs[idx++] = raw.gyroscope.y();
                obs[idx++] = raw.gyroscope.z();

                const Eigen::Matrix3d Rwt =
                    rpy_intrinsic_to_mat(Eigen::Vector3d(raw.imu_rpy.x(), raw.imu_rpy.y(), raw.imu_rpy.z()));
                const Eigen::Vector3d grav = Rwt.transpose() * Eigen::Vector3d(0.0, 0.0, -1.0);
                obs[idx++]                 = static_cast<float>(grav.x());
                obs[idx++]                 = static_cast<float>(grav.y());
                obs[idx++]                 = static_cast<float>(grav.z());

                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    obs[idx++] = static_cast<float>(servos[j]->present_position - cfg.default_pose[j]);
                }
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    obs[idx++] = servos[j]->present_velocity;
                }
                for (std::size_t k = 0; k < JOINT_COUNT; ++k) {
                    obs[idx++] = last_action[k];
                }

                // --- inference ---
                const bool forward = task.forward_brace && forward_model;
                Joints targets{};
                if (forward) {
                    Joints q{}, dq{};
                    for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                        q[j]  = servos[j]->present_position;
                        dq[j] = servos[j]->present_velocity;
                    }
                    targets = forward_targets(q,
                                              dq,
                                              grav,
                                              raw.gyroscope.cast<double>(),
                                              raw.accelerometer.norm(),
                                              NUClear::clock::now());
                }
                else {
                    const std::vector<float> action = policy->infer(std::vector<float>(obs.begin(), obs.end()));
                    if (action.size() != JOINT_COUNT) {
                        throw std::runtime_error("Get-up policy output size mismatch");
                    }
                    std::copy(action.begin(), action.end(), last_action.begin());

                    for (std::size_t j = 0; j < JOINT_COUNT; ++j)
                        targets[j] = servos[j]->present_position + cfg.action_scale_joint[j] * last_action[j];
                }
                // --- action -> low-level joint command: offsets on the CURRENT pose ---
                auto low      = std::make_unique<BoosterLowCmd>();
                low->cmd_type = BoosterLowCmd::CmdType::SERIAL;
                low->motor_cmd.resize(JOINT_COUNT);
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    auto& motor  = low->motor_cmd[j];
                    motor.mode   = 1;
                    motor.q      = static_cast<float>(targets[j]);
                    motor.dq     = 0.0f;
                    motor.tau    = 0.0f;
                    motor.kp     = static_cast<float>(forward ? forward_kp[j] : cfg.kp[j]);
                    motor.kd     = static_cast<float>(forward ? forward_kd[j] : cfg.kd[j]);
                    motor.weight = 0.0f;
                }
                // --- completion: upright attitude AND knees near extension, sustained ---
                // Attitude alone fires mid-rise (torso is vertical while still deep in a
                // crouch) and hands the robot to the walk policy before it can balance;
                // there is no torso-height sensor on this side, so knee angle is the
                // "actually standing" proxy (stand ~0.4 rad, mid-rise > 1 rad).
                const bool knees_extended = raw.servo.l_knee.present_position < cfg.knee_extended_angle
                                            && raw.servo.r_knee.present_position < cfg.knee_extended_angle;
                // Posture alone also fires while the robot is still oscillating from a
                // dynamic rise; require the gyro to be quiet too so the walk policy takes
                // over a settled robot, not a moving one.
                const double upright_angle = forward ? 0.436 : cfg.upright_angle;
                const double upright_time  = forward ? 0.20 : cfg.upright_time;
                const bool settled         = raw.gyroscope.norm() < (forward ? 2.0 : cfg.settled_gyro);
                const bool upright         = knees_extended && settled && std::abs(raw.imu_rpy.x()) < upright_angle
                                     && std::abs(raw.imu_rpy.y()) < upright_angle;
                const auto now = NUClear::clock::now();
                if (upright && !was_upright) {
                    upright_since = now;
                }
                was_upright = upright;

                if (upright
                    && now - upright_since > std::chrono::duration_cast<NUClear::clock::duration>(
                           std::chrono::duration<double>(upright_time))) {
                    log<INFO>("Finished getting up (policy)");
                    emit(std::make_unique<Stability>(Stability::STANDING));
                    emit<Task>(std::make_unique<Done>());
                    return;
                }

                // Emit the command as a Director-arbitrated Servos subtask (not a raw
                // BoosterLowCmd), so get-up owns the low-level channel by priority while it
                // runs. The subtask keeps the GetUp task alive, so no Continue is needed.
                auto k1_servos     = std::make_unique<message::actuation::Servos>();
                k1_servos->command = *low;
                emit<Task>(std::move(k1_servos));
            });
    }

}  // namespace module::skill
