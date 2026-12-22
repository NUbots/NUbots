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

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "extension/Configuration.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/platform/RawSensors.hpp"
#include "message/skill/GetUp.hpp"

#include "utility/actuation/K1Joints.hpp"
#include "utility/math/euler.hpp"
#include "utility/platform/RawSensors.hpp"

namespace module::skill {

    using extension::Configuration;

    using message::actuation::Body;
    using message::behaviour::state::Stability;
    using message::booster::BoosterMode;
    using message::booster::K1Mode;
    using message::platform::RawSensors;
    using utility::actuation::k1::SDK_ORDER;
    using utility::platform::get_raw_servo;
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

    SimK1GetUp::SimK1GetUp(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("SimK1GetUp.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.model_path          = config["model_path"].as<std::string>();
            cfg.device              = config["device"].as<std::string>();
            cfg.upright_angle       = config["upright_angle"].as<double>();
            cfg.upright_time        = config["upright_time"].as<double>();
            cfg.knee_extended_angle = config["knee_extended_angle"].as<double>();
            cfg.settled_gyro        = config["settled_gyro"].as<double>();
            cfg.stall_gyro          = config["stall"]["gyro"].as<double>();
            cfg.stall_time          = config["stall"]["time"].as<double>();
            cfg.stall_push_time     = config["stall"]["push_time"].as<double>();
            cfg.stall_range         = config["stall"]["range"].as<double>();

            cfg.kp                    = load_joint_array<JOINT_COUNT>(config, "kp");
            cfg.kd                    = load_joint_array<JOINT_COUNT>(config, "kd");
            cfg.action_scale_joint    = load_joint_array<JOINT_COUNT>(config, "action_scale_joint");
            cfg.default_pose          = load_joint_array<JOINT_COUNT>(config, "default_pose");
            const double action_scale = config["action_scale"].as<double>();
            for (double& s : cfg.action_scale_joint) {
                s *= action_scale;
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

        on<Start<GetUpTask>>().then([this]() {
            // Never take the robot into CUSTOM with nothing to stream (see SimK1Walk)
            if (!model_loaded) {
                log<ERROR>("GetUp task started but no get-up policy is loaded; staying out of CUSTOM mode");
                return;
            }
            log<INFO>("Getting up (policy)...");
            last_action.fill(0.0f);
            was_upright = false;
            still_steps = 0;
            push_steps  = 0;
            // Make sure other policy skills yield the low-level channel until we finish
            emit(std::make_unique<Stability>(Stability::FALLEN));
            auto mode  = std::make_unique<BoosterMode>();
            mode->mode = K1Mode::CUSTOM;
            emit(std::move(mode));
        });

        // 50 Hz inference loop, matching the training control rate (ctrl_dt = 0.02 s)
        on<Provide<GetUpTask>, Every<50, Per<std::chrono::seconds>>, With<RawSensors>, Single>().then(
            [this](const RawSensors& raw) {
                if (!model_loaded) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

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
                    obs[idx++] =
                        static_cast<float>(get_raw_servo(SDK_ORDER[j], raw).present_position - cfg.default_pose[j]);
                }
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    obs[idx++] = get_raw_servo(SDK_ORDER[j], raw).present_velocity;
                }
                for (std::size_t k = 0; k < JOINT_COUNT; ++k) {
                    obs[idx++] = last_action[k];
                }

                // --- inference ---
                const std::vector<float> action = policy->infer(std::vector<float>(obs.begin(), obs.end()));
                if (action.size() != JOINT_COUNT) {
                    throw std::runtime_error("Get-up policy output size mismatch");
                }
                std::copy(action.begin(), action.end(), last_action.begin());

                // --- the policy can settle lying down, asking for the same thing for ever: push it out of that ---
                constexpr double RATE  = 50.0;  // Hz
                constexpr double LYING = 0.8;   // rad off upright
                const bool lying       = -grav.z() < std::cos(LYING);
                still_steps            = lying && raw.gyroscope.norm() < cfg.stall_gyro ? still_steps + 1 : 0;
                if (push_steps > 0) {
                    --push_steps;
                }
                else if (still_steps > cfg.stall_time * RATE) {
                    log<INFO>("Stuck getting up, trying from another pose");
                    std::uniform_real_distribution<double> offset(-cfg.stall_range, cfg.stall_range);
                    for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                        push_pose[j] = cfg.default_pose[j] + offset(random);
                    }
                    push_steps  = static_cast<int>(cfg.stall_push_time * RATE);
                    still_steps = 0;
                }
                if (push_steps > 0) {
                    last_action.fill(0.0f);
                }

                // --- action -> joint targets: offsets on the CURRENT pose ---
                std::array<double, JOINT_COUNT> cmd_q{};
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    // (no further off than this at once, which bounds the torque of a push)
                    constexpr double MAX_PUSH = 0.8;  // rad
                    const double position     = get_raw_servo(SDK_ORDER[j], raw).present_position;
                    cmd_q[j]                  = position
                               + (push_steps > 0 ? std::clamp(push_pose[j] - position, -MAX_PUSH, MAX_PUSH)
                                                 : cfg.action_scale_joint[j] * last_action[j]);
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
                const bool settled = raw.gyroscope.norm() < cfg.settled_gyro;
                const bool upright = knees_extended && settled && std::abs(raw.imu_rpy.x()) < cfg.upright_angle
                                     && std::abs(raw.imu_rpy.y()) < cfg.upright_angle;
                const auto now = NUClear::clock::now();
                if (upright && !was_upright) {
                    upright_since = now;
                }
                was_upright = upright;

                if (upright
                    && now - upright_since > std::chrono::duration_cast<NUClear::clock::duration>(
                           std::chrono::duration<double>(cfg.upright_time))) {
                    log<INFO>("Finished getting up (policy)");
                    emit(std::make_unique<Stability>(Stability::STANDING));
                    emit<Task>(std::make_unique<Done>());
                    return;
                }

                // Request control of the full body
                auto body = std::make_unique<Body>();
                utility::actuation::k1::fill_group(*body, now, cmd_q, cfg.kp, cfg.kd, [](auto) { return true; });
                emit<Task>(std::move(body));
            });
    }

}  // namespace module::skill
