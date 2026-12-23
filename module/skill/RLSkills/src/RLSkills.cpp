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
#include "RLSkills.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fmt/format.h>
#include <fmt/ranges.h>
#include <stdexcept>
#include <vector>

#include "extension/Configuration.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/GroundTruthMode.hpp"
#include "message/skill/BallSkills.hpp"
#include "message/vision/Ball.hpp"

#include "utility/actuation/K1Joints.hpp"
#include "utility/math/euler.hpp"
#include "utility/skill/policy.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::skill {

    using extension::Configuration;

    using message::actuation::Body;
    using message::actuation::ServoTargets;
    using message::behaviour::state::Stability;
    using message::booster::BoosterMode;
    using message::booster::K1Mode;
    using message::input::Sensors;
    using message::localisation::GroundTruthMode;
    using message::skill::AirKick;
    using message::skill::Dribble;
    using message::skill::FirstPass;
    using message::skill::FirstTouch;
    using message::skill::GroundKick;
    using message::skill::Receive;
    using LocalisationBall = message::localisation::Ball;
    using VisionBalls      = message::vision::Balls;

    using utility::actuation::k1::fill_group;
    using utility::actuation::k1::is_head;
    using utility::actuation::k1::SDK_ORDER;
    using utility::math::euler::rpy_intrinsic_to_mat;
    using utility::skill::last_targets;
    using utility::skill::to_action;
    using utility::support::Expression;

    namespace {

        /// @brief Gets a time on NUClear's clock in seconds
        double to_seconds(const NUClear::clock::time_point& time) {
            return std::chrono::duration<double>(time.time_since_epoch()).count();
        }

        /// @brief Converts a configured number of seconds
        NUClear::clock::duration to_duration(const double& seconds) {
            return std::chrono::duration_cast<NUClear::clock::duration>(std::chrono::duration<double>(seconds));
        }

    }  // namespace

    template <typename Skill>
    void RLSkills::add_skill(const std::string& name, const std::function<Eigen::Vector2d(const Skill&)>& command) {

        on<Start<Skill>, Optional<With<ServoTargets>>, Sync<RLSkills>>().then(
            [this, name](const std::shared_ptr<const ServoTargets>& servo_targets) {
                if (policies.contains(name)) {
                    log<INFO>("Starting", name);
                    // The robot only follows joint targets in CUSTOM mode
                    emit(std::make_unique<BoosterMode>(K1Mode::CUSTOM));
                    take_over(*policies.at(name), servo_targets);
                }
            });

        // Only while the Director gives the skill the whole body, so that it never steps alongside the walk or a
        // get-up. That includes the head, as the policies look for the ball themselves. High priority so a busy thread
        // pool does not run the step late, and Single so that a late one is dropped rather than run straight after the
        // next.
        on<Provide<Skill>,
           Needs<Body>,
           Every<POLICY_RATE, Per<std::chrono::seconds>>,
           With<Sensors>,
           With<Stability>,
           Optional<With<ServoTargets>>,
           Single,
           Sync<RLSkills>,
           Priority::HIGH>()
            .then([this, name, command](const Skill& skill,
                                        const RunReason& run_reason,
                                        const Sensors& sensors,
                                        const Stability& stability,
                                        const std::shared_ptr<const ServoTargets>& servo_targets) {
                // The Director also runs this when the Task is emitted again, and stepping then would break the trained
                // period
                if (run_reason != RunReason::OTHER_TRIGGER) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                // A policy that did not load was reported then
                if (!policies.contains(name)) {
                    return;
                }
                // The robot's own get-up does not take the servos through the Director, so keep off them. The policies
                // start again afterwards, as what they observe must not span a fall.
                if (stability == Stability::FALLEN) {
                    last_step = {};
                    take_over(*policies.at(name), nullptr);
                    return;
                }
                step(name, command(skill), sensors, servo_targets);
            });
    }

    RLSkills::RLSkills(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        add_skill<Receive>("receive", [](const Receive& /*receive*/) { return Eigen::Vector2d::Zero(); });
        add_skill<Dribble>("dribble", [this](const Dribble& task) { return cfg.limits.dribble(task.velocity); });
        add_skill<GroundKick>("kick", [this](const GroundKick& task) { return cfg.limits.kick(task.velocity); });
        add_skill<AirKick>("kick_air", [this](const AirKick& task) { return cfg.limits.kick(task.velocity); });
        add_skill<FirstTouch>("first_touch",
                              [this](const FirstTouch& task) { return cfg.limits.first_touch(task.velocity); });
        add_skill<FirstPass>("first_pass",
                             [this](const FirstPass& task) { return cfg.limits.first_pass(task.velocity); });

        on<Configuration, Sync<RLSkills>>("BallSkills.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            policies.clear();
            const auto device = config["device"].as<std::string>();
            for (const auto& model : config["models"].config) {
                const auto name = model.first.as<std::string>();
                const auto path = model.second.as<std::string>();
                try {
                    policies[name] = std::make_unique<ball_skill::Policy>(path, device);
                    log<INFO>("Loaded the", name, "policy", path);
                }
                catch (const std::exception& e) {
                    log<ERROR>("Failed to load the", name, "policy", path, e.what());
                }
            }

            const auto source = config["ball"]["source"].as<std::string>();
            if (source != "vision" && source != "ground_truth") {
                throw std::runtime_error("BallSkills.yaml: ball.source must be vision or ground_truth, got " + source);
            }
            cfg.use_ground_truth = source == "ground_truth";
            cfg.ball_radius      = config["ball"]["radius"].as<double>();
            cfg.max_age          = to_duration(config["ball"]["max_age"].as<double>());
            cfg.sighting_delay   = to_duration(config["ball"]["delay"].as<double>());

            const auto camera = config["camera"];
            cfg.camera.offset = camera["offset"].as<Expression>();
            cfg.camera.hfov   = camera["hfov"].as<Expression>();
            cfg.camera.vfov   = camera["vfov"].as<Expression>();
            cfg.camera.range  = camera["range"].as<double>();

            const auto limits          = config["limits"];
            cfg.limits.dribble_min     = limits["dribble"][0].as<double>();
            cfg.limits.dribble_max     = limits["dribble"][1].as<double>();
            cfg.limits.kick_min        = limits["kick"][0].as<double>();
            cfg.limits.kick_max        = limits["kick"][1].as<double>();
            cfg.limits.kick_angle      = limits["kick_angle"].as<Expression>();
            cfg.limits.shot_speed      = limits["shot_speed"].as<double>();
            cfg.limits.shot_angle      = limits["shot_angle"].as<Expression>();
            cfg.limits.first_touch_min = limits["first_touch"][0].as<double>();
            cfg.limits.first_touch_max = limits["first_touch"][1].as<double>();
            cfg.limits.first_pass_min  = limits["first_pass"][0].as<double>();
            cfg.limits.first_pass_max  = limits["first_pass"][1].as<double>();
            cfg.joint_lower            = config["joint_lower"].as<std::array<double, JOINT_COUNT>>();
            cfg.joint_upper            = config["joint_upper"].as<std::array<double, JOINT_COUNT>>();
            cfg.head_rate_limit        = config["head_rate_limit"].as<double>();
            cfg.handoff_blend          = config["handoff_blend"].as<double>();
            cfg.handover_window        = to_duration(config["handover_window"].as<double>());
        });

        // The camera's mounting on the head, kept the same as Sensors' so the ball lands in the same place
        on<Configuration, Sync<RLSkills>>("Sensors.yaml").then([this](const Configuration& config) {
            const auto Hpc = config["Hpc"];
            cfg.camera.Hpc = Eigen::Isometry3d::Identity();
            cfg.camera.Hpc.translation() << Hpc["translation"][0].as<double>(), Hpc["translation"][1].as<double>(),
                Hpc["translation"][2].as<double>();
            cfg.camera.Hpc.linear() = rpy_intrinsic_to_mat(Eigen::Vector3d(Hpc["rotation_rpy"][0].as<double>(),
                                                                           Hpc["rotation_rpy"][1].as<double>(),
                                                                           Hpc["rotation_rpy"][2].as<double>()));
        });

        // Kept while no ball skill runs too, so a sighting from before a ball skill starts is put in the right place
        on<Trigger<Sensors>, Sync<RLSkills>>().then([this](const Sensors& sensors) {
            torso_track.add(to_seconds(sensors.timestamp),
                            Eigen::Isometry3d(sensors.Htw).inverse().translation().head<2>());
        });

        // Vision: the detection nearest the camera, put on the ball centre in the world
        on<Trigger<VisionBalls>, Optional<With<GroundTruthMode>>, Sync<RLSkills>>().then(
            [this](const VisionBalls& balls, const std::shared_ptr<const GroundTruthMode>& mode) {
                if (cfg.use_ground_truth && mode != nullptr && mode->enabled) {
                    return;
                }
                const Eigen::Isometry3d Hcw(balls.Hcw);
                const Eigen::Vector3d rCWw = Hcw.inverse().translation();
                std::optional<Eigen::Vector3d> nearest{};
                for (const auto& ball : balls.balls) {
                    if (ball.is_invalid) {
                        continue;
                    }
                    const auto rBWw = ball_skill::ray_to_ball_centre(ball.uBCc, Hcw, cfg.ball_radius);
                    if (rBWw && (!nearest || (*rBWw - rCWw).norm() < (*nearest - rCWw).norm())) {
                        nearest = rBWw;
                    }
                }
                if (nearest) {
                    add_sighting(*nearest, balls.timestamp);
                }
            });

        // NUSim's ground truth. A filtered estimate is not used: it does not say when its image was taken, and it
        // takes the robot's own steps out
        on<Trigger<LocalisationBall>, With<GroundTruthMode>, Sync<RLSkills>>().then(
            [this](const LocalisationBall& ball, const GroundTruthMode& mode) {
                if (cfg.use_ground_truth && mode.enabled && ball.confidence > 0.0) {
                    add_sighting(Eigen::Vector3d(ball.rBWw), ball.time_of_measurement);
                }
            });
    }

    void RLSkills::take_over(const ball_skill::Policy& policy,
                             const std::shared_ptr<const ServoTargets>& servo_targets) {
        const auto now = NUClear::clock::now();

        // Straight on from another ball skill, the observation and the last action carry on, as in training
        if (now - last_step < cfg.handover_window) {
            return;
        }

        observation.reset();
        last_action.fill(0.0f);
        running_since = now;

        // Straight on from another skill, such as the walk, the last action is what it last asked of the joints
        const auto targets = last_targets(servo_targets, now - cfg.handover_window);
        blend_in           = !targets.has_value();
        if (!blend_in) {
            for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                last_action[j] = to_action((*targets)[j], policy.default_pose()[j], policy.action_scale()[j]);
            }
        }
    }

    void RLSkills::step(const std::string& name,
                        const Eigen::Vector2d& command,
                        const Sensors& sensors,
                        const std::shared_ptr<const ServoTargets>& servo_targets) {
        const auto now             = NUClear::clock::now();
        ball_skill::Policy& policy = *policies.at(name);

        // Observe
        const Eigen::Vector3d gravity = sensors.Htw.linear() * -Eigen::Vector3d::UnitZ();
        ball_skill::Frame frame{};
        for (int k = 0; k < 3; ++k) {
            frame.gyro[k]    = static_cast<float>(sensors.gyroscope[k]);
            frame.gravity[k] = static_cast<float>(gravity[k]);
        }
        for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
            const auto& servo = sensors.servo[SDK_ORDER[j]];
            frame.q[j]        = static_cast<float>(servo.present_position - policy.default_pose()[j]);
            frame.dq[j]       = static_cast<float>(servo.present_velocity);
        }
        frame.action  = last_action;
        frame.command = {static_cast<float>(command.x()), static_cast<float>(command.y())};
        frame.ball    = ball_observation(sensors);
        observation.push(frame);
        std::vector<float> input = observation.input();

        // Checked for every skill, so that the path is good when one that takes it starts
        const Eigen::Matrix3d Rwt = Eigen::Isometry3d(sensors.Htw).inverse().linear();
        const double yaw          = std::atan2(Rwt(1, 0), Rwt(0, 0));
        ball_track.check_jump(to_seconds(now), yaw);
        if (policy.takes_track()) {
            const auto track = ball_track.input(to_seconds(now), yaw);
            input.insert(input.end(), track.begin(), track.end());
        }

        // Act
        last_action = policy.infer(input);
        last_step   = now;

        const double age       = std::chrono::duration<double>(now - running_since).count();
        const double alpha     = blend_in && cfg.handoff_blend > 0.0 ? std::min(1.0, age / cfg.handoff_blend) : 1.0;
        const double head_step = cfg.head_rate_limit / POLICY_RATE;

        const auto last_sent  = last_targets(servo_targets, now - cfg.handover_window);
        const bool limit_head = last_sent.has_value() && head_step > 0.0;

        std::array<double, JOINT_COUNT> targets{};
        for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
            double target = policy.default_pose()[j] + policy.action_scale()[j] * last_action[j];
            // The policy looks for the ball itself, within the head motors' speed
            if (limit_head && is_head(SDK_ORDER[j])) {
                const double last = (*last_sent)[j];
                target            = std::clamp(target, last - head_step, last + head_step);
            }
            const double blended = (1.0 - alpha) * sensors.servo[SDK_ORDER[j]].present_position + alpha * target;
            targets[j]           = std::clamp(blended, cfg.joint_lower[j], cfg.joint_upper[j]);
        }
        auto body = std::make_unique<Body>();
        fill_group(*body, now, targets, policy.kp(), policy.kd(), [](const auto& /*id*/) { return true; });
        emit<Task>(std::move(body));

        if (log_level <= DEBUG && tick % POLICY_RATE == 0) {
            log<DEBUG>(fmt::format("{} cmd=({:.2f}, {:.2f}) ball=({:.2f}, {:.2f}, {:.2f}) seen={}",
                                   name,
                                   command.x(),
                                   command.y(),
                                   frame.ball[0],
                                   frame.ball[1],
                                   frame.ball[2],
                                   static_cast<int>(frame.ball[3])));
        }
        if (log_level <= TRACE) {
            log<TRACE>(fmt::format("BALLOBS {} {} t={:.6f} {}", tick, name, to_seconds(now), fmt::join(input, " ")));
        }
        ++tick;
    }

    void RLSkills::add_sighting(const Eigen::Vector3d& rBWw, const NUClear::clock::time_point& time) {
        waiting_sightings.push_back({rBWw, time});
        take_sightings();
    }

    void RLSkills::take_sightings() {
        while (!waiting_sightings.empty()
               && NUClear::clock::now() - waiting_sightings.front().time >= cfg.sighting_delay) {
            const auto [rBWw, time] = waiting_sightings.front();
            waiting_sightings.pop_front();
            const auto rTWw = torso_track.at(to_seconds(time));
            if (!rTWw) {
                continue;
            }
            ball_sighting = Eigen::Vector3d(rBWw.x() - rTWw->x(), rBWw.y() - rTWw->y(), rBWw.z());
            ball_time     = time;
            ball_track.add(to_seconds(time), ball_sighting->head<2>());
        }
    }

    std::array<float, ball_skill::BALL_DIM> RLSkills::ball_observation(const Sensors& sensors) {
        take_sightings();
        // Out of view the last sighting is repeated with the flag down, as in training
        std::array<float, ball_skill::BALL_DIM> obs = last_ball_seen;
        obs[3]                                      = 0.0f;
        if (!ball_sighting) {
            return obs;
        }
        if (NUClear::clock::now() - ball_time > cfg.max_age) {
            return obs;
        }
        // Where the sighting is from the robot now if only its turning, not its steps, has moved it since the image
        Eigen::Vector3d rBWw = *ball_sighting;
        rBWw.head<2>() += Eigen::Isometry3d(sensors.Htw).inverse().translation().head<2>();
        const Eigen::Vector3d r = cfg.camera.to_policy(rBWw, Eigen::Isometry3d(sensors.Hcw));
        if (!cfg.camera.in_view(r)) {
            return obs;
        }
        last_ball_seen = {static_cast<float>(r.x()), static_cast<float>(r.y()), static_cast<float>(r.z()), 1.0f};
        return last_ball_seen;
    }

}  // namespace module::skill
