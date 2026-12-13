/*
 * MIT License
 *
 * Copyright (c) 2023 NUbots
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
#include "Look.hpp"

#include <algorithm>
#include <cmath>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/actuation/HeadLimits.hpp"
#include "message/actuation/Limbs.hpp"
#include "message/input/Sensors.hpp"
#include "message/skill/Look.hpp"

#include "utility/input/ServoID.hpp"
#include "utility/math/coordinates.hpp"
#include "utility/nusight/NUhelpers.hpp"

namespace module::skill {

    using extension::Configuration;
    using message::actuation::Head;
    using message::actuation::HeadLimits;
    using message::input::Sensors;
    using utility::input::ServoID;
    using utility::math::coordinates::screen_angular_from_object_direction;
    using utility::nusight::graph;
    using LookTask = message::skill::Look;

    namespace {
        constexpr int UPDATE_HZ = 90;
        // A delayed tick may advance at most 50 ms of motion (0.15 rad at 3 rad/s).
        constexpr double MAX_SMOOTHING_DT = 0.05;
    }  // namespace

    Look::Look(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<Look>>("Look.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
            // The exponential filter blends between holding (0) and using the full target (1).
            cfg.smoothing_factor = std::clamp(config["smoothing_factor"].as<double>(), 0.0, 1.0);
            // Angular speed is a nonnegative magnitude in rad/s.
            cfg.max_speed = std::max(0.0, config["max_speed"].as<double>(3.0));
        });

        on<Start<LookTask>, Sync<Look>>().then([this] { initialised = false; });
        on<Provide<LookTask>,
           Needs<Head>,
           Every<UPDATE_HZ, Per<std::chrono::seconds>>,
           With<HeadLimits>,
           Optional<With<Sensors>>,
           Sync<Look>>()
            .then(
                [this](const LookTask& look, const HeadLimits& limits, const std::shared_ptr<const Sensors>& sensors) {
                    if (!look.rPCt.allFinite() || look.rPCt.squaredNorm() < 1e-12) {
                        return;
                    }
                    Eigen::Vector2d target = screen_angular_from_object_direction(Eigen::Vector3d(look.rPCt));
                    target.y()             = -target.y();
                    // Clamp before filtering to avoid a long return from a target outside the K1 head limits.
                    target         = target.cwiseMax(limits.lower).cwiseMin(limits.upper);
                    const auto now = NUClear::clock::now();
                    if (!initialised && sensors
                        && sensors->servo.size() > std::max(ServoID::HEAD_YAW, ServoID::HEAD_PITCH)) {
                        commanded = {sensors->servo[ServoID::HEAD_YAW].present_position,
                                     sensors->servo[ServoID::HEAD_PITCH].present_position};
                    }
                    const double dt = initialised ? std::clamp(std::chrono::duration<double>(now - last_update).count(),
                                                               0.0,
                                                               MAX_SMOOTHING_DT)
                                                  : 1.0 / UPDATE_HZ;
                    last_update     = now;
                    initialised     = true;
                    if (look.smooth) {
                        // Preserve the configured response at the nominal update rate even when the Director re-emits
                        // the task.
                        const double alpha    = 1.0 - std::pow(1.0 - cfg.smoothing_factor, UPDATE_HZ * dt);
                        Eigen::Vector2d delta = alpha * (target - commanded);
                        const double length   = delta.norm();
                        if (length > cfg.max_speed * dt) {
                            delta *= cfg.max_speed * dt / length;
                        }
                        commanded += delta;
                    }
                    else {
                        commanded = target;
                    }
                    auto head                                  = std::make_unique<Head>();
                    head->servos[ServoID::HEAD_YAW].position   = static_cast<float>(commanded.x());
                    head->servos[ServoID::HEAD_PITCH].position = static_cast<float>(commanded.y());
                    emit<Task>(std::move(head));
                    if (log_level <= NUClear::LogLevel::DEBUG) {
                        emit(graph("Look head rot (yaw, pitch)", commanded.x(), commanded.y()));
                    }
                });
    }
}  // namespace module::skill
