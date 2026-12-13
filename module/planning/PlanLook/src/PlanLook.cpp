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
#include "PlanLook.hpp"

#include <algorithm>
#include <cmath>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/Sensors.hpp"
#include "message/planning/LookAround.hpp"
#include "message/skill/Look.hpp"

#include "utility/input/ServoID.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::planning {

    using extension::Configuration;
    using extension::behaviour::RunState;
    using message::input::Sensors;
    using message::planning::LookAround;
    using message::skill::Look;
    using utility::input::ServoID;
    using utility::support::resolve_expression;

    PlanLook::PlanLook(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<PlanLook>>("PlanLook.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
            cfg       = {.search_fixation_time = config["search_fixation_time"].as<double>(),
                         .max_speed            = config["max_speed"].as<double>(2.0),
                         .search_positions     = resolve_expression<Eigen::Vector2d>(config["search_positions"].config)};
            searching = false;
            if (cfg.search_positions.empty() || !std::isfinite(cfg.max_speed) || cfg.max_speed <= 0.0
                || !std::isfinite(cfg.search_fixation_time) || cfg.search_fixation_time < 0.0
                || !std::all_of(cfg.search_positions.begin(), cfg.search_positions.end(), [](const auto& position) {
                       return position.allFinite();
                   })) {
                log<WARN>("Head search disabled until valid waypoints, speed and fixation time are configured");
                cfg.search_positions.clear();
            }
        });

        on<Start<LookAround>, Sync<PlanLook>>().then([this] { searching = false; });

        on<Provide<LookAround>,
           Every<50, Per<std::chrono::seconds>>,
           Optional<With<Sensors>>,
           Uses<Look>,
           Sync<PlanLook>>()
            .then([this](const std::shared_ptr<const Sensors>& sensors, const Uses<Look>& look) {
                if (cfg.search_positions.empty()) {
                    return;
                }
                if (look.run_state == RunState::QUEUED) {
                    // Tracking the ball owns the head. Resume from its measured angles when it releases Look.
                    searching = false;
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                const auto now = NUClear::clock::now();
                if (!searching) {
                    start_angles.setZero();
                    if (sensors && sensors->servo.size() > std::max(ServoID::HEAD_YAW, ServoID::HEAD_PITCH)) {
                        start_angles = {sensors->servo[ServoID::HEAD_YAW].present_position,
                                        sensors->servo[ServoID::HEAD_PITCH].present_position};
                    }
                    const auto nearest =
                        std::min_element(cfg.search_positions.begin(),
                                         cfg.search_positions.end(),
                                         [this](const auto& a, const auto& b) {
                                             return (a - start_angles).squaredNorm() < (b - start_angles).squaredNorm();
                                         });
                    search_idx = static_cast<std::size_t>(nearest - cfg.search_positions.begin());
                    leg_start  = now;
                    searching  = true;
                }
                const auto& target = cfg.search_positions[search_idx];
                // Cubic easing starts and ends at zero speed and peaks at 1.5 times the mean speed.
                const double duration        = std::max(0.2, 1.5 * (target - start_angles).norm() / cfg.max_speed);
                const double elapsed         = std::chrono::duration<double>(now - leg_start).count();
                const double t               = std::clamp(elapsed / duration, 0.0, 1.0);
                const Eigen::Vector2d angles = start_angles + (target - start_angles) * (t * t * (3.0 - 2.0 * t));
                // Look maps a direction to atan2(y,x) and -atan2(z,x), respectively.
                const Eigen::Vector3d direction(1.0, std::tan(angles.x()), -std::tan(angles.y()));
                emit<Task>(std::make_unique<Look>(direction.normalized(), true));
                if (elapsed >= duration + cfg.search_fixation_time) {
                    start_angles = target;
                    search_idx   = (search_idx + 1) % cfg.search_positions.size();
                    leg_start    = now;
                }
            });
    }
}  // namespace module::planning
