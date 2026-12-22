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
#include "GetUpPlanner.hpp"

#include <cmath>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/Sensors.hpp"
#include "message/planning/GetUpWhenFallen.hpp"
#include "message/skill/GetUp.hpp"

#include "utility/support/yaml_expression.hpp"

namespace module::planning {

    using extension::Configuration;
    using message::input::Sensors;
    using message::planning::GetUpWhenFallen;
    using message::skill::GetUp;
    using utility::support::Expression;

    GetUpPlanner::GetUpPlanner(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<GetUpPlanner>>("GetUpPlanner.yaml").then([this](const Configuration& config) {
            this->log_level = config["log_level"].as<NUClear::LogLevel>();
            cfg.settle_time = std::chrono::milliseconds(config["settle_time_ms"].as<unsigned int>(0));
            settled_since.reset();
            last_sample.reset();
            cfg.fallen_angle = config["fallen_angle"].as<float>();
        });

        on<Provide<GetUpWhenFallen>, Uses<GetUp>, Trigger<Sensors>, Sync<GetUpPlanner>>().then(
            [this](const Uses<GetUp>& getup, const Sensors& sensors) {
                if (getup.run_state == RunState::RUNNING && !getup.done) {
                    emit<Task>(std::make_unique<Continue>());
                    log<DEBUG>("Idle");
                    return;
                }
                const Eigen::Vector3d gravity = sensors.Htw.linear() * -Eigen::Vector3d::UnitZ();
                const bool fallen             = -gravity.z() < std::cos(cfg.fallen_angle);
                const bool wait_for_settle    = cfg.settle_time.count() > 0;
                if (!fallen || getup.run_state != RunState::NO_TASK) {
                    settled_since.reset();
                    return;
                }
                if (wait_for_settle) {
                    // A quiet, tilted IMU under roughly one g is the on-board proxy for ground support.
                    const double acceleration = sensors.accelerometer.norm();
                    if (last_sample
                        && (sensors.timestamp < *last_sample
                            || sensors.timestamp - *last_sample > std::chrono::milliseconds(100))) {
                        settled_since.reset();
                    }
                    last_sample = sensors.timestamp;
                    if (!(sensors.gyroscope.norm() < 1.6 && acceleration > 7.0 && acceleration < 13.0)) {
                        settled_since.reset();
                        return;
                    }
                    if (!settled_since) {
                        settled_since = sensors.timestamp;
                    }
                    if (sensors.timestamp - *settled_since < cfg.settle_time) {
                        return;
                    }
                }
                auto task       = std::make_unique<GetUp>();
                task->settled   = wait_for_settle;
                task->face_down = wait_for_settle && gravity.x() > 0.44;
                settled_since.reset();
                emit<Task>(std::move(task));
                log<DEBUG>("Execute getup");
            });
    }

}  // namespace module::planning
