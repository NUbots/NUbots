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

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/behaviour/state/Stability.hpp"
#include "message/planning/GetUpWhenFallen.hpp"
#include "message/skill/GetUp.hpp"

namespace module::planning {

    using extension::Configuration;
    using message::behaviour::state::Stability;
    using message::planning::GetUpWhenFallen;
    using message::skill::GetUp;

    GetUpPlanner::GetUpPlanner(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("GetUpPlanner.yaml").then([this](const Configuration& config) {
            this->log_level = config["log_level"].as<NUClear::LogLevel>();
        });

        on<Provide<GetUpWhenFallen>, Uses<GetUp>, When<Stability, std::equal_to, Stability::FALLEN>>().then(
            [this](const Uses<GetUp>& getup) {
                if (getup.run_state == RunState::RUNNING && !getup.done) {
                    emit<Task>(std::make_unique<Continue>());
                    log<DEBUG>("Idle");
                    return;
                }

                // The get up is done, so the robot is standing again
                if (getup.done) {
                    log<DEBUG>("Get up finished");
                    emit(std::make_unique<Stability>(Stability::STANDING));
                    return;
                }

                // Only emit if we're not already requesting a getup
                if (getup.run_state == RunState::NO_TASK) {
                    emit<Task>(std::make_unique<GetUp>());
                    log<DEBUG>("Execute getup");
                }
                // Otherwise do not need to get up so emit no tasks
            });
    }

}  // namespace module::planning
