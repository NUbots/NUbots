/*
 * MIT License
 *
 * Copyright (c) 2022 NUbots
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
#ifndef MODULE_MOTION_SERVOS_HPP
#define MODULE_MOTION_SERVOS_HPP

#include <nuclear>

#include "extension/Behaviour.hpp"

#include "message/actuation/ServoTarget.hpp"

#include "utility/actuation/ServoMap.hpp"
#include "utility/input/ServoID.hpp"
#include "utility/nusight/NUhelpers.hpp"

namespace module::actuation {
    using message::actuation::ServoCommand;
    using message::actuation::ServoTarget;

    using utility::input::ServoID;
    using utility::nusight::graph;

    class Servos : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Creates a reaction that sends a given servo command as a servo target command for the platform module
        /// to use
        template <typename Servo, ServoID::Value ID>
        void add_servo_provider() {
            on<Provide<Servo>, Priority::HIGH>().then([this](const Servo& servo) {
                if (log_level <= DEBUG) {
                    emit(graph("Servo " + std::to_string(ID) + " (Position, Gain, Torque Enabled, Kd): ",
                               servo.command.position,
                               servo.command.state.gain,
                               servo.command.state.torque,
                               servo.command.state.kd));
                }
                // Emit the request to move the servo
                emit(std::make_unique<ServoTarget>(servo.command.time,
                                                   ID,
                                                   servo.command.position,
                                                   servo.command.state.gain,
                                                   servo.command.state.torque,
                                                   servo.command.state.kd));
            });
        }

        /// @brief Creates a reaction that takes a servo wrapper task (eg LeftLeg) and emits a task for each servo.
        /// @tparam Group is a servo wrapper task (eg LeftLeg)
        /// @tparam Elements is a template pack of Servos that Group uses
        template <typename Group, typename... Elements>
        void add_group_provider() {
            on<Provide<Group>, Needs<Elements>..., Priority::HIGH>().then([this](const Group& group) {
                (
                    // Runs an emit for each servo, if that servo was included in the map
                    [&] {
                        // Check if the Task includes this servo
                        if (group.servos.contains(utility::actuation::ServoMap<Elements>::value)) {
                            // Emit a Task for the servo if the map contains a value for it
                            emit<Task>(std::make_unique<Elements>(
                                group.servos.at(utility::actuation::ServoMap<Elements>::value)));
                        }
                        else {  // if a servo was not filled in the map for this group, log it
                            log<TRACE>("Requested a Servo Group Task but did not provide values for Servo",
                                       ServoID(utility::actuation::ServoMap<Elements>::value));
                        }
                    }(),
                    ...);
            });
        }

    public:
        /// @brief Called by the powerplant to build and setup the Servos reactor.
        explicit Servos(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::actuation

#endif  // MODULE_MOTION_SERVOS_HPP
