/*
 * MIT License
 *
 * Copyright (c) 2024 NUbots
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

#include "Servos.hpp"

#include "extension/Configuration.hpp"

#include "message/actuation/Servos.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterMode.hpp"

namespace module::actuation {

    using extension::Configuration;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::K1Mode;
    using ServosTask = message::actuation::Servos;

    Servos::Servos(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<Servos>>("Servos.yaml").then([this](const Configuration& config) {
            log_level               = config["log_level"].as<NUClear::LogLevel>();
            cfg.mode_request_period = std::chrono::duration_cast<NUClear::clock::duration>(
                std::chrono::duration<double>(config["mode_request_period"].as<double>()));
        });

        // The robot only follows joint commands in CUSTOM mode
        on<Provide<ServosTask>, When<K1Mode, std::equal_to, K1Mode::CUSTOM>, Priority::HIGH>().then(
            [this](const ServosTask& servos) { send(servos.command); });

        // In any other mode, or before the mode is known, ask for CUSTOM. The commands are sent too, so that the robot
        // has one to follow the moment it changes mode: without one it goes limp.
        on<Provide<ServosTask>, Causing<K1Mode, K1Mode::CUSTOM>, Sync<Servos>, Priority::HIGH>().then(
            [this](const ServosTask& servos) {
                send(servos.command);

                const auto now = NUClear::clock::now();
                if (now - last_mode_request > cfg.mode_request_period) {
                    last_mode_request = now;
                    emit(std::make_unique<BoosterMode>(K1Mode::CUSTOM));
                }
            });
    }

    void Servos::send(const BoosterLowCmd& command) {
        auto stamped       = std::make_unique<BoosterLowCmd>(command);
        stamped->timestamp = NUClear::clock::now();
        emit(std::move(stamped));
    }

}  // namespace module::actuation
