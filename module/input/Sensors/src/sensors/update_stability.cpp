/*
 * MIT License
 *
 * Copyright (c) 2025 NUbots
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
#include <algorithm>
#include <cmath>
#include <mutex>

#include "Sensors.hpp"

#include "utility/math/filter/smooth.hpp"
#include "utility/nusight/NUhelpers.hpp"

namespace module::input {

    using utility::math::filter::smooth;
    using utility::nusight::graph;

    void Sensors::update_stability(const std::unique_ptr<SensorsMsg>& sensors,
                                   const std::shared_ptr<const Stability>& current,
                                   WalkState::State walk_state) {
        /// @brief How each falling signal rates the robot
        enum class State {
            /// @brief This signal believes the robot is stable
            STABLE,
            /// @brief This signal believes the robot is unstable but is unsure if it is falling
            UNSTABLE,
            /// @brief This signal believes the robot is falling
            FALLING
        };

        std::lock_guard<std::mutex> lock(stability_mutex);

        // ********** SMOOTH THE FALLING SIGNALS **********
        // Always update these, so they are already settled when a FALLEN hold is released
        const Eigen::Vector3d& a = sensors->accelerometer;
        const Eigen::Vector3d& g = sensors->gyroscope;

        gyro_mag  = smooth(gyro_mag,
                          std::abs(std::abs(g.x()) + std::abs(g.y()) + std::abs(g.z()) - cfg.gyro_mag.mean),
                          cfg.gyro_mag.smoothing);
        acc_mag   = smooth(acc_mag, a.norm(), cfg.acc_mag.smoothing);
        acc_angle = smooth(acc_angle,
                           std::abs(std::acos(std::min(1.0, std::abs(a.normalized().z()))) - cfg.acc_angle.mean),
                           cfg.acc_angle.smoothing);

        // ********** WORK OUT THE NEW STABILITY **********
        Stability next = Stability::UNKNOWN;

        // Fallen if the angle between the torso z axis and the world z axis is past the threshold
        const Eigen::Vector3d uZTw = Eigen::Isometry3d(sensors->Htw).inverse().linear().col(2);
        const double angle         = std::acos(std::clamp(uZTw.z(), -1.0, 1.0));

        // Rate each signal against its thresholds. The gyroscope and angle rise as we fall, while the accelerometer
        // magnitude drops towards zero as the robot approaches free fall
        const auto rising = [](double value, const Config::Levels& levels) {
            return value < levels.unstable ? State::STABLE : value < levels.falling ? State::UNSTABLE : State::FALLING;
        };
        const auto dropping = [](double value, const Config::Levels& levels) {
            return value > levels.unstable ? State::STABLE : value > levels.falling ? State::UNSTABLE : State::FALLING;
        };
        const State gyro_mag_state  = rising(gyro_mag, cfg.gyro_mag);
        const State acc_mag_state   = dropping(acc_mag, cfg.acc_mag);
        const State acc_angle_state = rising(acc_angle, cfg.acc_angle);

        // Falling if any 2 of 3 signals report falling or the angle reports falling
        const bool falling = (gyro_mag_state == State::FALLING && acc_mag_state == State::FALLING)
                             || (gyro_mag_state == State::FALLING && acc_angle_state == State::FALLING)
                             || (acc_mag_state == State::FALLING && acc_angle_state == State::FALLING)
                             || (acc_angle_state == State::FALLING);

        if (angle > cfg.fallen_angle) {
            next = Stability::FALLEN;
        }
        else if (falling) {
            next = Stability::FALLING;
        }
        // Not moving under the walk engine, so standing still
        else if (walk_state == WalkState::State::STOPPED || walk_state == WalkState::State::UNKNOWN) {
            next = Stability::STANDING;
        }
        // Walking, so only stable while the walk keeps balancing us
        else {
            next = Stability::DYNAMIC;
        }

        if (log_level <= DEBUG) {
            emit(graph("Stability signals: x:gyro, y:acc, z:angle (deg)", gyro_mag, acc_mag, acc_angle * 180.0 / M_PI));
            emit(graph("Stability torso angle (deg)", angle * 180.0 / M_PI));
        }

        // ********** HOLD FALLEN UNTIL THE GET UP IS DONE **********
        // A get up passes back under the fallen angle long before it is finished, so leaving FALLEN early would
        // interrupt it. Once fallen, the hold only ends when a different Stability is emitted elsewhere.
        if (current != nullptr && *current == Stability::FALLEN) {
            return;
        }

        // ********** EMIT ON CHANGE **********
        if (current == nullptr || *current != next) {
            log<DEBUG>("Stability changed to", next);
            emit(std::make_unique<Stability>(next));
        }
    }

}  // namespace module::input
