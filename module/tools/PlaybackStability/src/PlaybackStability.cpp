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

#include "PlaybackStability.hpp"

#include <Eigen/Geometry>
#include <cmath>

#include "message/behaviour/state/Stability.hpp"
#include "message/input/Sensors.hpp"

#include "utility/input/ServoID.hpp"

namespace module::tools {

    using message::behaviour::state::Stability;
    using message::input::Sensors;
    using utility::input::ServoID;

    PlaybackStability::PlaybackStability(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        on<Trigger<Sensors>, Single>().then([this](const Sensors& sensors) {
            const Eigen::Matrix3d Rwt = Eigen::Isometry3d(sensors.Htw).inverse().linear();
            const double tilt         = std::acos(std::clamp(Rwt(2, 2), -1.0, 1.0));
            const double t            = std::chrono::duration<double>(sensors.timestamp.time_since_epoch()).count();

            if (!fallen) {
                if (tilt > FALLEN_ANGLE) {
                    fallen      = true;
                    was_upright = false;
                    log<INFO>("FALLEN");
                    emit(std::make_unique<Stability>(Stability::FALLEN));
                }
                return;
            }

            double l_knee = 0.0;
            double r_knee = 0.0;
            for (const auto& servo : sensors.servo) {
                if (servo.id == ServoID::L_KNEE) {
                    l_knee = servo.present_position;
                }
                if (servo.id == ServoID::R_KNEE) {
                    r_knee = servo.present_position;
                }
            }
            const double roll         = std::atan2(Rwt(2, 1), Rwt(2, 2));
            const double pitch        = std::asin(std::clamp(-Rwt(2, 0), -1.0, 1.0));
            const bool upright = l_knee < KNEE_EXTENDED_ANGLE && r_knee < KNEE_EXTENDED_ANGLE
                                 && Eigen::Vector3d(sensors.gyroscope).norm() < SETTLED_GYRO
                                 && std::abs(roll) < UPRIGHT_ANGLE && std::abs(pitch) < UPRIGHT_ANGLE;
            if (upright && !was_upright) {
                upright_since = t;
            }
            was_upright = upright;
            if (upright && t - upright_since > UPRIGHT_TIME) {
                fallen = false;
                log<INFO>("STANDING");
                emit(std::make_unique<Stability>(Stability::STANDING));
            }
        });
    }

}  // namespace module::tools
