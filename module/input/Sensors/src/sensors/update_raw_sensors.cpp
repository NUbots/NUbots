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
#include "Sensors.hpp"

#include "utility/platform/RawSensors.hpp"

namespace module::input {

    using message::platform::RawSensors;

    using utility::platform::get_raw_servo;

    void Sensors::update_raw_sensors(std::unique_ptr<SensorsMsg>& sensors, const RawSensors& raw_sensors) {

        // **************** Servos ****************
        for (uint32_t id = 0; id < n_servos; ++id) {
            const auto& raw_servo = get_raw_servo(id, raw_sensors);

            sensors->servo.emplace_back(raw_servo.error,
                                        id,
                                        raw_servo.torque_enabled,
                                        raw_servo.present_position,
                                        raw_servo.present_velocity,
                                        raw_servo.present_acceleration,
                                        raw_servo.present_torque,
                                        static_cast<float>(raw_servo.temperature),
                                        raw_servo.packet_loss,
                                        raw_servo.comm_freq);
        }

        // **************** Accelerometer and Gyroscope ****************
        sensors->accelerometer = raw_sensors.accelerometer.cast<double>();
        sensors->gyroscope     = raw_sensors.gyroscope.cast<double>();

        // **************** Timestamp ****************
        sensors->timestamp = raw_sensors.timestamp;

        // **************** Battery Voltage  ****************
        // Update the current battery voltage, current and state-of-charge of the whole robot
        sensors->battery = raw_sensors.battery;

        // **************** Buttons and LEDs ****************
        sensors->button.reserve(2);
        sensors->button.emplace_back(0, raw_sensors.buttons.left);
        sensors->button.emplace_back(1, raw_sensors.buttons.middle);
    }
}  // namespace module::input
