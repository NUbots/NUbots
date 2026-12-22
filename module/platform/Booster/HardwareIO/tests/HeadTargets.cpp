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
#include "HeadTargets.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <limits>

using Catch::Approx;
using message::actuation::Head;
using message::booster::BoosterLowCmd;
using module::platform::Booster::apply_head_target;
using module::platform::Booster::apply_serial_head_target;
using module::platform::Booster::FIRMWARE_PITCH_MAX;
using utility::input::ServoID;

TEST_CASE("K1 head commands accept individual finite servo targets", "[head]") {
    Head head;
    Eigen::Vector2d target(0.12, -0.05);
    CHECK_FALSE(apply_head_target(head, target, FIRMWARE_PITCH_MAX));
    head.servos[ServoID::HEAD_YAW].position   = -2.0F;
    head.servos[ServoID::HEAD_PITCH].position = std::numeric_limits<float>::quiet_NaN();
    REQUIRE(apply_head_target(head, target, FIRMWARE_PITCH_MAX));
    CHECK(target.x() == Approx(-0.785));
    CHECK(target.y() == Approx(-0.05));
    head.servos[ServoID::HEAD_PITCH].position = 2.0F;
    REQUIRE(apply_head_target(head, target, FIRMWARE_PITCH_MAX));
    CHECK(target.y() == Approx(1.0));
}

TEST_CASE("Only a delegated serial packet accepts new head positions", "[head]") {
    BoosterLowCmd cmd;
    cmd.cmd_type = BoosterLowCmd::CmdType::SERIAL;
    Head head;
    head.servos[ServoID::HEAD_PITCH].position = 1.0F;
    std::vector<booster_interface::msg::MotorCmd> motors(22);
    for (auto& motor : motors) {
        motor.q(0.125F);
        motor.kp(8.0F);
    }
    const auto original = motors;
    apply_serial_head_target(cmd, head, motors);
    CHECK(motors == original);
    cmd.use_head_task = true;
    cmd.cmd_type      = BoosterLowCmd::CmdType::PARALLEL;
    apply_serial_head_target(cmd, head, motors);
    CHECK(motors == original);
    cmd.cmd_type = BoosterLowCmd::CmdType::SERIAL;
    apply_serial_head_target(cmd, Head{}, motors);
    CHECK(motors == original);
    apply_serial_head_target(cmd, head, motors);
    auto expected = original;
    expected.at(static_cast<std::size_t>(booster::robot::b1::JointIndexK1::kHeadPitch)).q(0.855F);
    CHECK(motors == expected);
    motors.resize(1);
    apply_serial_head_target(cmd, head, motors);
    CHECK(motors.front() == original.front());
}
