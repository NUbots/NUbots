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
#include "HardwareIO.hpp"

#include <booster/robot/b1/b1_api_const.hpp>

#include "message/booster/BoosterModeState.hpp"

namespace module::platform::Booster {

    using b1API = booster::robot::b1;
    using message::booster::BoosterModeState;

    void HardwareIO::change_mode(b1API::RobotMode robot_mode) {
        int32_t res = booster_client.ChangeMode(robot_mode);
        if (res != 0) {
            log<ERROR>("Failed to change mode:", res_code_to_string(res));
            return;
        }
        // Publish the mode the robot is now in so other modules can query the current mode
        publish_current_mode();
    }

    void HardwareIO::publish_current_mode() {
        b1API::GetModeResponse mode_response{};
        int32_t res = booster_client.GetMode(mode_response);
        if (res != 0) {
            log<WARN>("Failed to get current mode:", res_code_to_string(res));
            return;
        }

        // Any mode transition invalidates the odometry track, so zero the odometry whenever the mode
        // changes, regardless of which mode it changed to. Skip the first observation (kUnknown) as
        // startup already resets odometry explicitly.
        if (current_mode != mode_response.mode_ && current_mode != b1API::RobotMode::kUnknown) {
            if (const int32_t reset_res = booster_client.ResetOdometry(); reset_res != 0) {
                log<ERROR>("Failed to reset odometry on mode change:", res_code_to_string(reset_res));
            }
        }

        // Cache the mode so movement/look commands can be gated without a per-command SDK round-trip
        current_mode = mode_response.mode_;

        auto state = std::make_unique<BoosterModeState>();
        switch (mode_response.mode_) {
            case b1API::RobotMode::kDamping: state->mode = b1API::K1Mode::DAMP; break;
            case b1API::RobotMode::kPrepare: state->mode = b1API::K1Mode::PREP; break;
            case b1API::RobotMode::kWalking: state->mode = b1API::K1Mode::WALK; break;
            case b1API::RobotMode::kCustom: state->mode = b1API::K1Mode::CUSTOM; break;
            case b1API::RobotMode::kSoccer: state->mode = b1API::K1Mode::SOCCER; break;
            default: log<WARN>("Booster reported an unknown motion mode:", mode_response.mode_); return;
        }
        emit(std::move(state));
    }

}  // namespace module::platform::Booster
