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

#include <booster/robot/b1/b1_api_const.hpp>
#include <fmt/format.h>

#include "HardwareIO.hpp"

#include "message/booster/BoosterFallDownState.hpp"
#include "message/booster/BoosterOdometry.hpp"
#include "message/booster/BoosterOdometryTwist.hpp"

namespace module::platform::Booster {

    namespace b1_booster = ::booster::robot::b1;

    using message::booster::BoosterFallDownState;
    using message::booster::BoosterOdometry;
    using message::booster::BoosterOdometryTwist;
    using message::booster::FallDownStateType;

    void HardwareIO::odometer_handler(const void* msg) {
        const auto* odo_msg = static_cast<const booster_interface::msg::Odometer*>(msg);
        auto out            = std::make_unique<BoosterOdometry>();
        out->x              = odo_msg->x();
        out->y              = odo_msg->y();
        out->theta          = odo_msg->theta();
        log<DEBUG>("Received odometry: x={}, y={}, theta={}", out->x, out->y, out->theta);
        emit(out);
    }

    void HardwareIO::ros_odometry_handler(const void* msg) {
        const auto* odom  = static_cast<const nav_msgs::msg::Odometry*>(msg);
        const auto& twist = odom->twist().twist();

        // Which frames the controller publishes in is not documented, so leave a record of them
        if (!ros_odometry_frames_logged.exchange(true)) {
            log<INFO>(fmt::format("Receiving {} odometry: pose in frame '{}', twist in frame '{}'",
                                  b1_booster::kTopicRosOdometer,
                                  odom->header().frame_id(),
                                  odom->child_frame_id()));
        }

        auto out            = std::make_unique<BoosterOdometryTwist>();
        out->timestamp      = NUClear::clock::now();
        out->linear         = Eigen::Vector3d(twist.linear().x(), twist.linear().y(), twist.linear().z());
        out->angular        = Eigen::Vector3d(twist.angular().x(), twist.angular().y(), twist.angular().z());
        out->frame_id       = odom->header().frame_id();
        out->child_frame_id = odom->child_frame_id();
        emit(out);
    }

    void HardwareIO::fall_down_handler(const void* msg) {
        const auto* fd_msg = static_cast<const booster_interface::msg::FallDownState*>(msg);
        auto out           = std::make_unique<BoosterFallDownState>();
        switch (fd_msg->fall_down_state()) {
            case booster_interface::msg::IS_READY: out->fall_down_state = FallDownStateType::IS_READY; break;
            case booster_interface::msg::IS_FALLING: out->fall_down_state = FallDownStateType::IS_FALLING; break;
            case booster_interface::msg::HAS_FALLEN: out->fall_down_state = FallDownStateType::HAS_FALLEN; break;
            case booster_interface::msg::IS_GETTING_UP: out->fall_down_state = FallDownStateType::IS_GETTING_UP; break;
            default: out->fall_down_state = FallDownStateType::IS_READY; break;
        }
        out->is_recovery_available = fd_msg->is_recovery_available();
        emit(std::move(out));
    }

}  // namespace module::platform::Booster
