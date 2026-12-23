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
#ifndef MODULE_PLATFORM_BOOSTER_HARDWAREIO_HPP
#define MODULE_PLATFORM_BOOSTER_HARDWAREIO_HPP

#include <array>
#include <atomic>
#include <booster/idl/b1/BatteryState.h>
#include <booster/idl/b1/ButtonEvent.h>
#include <booster/idl/b1/FallDownState.h>
#include <booster/idl/b1/Kick.h>
#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/idl/b1/Odometer.h>
#include <booster/idl/nav_msgs/Odometry.h>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/channel/channel_factory.hpp>
#include <nuclear>
#include <optional>
#include <string>

#include "extension/Behaviour.hpp"
#include "extension/BoosterTopic.hpp"

#include "message/actuation/ServoTarget.hpp"
#include "message/booster/BoosterFallDownState.hpp"
#include "message/booster/BoosterGetUp.hpp"
#include "message/booster/BoosterHeadRot.hpp"
#include "message/booster/BoosterKick.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/booster/BoosterOdometry.hpp"
#include "message/booster/BoosterOdometryTwist.hpp"
#include "message/booster/BoosterVisualKick.hpp"
#include "message/booster/BoosterWalk.hpp"
#include "message/localisation/Field.hpp"
#include "message/platform/RawSensors.hpp"

#include "utility/input/ServoID.hpp"


namespace module::platform::Booster {

    class HardwareIO : public NUClear::Reactor {
    private:
        struct Config {
            /// @brief Time to wait after commanding the gait to stop before switching into prep mode,
            /// so the robot comes to a complete stop and does not fall from switching mid-stride
            NUClear::clock::duration prep_settle_time{};

            /// @brief Physical limits of the servos to ensure robot safety
            /// Each value is (min, max)
            struct ServoLimits {
                std::vector<double> head_pitch{0, 0};
                std::vector<double> head_yaw{0, 0};
            } servo_limits{};

        } cfg;

        /// @brief The state of the robot's buttons, built up from button events and emitted on each change
        struct Buttons {
            bool left   = false;
            bool middle = false;
            bool right  = false;
        };
        /// @brief Working copy of the button state, only touched by the (synced) button event reaction
        Buttons buttons{};

        /// @brief Internal event used to switch into prep mode once the gait has had time to stop.
        struct EnterPrep {};
        /// @brief Whether a switch into prep mode is pending (waiting for the gait to stop). Used to
        /// cancel the deferred switch if another mode is requested in the meantime.
        bool prep_pending = false;

        /// @brief The robot's last known motion mode, refreshed whenever we poll the SDK. Used to drop
        /// movement/look commands while the robot is in prep mode (where it must not move).
        booster::robot::RobotMode current_mode = booster::robot::RobotMode::kUnknown;

        /// @brief A servo's target and the move towards it
        struct ServoMove {
            /// @brief The target to reach
            message::actuation::ServoTarget target{};
            /// @brief The position the move started from
            float start_position = 0.0f;
            /// @brief When the move started
            NUClear::clock::time_point start_time{};
        };
        /// @brief The latest target for each servo, indexed by ServoID, sent to the robot in CUSTOM mode
        struct ServoTargets {
            std::array<std::optional<ServoMove>, utility::input::ServoID::NUMBER_OF_SERVOS> targets{};
            /// @brief The position last sent for each servo, indexed by ServoID
            std::array<std::optional<float>, utility::input::ServoID::NUMBER_OF_SERVOS> sent_positions{};
        };
        /// @brief Working copy of the servo targets, only touched by reactions synced on ServoTargets
        ServoTargets servo_targets{};
        /// @brief Handle for the reaction that sends the servo targets, enabled only in CUSTOM mode
        ReactionHandle send_servo_targets_handle{};

        /// @brief The last commanded walk velocity, used to avoid requesting the same velocity
        Eigen::Vector3d last_walk_velocity = Eigen::Vector3d::Zero();
        /// @brief The last commanded head rotation, used to avoid requesting the same rotation
        Eigen::Vector2d last_head_rot = Eigen::Vector2d::Zero();

        /// @brief Channels for sending messages to the Booster SDK
        booster::robot::ChannelPtr<booster_interface::msg::LowCmd> low_cmd_channel{};
        booster::robot::ChannelPtr<brain::msg::Kick> kick_channel{};

        /// @brief Set once the frames of the first rt/odom message have been logged
        std::atomic<bool> ros_odometry_frames_logged{false};

        /// @brief The Booster SDK client used to send commands to the robot
        booster::robot::b1::B1LocoClient booster_client{};

        /// @brief Subscribe to the Booster SDK topics, converting their messages into NUClear messages
        void subscribe();

        /// @brief Convert the SDK's low-level state into RawSensors and emit it
        /// @param msg The low-level state message
        /// @param battery The latest battery state, or nullptr if none has been received
        /// @param buttons The latest button state, or nullptr if no button has been pressed
        void low_state_handler(const booster_interface::msg::LowState& msg,
                               const std::shared_ptr<const booster_interface::msg::BatteryState>& battery,
                               const std::shared_ptr<const Buttons>& buttons);

        /// @brief Update the button state from a button event and emit it
        /// @param msg The button event message
        void button_event_handler(const booster_interface::msg::ButtonEventMsg& msg);

        /// @brief Convert the SDK's fall down state into a BoosterFallDownState and emit it
        /// @param msg The fall down state message
        void fall_down_handler(const booster_interface::msg::FallDownState& msg);

        /// @brief Convert the SDK's odometer pose into a BoosterOdometry and emit it
        /// @param msg The odometer message
        void odometer_handler(const booster_interface::msg::Odometer& msg);

        /// @brief Convert the controller's ROS odometry into a BoosterOdometryTwist and emit it
        /// @param msg The ROS odometry message
        void ros_odometry_handler(const nav_msgs::msg::Odometry& msg);

        /// @brief Query the robot's current motion mode from the SDK and emit it as a K1Mode
        void publish_current_mode();

        /// @brief Assemble the latest servo targets into a LowCmd and write it to rt/joint_ctrl
        void send_servo_targets();

        /// @brief Change the robot's motion mode and publish the resulting mode.
        /// @param robot_mode The new robot mode
        void change_mode(booster::robot::RobotMode robot_mode);

        /// @brief Convert a Booster SDK result code into a human-readable string
        /// @param res_code The result code to convert
        /// @return A human-readable string describing the result code
        static std::string res_code_to_string(int32_t res_code) {
            std::string out = "";
            switch (res_code) {
                case 0: out = "Success"; break;
                case 100: out = "Request timed out"; break;
                case 400: out = "Bad request"; break;
                case 409: out = "Request conflict"; break;
                case 500: out = "Internal server error"; break;
                case 501: out = "Request rejected"; break;
                default: out = "UNKNOWN"; break;
            }
            return out + " (" + std::to_string(res_code) + ")";
        }

        /// @brief Fill a RawSensors::Servo from a booster_interface::msg::MotorState
        /// @param servo The native raw Servo state information
        /// @param motor The Booster SDK motor state information
        void fill_servo(message::platform::RawSensors::Servo& servo, const booster_interface::msg::MotorState& motor);

    public:
        explicit HardwareIO(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::platform::Booster

#endif  // MODULE_PLATFORM_BOOSTER_HARDWAREIO_HPP
