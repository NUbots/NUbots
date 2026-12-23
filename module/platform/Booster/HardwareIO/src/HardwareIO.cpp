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
#include <booster/robot/channel/channel_factory.hpp>
#include <booster/robot/common/robot_shared.hpp>
#include <fmt/format.h>
#include <vector>

#include "extension/Configuration.hpp"

#include "utility/math/comparison.hpp"
#include "utility/platform/Booster/channel_factory.hpp"

namespace module::platform::Booster {

    namespace b1_booster = ::booster::robot::b1;

    using booster::robot::ChannelFactory;
    using booster::robot::RobotMode;
    using booster_interface::msg::BatteryState;
    using booster_interface::msg::ButtonEventMsg;
    using booster_interface::msg::FallDownState;
    using booster_interface::msg::LowState;
    using booster_interface::msg::Odometer;
    using extension::BoosterTopic;
    using extension::Configuration;
    using message::actuation::ServoTarget;
    using message::booster::BoosterGetUp;
    using message::booster::BoosterHeadRot;
    using message::booster::BoosterKick;
    using message::booster::BoosterMode;
    using message::booster::BoosterVisualKick;
    using message::booster::BoosterWalk;
    using message::booster::K1Mode;
    using message::booster::VisualKickVer;
    using message::localisation::ResetFieldLocalisation;

    HardwareIO::HardwareIO(std::unique_ptr<NUClear::Environment> environment)
        : NUClear::Reactor(std::move(environment)) {

        on<Configuration>("HardwareIO.yaml").then([this](const Configuration& config) {
            this->log_level      = config["log_level"].as<NUClear::LogLevel>();
            cfg.prep_settle_time = std::chrono::duration_cast<NUClear::clock::duration>(
                std::chrono::duration<double>(config["prep_settle_time"].as<double>()));
            cfg.servo_limits.head_pitch = config["servo_limits"]["pitch"].as<std::vector<double>>();
            cfg.servo_limits.head_yaw   = config["servo_limits"]["yaw"].as<std::vector<double>>();
        });

        on<Startup>().then([this]() {
            log<INFO>("Starting Booster HardwareIO");
            utility::platform::Booster::ensure_channel_factory();

            booster_client.Init();
            booster_client.ChangeMode(RobotMode::kPrepare);
            // Publish the initial mode so other modules can query it before the first poll
            publish_current_mode();

            if (int32_t res = booster_client.ResetOdometry(); res != 0) {
                log<ERROR>("Failed to reset odometry on startup:", res_code_to_string(res));
            }

            // Subscribe after the odometry reset so we don't emit odometry from before it
            // Each reader is closed automatically when HardwareIO is destroyed
            on<BoosterTopic<LowState>, Optional<With<BatteryState>>, Optional<With<Buttons>>>("rt/low_state")
                .then("Low State",
                      [this](const LowState& msg,
                             const std::shared_ptr<const BatteryState>& battery,
                             const std::shared_ptr<const Buttons>& buttons) {
                          // Emits RawSensors
                          low_state_handler(msg, battery, buttons);
                      });

            // Re-emit the battery state so the low state reaction can read the latest one
            on<BoosterTopic<BatteryState>>("rt/battery_state").then("Battery State", [this](const BatteryState& msg) {
                emit(std::make_unique<BatteryState>(msg));
            });

            // Sync so button events are applied one at a time and in order
            on<BoosterTopic<ButtonEventMsg>, Sync<Buttons>>("rt/button_event")
                .then("Button Event", [this](const ButtonEventMsg& msg) { button_event_handler(msg); });

            on<BoosterTopic<FallDownState>>("rt/fall_down").then("Fall Down State", [this](const FallDownState& msg) {
                fall_down_handler(msg);
            });

            on<BoosterTopic<Odometer>>("rt/odometer_state").then("Odometer", [this](const Odometer& msg) {
                odometer_handler(msg);
            });

            // The controller's full ROS odometry; rt/odometer_state has only its planar pose
            on<BoosterTopic<nav_msgs::msg::Odometry>>(b1_booster::kTopicRosOdometer)
                .then("ROS Odometry", [this](const nav_msgs::msg::Odometry& msg) { ros_odometry_handler(msg); });

            low_cmd_channel =
                ChannelFactory::Instance()->CreateSendChannel<booster_interface::msg::LowCmd>("rt/joint_ctrl");

            kick_channel =
                ChannelFactory::Instance()->CreateSendChannel<brain::msg::Kick>(b1_booster::kTopicKickReference);
        });

        on<Shutdown>().then([this]() { booster_client.ChangeMode(RobotMode::kPrepare); });

        on<Trigger<BoosterWalk>>().then([this](const BoosterWalk& move) {
            // The robot must not move in prep mode, so drop walk commands while in (or entering) prep.
            if (current_mode == RobotMode::kPrepare || prep_pending) {
                return;
            }
            // Don't update if already in the requested velocity
            if (move.velocity.isApprox(last_walk_velocity)) {
                return;
            }
            last_walk_velocity = move.velocity;
            log<DEBUG>(fmt::format("Sending move command with velocity: {}, {}, {}",
                                   move.velocity.x(),
                                   move.velocity.y(),
                                   move.velocity.z()));
            int32_t res = booster_client.Move(move.velocity.x(), move.velocity.y(), move.velocity.z());
            if (res != 0) {
                log<ERROR>("Failed to move:", res_code_to_string(res));
            }
        });

        on<Trigger<BoosterHeadRot>>().then([this](const BoosterHeadRot& head) {
            // The robot must not move in prep mode, so drop head/look commands while in/entering prep
            if (current_mode == RobotMode::kPrepare || prep_pending) {
                return;
            }

            // Clamp to the Booster SDK RotateHead limits (radians):
            const Eigen::Vector2d rot(
                utility::math::clamp(cfg.servo_limits.head_yaw[0], head.rot.x(), cfg.servo_limits.head_yaw[1]),
                utility::math::clamp(cfg.servo_limits.head_pitch[0], head.rot.y(), cfg.servo_limits.head_pitch[1]));

            // Don't move if already in position
            if (rot.isApprox(last_head_rot)) {
                return;
            }
            last_head_rot = rot;

            // Send the command and check for errors
            log<DEBUG>(fmt::format("Sending head rotation command with yaw={}, pitch={}", rot.x(), rot.y()));
            const int32_t res = booster_client.RotateHead(rot.y(), rot.x());
            if (res != 0) {
                log<ERROR>("Failed to rotate head:", res_code_to_string(res));
            }
        });

        on<Trigger<BoosterVisualKick>>().then([this](const BoosterVisualKick& kick) {
            // Use V1 unless V2 is requested
            b1_booster::VisualKickVersion version = kick.version == VisualKickVer::V2
                                                        ? b1_booster::VisualKickVersion::kV2
                                                        : b1_booster::VisualKickVersion::kV1;
            log<DEBUG>("Sending visual kick command: start=", kick.start, ", version={}", int(version));
            const int32_t res = booster_client.VisualKick(kick.start, version);
            if (res != 0) {
                log<ERROR>("Failed to visual kick:", res_code_to_string(res));
            }
        });

        // Keep the latest target for each servo, to be sent to the robot as one LowCmd
        on<Trigger<ServoTarget>, Sync<ServoTargets>>().then("Servo Target", [this](const ServoTarget& target) {
            if (target.id >= utility::input::ServoID::NUMBER_OF_SERVOS) {
                log<WARN>("Ignoring a ServoTarget for unknown servo id", target.id);
                return;
            }
            // Move to the target from the position last sent, reaching it at the target's time. With no time in the
            // future, or nothing sent yet, go straight to the target.
            const auto now         = NUClear::clock::now();
            const auto& sent       = servo_targets.sent_positions[target.id];
            const bool interpolate = target.time > now && sent.has_value();
            servo_targets.targets[target.id] =
                ServoMove{target, interpolate ? *sent : target.position, interpolate ? now : target.time};
        });

        // Stream the latest servo targets. The robot holds the last command it received, and follows it at its own
        // control rate. Only enabled while in CUSTOM mode, the only mode in which the robot follows rt/joint_ctrl.
        send_servo_targets_handle = on<Every<300, Per<std::chrono::seconds>>, Single, Sync<ServoTargets>>()
                                        .then("Send Servo Targets", [this] { send_servo_targets(); })
                                        .disable();

        // Stream servo targets only in CUSTOM mode. Clear the targets outside of it so a new CUSTOM session does not
        // start from old targets.
        on<Trigger<K1Mode>, Sync<ServoTargets>>().then("Servo Targets Mode", [this](const K1Mode& mode) {
            if (mode == K1Mode::CUSTOM) {
                send_servo_targets_handle.enable();
                return;
            }
            send_servo_targets_handle.disable();
            servo_targets.targets.fill(std::nullopt);
            servo_targets.sent_positions.fill(std::nullopt);
        });

        on<Trigger<BoosterKick>>().then([this](const BoosterKick& kick) {
            brain::msg::Kick msg{};
            msg.x(kick.x);
            msg.y(kick.y);
            msg.dir(kick.dir);
            msg.goal_x(kick.goal_x);
            msg.goal_y(kick.goal_y);
            msg.robot_theta_to_field(kick.robot_theta_to_field);
            msg.power(kick.power);

            log<DEBUG>(fmt::format("Sending kick reference: x={}, y={}, dir={}, power={}",
                                   kick.x,
                                   kick.y,
                                   kick.dir,
                                   kick.power));
            if (kick_channel == nullptr || !kick_channel->Write(&msg)) {
                log<ERROR>("Failed to publish kick reference");
            }
        });

        on<Trigger<BoosterGetUp>>().then([this]() {
            if (const int32_t res = booster_client.GetUpWithMode(RobotMode::kSoccer); res != 0) {
                log<ERROR>("Failed to get up:", res_code_to_string(res));
            }
        });

        on<Trigger<ResetFieldLocalisation>>().then([this] {
            if (const int32_t res = booster_client.ResetOdometry(); res != 0) {
                log<ERROR>("Failed to reset odometry:", res_code_to_string(res));
            }
        });

        on<Trigger<BoosterMode>>().then([this](const BoosterMode& mode_msg) {
            RobotMode robot_mode;
            switch (static_cast<int>(mode_msg.mode)) {
                case K1Mode::DAMP: robot_mode = RobotMode::kDamping; break;
                case K1Mode::PREP: robot_mode = RobotMode::kPrepare; break;
                case K1Mode::WALK: robot_mode = RobotMode::kWalking; break;
                case K1Mode::CUSTOM: robot_mode = RobotMode::kCustom; break;
                case K1Mode::SOCCER: robot_mode = RobotMode::kSoccer; break;
                default: robot_mode = RobotMode::kSoccer; break;
            }

            // Skip if the robot is already in the requested mode (avoids re-commanding and the
            // unnecessary stop-then-prep sequence when we're already in prep).
            b1_booster::GetModeResponse current_mode{};
            if (booster_client.GetMode(current_mode) == 0 && current_mode.mode_ == robot_mode) {
                log<DEBUG>("Booster is already in the requested mode, ignoring request");
                prep_pending = false;
                return;
            }

            // Switching into prep mid-stride makes the robot fall, so first command the gait to stop
            // and only switch to prep once it has had time to come to a complete stop.
            if (robot_mode == RobotMode::kPrepare) {
                log<DEBUG>("Stopping the gait before switching to prep mode");
                if (const int32_t res = booster_client.Move(0.0, 0.0, 0.0); res != 0) {
                    log<ERROR>("Failed to stop before prep:", res_code_to_string(res));
                }
                last_walk_velocity = Eigen::Vector3d::Zero();
                prep_pending       = true;
                emit<Scope::DELAY>(std::make_unique<EnterPrep>(), cfg.prep_settle_time);
                return;
            }

            // Any other mode request cancels a pending prep switch
            prep_pending = false;
            change_mode(robot_mode);
        });

        on<Trigger<EnterPrep>>().then([this] {
            // The switch may have been cancelled by another mode request while the gait was stopping
            if (!prep_pending) {
                return;
            }
            prep_pending = false;
            change_mode(RobotMode::kPrepare);
        });

        // Periodically poll the robot for its actual motion mode so the emitted K1Mode
        // stays correct even if the mode changes outside of a BoosterMode command (or a change is
        // still in progress).
        on<Every<2, Per<std::chrono::seconds>>>().then([this] { publish_current_mode(); });
    }

}  // namespace module::platform::Booster
