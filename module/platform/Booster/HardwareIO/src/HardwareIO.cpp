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
#include <limits>

#include "HeadTargets.hpp"

#include "extension/Configuration.hpp"

#include "utility/platform/Booster/channel_factory.hpp"

namespace module::platform::Booster {

    using booster::robot::ChannelFactory;
    using booster::robot::RobotMode;
    using booster::robot::b1::GetModeResponse;
    using booster::robot::b1::JointIndexK1;
    using extension::Configuration;
    using extension::behaviour::RunReason;
    using message::actuation::Head;
    using message::booster::BoosterFallDownState;
    using message::booster::BoosterGetUp;
    using message::booster::BoosterKick;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::BoosterModeState;
    using message::booster::BoosterOdometry;
    using message::booster::BoosterOdometryTwist;
    using message::booster::BoosterVisualKick;
    using message::booster::BoosterWalk;
    using message::booster::FallDownStateType;
    using message::booster::K1Mode;
    using message::booster::VisualKickVer;
    using message::localisation::ResetFieldLocalisation;
    using message::platform::RawSensors;

    /// Internal event used to switch into prep mode once the gait has had time to stop.
    struct EnterPrep {};

    static void fill_servo(RawSensors::Servo& servo, const booster_interface::msg::MotorState& motor) {
        servo.present_position = motor.q();
        servo.present_velocity = motor.dq();
        servo.present_current  = motor.tau_est();
        servo.temperature      = static_cast<float>(motor.temperature());
        servo.torque_enabled   = (motor.mode() != 0);
    }

    HardwareIO::HardwareIO(std::unique_ptr<NUClear::Environment> environment)
        : NUClear::Reactor(std::move(environment)) {

        on<Configuration>("HardwareIO.yaml").then([this](const Configuration& config) {
            this->log_level      = config["log_level"].as<NUClear::LogLevel>();
            cfg.prep_settle_time = std::chrono::duration_cast<NUClear::clock::duration>(
                std::chrono::duration<double>(config["prep_settle_time"].as<double>()));
        });

        on<Startup>().then([this]() {
            log<INFO>("Starting Booster HardwareIO");
            utility::platform::Booster::ensure_channel_factory();

            booster_client.Init();
            booster_client.ChangeMode(RobotMode::kPrepare);
            // Publish the initial mode so other modules can query it before the first poll
            publish_current_mode();

            if (int32_t res = booster_client.ResetOdometry(); res != 0) {
                log<ERROR>("Failed to reset odometry on startup: " + res_code_to_string(res));
            }

            low_state_channel = ChannelFactory::Instance()->CreateRecvChannel<booster_interface::msg::LowState>(
                "rt/low_state",
                [this](const void* msg) { low_state_handler(msg); });

            battery_channel = ChannelFactory::Instance()->CreateRecvChannel<booster_interface::msg::BatteryState>(
                "rt/battery_state",
                [this](const void* msg) { battery_handler(msg); });

            fall_down_channel = ChannelFactory::Instance()->CreateRecvChannel<booster_interface::msg::FallDownState>(
                "rt/fall_down",
                [this](const void* msg) { fall_down_handler(msg); });

            button_event_channel =
                ChannelFactory::Instance()->CreateRecvChannel<booster_interface::msg::ButtonEventMsg>(
                    "rt/button_event",
                    [this](const void* msg) { button_event_handler(msg); });

            odometer_channel = ChannelFactory::Instance()->CreateRecvChannel<booster_interface::msg::Odometer>(
                "rt/odometer_state",
                [this](const void* msg) { odometer_handler(msg); });

            // The controller's full ROS odometry; rt/odometer_state above has only its planar pose
            ros_odometry_channel = ChannelFactory::Instance()->CreateRecvChannel<nav_msgs::msg::Odometry>(
                booster::robot::b1::kTopicRosOdometer,
                [this](const void* msg) { ros_odometry_handler(msg); });

            low_cmd_channel =
                ChannelFactory::Instance()->CreateSendChannel<booster_interface::msg::LowCmd>("rt/joint_ctrl");

            kick_channel = ChannelFactory::Instance()->CreateSendChannel<brain::msg::Kick>(
                booster::robot::b1::kTopicKickReference);
        });

        on<Shutdown>().then([this]() {
            booster_client.ChangeMode(RobotMode::kPrepare);

            log<INFO>("Closing HardwareIO channels");
            if (low_state_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader("rt/low_state");
            }
            if (battery_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader("rt/battery_state");
            }
            if (fall_down_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader("rt/fall_down");
            }
            if (button_event_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader("rt/button_event");
            }
            if (odometer_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader("rt/odometer_state");
            }
            if (ros_odometry_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader(booster::robot::b1::kTopicRosOdometer);
            }
        });

        on<Trigger<BoosterWalk>>().then([this](const BoosterWalk& move) {
            // The robot must not move in prep mode, so drop walk commands while in (or entering) prep.
            if (current_mode == RobotMode::kPrepare || prep_pending) {
                return;
            }
            if (move.velocity.isApprox(last_walk_velocity)) {
                return;
            }
            last_walk_velocity = move.velocity;
            log<DEBUG>("Sending move command with velocity: " + std::to_string(move.velocity.x()) + " "
                       + std::to_string(move.velocity.y()) + " " + std::to_string(move.velocity.z()));
            int32_t res = booster_client.Move(move.velocity.x(), move.velocity.y(), move.velocity.z());
            if (res != 0) {
                log<ERROR>("Failed to move: " + res_code_to_string(res));
            }
        });

        on<Trigger<Head>, Optional<With<RawSensors>>, Single>().then(
            [this](const Head& head, const std::shared_ptr<const RawSensors>& raw) {
                const auto mode = current_mode.load();
                if (prep_pending || (mode != RobotMode::kWalking && mode != RobotMode::kSoccer)
                    || head.servos.empty()) {
                    last_head_rot.reset();
                    return;
                }

                // RotateHead requires both angles. Hold the measured position on an unspecified axis.
                const double unknown = std::numeric_limits<double>::quiet_NaN();
                Eigen::Vector2d rot(raw ? raw->servo.head_pan.present_position : unknown,
                                    raw ? raw->servo.head_tilt.present_position : unknown);
                if (!apply_head_target(head, rot, FIRMWARE_PITCH_MAX) || !rot.allFinite()) {
                    return;
                }
                rot.x() = std::clamp(rot.x(), -0.785, 0.785);
                rot.y() = std::clamp(rot.y(), -0.3, FIRMWARE_PITCH_MAX);
                if (last_head_rot && rot.isApprox(*last_head_rot)) {
                    return;
                }
                const int32_t res = booster_client.RotateHead(rot.y(), rot.x());
                if (res == 0) {
                    last_head_rot = rot;
                }
                else {
                    log<ERROR>("Failed to rotate head: " + res_code_to_string(res));
                }
            });

        on<Trigger<BoosterVisualKick>>().then([this](const BoosterVisualKick& kick) {
            booster::robot::b1::VisualKickVersion version;
            if (kick.version == VisualKickVer::V1) {
                version = booster::robot::b1::VisualKickVersion::kV1;
            }
            else if (kick.version == VisualKickVer::V2) {
                version = booster::robot::b1::VisualKickVersion::kV2;
            }
            else {
                version = booster::robot::b1::VisualKickVersion::kV1;
            }
            log<DEBUG>("Sending visual kick command: start=" + std::to_string(kick.start)
                       + ", version=" + std::to_string(int(version)));
            int32_t res = booster_client.VisualKick(kick.start, version);
            if (res != 0) {
                log<ERROR>("Failed to visual kick: " + res_code_to_string(res));
            }
        });

        // Low-level joint commands (policy inference output). Only honoured by the robot in
        // CUSTOM mode. Walk can delegate its two head positions to the current Head task.
        on<Trigger<BoosterLowCmd>, Optional<With<Head>>>().then([this](const BoosterLowCmd& cmd,
                                                                       const std::shared_ptr<const Head>& head) {
            booster_interface::msg::LowCmd low;
            low.cmd_type(cmd.cmd_type == BoosterLowCmd::CmdType::PARALLEL ? booster_interface::msg::PARALLEL
                                                                          : booster_interface::msg::SERIAL);
            std::vector<booster_interface::msg::MotorCmd> motors;
            motors.reserve(cmd.motor_cmd.size());
            for (const auto& mc : cmd.motor_cmd) {
                booster_interface::msg::MotorCmd motor;
                motor.mode(mc.mode);
                motor.q(mc.q);
                motor.dq(mc.dq);
                motor.tau(mc.tau);
                motor.kp(mc.kp);
                motor.kd(mc.kd);
                motor.weight(mc.weight);
                motors.push_back(motor);
            }
            if (head && current_mode == RobotMode::kCustom && !prep_pending) {
                apply_serial_head_target(cmd, *head, motors);
            }
            low.motor_cmd(std::move(motors));
            if (low_cmd_channel == nullptr || !low_cmd_channel->Write(&low)) {
                log<WARN>("Failed to write LowCmd to rt/joint_ctrl");
            }
        });

        on<Trigger<BoosterKick>>().then([this](const BoosterKick& kick) {
            brain::msg::Kick msg;
            msg.x(kick.x);
            msg.y(kick.y);
            msg.dir(kick.dir);
            msg.goal_x(kick.goal_x);
            msg.goal_y(kick.goal_y);
            msg.robot_theta_to_field(kick.robot_theta_to_field);
            msg.power(kick.power);
            log<DEBUG>("Sending kick reference: x=" + std::to_string(kick.x) + ", y=" + std::to_string(kick.y)
                       + ", dir=" + std::to_string(kick.dir) + ", power=" + std::to_string(kick.power));
            if (kick_channel == nullptr || !kick_channel->Write(&msg)) {
                log<ERROR>("Failed to publish kick reference");
            }
        });

        on<Trigger<BoosterGetUp>>().then([this]() {
            int32_t res = booster_client.GetUpWithMode(RobotMode::kSoccer);
            if (res != 0) {
                log<ERROR>("Failed to get up: " + res_code_to_string(res));
            }
        });

        on<Trigger<ResetFieldLocalisation>>().then([this] {
            int32_t res = booster_client.ResetOdometry();
            if (res != 0) {
                log<ERROR>("Failed to reset odometry: " + res_code_to_string(res));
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
            GetModeResponse current_mode{};
            if (booster_client.GetMode(current_mode) == 0 && current_mode.mode_ == robot_mode) {
                log<DEBUG>("Booster is already in the requested mode, ignoring request");
                prep_pending = false;
                return;
            }

            // Switching into prep mid-stride makes the robot fall, so first command the gait to stop
            // and only switch to prep once it has had time to come to a complete stop.
            if (robot_mode == RobotMode::kPrepare) {
                log<DEBUG>("Stopping the gait before switching to prep mode");
                if (int32_t res = booster_client.Move(0.0, 0.0, 0.0); res != 0) {
                    log<ERROR>("Failed to stop before prep: " + res_code_to_string(res));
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

        // Periodically poll the robot for its actual motion mode so the published BoosterModeState
        // stays correct even if the mode changes outside of a BoosterMode command (or a change is
        // still in progress).
        on<Every<2, Per<std::chrono::seconds>>>().then([this] { publish_current_mode(); });
    }

    void HardwareIO::change_mode(RobotMode robot_mode) {
        int32_t res = booster_client.ChangeMode(robot_mode);
        if (res != 0) {
            log<ERROR>("Failed to change mode: " + res_code_to_string(res));
            return;
        }
        // Publish the mode the robot is now in so other modules can query the current mode
        publish_current_mode();
    }

    void HardwareIO::publish_current_mode() {
        GetModeResponse mode_response{};
        int32_t res = booster_client.GetMode(mode_response);
        if (res != 0) {
            log<WARN>("Failed to get current mode: " + res_code_to_string(res));
            return;
        }

        // Any mode transition invalidates the odometry track, so zero the odometry whenever the mode
        // changes, regardless of which mode it changed to. Skip the first observation (kUnknown) as
        // startup already resets odometry explicitly.
        if (current_mode != mode_response.mode_ && current_mode != RobotMode::kUnknown) {
            if (int32_t reset_res = booster_client.ResetOdometry(); reset_res != 0) {
                log<ERROR>("Failed to reset odometry on mode change: " + res_code_to_string(reset_res));
            }
        }

        // Cache the mode so movement/look commands can be gated without a per-command SDK round-trip
        current_mode = mode_response.mode_;

        auto state = std::make_unique<BoosterModeState>();
        switch (mode_response.mode_) {
            case RobotMode::kDamping: state->mode = K1Mode::DAMP; break;
            case RobotMode::kPrepare: state->mode = K1Mode::PREP; break;
            case RobotMode::kWalking: state->mode = K1Mode::WALK; break;
            case RobotMode::kCustom: state->mode = K1Mode::CUSTOM; break;
            case RobotMode::kSoccer: state->mode = K1Mode::SOCCER; break;
            default: log<WARN>("Booster reported an unknown motion mode"); return;
        }
        emit(std::move(state));
    }

    void HardwareIO::low_state_handler(const void* msg) {
        const auto* low_msg = static_cast<const booster_interface::msg::LowState*>(msg);

        auto sensors       = std::make_unique<RawSensors>();
        sensors->timestamp = NUClear::clock::now();

        // IMU
        const auto& imu            = low_msg->imu_state();
        sensors->accelerometer.x() = imu.acc()[0];
        sensors->accelerometer.y() = imu.acc()[1];
        sensors->accelerometer.z() = imu.acc()[2];
        sensors->gyroscope.x()     = imu.gyro()[0];
        sensors->gyroscope.y()     = imu.gyro()[1];
        sensors->gyroscope.z()     = imu.gyro()[2];
        sensors->imu_rpy.x()       = imu.rpy()[0];
        sensors->imu_rpy.y()       = imu.rpy()[1];
        sensors->imu_rpy.z()       = imu.rpy()[2];

        // Read joint-space feedback from the serial chain (the SDK converts the parallel ankle
        // mechanism for us). Indices match the JointIndex enum directly; the ankles occupy the
        // slots the enum labels kCrank{Up,Down}{Left,Right}.
        const auto& serial = low_msg->motor_state_serial();

        auto fill_serial = [&](RawSensors::Servo& servo, JointIndexK1 idx) {
            auto i = static_cast<size_t>(idx);
            if (i < serial.size()) {
                fill_servo(servo, serial[i]);
            }
        };

        fill_serial(sensors->servo.head_pan, JointIndexK1::kHeadYaw);
        fill_serial(sensors->servo.head_tilt, JointIndexK1::kHeadPitch);
        fill_serial(sensors->servo.l_shoulder_pitch, JointIndexK1::kLeftShoulderPitch);
        fill_serial(sensors->servo.l_shoulder_roll, JointIndexK1::kLeftShoulderRoll);
        fill_serial(sensors->servo.l_elbow, JointIndexK1::kLeftElbowPitch);
        fill_serial(sensors->servo.l_elbow_yaw, JointIndexK1::kLeftElbowYaw);
        fill_serial(sensors->servo.r_shoulder_pitch, JointIndexK1::kRightShoulderPitch);
        fill_serial(sensors->servo.r_shoulder_roll, JointIndexK1::kRightShoulderRoll);
        fill_serial(sensors->servo.r_elbow, JointIndexK1::kRightElbowPitch);
        fill_serial(sensors->servo.r_elbow_yaw, JointIndexK1::kRightElbowYaw);

        fill_serial(sensors->servo.l_hip_pitch, JointIndexK1::kLeftHipPitch);
        fill_serial(sensors->servo.l_hip_roll, JointIndexK1::kLeftHipRoll);
        fill_serial(sensors->servo.l_hip_yaw, JointIndexK1::kLeftHipYaw);
        fill_serial(sensors->servo.l_knee, JointIndexK1::kLeftKneePitch);
        fill_serial(sensors->servo.l_ankle_pitch, JointIndexK1::kCrankUpLeft);   // L ankle pitch
        fill_serial(sensors->servo.l_ankle_roll, JointIndexK1::kCrankDownLeft);  // L ankle roll
        fill_serial(sensors->servo.r_hip_pitch, JointIndexK1::kRightHipPitch);
        fill_serial(sensors->servo.r_hip_roll, JointIndexK1::kRightHipRoll);
        fill_serial(sensors->servo.r_hip_yaw, JointIndexK1::kRightHipYaw);
        fill_serial(sensors->servo.r_knee, JointIndexK1::kRightKneePitch);
        fill_serial(sensors->servo.r_ankle_pitch, JointIndexK1::kCrankUpRight);   // R ankle pitch
        fill_serial(sensors->servo.r_ankle_roll, JointIndexK1::kCrankDownRight);  // R ankle roll

        // Battery SOC (updated by battery_handler)
        {
            std::lock_guard<std::mutex> lock(battery_mutex);
            sensors->battery = battery_soc;
        }

        // Buttons (updated by button_event_handler)
        {
            std::lock_guard<std::mutex> lock(buttons_mutex);
            sensors->buttons.left   = buttons.left;
            sensors->buttons.middle = buttons.middle;
            sensors->buttons.right  = buttons.right;
        }

        emit(std::move(sensors));
    }

    void HardwareIO::odometer_handler(const void* msg) {
        const auto* odo_msg = static_cast<const booster_interface::msg::Odometer*>(msg);
        auto out            = std::make_unique<BoosterOdometry>();
        out->x              = odo_msg->x();
        out->y              = odo_msg->y();
        out->theta          = odo_msg->theta();
        log<DEBUG>("Received odometry: x=" + std::to_string(out->x) + ", y=" + std::to_string(out->y)
                   + ", theta=" + std::to_string(out->theta));
        emit(out);
    }

    void HardwareIO::ros_odometry_handler(const void* msg) {
        const auto* odom  = static_cast<const nav_msgs::msg::Odometry*>(msg);
        const auto& twist = odom->twist().twist();

        // Which frames the controller publishes in is not documented, so leave a record of them
        if (!ros_odometry_frames_logged.exchange(true)) {
            log<INFO>("Receiving " + booster::robot::b1::kTopicRosOdometer + " odometry: pose in frame '"
                      + odom->header().frame_id() + "', twist in frame '" + odom->child_frame_id() + "'");
        }

        auto out            = std::make_unique<BoosterOdometryTwist>();
        out->timestamp      = NUClear::clock::now();
        out->linear         = Eigen::Vector3d(twist.linear().x(), twist.linear().y(), twist.linear().z());
        out->angular        = Eigen::Vector3d(twist.angular().x(), twist.angular().y(), twist.angular().z());
        out->frame_id       = odom->header().frame_id();
        out->child_frame_id = odom->child_frame_id();
        emit(out);
    }

    void HardwareIO::battery_handler(const void* msg) {
        const auto* bat_msg = static_cast<const booster_interface::msg::BatteryState*>(msg);
        std::lock_guard<std::mutex> lock(battery_mutex);
        battery_soc = bat_msg->soc();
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

    void HardwareIO::button_event_handler(const void* msg) {
        const auto* btn_msg = static_cast<const booster_interface::msg::ButtonEventMsg*>(msg);
        const bool pressed  = (btn_msg->event() == booster_interface::msg::PRESS_DOWN
                              || btn_msg->event() == booster_interface::msg::LONG_PRESS_START
                              || btn_msg->event() == booster_interface::msg::LONG_PRESS_HOLD);

        std::lock_guard<std::mutex> lock(buttons_mutex);
        switch (btn_msg->button()) {
            case 0: buttons.left = pressed; break;
            case 1: buttons.middle = pressed; break;
            case 2: buttons.right = pressed; break;
            default: break;
        }
    }

}  // namespace module::platform::Booster
