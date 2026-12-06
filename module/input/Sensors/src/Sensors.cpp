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
#include "Sensors.hpp"

#include <chrono>
#include <cmath>
#include <limits>

#include "extension/Configuration.hpp"

#include "message/booster/BoosterModeState.hpp"
#include "message/booster/BoosterOdometry.hpp"
#include "message/booster/BoosterOdometryTwist.hpp"
#include "message/input/Buttons.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Field.hpp"
#include "message/platform/RawSensors.hpp"

#include "utility/math/euler.hpp"
#include "utility/nusight/NUhelpers.hpp"
#include "utility/platform/Booster/channel_factory.hpp"
#include "utility/platform/RawSensors.hpp"
#include "utility/support/yaml_expression.hpp"


namespace module::input {

    using booster::robot::ChannelFactory;
    using extension::Configuration;
    using message::booster::BoosterModeState;
    using message::booster::BoosterOdometry;
    using message::booster::BoosterOdometryTwist;
    using message::input::ButtonLeftDown;
    using message::input::ButtonLeftUp;
    using message::input::ButtonMiddleDown;
    using message::input::ButtonMiddleUp;
    using message::localisation::ResetFieldLocalisation;
    using message::platform::RawSensors;
    using utility::nusight::graph;
    using utility::support::Expression;

    using utility::math::euler::mat_to_rpy_intrinsic;
    using utility::math::euler::rpy_intrinsic_to_mat;


    void Sensors::pose_handler(const void* msg) {
        const auto& pose = *static_cast<const geometry_msgs::msg::Pose*>(msg);
        const auto& p    = pose.position();
        const auto& q    = pose.orientation();

        log<DEBUG>("Head pose position xyz=", p.x(), p.y(), p.z(), "orientation xyzw=", q.x(), q.y(), q.z(), q.w());

        Eigen::Isometry3d H = Eigen::Isometry3d::Identity();
        H.translation() << p.x(), p.y(), p.z();
        H.linear() = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()).normalized().toRotationMatrix();

        std::lock_guard<std::mutex> lock(pose_mutex);
        Hrh       = H;
        have_pose = true;
    }

    Sensors::Sensors(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {

        on<Configuration>("Sensors.yaml").then([this](const Configuration& config) {
            // Use configuration here from file Sensors.yaml
            this->log_level = config["log_level"].as<NUClear::LogLevel>();

            // The DDS reader is created once at startup, so a reload cannot re-point it at a new
            // topic. Keep using the topic we subscribed to rather than silently ignoring the change.
            const auto pose_topic = config["head_pose"]["topic"].as<std::string>();
            if (channel_created && pose_topic != cfg.pose_topic) {
                log<WARN>("head_pose topic changed but the reader already exists, restart to apply");
            }
            else {
                cfg.pose_topic = pose_topic;
            }

            cfg.odometry_deadband      = config["odometry_deadband"].as<double>();
            cfg.odometry_twist_max_age = std::chrono::duration_cast<NUClear::clock::duration>(
                std::chrono::duration<double>(config["odometry_twist_max_age"].as<double>()));

            // Stability detection
            cfg.fallen_angle        = config["fallen_angle"].as<Expression>();
            cfg.gyro_mag.mean       = config["gyroscope_magnitude"]["mean"].as<Expression>();
            cfg.gyro_mag.unstable   = config["gyroscope_magnitude"]["unstable"].as<Expression>();
            cfg.gyro_mag.falling    = config["gyroscope_magnitude"]["falling"].as<Expression>();
            cfg.gyro_mag.smoothing  = config["gyroscope_magnitude"]["smoothing"].as<Expression>();
            cfg.acc_mag.unstable    = config["accelerometer_magnitude"]["unstable"].as<Expression>();
            cfg.acc_mag.falling     = config["accelerometer_magnitude"]["falling"].as<Expression>();
            cfg.acc_mag.smoothing   = config["accelerometer_magnitude"]["smoothing"].as<Expression>();
            cfg.acc_angle.mean      = config["accelerometer_angle"]["mean"].as<Expression>();
            cfg.acc_angle.unstable  = config["accelerometer_angle"]["unstable"].as<Expression>();
            cfg.acc_angle.falling   = config["accelerometer_angle"]["falling"].as<Expression>();
            cfg.acc_angle.smoothing = config["accelerometer_angle"]["smoothing"].as<Expression>();

            // Hpc: pitch frame to camera optical frame
            const auto& Hpc_config = config["Hpc"];
            cfg.Hpc                = Eigen::Isometry3d::Identity();
            const auto Hpc_trans   = Hpc_config["translation"];
            cfg.Hpc.translation() << Hpc_trans[0].as<double>(), Hpc_trans[1].as<double>(), Hpc_trans[2].as<double>();
            const auto Hpc_rpy = Hpc_config["rotation_rpy"];
            cfg.Hpc.linear()   = rpy_intrinsic_to_mat(
                Eigen::Vector3d(Hpc_rpy[0].as<double>(), Hpc_rpy[1].as<double>(), Hpc_rpy[2].as<double>()));

            // Hhp: head frame to pitch frame
            const auto& Hhp_config = config["Hhp"];
            cfg.Hhp                = Eigen::Isometry3d::Identity();
            const auto Hhp_trans   = Hhp_config["translation"];
            cfg.Hhp.translation() << Hhp_trans[0].as<double>(), Hhp_trans[1].as<double>(), Hhp_trans[2].as<double>();
            const auto Hhp_rpy = Hhp_config["rotation_rpy"];
            cfg.Hhp.linear()   = rpy_intrinsic_to_mat(
                Eigen::Vector3d(Hhp_rpy[0].as<double>(), Hhp_rpy[1].as<double>(), Hhp_rpy[2].as<double>()));

            std::lock_guard<std::mutex> odometry_lock(odometry_mutex);
            booster_odometry_has_offset = false;
            booster_odometry_offset     = {};
        });


        on<Startup>().then("Subscribe to head pose", [this] {
            utility::platform::Booster::ensure_channel_factory();

            log<INFO>("Subscribing to head pose on", cfg.pose_topic);

            pose_channel = ChannelFactory::Instance()->CreateRecvChannel<geometry_msgs::msg::Pose>(
                cfg.pose_topic,
                [this](const void* msg) { pose_handler(msg); },
                /* reliable = */ true);

            channel_created = true;
        });


        // When field localisation is reset, re-capture the BoosterOdometry zero offset so that odometry is
        // reported relative to the robot's new post-reset pose.
        on<Trigger<ResetFieldLocalisation>>().then([this] {
            std::lock_guard<std::mutex> odometry_lock(odometry_mutex);
            booster_odometry_has_offset = false;
            booster_odometry_offset     = {};
            log<INFO>("Sensors clearing BoosterOdometry offset after field localisation reset");
        });


        // Any motion mode change causes HardwareIO to reset the Booster odometry, so re-capture the
        // zero offset from the first sample after the change, regardless of which mode was entered.
        on<Trigger<BoosterModeState>>().then([this](const BoosterModeState& mode_state) {
            std::lock_guard<std::mutex> odometry_lock(odometry_mutex);
            const int mode = static_cast<int>(mode_state.mode);
            if (last_booster_mode != -1 && mode != last_booster_mode) {
                booster_odometry_has_offset = false;
                booster_odometry_offset     = {};
                log<INFO>("Sensors clearing BoosterOdometry offset after mode change");
            }
            last_booster_mode = mode;
        });


        on<Trigger<RawSensors>,
           With<BoosterOdometry>,
           Optional<With<BoosterOdometryTwist>>,
           Optional<With<Stability>>,
           Optional<With<WalkState>>>()
            .then([this](const RawSensors& raw_sensors,
                         const BoosterOdometry& odo,
                         const std::shared_ptr<const BoosterOdometryTwist>& twist,
                         const std::shared_ptr<const Stability>& stability,
                         const std::shared_ptr<const WalkState>& walk_state) {
                std::array<double, 3> normalized_odometry{};
                {
                    std::lock_guard<std::mutex> lock(odometry_mutex);
                    if (!booster_odometry_has_offset) {
                        booster_odometry_offset     = {odo.x, odo.y, odo.theta};
                        booster_odometry_has_offset = true;
                        log<INFO>("Sensors stored BoosterOdometry zero offset",
                                  booster_odometry_offset[0],
                                  booster_odometry_offset[1],
                                  booster_odometry_offset[2]);
                    }

                    normalized_odometry = {
                        odo.x - booster_odometry_offset[0],
                        odo.y - booster_odometry_offset[1],
                        odo.theta - booster_odometry_offset[2],
                    };
                }

                // Snap tiny residuals to zeroes
                for (double& v : normalized_odometry) {
                    if (std::abs(v) < cfg.odometry_deadband) {
                        v = 0.0;
                    }
                }

                log<DEBUG>("Received odometry: x=" + std::to_string(odo.x) + ", y=" + std::to_string(odo.y) + ", theta="
                           + std::to_string(odo.theta) + " normalised x=" + std::to_string(normalized_odometry[0])
                           + ", y=" + std::to_string(normalized_odometry[1])
                           + ", theta=" + std::to_string(normalized_odometry[2]));


                Eigen::Isometry3d Hwr = Eigen::Isometry3d::Identity();
                Hwr.translation() << normalized_odometry[0], normalized_odometry[1], 0.0;
                // Convert yaw to rotation matrix
                Eigen::Vector3d rpy(0.0, 0.0, normalized_odometry[2]);
                Hwr.linear() = rpy_intrinsic_to_mat(rpy);

                // Hrh: head frame in robot base frame, from the most recent head pose message.
                Eigen::Isometry3d Hrh_now;
                bool got_pose = false;
                {
                    std::lock_guard<std::mutex> lock(pose_mutex);
                    Hrh_now  = Hrh;
                    got_pose = have_pose;
                }
                if (!got_pose && !pose_warned.exchange(true)) {
                    log<WARN>("No head pose received on", cfg.pose_topic, "- using identity");
                }

                // Hrc: camera optical frame in robot base frame
                Eigen::Isometry3d Hrc = Hrh_now * cfg.Hhp * cfg.Hpc;

                Eigen::Isometry3d Hwc = Hwr * Hrc;
                log<DEBUG>("Computed head pose in world frame: position xyz=",
                           Hwc.translation().x(),
                           Hwc.translation().y(),
                           Hwc.translation().z(),
                           "orientation xyzw=",
                           Eigen::Quaterniond(Hwc.linear()).x(),
                           Eigen::Quaterniond(Hwc.linear()).y(),
                           Eigen::Quaterniond(Hwc.linear()).z(),
                           Eigen::Quaterniond(Hwc.linear()).w());


                // Populate and emit the Sensors message
                auto sensors       = std::make_unique<SensorsMsg>();
                sensors->timestamp = raw_sensors.timestamp;
                sensors->Hcw       = Hwc.inverse();
                sensors->Hrw       = Hwr.inverse();

                // Update raw sensor data including servo/joint information
                update_raw_sensors(sensors, raw_sensors);

                // Compute Htw using forward kinematics.
                // compute_Htp gives Htp: Head_2 pitch_link in Trunk (base) frame.
                // Full chain: camera_optical(c) → pitch_link(p) → Trunk(t)
                //   Htc = Htp * Hpc
                // Then: Htw = Htc * Hcw  (world → camera_optical → Trunk)
                {
                    const Eigen::Isometry3d Htp = compute_Htp(sensors);
                    const Eigen::Isometry3d Htc = Htp * cfg.Hpc;
                    sensors->Htw                = Htc * sensors->Hcw;
                }

                // vTw: the controller's odometry twist, which is in its body frame (child_frame_id, by ROS
                // convention), rotated into the world by the torso's orientation. NaN without a recent twist.
                sensors->vTw = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
                if (twist != nullptr && raw_sensors.timestamp - twist->timestamp <= cfg.odometry_twist_max_age) {
                    Eigen::Vector3d vtw =
                        Eigen::Isometry3d(sensors->Htw).inverse().linear() * Eigen::Vector3d(twist->linear);
                    sensors->vTw = vtw;

                    if (log_level <= DEBUG) {
                        // Emit to plotjuggler
                        emit(graph("Sensors: vTw", vtw));
                    }
                }
                else if (!twist_warned.exchange(true)) {
                    log<WARN>("No recent odometry twist from rt/odom - Sensors.vTw is not measured");
                }

                bool new_left_down   = raw_sensors.buttons.left;
                bool new_middle_down = raw_sensors.buttons.middle;

                if (left_down != new_left_down) {
                    left_down = new_left_down;
                    if (left_down) {
                        log<INFO>("Left Button Down");
                        emit<Scope::INLINE>(std::make_unique<ButtonLeftDown>());
                    }
                    else {
                        log<INFO>("Left Button Up");
                        emit<Scope::INLINE>(std::make_unique<ButtonLeftUp>());
                    }
                }

                if (middle_down != new_middle_down) {
                    middle_down = new_middle_down;
                    if (middle_down) {
                        log<INFO>("Middle Button Down");
                        emit<Scope::INLINE>(std::make_unique<ButtonMiddleDown>());
                    }
                    else {
                        log<INFO>("Middle Button Up");
                        emit<Scope::INLINE>(std::make_unique<ButtonMiddleUp>());
                    }
                }

                // Stability: fallen, falling, standing or dynamic
                update_stability(
                    sensors,
                    stability,
                    walk_state != nullptr ? walk_state->state : WalkState::State(WalkState::State::UNKNOWN));

                emit(sensors);
            });

        on<Shutdown>().then([this] {
            if (pose_channel != nullptr) {
                log<INFO>("Closing head pose channel");
                ChannelFactory::Instance()->CloseReader(cfg.pose_topic);
            }
        });
    }

    Sensors::~Sensors() = default;

}  // namespace module::input
