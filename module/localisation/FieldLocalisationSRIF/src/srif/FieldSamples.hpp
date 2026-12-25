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

#ifndef MODULE_LOCALISATION_SRIF_FIELDSAMPLES_HPP
#define MODULE_LOCALISATION_SRIF_FIELDSAMPLES_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <vector>


namespace module::localisation::srif {

    /**
     * @brief A single message.input.Sensors sample (IMU + torso pose estimate at capture time)
     */
    struct SensorsSample {
        /// @brief capture time [s since the first Sensors message]
        double t = 0.0;
        /// @brief world -> torso
        Eigen::Isometry3d Htw = Eigen::Isometry3d::Identity();
        /// @brief [m/s^2], torso frame
        Eigen::Vector3d accelerometer = Eigen::Vector3d::Zero();
        /// @brief [rad/s], torso frame
        Eigen::Vector3d gyroscope = Eigen::Vector3d::Zero();
        /// @brief Torso-fixed linear velocity [m/s], Sensors.vTw in the torso frame; non-finite when
        ///        unavailable
        Eigen::Vector3d vTt = Eigen::Vector3d::Zero();
    };

    /**
     * @brief A single detected bounding box within a message.vision.BoundingBoxes sample
     */
    struct Detection {
        /// @brief YOLO class name
        std::string name;
        /// @brief Detection confidence reported by YOLO, between 0 and 1
        double confidence = 0.0;
        /// @brief unit rays in camera frame {c}; columns TL, TR, BR, BL
        Eigen::Matrix<double, 3, 4> corners = Eigen::Matrix<double, 3, 4>::Zero();
    };

    /**
     * @brief A single message.vision.BoundingBoxes sample (camera pose + detections at capture time)
     */
    struct VisionSample {
        /// @brief image capture time [s since the first Sensors message]
        double t = 0.0;
        /// @brief world -> camera
        Eigen::Isometry3d Hcw = Eigen::Isometry3d::Identity();
        /// @brief Field detections in this image
        std::vector<Detection> detections;
    };
}  // namespace module::localisation::srif

#endif  // MODULE_LOCALISATION_SRIF_FIELDSAMPLES_HPP
