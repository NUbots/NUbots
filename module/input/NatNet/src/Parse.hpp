/*
 * MIT License
 *
 * Copyright (c) 2015 NUbots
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

#ifndef MODULES_INPUT_NATNET_PARSE_HPP
#define MODULES_INPUT_NATNET_PARSE_HPP

#include <nuclear>

#include "NatNet.hpp"

#include "message/input/MotionCapture.hpp"

namespace module::input {

    /// @brief Motion capture marker message
    using Marker        = message::input::MotionCapture::Marker;
    /// @brief Motion capture marker set message
    using MarkerSet     = message::input::MotionCapture::MarkerSet;
    /// @brief Motion capture rigid body message
    using RigidBody     = message::input::MotionCapture::RigidBody;
    /// @brief Motion capture skeleton message
    using Skeleton      = message::input::MotionCapture::Skeleton;
    /// @brief Motion capture labelled marker message
    using LabeledMarker = message::input::MotionCapture::LabeledMarker;
    /// @brief Motion capture force plate message
    using ForcePlate    = message::input::MotionCapture::ForcePlate;
    /// @brief Motion capture device message
    using Device        = message::input::MotionCapture::Device;

    /// @brief Reads plain old data such as integers and floats from a NatNet packet
    template <typename T>
    struct ReadData {
        /// @brief Reads the next value and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The value, referencing the packet
        static const std::enable_if_t<std::is_trivial_v<T>, T>& read(
            const char*& ptr,
            const uint32_t /*version*/) {

            const T& val = *reinterpret_cast<const T*>(ptr);
            ptr += sizeof(T);
            return val;
        }
    };

    /// @brief Reads null-terminated strings from a NatNet packet
    template <>
    struct ReadData<std::string> {
        /// @brief Reads the next string and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The string
        static std::string read(const char*& ptr, const uint32_t /*version*/) {

            std::string str(ptr);
            ptr += str.size() + 1;
            return str;
        }
    };

    /// @brief Reads a fixed-size Eigen matrix
    template <typename Scalar, int rows, int cols>
    struct ReadData<Eigen::Matrix<Scalar, rows, cols>> {
        /// @brief Reads the matrix and moves the pointer past it
        /// @param ptr Pointer to the data, advanced past what was read
        /// @return The matrix
        static Eigen::Matrix<Scalar, rows, cols> read(const char*& ptr, const uint32_t /*version*/) {

            const auto data =
                Eigen::Map<const Eigen::Matrix<Scalar, rows, cols>>(reinterpret_cast<const Scalar*>(ptr), rows, cols);
            ptr += sizeof(Scalar) * rows * cols;
            return data;
        }
    };

    /// @brief Reads a vector, stored as a 32-bit count followed by the elements
    template <typename T>
    struct ReadData<std::vector<T>> {
        /// @brief Reads the vector and moves the pointer past it
        /// @param ptr Pointer to the data, advanced past what was read
        /// @param version The NatNet version, passed on to each element
        /// @return The vector
        static std::vector<T> read(const char*& ptr, const uint32_t version) {

            // Make a vector of the correct length
            std::vector<T> data(ReadData<uint32_t>::read(ptr, version));

            // Read the data elements
            for (T& element : data) {
                element = ReadData<T>::read(ptr, version);
            }
            return data;
        }
    };

    /// @brief Reads markers, which are stored as parallel arrays of positions, IDs and sizes from a NatNet packet
    template <>
    struct ReadData<std::vector<Marker>> {
        /// @brief Reads the next markers and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The markers
        static std::vector<Marker> read(const char*& ptr, const uint32_t version) {

            // Create a vector of the correct length to hold the markers
            std::vector<Marker> markers(ReadData<uint32_t>::read(ptr, version));

            // Read all the positions
            for (auto& marker : markers) {
                marker.position = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);
            }

            // If we are version 2 or greater we have additional information
            if (version >= 0x02000000) {
                for (auto& marker : markers) {
                    marker.id = ReadData<uint32_t>::read(ptr, version);
                }
                for (auto& marker : markers) {
                    marker.size = ReadData<float>::read(ptr, version);
                }
            }
            else {
                for (auto& marker : markers) {
                    marker.id   = -1;
                    marker.size = -1;
                }
            }

            return markers;
        }
    };

    /// @brief Reads marker sets from a NatNet packet
    template <>
    struct ReadData<MarkerSet> {
        /// @brief Reads the next marker set and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The marker set
        static MarkerSet read(const char*& ptr, const uint32_t version) {

            MarkerSet set;

            set.name               = ReadData<std::string>::read(ptr, version);
            const auto markers_positions = ReadData<std::vector<Eigen::Matrix<float, 3, 1>>>::read(ptr, version);
            set.markers.reserve(markers_positions.size());

            // Build markers
            for (const auto& position : markers_positions) {
                Marker marker;
                marker.position = position;
                marker.id       = -1;
                marker.size     = -1;
                set.markers.push_back(marker);
            }

            return set;
        }
    };

    /// @brief Reads rigid bodies from a NatNet packet
    template <>
    struct ReadData<RigidBody> {
        /// @brief Reads the next rigid body and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The rigid body
        static RigidBody read(const char*& ptr, const uint32_t version) {

            RigidBody rigid_body;

            rigid_body.id       = ReadData<uint32_t>::read(ptr, version);
            rigid_body.position = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);
            rigid_body.rotation = ReadData<Eigen::Matrix<float, 4, 1>>::read(ptr, version);

            // Version specific information
            if (version < 0x03000000) {
                rigid_body.markers = ReadData<std::vector<Marker>>::read(ptr, version);
            }
            rigid_body.error = version >= 0x02000000 ? ReadData<float>::read(ptr, version) : -1;
            rigid_body.tracking_valid =
                version >= 0x02060000 ? (ReadData<uint16_t>::read(ptr, version) & 0x01U) == 0x01U : true;

            return rigid_body;
        }
    };

    /// @brief Reads skeletons from a NatNet packet
    template <>
    struct ReadData<Skeleton> {
        /// @brief Reads the next skeleton and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The skeleton
        static Skeleton read(const char*& ptr, const uint32_t version) {

            Skeleton skeleton;

            skeleton.id    = ReadData<uint32_t>::read(ptr, version);
            skeleton.bones = ReadData<std::vector<RigidBody>>::read(ptr, version);

            return skeleton;
        }
    };

    /// @brief Reads labelled markers from a NatNet packet
    template <>
    struct ReadData<LabeledMarker> {
        /// @brief Reads the next labelled marker and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The labelled marker
        static LabeledMarker read(const char*& ptr, const uint32_t version) {

            LabeledMarker marker;

            marker.marker.id       = ReadData<uint32_t>::read(ptr, version);
            marker.marker.position = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);
            marker.marker.size     = ReadData<float>::read(ptr, version);

            if (version >= 0x02060000) {
                const uint16_t params     = ReadData<uint16_t>::read(ptr, version);
                marker.occluded           = (params & 0x01U) == 0x01U;
                marker.point_cloud_solved = (params & 0x02U) == 0x02U;
                marker.model_solved       = (params & 0x04U) == 0x04U;
                if (version >= 0x03000000) {
                    marker.has_model     = (params & 0x08U) == 0x08U;
                    marker.unlabeled     = (params & 0x10U) == 0x10U;
                    marker.active_marker = (params & 0x20U) == 0x20U;
                    marker.err           = ReadData<uint32_t>::read(ptr, version);
                }
            }
            else {
                marker.occluded           = false;
                marker.point_cloud_solved = false;
                marker.model_solved       = false;
            }

            return marker;
        }
    };

    /// @brief Reads force plate frame data from a NatNet packet
    template <>
    struct ReadData<ForcePlate> {
        /// @brief Reads the next force plate and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The force plate
        static ForcePlate read(const char*& ptr, const uint32_t version) {

            ForcePlate force_plate;

            force_plate.id = ReadData<uint32_t>::read(ptr, version);
            auto channels  = ReadData<std::vector<std::vector<float>>>::read(ptr, version);
            // TODO(HardwareTeam): reserve does not change the size, so writing channels[channel] below is out of bounds
            // and the channel data is lost. This should be resize
            force_plate.channels.reserve(channels.size());
            for (uint channel = 0; channel < channels.size(); channel++) {
                force_plate.channels[channel].channel = std::move(channels[channel]);
            }

            return force_plate;
        }
    };

    /// @brief Reads device frame data from a NatNet packet
    template <>
    struct ReadData<Device> {
        /// @brief Reads the next device and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The device
        static Device read(const char*& ptr, const uint32_t version) {
            Device device;

            device.id     = ReadData<uint32_t>::read(ptr, version);
            auto channels = ReadData<std::vector<std::vector<float>>>::read(ptr, version);
            // TODO(HardwareTeam): same out of bounds write as the force plates above, this should be resize
            device.channels.reserve(channels.size());
            for (uint channel = 0; channel < channels.size(); channel++) {
                device.channels[channel].channel = std::move(channels[channel]);
            }

            return device;
        }
    };

    /// @brief Reads marker set models from a NatNet packet
    template <>
    struct ReadData<NatNet::MarkerSetModel> {
        /// @brief Reads the next marker set model and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The marker set model
        static NatNet::MarkerSetModel read(const char*& ptr, const uint32_t version) {

            NatNet::MarkerSetModel model;
            model.name         = ReadData<std::string>::read(ptr, version);
            model.marker_names = ReadData<std::vector<std::string>>::read(ptr, version);
            return model;
        }
    };

    /// @brief Reads rigid body models from a NatNet packet
    template <>
    struct ReadData<NatNet::RigidBodyModel> {
        /// @brief Reads the next rigid body model and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The rigid body model
        static NatNet::RigidBodyModel read(const char*& ptr, const uint32_t version) {

            NatNet::RigidBodyModel model;
            model.name      = version >= 0x02000000 ? ReadData<std::string>::read(ptr, version) : "";
            model.id        = ReadData<uint32_t>::read(ptr, version);
            model.parent_id = ReadData<uint32_t>::read(ptr, version);
            model.offset    = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);

            const uint32_t n_markers = ReadData<uint32_t>::read(ptr, version);
            const char* ptr2   = ptr + (static_cast<size_t>(n_markers) * 3 * sizeof(float));
            const char* ptr3   = ptr2 + (n_markers * (sizeof(int)));

            if (version >= 0x03000000) {

                std::vector<NatNet::RigidBodyMarker> data(n_markers);

                for (NatNet::RigidBodyMarker& marker : data) {
                    // Marker position
                    marker.position = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);
                    // Marker Required Active Labels
                    marker.active_label = ReadData<uint32_t>::read(ptr2, version);

                    if (version >= 0x04000000) {
                        // Marker Name
                        marker.marker_name = ReadData<std::string>::read(ptr3, version);
                    }
                    model.rigid_body_markers[marker.active_label] = marker;
                }
            }
            ptr = ptr3;
            return model;
        }
    };

    /// @brief Reads skeleton models from a NatNet packet
    template <>
    struct ReadData<NatNet::SkeletonModel> {
        /// @brief Reads the next skeleton model and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The skeleton model
        static NatNet::SkeletonModel read(const char*& ptr, const uint32_t version) {

            NatNet::SkeletonModel model;
            model.name = ReadData<std::string>::read(ptr, version);
            model.id   = ReadData<uint32_t>::read(ptr, version);

            // Convert our bone models into a map
            const auto bone_models = ReadData<std::vector<NatNet::RigidBodyModel>>::read(ptr, version);
            for (const auto& bone : bone_models) {
                model.bone_models[bone.id] = bone;
            }

            return model;
        }
    };

    /// @brief Reads force plate models from a NatNet packet
    template <>
    struct ReadData<NatNet::ForcePlateModel> {
        /// @brief Reads the next force plate model and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The force plate model
        static NatNet::ForcePlateModel read(const char*& ptr, const uint32_t version) {

            NatNet::ForcePlateModel model;
            if (version >= 0x03000000) {
                model.id                 = ReadData<uint32_t>::read(ptr, version);
                model.name               = ReadData<std::string>::read(ptr, version);
                model.width              = ReadData<uint32_t>::read(ptr, version);
                model.length             = ReadData<uint32_t>::read(ptr, version);
                model.origin             = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);
                model.calibration_matrix = ReadData<Eigen::Matrix<uint32_t, 12, 12>>::read(ptr, version);
                model.corners            = ReadData<Eigen::Matrix<uint32_t, 4, 3>>::read(ptr, version);
                model.plate_type         = ReadData<uint32_t>::read(ptr, version);
                model.channel_type       = ReadData<uint32_t>::read(ptr, version);
                model.channels           = ReadData<uint32_t>::read(ptr, version);
                // TODO(HardwareTeam): this skips one fewer channel name than there are channels, check whether it should
                // start from 0
                for (uint32_t channel = 1; channel < model.channels; channel++) {
                    ReadData<std::string>::read(ptr, version);
                }
            }

            return model;
        }
    };

    /// @brief Reads device models from a NatNet packet
    template <>
    struct ReadData<NatNet::DeviceModel> {
        /// @brief Reads the next device model and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The device model
        static NatNet::DeviceModel read(const char*& ptr, const uint32_t version) {

            NatNet::DeviceModel model;
            if (version >= 0x03000000) {
                model.id                = ReadData<uint32_t>::read(ptr, version);
                model.name              = ReadData<std::string>::read(ptr, version);
                model.serial_no         = ReadData<std::string>::read(ptr, version);
                model.device_type       = ReadData<uint32_t>::read(ptr, version);
                model.channel_data_type = ReadData<uint32_t>::read(ptr, version);
                model.channels          = ReadData<uint32_t>::read(ptr, version);
                // TODO(HardwareTeam): this skips one fewer channel name than there are channels, check whether it should
                // start from 0
                for (uint32_t channel = 1; channel < model.channels; channel++) {
                    ReadData<std::string>::read(ptr, version);
                }
            }

            return model;
        }
    };

    /// @brief Reads camera models from a NatNet packet
    template <>
    struct ReadData<NatNet::CameraModel> {
        /// @brief Reads the next camera model and moves ptr past it
        /// @param ptr Pointer into the packet, moved past the data that was read
        /// @param version NatNet version of the server, which decides the packet layout
        /// @return The camera model
        static NatNet::CameraModel read(const char*& ptr, const uint32_t version) {

            NatNet::CameraModel model;
            if (version >= 0x03000000) {
                model.name        = ReadData<std::string>::read(ptr, version);
                model.position    = ReadData<Eigen::Matrix<float, 3, 1>>::read(ptr, version);
                model.orientation = ReadData<Eigen::Matrix<float, 4, 1>>::read(ptr, version);
            }

            return model;
        }
    };
}  // namespace module::input

#endif  // MODULES_INPUT_NATNET_PARSE_HPP
