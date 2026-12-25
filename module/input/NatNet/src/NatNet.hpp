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

#ifndef MODULES_INPUT_NATNET_HPP
#define MODULES_INPUT_NATNET_HPP

#include <Eigen/Core>
#include <chrono>
#include <nuclear>

namespace module::input {

    /// @brief Receives OptiTrack NatNet motion capture data from Motive and emits it as MotionCapture messages.
    /// Connects to the first server heard, pings it for its NatNet version, requests its model definitions, then
    /// parses each frame of data.
    class NatNet : public NUClear::Reactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            Config() = default;
            /// @brief Motive Multicast Address
            std::string multicast_address = "";
            /// @brief UDP Command port for communicating with motive
            uint16_t command_port = 0;
            /// @brief UDP Data port for communicating with motive
            uint16_t data_port = 0;
            /// @brief Allows motive packets to be dumped to file
            bool dump_packets = false;

            /// @brief Maximum number of delay samples to store
            size_t max_delay_samples = 0;
        } cfg;

        /// @brief Time point when the last frame was received
        std::chrono::steady_clock::time_point last_frame_receive_time = std::chrono::steady_clock::now();
        /// @brief Timestamp from the last NatNet frame
        double last_natnet_timestamp = 0.0;
        /// @brief Vector storing recent network delay samples
        std::vector<double> delay_samples;
        /// @brief Estimated offset between local and NatNet clock
        double estimated_clock_offset = 0.0;
        /// @brief Flag indicating if clock offset has been initialised
        bool clock_offset_initialised = false;

        /// @brief Estimate the network delay between the local and NatNet clock. The first frame sets the clock offset;
        /// later frames record their delay against it, log statistics, and low-pass filter the offset to follow drift
        /// @param receive_time the local time the frame was received
        /// @param natnet_timestamp the timestamp NatNet put in the frame, in seconds
        void estimate_network_delay(std::chrono::steady_clock::time_point receive_time, double natnet_timestamp);

    public:
        /// @brief The header of a NatNet packet, laid over the raw UDP payload. Only the first payload byte is
        /// declared as `data`; the rest follows it in memory, so `&data` starts a buffer `length` bytes long
        struct Packet {
            /// @brief NatNet message IDs
            enum class Type : uint16_t {
                PING                      = 0,
                PING_RESPONSE             = 1,
                REQUEST                   = 2,
                RESPONSE                  = 3,
                REQUEST_MODEL_DEFINITIONS = 4,
                MODEL_DEF                 = 5,
                REQUEST_FRAMEOFDATA       = 6,
                FRAME_OF_DATA             = 7,
                MESSAGE_STRING            = 8,
                UNRECOGNIZED_REQUEST      = 100,
            };

            Packet() = default;
            /// @brief The type of message this packet holds
            Type type{Type::PING};
            /// @brief Number of bytes of payload following the header
            uint16_t length = 0;
            /// @brief First byte of the payload; take its address to read the whole payload
            char data = 0;
        };

        /// @brief Definition of a named set of markers, used to name the markers in each frame's marker sets
        struct MarkerSetModel {
            MarkerSetModel() = default;
            /// @brief Name of the marker set
            std::string name;
            /// @brief Names of the markers in the set, in the order they appear in frame data
            std::vector<std::string> marker_names;
        };

        /// @brief Definition of one marker on a rigid body (NatNet 3.0 and later)
        struct RigidBodyMarker {
            /// @brief Position of the marker relative to the rigid body
            Eigen::Vector3f position = Eigen::Vector3f::Zero();
            /// @brief Active marker label, used as this marker's key in RigidBodyModel::rigid_body_markers
            uint32_t active_label = 0;
            /// @brief Name of the marker (NatNet 4.0 and later, otherwise empty)
            std::string marker_name;
        };

        /// @brief Definition of a rigid body, used to name and parent the rigid bodies in each frame
        struct RigidBodyModel {
            RigidBodyModel() = default;
            /// @brief Name of the rigid body (NatNet 2.0 and later, otherwise empty)
            std::string name;
            /// @brief ID of the rigid body, matching the IDs in frame data
            uint32_t id = 0;
            /// @brief ID of the parent rigid body, used for skeleton bones
            uint32_t parent_id = 0;
            /// @brief Position offset of the rigid body from its parent
            Eigen::Vector3f offset = Eigen::Vector3f::Zero();
            /// @brief Rotation of the rigid body. Not filled in by the parser, so always zero
            Eigen::Vector3f rotation = Eigen::Vector3f::Zero();
            /// @brief Markers on this rigid body, keyed by active label (NatNet 3.0 and later)
            std::map<uint32_t, RigidBodyMarker> rigid_body_markers;
        };

        /// @brief Definition of a skeleton, made of rigid body bones
        struct SkeletonModel {
            SkeletonModel() = default;
            /// @brief Name of the skeleton
            std::string name;
            /// @brief ID of the skeleton, matching the IDs in frame data
            uint32_t id = 0;
            /// @brief The skeleton's bones, keyed by rigid body ID
            std::map<uint32_t, RigidBodyModel> bone_models;
        };

        /// @brief Definition of a force plate (NatNet 3.0 and later)
        struct ForcePlateModel {
            ForcePlateModel() = default;
            /// @brief Name (serial number) of the force plate
            std::string name;
            /// @brief ID of the force plate, matching the IDs in frame data
            uint32_t id = 0;
            /// @brief Width of the force plate
            uint32_t width = 0;
            /// @brief Length of the force plate
            uint32_t length = 0;
            /// @brief Position of the force plate's origin
            Eigen::Vector3f origin = Eigen::Vector3f::Zero();
            /// @brief Calibration matrix of the force plate
            Eigen::Matrix<uint32_t, 12, 12> calibration_matrix = Eigen::Matrix<uint32_t, 12, 12>::Zero();
            /// @brief Positions of the force plate's four corners
            Eigen::Matrix<uint32_t, 4, 3> corners = Eigen::Matrix<uint32_t, 4, 3>::Zero();
            /// @brief Type of force plate
            uint32_t plate_type = 0;
            /// @brief Data type of the force plate's channels
            uint32_t channel_type = 0;
            /// @brief Number of data channels
            uint32_t channels = 0;
        };

        /// @brief Definition of a peripheral device, such as an analogue input (NatNet 3.0 and later)
        struct DeviceModel {
            DeviceModel() = default;
            /// @brief Name of the device
            std::string name;
            /// @brief ID of the device, matching the IDs in frame data
            uint32_t id = 0;
            /// @brief Serial number of the device
            std::string serial_no;
            /// @brief Type of device
            uint32_t device_type = 0;
            /// @brief Data type of the device's channels
            uint32_t channel_data_type = 0;
            /// @brief Number of data channels
            uint32_t channels = 0;
        };

        /// @brief Definition of a Motive camera (NatNet 3.0 and later)
        struct CameraModel {
            CameraModel() = default;
            /// @brief Name of the camera
            std::string name;
            /// @brief Position of the camera
            Eigen::Vector3f position = Eigen::Vector3f::Zero();
            /// @brief Orientation of the camera as a quaternion
            Eigen::Vector4f orientation = Eigen::Vector4f::Zero();
        };

        /// @brief Marker set definitions from the server, keyed by marker set name
        std::map<std::string, MarkerSetModel> marker_set_models;
        /// @brief Rigid body definitions from the server, keyed by rigid body ID
        std::map<uint32_t, RigidBodyModel> rigid_body_models;
        /// @brief Skeleton definitions from the server, keyed by skeleton ID
        std::map<uint32_t, SkeletonModel> skeleton_models;
        /// @brief Force plate definitions from the server, keyed by force plate ID
        std::map<uint32_t, ForcePlateModel> force_plate_models;
        /// @brief Device definitions from the server, keyed by device ID
        std::map<uint32_t, DeviceModel> device_models;
        /// @brief Camera definitions from the server, keyed by the order they were received. The key is not the
        /// camera's number in Motive
        std::map<uint32_t, CameraModel> camera_models;

        /// @brief IP address of the NatNet server we are connected to, empty until we hear from one
        std::string remote;
        /// @brief NatNet version of the server, one byte per version part (e.g. 0x02070000 is 2.7). Zero until
        /// the server replies to our ping
        uint32_t version = 0;

        /// @brief Handle for the UDP reaction that receives command replies
        ReactionHandle command_handle;
        /// @brief Handle for the UDP reaction that receives frame data broadcasts
        ReactionHandle data_handle;
        /// @brief File descriptor of the command socket, used to send commands to the server
        int command_fd = 0;

        /// @brief Parse a frame of data, name it from the stored models, and emit it as a MotionCapture message
        /// @param packet the FRAME_OF_DATA packet to parse
        void process_frame(const Packet& packet);

        /// @brief Send a command to the NatNet server, or log a warning if we have not found a server yet
        /// @param type the type of command to send
        /// @param data the command's payload, if any
        void send_command(Packet::Type type, std::vector<char> data = std::vector<char>());

        /// @brief Parse a model definitions packet and store each model it contains
        /// @param packet the MODEL_DEF packet to parse
        void process_model(const Packet& packet);

        /// @brief Handle the server's reply to our ping: store its NatNet version, then request its model definitions
        /// @param packet the PING_RESPONSE packet
        void process_ping(const Packet& packet);

        /// @brief Handle the server's reply to a request. Currently ignored
        /// @param packet the RESPONSE packet
        void process_response(const Packet& packet);

        /// @brief Handle a text message from the server. Currently ignored
        /// @param packet the MESSAGE_STRING packet
        static void process_string(const Packet& packet);

        /// @brief Send a raw packet from either socket to the handler for its type, dumping it to file if dump_packets
        /// @param input the raw UDP payload
        void process(const std::vector<uint8_t>& input);

        /// @brief Called by the powerplant to build and setup the NatNet reactor.
        explicit NatNet(std::unique_ptr<NUClear::Environment> environment);
    };
}  // namespace module::input

#endif  // MODULES_INPUT_NATNET_HPP
