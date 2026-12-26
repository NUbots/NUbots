/*
 * MIT License
 *
 * Copyright (c) 2019 NUbots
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
#ifndef MODULE_INPUT_NUSIMCAMERA_HPP
#define MODULE_INPUT_NUSIMCAMERA_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <cstdint>
#include <memory>
#include <nuclear>
#include <string>
#include <thread>
#include <vector>

#include "utility/input/PoseHistory.hpp"

namespace module::input {

    class NUSimCamera : public NUClear::Reactor {
    private:
        /// @brief Settings used by a camera thread.
        /// Each thread keeps its own copy, so a reload can't change them while the thread is reading.
        struct ReaderConfig {
            /// @brief How long to wait before reopening a segment that is missing or has the wrong layout
            NUClear::clock::duration reconnect_delay{};
            /// @brief How long a segment may go without a new frame before the reader reconnects
            NUClear::clock::duration stall_timeout{};
            /// @brief How often to check the seqlock for a new frame
            NUClear::clock::duration poll_interval{};
            /// @brief Largest image, in bytes, that the reader will copy out of a segment
            std::size_t max_image_bytes = 0;
            /// @brief How far a capture timestamp may be from our clock before the receive time is used instead
            NUClear::clock::duration max_clock_skew{};
        };

        /// @brief State for one camera and the thread that reads its shared-memory segment
        struct CameraContext {
            /// @brief Name of the shared-memory segment that NUSim writes this camera's images to
            std::string segment_name;
            /// @brief Name of the camera, set on each emitted image
            std::string camera_name;
            /// @brief Camera ID, set on each emitted image
            uint32_t id = 0;
            /// @brief Settings this camera's thread uses
            ReaderConfig cfg;
            /// @brief Set to false to tell the thread to stop. The thread checks it each time round its loop.
            std::atomic<bool> running{true};
            /// @brief Thread that reads the segment.
            /// A std::jthread waits for its thread to finish when it is destroyed, so destroying this context
            /// stops here until the thread has returned. Members are destroyed in reverse order, so declaring
            /// this last means the thread has finished before the members it reads are destroyed.
            std::jthread thread;
        };

        /// @brief Header at the start of a NUSim camera segment, followed by the pixels.
        /// Keep the v2 header and pixel offset identical to NUSim's SharedImageWriter.
        /// New writers append the capture time after the pixels under the same seqlock.
        struct SharedImageHeader {
            /// @brief Value of magic in a NUSim image segment, "NBIM"
            static constexpr uint32_t MAGIC = 0x4E42494D;
            /// @brief Layout version this reader understands
            static constexpr uint32_t VERSION = 2;
            /// @brief Identifies the segment as a NUSim image segment
            uint32_t magic = MAGIC;
            /// @brief Layout version of the segment
            uint32_t version = VERSION;
            /// @brief Odd while the writer is updating the frame, even once the frame is complete
            std::atomic<uint64_t> seqlock{0};
            /// @brief Number of pixel bytes after the header
            uint32_t data_size = 0;
            /// @brief Image width in pixels
            uint32_t width = 0;
            /// @brief Image height in pixels
            uint32_t height = 0;
            /// @brief ROS image encoding, null-terminated unless it fills the array
            char encoding[32]{};  // NOLINT(*-avoid-c-arrays): mirrors NUSim's writer struct byte for byte
            /// @brief Focal length in pixels divided by image width
            float focal_length = 0.0f;
            /// @brief Angular diameter the lens covers, in radians
            float fov = 0.0f;
            /// @brief Horizontal pixels from image centre to optical axis, divided by image width
            float centre_x = 0.0f;
            /// @brief Vertical pixels from image centre to optical axis, divided by image width
            float centre_y = 0.0f;
            /// @brief First radial distortion coefficient
            float k1 = 0.0f;
            /// @brief Second radial distortion coefficient
            float k2 = 0.0f;
        };

        /// @brief Cameras whose threads are running. Only touched by reactions in the Sync<NUSimCamera> group.
        std::vector<std::unique_ptr<CameraContext>> cameras;
        /// @brief Recent world to camera transforms, matched against each image's capture time
        utility::input::PoseHistory pose_history;

        /// @brief Reads a camera's segment until ctx.running is cleared, reopening it whenever read_segment returns
        /// or the segment can't be opened.
        /// @param ctx The camera to read, owned by cameras for the life of the thread
        void camera_thread(CameraContext& ctx);

        /// @brief Maps a camera's segment and emits its frames until it needs reopening or ctx.running is cleared.
        /// Returns when the segment has the wrong layout, is truncated or stops producing frames.
        /// @param ctx The camera to read
        /// @throws boost::interprocess::interprocess_exception if the segment can't be opened or mapped
        void read_segment(CameraContext& ctx);

        /// @brief Stops every camera thread and waits for them to finish.
        /// Must be called from a reaction in the Sync<NUSimCamera> group.
        void stop_cameras();

    public:
        /// @brief Called by the powerplant to build and setup the NUSimCamera reactor.
        explicit NUSimCamera(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::input

#endif  // MODULE_INPUT_NUSIMCAMERA_HPP
