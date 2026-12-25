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
#include <mutex>
#include <nuclear>
#include <string>
#include <thread>
#include <vector>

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
        };
        struct CameraContext {
            std::string segment_name;
            std::string camera_name;
            uint32_t id = 0;
            std::atomic<bool> running{true};
            std::thread thread;
        };


        std::mutex cameras_mutex;
        std::mutex sensors_mutex;
        std::vector<std::unique_ptr<CameraContext>> cameras;
        std::vector<std::pair<NUClear::clock::time_point, Eigen::Isometry3d>> Hcws;

        void camera_thread(CameraContext& ctx);
        void stop_cameras();

    public:
        /// @brief Called by the powerplant to build and setup the NUSimCamera reactor.
        explicit NUSimCamera(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::input

#endif  // MODULE_INPUT_NUSIMCAMERA_HPP
