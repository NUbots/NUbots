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
#include "NUSimCamera.hpp"

#include <atomic>
#include <boost/interprocess/mapped_region.hpp>
#include <boost/interprocess/shared_memory_object.hpp>
#include <chrono>
#include <cstring>
#include <fmt/format.h>
#include <optional>
#include <string>
#include <thread>

#include "CaptureTime.hpp"

#include "extension/Configuration.hpp"

#include "message/input/Image.hpp"
#include "message/input/Sensors.hpp"

#include "utility/nusight/NUhelpers.hpp"
#include "utility/support/time.hpp"
#include "utility/vision/fourcc.hpp"

namespace bip = boost::interprocess;


namespace module::input {

    using extension::Configuration;
    using message::input::Image;
    using message::input::Sensors;
    using utility::nusight::graph;
    using utility::support::from_seconds;
    using utility::support::to_seconds;
    using utility::vision::ros_encoding_to_fourcc;

    namespace {

        /// @brief Why a frame can't be read, and whether reopening the segment might fix it
        struct FrameProblem {
            /// @brief What is wrong, phrased to follow "Segment '<name>'"
            std::string description;
            /// @brief True if the segment should be reopened, false if only this frame should be skipped
            bool reconnect = false;
        };

        /// @brief Size limits a frame's data_size must fit within
        struct FrameLimits {
            /// @brief The bytes available after the header in the mapped segment
            std::size_t pixel_capacity = 0;
            /// @brief The largest image the reader will copy
            std::size_t max_image_bytes = 0;
        };

        /// @brief Checks a frame's header fields before its pixels are copied
        /// @param format The fourcc from the header's encoding, 0 if the encoding is unknown
        /// @param encoding The header's encoding string
        /// @param data_size The number of pixel bytes the header claims
        /// @param limits The size limits data_size must fit within
        /// @return The problem with the frame, or nothing if it can be read
        std::optional<FrameProblem> check_frame(const uint32_t format,
                                                const std::string& encoding,
                                                const uint32_t data_size,
                                                const FrameLimits& limits) {
            if (format == 0) {
                return FrameProblem{fmt::format("has unknown encoding '{}'", encoding)};
            }
            if (limits.pixel_capacity < data_size) {
                return FrameProblem{fmt::format("is too small for its data_size {}", data_size), true};
            }
            if (data_size > limits.max_image_bytes) {
                return FrameProblem{
                    fmt::format("data_size {} exceeds max_image_bytes {}", data_size, limits.max_image_bytes)};
            }
            return std::nullopt;
        }

    }  // namespace

    void NUSimCamera::stop_cameras() {
        if (!cameras.empty()) {
            log<INFO>("Stopping camera threads");
        }

        // Tell every camera thread to stop before waiting for any of them.
        // Each thread checks `running` in its loop and returns once it sees false. It notices within one
        // poll_interval, or one reconnect_delay if it is waiting to reopen its segment.
        // Clearing `cameras` destroys each CameraContext. Destroying a std::jthread waits for its thread to
        // return, so clear() only finishes once every thread has stopped.
        // Setting every flag first means the threads all stop at the same time, so shutdown waits about as
        // long as the slowest thread rather than the sum of all of them.
        for (auto& cam : cameras) {
            cam->running = false;
        }
        cameras.clear();
    }

    void NUSimCamera::camera_thread(CameraContext& ctx) {
        // Retry until the segment is available (NUSim may start after NUbots) and after any reconnect.
        log<INFO>(fmt::format("Starting thread for camera '{}'", ctx.camera_name));
        while (ctx.running) {
            try {
                read_segment(ctx);
            }
            catch (const bip::interprocess_exception& ex) {
                if (ctx.running) {
                    log<WARN>(fmt::format("NUSimCamera: segment '{}' unavailable: {} — retrying in {} s",
                                          ctx.segment_name,
                                          ex.what(),
                                          to_seconds(ctx.cfg.reconnect_delay)));
                    std::this_thread::sleep_for(ctx.cfg.reconnect_delay);
                }
            }
        }
    }

    void NUSimCamera::read_segment(CameraContext& ctx) {
        log<INFO>(fmt::format("Opening segment '{}' for camera '{}'", ctx.segment_name, ctx.camera_name));
        // Read-only: the seqlock reader never writes to the segment, only NUSim does.
        bip::shared_memory_object shm(bip::open_only, ctx.segment_name.c_str(), bip::read_only);
        bip::mapped_region region(shm, bip::read_only);

        if (region.get_size() < sizeof(SharedImageHeader)) {
            log<WARN>(fmt::format("Segment '{}' is smaller than its header — retrying in {} s",
                                  ctx.segment_name,
                                  to_seconds(ctx.cfg.reconnect_delay)));
            std::this_thread::sleep_for(ctx.cfg.reconnect_delay);
            return;
        }

        const auto* header               = reinterpret_cast<const SharedImageHeader*>(region.get_address());
        const auto* pixels               = reinterpret_cast<const uint8_t*>(header + 1);
        const std::size_t pixel_capacity = region.get_size() - sizeof(SharedImageHeader);

        log<INFO>(fmt::format("Mapped segment '{}' for camera '{}'", ctx.segment_name, ctx.camera_name));

        if (header->magic != SharedImageHeader::MAGIC || header->version != SharedImageHeader::VERSION) {
            log<WARN>(
                fmt::format("Segment '{}' layout mismatch (magic {:#x}, version {}) — expected version {}; "
                            "NUSimCamera only reads NUSim segments. Retrying in {} s.",
                            ctx.segment_name,
                            header->magic,
                            header->version,
                            SharedImageHeader::VERSION,
                            to_seconds(ctx.cfg.reconnect_delay)));
            std::this_thread::sleep_for(ctx.cfg.reconnect_delay);
            return;
        }

        uint64_t last_sequence = 0;
        auto last_frame_time   = std::chrono::steady_clock::now();

        // Lock-free seqlock read. Poll `seqlock` for a new even value (a complete frame), snapshot the
        // header and pixels without any lock, then re-check `seqlock` to reject a read torn by the writer.
        // Polling keeps shutdown and the stall watchdog responsive without a condition variable.
        while (ctx.running) {
            const uint64_t sequence = header->seqlock.load(std::memory_order_acquire);

            // Nothing new since the last frame. A long gap usually means NUSim restarted: it deletes the old
            // segment and creates a new one, so this mapping will never see another frame and must be reopened.
            if (sequence == last_sequence) {
                if (std::chrono::steady_clock::now() - last_frame_time > ctx.cfg.stall_timeout) {
                    log<WARN>(fmt::format("NUSimCamera: no new frame from '{}' for {} s — reconnecting",
                                          ctx.segment_name,
                                          to_seconds(ctx.cfg.stall_timeout)));
                    return;
                }
                std::this_thread::sleep_for(ctx.cfg.poll_interval);
                continue;
            }

            // Odd: the writer is part way through a frame
            if ((sequence & 1ULL) != 0) {
                std::this_thread::sleep_for(ctx.cfg.poll_interval);
                continue;
            }

            // True if the writer has started another frame since `sequence`, so anything read since is unreliable
            const auto torn = [&] {
                std::atomic_thread_fence(std::memory_order_acquire);
                return header->seqlock.load(std::memory_order_acquire) != sequence;
            };

            // Snapshot the header fields straight into the message; it is discarded if the read is torn.
            // A failed check below is only acted on if the read wasn't torn, since a torn header can hold anything.
            const uint32_t data_size = header->data_size;
            const std::string encoding(header->encoding, strnlen(header->encoding, sizeof(header->encoding)));

            auto msg               = std::make_unique<Image>();
            msg->format            = ros_encoding_to_fourcc(encoding);
            msg->dimensions.x()    = header->width;
            msg->dimensions.y()    = header->height;
            msg->id                = ctx.id;
            msg->name              = ctx.camera_name;
            msg->lens.projection   = Image::Lens::Projection::RECTILINEAR;
            msg->lens.focal_length = header->focal_length;
            msg->lens.fov          = header->fov;
            msg->lens.centre       = {header->centre_x, header->centre_y};
            msg->lens.k            = {header->k1, header->k2};

            if (const auto problem =
                    check_frame(msg->format,
                                encoding,
                                data_size,
                                {.pixel_capacity = pixel_capacity, .max_image_bytes = ctx.cfg.max_image_bytes})) {
                if (torn()) {
                    continue;
                }
                log<WARN>(fmt::format("Segment '{}' {}", ctx.segment_name, problem->description));
                if (problem->reconnect) {
                    return;
                }
                last_sequence = sequence;  // Skip this frame and wait for the next one
                continue;
            }

            // Copy the raw pixels, then verify the writer didn't overwrite the frame mid-copy. If it did,
            // drop this read and retry (don't emit a torn frame, don't advance last_sequence).
            msg->data.assign(pixels, pixels + data_size);
            msg->timestamp = nusim::capture_time({pixels + data_size, pixel_capacity - data_size},
                                                 NUClear::clock::now(),
                                                 ctx.cfg.max_clock_skew);
            if (torn()) {
                continue;
            }

            // Each published frame advances seqlock by 2 (odd then even).
            if (last_sequence != 0 && sequence != last_sequence + 2) {
                log<DEBUG>(fmt::format("Camera '{}' dropped {} frame(s)",
                                       ctx.camera_name,
                                       (sequence - last_sequence) / 2 - 1));
            }
            last_sequence   = sequence;
            last_frame_time = std::chrono::steady_clock::now();

            msg->Hcw = pose_history.nearest(msg->timestamp).value_or(Eigen::Isometry3d::Identity());
            emit(graph("Camera Pose",
                       msg->Hcw.translation().x(),
                       msg->Hcw.translation().y(),
                       msg->Hcw.translation().z()));
            emit(msg);
        }
    }

    NUSimCamera::NUSimCamera(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {

        // Configuration and Shutdown share a sync group so a reload or shutdown runs as one step,
        // and those two are the only reactions that touch cameras.
        on<Configuration, Sync<NUSimCamera>>("NUSimCamera.yaml").then([this](const Configuration& cfg) {
            // Stop any cameras from a previous configuration so a reload doesn't duplicate readers.
            stop_cameras();

            this->log_level = cfg["log_level"].as<NUClear::LogLevel>();

            pose_history.set_duration(from_seconds(cfg["hcw_history"].as<double>()));

            ReaderConfig reader_cfg;
            reader_cfg.reconnect_delay = from_seconds(cfg["reconnect_delay"].as<double>());
            reader_cfg.stall_timeout   = from_seconds(cfg["stall_timeout"].as<double>());
            reader_cfg.poll_interval   = from_seconds(cfg["poll_interval"].as<double>());
            reader_cfg.max_image_bytes = cfg["max_image_bytes"].as<std::size_t>();
            reader_cfg.max_clock_skew  = from_seconds(cfg["max_clock_skew"].as<double>());

            for (const auto& entry : cfg["cameras"]) {
                auto ctx          = std::make_unique<CameraContext>();
                ctx->segment_name = entry["segment"].as<std::string>();
                ctx->camera_name  = entry["name"].as<std::string>();
                ctx->id           = entry["id"].as<uint32_t>();
                ctx->cfg          = reader_cfg;
                ctx->thread       = std::jthread([this, raw = ctx.get()] { camera_thread(*raw); });
                cameras.push_back(std::move(ctx));
            }
        });

        on<Trigger<Sensors>>().then("Buffer Hcw", [this](const Sensors& sensors) {
            pose_history.add(sensors.timestamp, Eigen::Isometry3d(sensors.Hcw));
        });

        on<Shutdown, Sync<NUSimCamera>>().then([this] { stop_cameras(); });
    }

}  // namespace module::input
