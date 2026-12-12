/*
 * MIT License
 *
 * Copyright (c) 2017 NUbots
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
#include "Camera.hpp"

#include <algorithm>
#include <booster/common/dds/dds_entity.hpp>
#include <chrono>
#include <cmath>
#include <fmt/format.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "extension/BoosterTopic.hpp"
#include "extension/Configuration.hpp"

#include "message/input/Sensors.hpp"

#include "utility/nusight/NUhelpers.hpp"
#include "utility/support/yaml_expression.hpp"
#include "utility/vision/fourcc.hpp"

namespace module::input {

    using extension::BoosterTopic;
    using extension::Configuration;
    using message::input::Image;
    using message::input::Sensors;
    using utility::nusight::graph;
    using utility::support::Expression;
    using utility::vision::fourcc;
    using utility::vision::ros_encoding_to_fourcc;

    using booster::common::DdsExecutorDispatchMode;
    using booster::common::DdsExecutorOverflowPolicy;
    using booster::common::DdsReaderExecutorOptions;

    Eigen::Isometry3d Camera::nearest_Hcw(const NUClear::clock::time_point& timestamp) {
        std::lock_guard<std::mutex> lock(sensors_mutex);

        if (Hcws.empty()) {
            log<WARN>("No Sensors data available to compute Hcw.");
            return Eigen::Isometry3d::Identity();
        }

        // Find the first sample that is not less than the requested timestamp
        auto it = std::lower_bound(Hcws.begin(), Hcws.end(), timestamp, [](const auto& a, const auto& t) {
            return a.first < t;
        });
        // If the requested timestamp is after the last sample, return the last sample
        if (it == Hcws.end()) {
            return std::prev(it)->second;
        }
        // If the requested timestamp is before the first sample, return the first sample
        if (it == Hcws.begin()) {
            return it->second;
        }
        // Pick whichever of the two straddling samples is closer in time
        return std::abs((it->first - timestamp).count()) < std::abs((std::prev(it)->first - timestamp).count())
                   ? it->second
                   : std::prev(it)->second;
    }

    bool Camera::camera_info_handler(CameraContext& ctx, const sensor_msgs::msg::CameraInfo& info) {
        // A message may still arrive after the subscription is unbound, and the lens must not change once set
        if (ctx.have_camera_info.load(std::memory_order_acquire)) {
            return true;
        }

        const auto& k = info.k();
        if (k.size() < 6 || k[0] == 0.0) {
            log<WARN>(fmt::format("Ignoring CameraInfo on '{}' with an unusable intrinsic matrix", ctx.info_topic));
            return false;
        }

        const float fx = static_cast<float>(k[0]);
        const float cx = static_cast<float>(k[2]);
        const float cy = static_cast<float>(k[5]);
        const float w  = static_cast<float>(info.width());
        const float h  = static_cast<float>(info.height());

        if (w == 0.0f || h == 0.0f) {
            log<WARN>(fmt::format("Ignoring CameraInfo on '{}' with zero dimensions", ctx.info_topic));
            return false;
        }

        // message::input::Image::Lens stores focal_length and centre normalised by image width
        Image::Lens lens{};
        lens.projection   = Image::Lens::Projection::RECTILINEAR;
        lens.focal_length = fx / w;
        lens.fov          = 2.0f * std::atan(w / (2.0f * fx));
        lens.centre       = Eigen::Vector2f((cx - w / 2.0f) / w, (cy - h / 2.0f) / w);
        lens.k            = Eigen::Vector2f(info.d().size() > 0 ? static_cast<float>(info.d()[0]) : 0.0f,
                                 info.d().size() > 1 ? static_cast<float>(info.d()[1]) : 0.0f);

        // Publish the lens to the image reaction, which only reads it once this flag is set
        ctx.lens = lens;
        ctx.have_camera_info.store(true, std::memory_order_release);

        log<INFO>(
            fmt::format("Got CameraInfo for '{}': focal_length {:.4f}, fov {:.3f} rad, centre ({:.4f},"
                        " {:.4f})",
                        ctx.camera_name,
                        lens.focal_length,
                        lens.fov,
                        lens.centre.x(),
                        lens.centre.y()));
        return true;
    }

    NUClear::clock::time_point Camera::capture_time(CameraContext& ctx, const sensor_msgs::msg::Image& image) {
        // Prefer the capture timestamp from the camera over our receive time, so the image is
        // matched against the kinematics from when it was actually taken
        const auto& stamp  = image.header().stamp();
        const auto now     = NUClear::clock::now();
        const auto stamped = NUClear::clock::time_point(std::chrono::duration_cast<NUClear::clock::duration>(
            std::chrono::seconds(stamp.sec()) + std::chrono::nanoseconds(stamp.nanosec())));

        const auto skew = std::chrono::abs(stamped - now);
        if (stamp.sec() == 0 || skew > max_clock_skew.load()) {
            if (!ctx.warned_about_timestamp.exchange(true)) {
                log<WARN>(
                    fmt::format("Capture timestamps on '{}' are {} s from our clock, using receive time"
                                " instead. Check that BoosterOS and NUbots share a clock.",
                                ctx.image_topic,
                                std::chrono::duration_cast<std::chrono::duration<double>>(skew).count()));
            }
            return now;
        }
        return stamped;
    }

    void Camera::image_handler(CameraContext& ctx, const sensor_msgs::msg::Image& image) {
        const uint32_t width  = image.width();
        const uint32_t height = image.height();
        const auto& bytes     = image.data();

        if (width == 0 || height == 0 || bytes.empty()) {
            log<WARN>(fmt::format("Dropping empty frame from '{}'", ctx.camera_name));
            return;
        }

        uint32_t format = ros_encoding_to_fourcc(image.encoding());
        if (format == 0) {
            log<WARN>(fmt::format("Unknown encoding '{}' on '{}'", image.encoding(), ctx.image_topic));
            return;
        }

        auto out = std::make_unique<Image>();

        // Convert NV12 to RGB3
        if (format == fourcc("NV12")) {
            const std::size_t expected = std::size_t(width) * height * 3 / 2;
            if (bytes.size() < expected) {
                log<WARN>(fmt::format("Dropping truncated NV12 frame from '{}': {} bytes, expected {}",
                                      ctx.camera_name,
                                      bytes.size(),
                                      expected));
                return;
            }
            // Size the destination first and point a Mat at it, so cvtColor writes the converted
            // pixels straight into the message
            out->data.resize(std::size_t(width) * height * 3);
            const cv::Mat nv12(int(height * 3 / 2), int(width), CV_8UC1, const_cast<uint8_t*>(bytes.data()));
            cv::Mat rgb(int(height), int(width), CV_8UC3, out->data.data());
            cv::cvtColor(nv12, rgb, cv::COLOR_YUV2RGB_NV12);
            format = fourcc("RGB3");
        }
        else {
            out->data.assign(bytes.begin(), bytes.end());
        }

        const auto timestamp = capture_time(ctx, image);

        out->format         = format;
        out->dimensions.x() = width;
        out->dimensions.y() = height;
        out->id             = ctx.id;
        out->name           = ctx.camera_name;
        out->timestamp      = timestamp;
        // Until CameraInfo arrives the image goes out with an unknown lens
        if (ctx.have_camera_info.load(std::memory_order_acquire)) {
            out->lens = ctx.lens;
        }
        out->Hcw = nearest_Hcw(timestamp);

        emit(graph("Camera Pose", out->Hcw.translation().x(), out->Hcw.translation().y(), out->Hcw.translation().z()));
        emit(out);
    }

    Camera::Camera(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {

        on<Configuration>("Camera.yaml").then([this](const Configuration& cfg) {
            this->log_level = cfg["log_level"].as<NUClear::LogLevel>();

            hcw_buffer_duration = std::chrono::milliseconds(cfg["hcw_buffer_duration"].as<int>());
            max_clock_skew      = std::chrono::milliseconds(cfg["max_clock_skew"].as<int>());

            // The cameras are only subscribed to on the first load
            if (!cameras.empty()) {
                log<WARN>("Camera topics changed but readers already exist, restart to apply");
                return;
            }

            // Only keep the newest image waiting in the SDK, so we never fall behind the cameras
            DdsReaderExecutorOptions image_options;
            image_options.queue_capacity  = 1;
            image_options.overflow_policy = DdsExecutorOverflowPolicy::kLatestOnly;
            image_options.dispatch_mode   = DdsExecutorDispatchMode::kDedicated;

            for (const auto& entry : cfg["cameras"]) {
                auto ctx         = std::make_shared<CameraContext>();
                ctx->image_topic = entry["topic"].as<std::string>();
                ctx->info_topic  = ctx->image_topic + "/camera_info";
                ctx->camera_name = entry["name"].as<std::string>();
                ctx->id          = entry["id"].as<uint32_t>();

                log<INFO>(fmt::format("Subscribing to '{}' for camera '{}'", ctx->image_topic, ctx->camera_name));

                // Use Single to only process the latest image each time, to avoid falling behind
                on<BoosterTopic<sensor_msgs::msg::Image>, Single>(ctx->image_topic, false, image_options)
                    .then(fmt::format("Image from {}", ctx->camera_name),
                          [this, ctx](const sensor_msgs::msg::Image& image) { image_handler(*ctx, image); });

                // The intrinsics don't change while running, so stop listening once we have a usable CameraInfo.
                // Single keeps two messages from setting the lens at the same time.
                on<BoosterTopic<sensor_msgs::msg::CameraInfo>, Single>(ctx->info_topic, true)
                    .then(fmt::format("Camera info from {}", ctx->camera_name),
                          [this, ctx](const sensor_msgs::msg::CameraInfo& info) {
                              if (camera_info_handler(*ctx, info)) {
                                  // Unbinding also closes this reaction's DDS reader
                                  NUClear::threading::ReactionTask::get_current_task()->parent->unbind();
                              }
                          });

                cameras.push_back(std::move(ctx));
            }
        });

        on<Trigger<Sensors>>().then("Buffer Hcw", [this](const Sensors& sensors) {
            std::lock_guard<std::mutex> lock(sensors_mutex);
            const auto cutoff = NUClear::clock::now() - hcw_buffer_duration.load();
            while (!Hcws.empty() && Hcws.front().first < cutoff) {
                Hcws.pop_front();
            }
            Hcws.emplace_back(sensors.timestamp, Eigen::Isometry3d(sensors.Hcw));
        });
    }

}  // namespace module::input
