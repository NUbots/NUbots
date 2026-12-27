#include "MCPServer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mcp/mcp.hpp>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <turbojpeg.h>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/Image.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Field.hpp"
#include "message/skill/Look.hpp"
#include "message/skill/Walk.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"

#include "utility/vision/Vision.hpp"
#include "utility/vision/fourcc.hpp"

namespace module::network {

    using extension::Configuration;
    using extension::behaviour::Task;
    using message::input::Image;
    using message::input::Sensors;
    using message::localisation::Field;
    using message::skill::Look;
    using message::skill::Walk;
    using message::strategy::WalkToFieldPosition;

    namespace {
        /// @brief Base64-encodes raw bytes for embedding in an MCP ImageContent block
        std::string base64_encode(const std::vector<uint8_t>& bytes) {
            static constexpr char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

            std::string out;
            out.reserve(((bytes.size() + 2) / 3) * 4);

            size_t i = 0;
            for (; i + 2 < bytes.size(); i += 3) {
                uint32_t chunk = (uint32_t(bytes[i]) << 16) | (uint32_t(bytes[i + 1]) << 8) | uint32_t(bytes[i + 2]);
                out.push_back(table[(chunk >> 18) & 0x3F]);
                out.push_back(table[(chunk >> 12) & 0x3F]);
                out.push_back(table[(chunk >> 6) & 0x3F]);
                out.push_back(table[chunk & 0x3F]);
            }

            const size_t remaining = bytes.size() - i;
            if (remaining == 1) {
                uint32_t chunk = uint32_t(bytes[i]) << 16;
                out.push_back(table[(chunk >> 18) & 0x3F]);
                out.push_back(table[(chunk >> 12) & 0x3F]);
                out.push_back('=');
                out.push_back('=');
            }
            else if (remaining == 2) {
                uint32_t chunk = (uint32_t(bytes[i]) << 16) | (uint32_t(bytes[i + 1]) << 8);
                out.push_back(table[(chunk >> 18) & 0x3F]);
                out.push_back(table[(chunk >> 12) & 0x3F]);
                out.push_back(table[(chunk >> 6) & 0x3F]);
                out.push_back('=');
            }

            return out;
        }

        /// @brief Demosaics/unpacks a raw camera Image into a contiguous RGB8 buffer readable as a normal photo
        std::vector<uint8_t> debayer_to_rgb8(const Image& image) {
            const uint32_t width  = image.dimensions.x();
            const uint32_t height = image.dimensions.y();

            std::vector<uint8_t> rgb(size_t(width) * height * 3);

            const uint32_t format = image.format;
            const bool four_channel =
                format == utility::vision::fourcc("RGBA") || format == utility::vision::fourcc("BGRA");
            const bool three_channel =
                format == utility::vision::fourcc("RGB8") || format == utility::vision::fourcc("RGB3")
                || format == utility::vision::fourcc("BGR8") || format == utility::vision::fourcc("BGR3");

            // utility::vision::getPixel returns black for most already-packed colour formats, so unpack them here
            if (four_channel || three_channel) {
                const size_t channels = four_channel ? 4 : 3;
                const bool bgr = format == utility::vision::fourcc("BGRA") || format == utility::vision::fourcc("BGR8")
                                 || format == utility::vision::fourcc("BGR3");
                if (image.data.size() < size_t(width) * height * channels) {
                    throw std::runtime_error("Camera image is smaller than its dimensions require");
                }
                for (size_t i = 0; i < size_t(width) * height; ++i) {
                    rgb[i * 3 + 0] = image.data[i * channels + (bgr ? 2 : 0)];
                    rgb[i * 3 + 1] = image.data[i * channels + 1];
                    rgb[i * 3 + 2] = image.data[i * channels + (bgr ? 0 : 2)];
                }
                return rgb;
            }

            // NV12: a full resolution Y plane, then a half resolution interleaved UV plane (BT.601 limited range).
            // Converted by hand as utility::vision::nv12_to_rgb would require this module to link OpenCV.
            if (format == utility::vision::fourcc("NV12")) {
                const size_t uv_start = size_t(width) * height;
                if (width % 2 != 0 || height % 2 != 0 || image.data.size() < uv_start * 3 / 2) {
                    throw std::runtime_error("NV12 camera image has invalid dimensions or is truncated");
                }
                const auto to_byte = [](const double v) { return uint8_t(std::clamp(v + 0.5, 0.0, 255.0)); };
                for (size_t y = 0; y < height; ++y) {
                    for (size_t x = 0; x < width; ++x) {
                        const size_t uv     = uv_start + (y / 2) * width + (x / 2) * 2;
                        const double luma   = 1.164 * (double(image.data[y * width + x]) - 16.0);
                        const double u      = double(image.data[uv]) - 128.0;
                        const double v      = double(image.data[uv + 1]) - 128.0;
                        const size_t origin = (y * width + x) * 3;
                        rgb[origin + 0]     = to_byte(luma + 1.596 * v);
                        rgb[origin + 1]     = to_byte(luma - 0.392 * u - 0.813 * v);
                        rgb[origin + 2]     = to_byte(luma + 2.017 * u);
                    }
                }
                return rgb;
            }

            for (uint32_t y = 0; y < height; ++y) {
                for (uint32_t x = 0; x < width; ++x) {
                    const utility::vision::Pixel p = utility::vision::getPixel(x,
                                                                               y,
                                                                               width,
                                                                               height,
                                                                               image.data,
                                                                               utility::vision::FOURCC(image.format));
                    const size_t origin            = (size_t(y) * width + x) * 3;
                    rgb[origin + 0]                = p.components.r;
                    rgb[origin + 1]                = p.components.g;
                    rgb[origin + 2]                = p.components.b;
                }
            }

            return rgb;
        }

        /// @brief JPEG-encodes an RGB8 buffer
        std::vector<uint8_t> encode_jpeg_rgb8(const std::vector<uint8_t>& rgb, uint32_t width, uint32_t height) {
            auto deleter = [](void* ptr) {
                if (ptr != nullptr) {
                    tjDestroy(ptr);
                }
            };
            std::unique_ptr<void, decltype(deleter)> compressor(tjInitCompress(), deleter);

            unsigned long jpeg_size = 0;  // NOLINT(google-runtime-int) matches libjpeg-turbo API
            uint8_t* compressed     = nullptr;

            tjCompress2(compressor.get(),
                        rgb.data(),
                        int(width),
                        0,
                        int(height),
                        TJPF_RGB,
                        &compressed,
                        &jpeg_size,
                        TJSAMP_444,
                        90,
                        TJFLAG_FASTDCT);

            std::vector<uint8_t> output(compressed, compressed + jpeg_size);
            tjFree(compressed);

            return output;
        }
    }  // namespace

    std::string run(const std::string& cmd) {
        std::array<char, 128> buffer;
        std::string result;

        // "r" = read the command's stdout. Note popen won't capture stderr
        // unless you redirect it, e.g. cmd + " 2>&1"
        // Wrapped in a lambda (rather than decltype(&pclose)) because glibc's pclose carries
        // a nonnull attribute that decltype drops, tripping -Wignored-attributes under -Werror.
        auto pipe_deleter = [](FILE* f) { pclose(f); };
        std::unique_ptr<FILE, decltype(pipe_deleter)> pipe(popen(cmd.c_str(), "r"), pipe_deleter);
        if (!pipe) {
            throw std::runtime_error("popen() failed");
        }

        while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
            result += buffer.data();
        }
        return result;
    }

    /// @brief Converts a desired real walk speed (m/s) into the speed to command, using a curve fitted to measurements
    /// of a real K1. It is an estimate, and was not fitted to the simulated walk.
    float find_accurate_walk_speed(float target_velocity) {
        const float output = (-0.9358f + std::sqrt(0.85869f + 1.2096f * target_velocity)) / 0.6048f;
        // The curve does not pass through the origin, so without this a stop command would creep backwards
        return std::max(output, 0.0f);
    }

    MCPServer::MCPServer(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {

        on<Configuration>("MCPServer.yaml").then([this](const Configuration& config) {
            this->log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.host                = config["host"].as<std::string>();
            cfg.port                = config["port"].as<int>();
            cfg.path                = config["path"].as<std::string>();
            cfg.allowed_origins     = config["allowed_origins"].as<std::vector<std::string>>();
            cfg.allow_ace           = config["allow_ace"].as<bool>();
            cfg.walk_start_speed    = config["walk_start_speed"].as<double>();
            cfg.walk_start_distance = config["walk_start_distance"].as<double>();
            cfg.walk_start_yaw      = config["walk_start_yaw"].as<double>();
            cfg.walk_start_timeout  = config["walk_start_timeout"].as<double>();
        });

        on<Startup>().then([this] {
            host = std::make_unique<mcp::HttpServerHost>(
                mcp::Implementation{
                    .name        = "nubots-mcp",
                    .title       = std::nullopt,
                    .version     = "1.0.0",
                    .description = std::nullopt,
                    .website_url = std::nullopt,
                    .icons       = std::nullopt,
                    .meta        = std::nullopt,
                },
                mcp::HttpServerHost::Options{
                    .host                  = cfg.host,
                    .port                  = cfg.port,
                    .path                  = cfg.path,
                    .allowed_origins       = cfg.allowed_origins,
                    .bearer_validator      = nullptr,
                    .resource_metadata     = std::nullopt,
                    .resource_metadata_url = "",
                    .on_session_closed     = nullptr,
                },
                [this](mcp::Server& server) { register_tools(server); });

            host->start();
            log<INFO>("MCP server listening on", cfg.host, "port", host->port(), "path", cfg.path);
        });

        on<Shutdown>().then([this] {
            if (host != nullptr) {
                host->stop();
                host.reset();
            }
        });

        on<Trigger<Image>>().then("Cache Latest Image", [this](const std::shared_ptr<const Image>& image) {
            std::lock_guard<std::mutex> lock(image_mutex);
            last_image = image;
        });

        on<Trigger<Sensors>>().then("Cache Latest Sensors", [this](const std::shared_ptr<const Sensors>& sensors) {
            std::lock_guard<std::mutex> lock(sensors_mutex);
            last_sensors = sensors;
        });

        on<Trigger<Sensors>>().then("Detect Walk Start", [this](const Sensors& sensors) {
            // Odometry says whether the robot has actually started moving, so the duration timer doesn't include
            // the gait's startup lean
            const Eigen::Isometry3d Hwt = Eigen::Isometry3d(sensors.Htw).inverse();
            uint64_t generation         = 0;
            double duration             = 0.0;
            double distance             = 0.0;
            double dyaw                 = 0.0;
            double elapsed              = 0.0;
            double speed                = 0.0;
            bool speed_measured         = false;
            {
                std::lock_guard<std::mutex> lock(walk_start_mutex);
                if (!pending_walk_start.active) {
                    return;
                }
                const Eigen::Isometry3d& Hwt0 = pending_walk_start.Hwt_start;
                distance                      = (Hwt.translation() - Hwt0.translation()).head<2>().norm();
                const Eigen::Vector3d x0      = Hwt0.rotation().col(0);
                const Eigen::Vector3d x1      = Hwt.rotation().col(0);
                dyaw = std::abs(std::atan2(x0.x() * x1.y() - x0.y() * x1.x(), x0.x() * x1.x() + x0.y() * x1.y()));
                // vTw is measured torso velocity from rt/odom (NaN when no recent twist), so prefer it for
                // linear motion and only fall back to displacement when it isn't available. It has no yaw rate,
                // so turning is always detected from the pose.
                const Eigen::Vector2d v_xy = sensors.vTw.head<2>();
                speed_measured             = v_xy.allFinite();
                speed                      = speed_measured ? v_xy.norm() : 0.0;
                const bool moving_linear =
                    speed_measured ? speed > cfg.walk_start_speed : distance >= cfg.walk_start_distance;
                if (!moving_linear && dyaw < cfg.walk_start_yaw) {
                    return;
                }
                pending_walk_start.active = false;
                generation                = pending_walk_start.generation;
                duration                  = pending_walk_start.duration;
                elapsed =
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - pending_walk_start.commanded_at)
                        .count();
            }
            log<DEBUG>(
                "Walk movement detected by odometry",
                elapsed,
                "s after walk command (moved",
                distance,
                "m, turned",
                dyaw,
                "rad, speed",
                speed_measured ? std::to_string(speed) + " m/s" : std::string("unmeasured (fell back to displacement)"),
                "). Starting duration timer of",
                duration,
                "seconds.");
            schedule_walk_stop(generation, duration);
        });

        on<Trigger<WalkStartTimeout>>().then("Walk Start Timeout", [this](const WalkStartTimeout& timeout) {
            uint64_t generation = 0;
            double duration     = 0.0;
            {
                std::lock_guard<std::mutex> lock(walk_start_mutex);
                if (!pending_walk_start.active || pending_walk_start.generation != timeout.generation) {
                    return;
                }
                pending_walk_start.active = false;
                generation                = pending_walk_start.generation;
                duration                  = pending_walk_start.duration;
            }
            log<WARN>("No movement detected by odometry before timeout, starting duration timer anyway.");
            schedule_walk_stop(generation, duration);
        });

        on<Trigger<Field>>().then("Cache Latest Field", [this](const std::shared_ptr<const Field>& field) {
            std::lock_guard<std::mutex> lock(field_mutex);
            last_field = field;
        });

        // WalkToFieldPosition and PlanWalkPath only recalculate when they are sent a task, so a target sent once would
        // leave the robot following its first velocity command forever. Keep resending it, as the purposes do.
        on<Every<10, Per<std::chrono::seconds>>, Single>().then("Walk To Field Target", [this] {
            std::shared_ptr<const Field> field;
            /* Mutex Scope */ {
                std::lock_guard<std::mutex> lock(field_mutex);
                field = last_field;
            }
            // Held while emitting so a cancelled target cannot be resent after its cancellation
            std::lock_guard<std::mutex> lock(field_target_mutex);
            if (!field_target.has_value()) {
                return;
            }
            if (field != nullptr && field->localised) {
                if (field_target->paused) {
                    log<INFO>("Localised again, resuming the walk to the field position");
                    field_target->paused = false;
                    emit<Task>(std::unique_ptr<Walk>(nullptr));
                }
                emit<Task>(std::make_unique<WalkToFieldPosition>(field_target->Hfd, field_target->stop_at_target), 3);
            }
            else if (!field_target->paused) {
                log<WARN>("Localisation is not confident, pausing the walk to the field position");
                field_target->paused = true;
                emit<Task>(std::unique_ptr<WalkToFieldPosition>(nullptr));
                emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 3);
            }
        });

        on<Trigger<StopWalk>>().then("Stop Walk After Duration", [this](const StopWalk& stop_walk) {
            // Only stop if no newer walk call has come in since this one was scheduled
            if (stop_walk.generation == walk_generation.load()) {
                emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 3);
            }
        });
    }

    void MCPServer::schedule_walk_stop(uint64_t generation, double duration) {
        emit<Scope::DELAY>(std::make_unique<StopWalk>(StopWalk{generation}),
                           std::chrono::milliseconds(int64_t(duration * 1000)));
    }

    uint64_t MCPServer::supersede_walk() {
        const uint64_t generation = ++walk_generation;
        std::lock_guard<std::mutex> lock(walk_start_mutex);
        pending_walk_start.active = false;
        return generation;
    }

    void MCPServer::register_tools(mcp::Server& server) {
        server.tool("get_status",  // this tool just returns "I am online".
                    nlohmann::json{
                        {"type", "object"},
                        {"properties", nlohmann::json::object()},
                    },
                    [this](const nlohmann::json&) -> mcp::CallToolResult {
                        log<DEBUG>("get_status called: I returned \"I am online.\"");
                        return {
                            .content = {mcp::TextContent{.text = "I am online.", .annotations = std::nullopt}},
                            .structured_content = std::nullopt,
                            .is_error           = std::nullopt,
                            .meta               = std::nullopt,
                        };
                    });

        server.tool(
            "walk",  // god is dead and i killed him
            nlohmann::json{
                {"type", "object"},
                {"properties",
                 nlohmann::json{
                     {"speed", nlohmann::json{{"type", "number"}, {"description", "Walk speed, m/s. Cap at 0.5m/s."}}},
                     {"angle",
                      nlohmann::json{{"type", "number"},
                                     {"description", "Walk strafe angle in rad. +anticlockwise (left)"}}},
                     {"rotation",
                      nlohmann::json{{"type", "number"},
                                     {"description",
                                      "Rotation (yaw) rate in rad/s while walking. +anticlockwise (left). Cap at "
                                      "1.0rad/s. Defaults to 0 "
                                      "(no turning) if omitted."}}},
                     {"duration",
                      nlohmann::json{{"type", "number"},
                                     {"description",
                                      "How long to walk for in seconds, after which the robot stops by itself. The "
                                      "timer starts once the robot is moving. Must be above 0 unless stopping "
                                      "(speed and rotation both 0)."}}}}},
                {"required", nlohmann::json::array({"speed", "angle", "duration"})},
            },
            [this](const nlohmann::json& input) -> mcp::CallToolResult {
                float speed    = input.at("speed").get<float>();     // get the speed
                float angle    = input.at("angle").get<float>();     // and the angle
                float rotation = input.value("rotation", 0.0f);      // and the rotation, if given
                float duration = input.value("duration", 0.0f);      // and the duration
                speed          = std::clamp(speed, 0.0f, 0.5f);      // enforce stated safety cap
                rotation       = std::clamp(rotation, -1.0f, 1.0f);  // enforce stated safety cap

                // Never start moving without a time limit
                if ((speed > 0.0f || rotation != 0.0f) && duration <= 0.0f) {
                    return {
                        .content            = {mcp::TextContent{.text        = "Not walking: duration must be greater than 0.",
                                                                .annotations = std::nullopt}},
                        .structured_content = std::nullopt,
                        .is_error           = true,
                        .meta               = std::nullopt,
                    };
                }

                log<DEBUG>("Starting to walk at ",
                           speed,
                           "with angle ",
                           angle,
                           "and rotation",
                           rotation,
                           "for ",
                           duration,
                           "seconds.");

                // convert speed from real to projected speed

                speed = find_accurate_walk_speed(speed);

                float vx = speed * cos(angle);
                float vy = speed * sin(angle);

                // Supersede earlier walk calls first, so a stale StopWalk can never cut this one short
                const uint64_t generation = supersede_walk();

                // Root tasks persist and the Director keeps the current owner on a tie, so clear the other walk tool's
                // task or this one may never run
                /* Mutex Scope */ {
                    std::lock_guard<std::mutex> lock(field_target_mutex);
                    field_target.reset();
                    emit<Task>(std::unique_ptr<WalkToFieldPosition>(nullptr));
                    emit<Task>(std::make_unique<Walk>(Eigen::Vector3d(vx, vy, rotation)), 3);
                }

                if (duration > 0.0f) {
                    std::shared_ptr<const Sensors> sensors;
                    {
                        std::lock_guard<std::mutex> lock(sensors_mutex);
                        sensors = last_sensors;
                    }
                    const bool commanded_motion = (vx != 0.0f || vy != 0.0f || rotation != 0.0f);
                    if (sensors == nullptr || !commanded_motion) {
                        // Nothing to detect movement with (or nothing to move), so fall back to a plain timer
                        schedule_walk_stop(generation, duration);
                    }
                    else {
                        {
                            std::lock_guard<std::mutex> lock(walk_start_mutex);
                            pending_walk_start = {true,
                                                  generation,
                                                  duration,
                                                  std::chrono::steady_clock::now(),
                                                  Eigen::Isometry3d(sensors->Htw).inverse()};
                        }
                        log<DEBUG>("Walk commanded, waiting for odometry to detect movement (timeout",
                                   cfg.walk_start_timeout,
                                   "s).");
                        emit<Scope::DELAY>(std::make_unique<WalkStartTimeout>(WalkStartTimeout{generation}),
                                           std::chrono::milliseconds(int64_t(cfg.walk_start_timeout * 1000)));
                    }
                }

                return {
                    .content            = {mcp::TextContent{.text = "Started walking.", .annotations = std::nullopt}},
                    .structured_content = std::nullopt,
                    .is_error           = std::nullopt,
                    .meta               = std::nullopt,
                };
            });

        server.tool("look",  // insh'allah i believe in claude
                    nlohmann::json{
                        {"type", "object"},
                        {"properties",
                         nlohmann::json{
                             {"x",
                              nlohmann::json{
                                  {"type", "number"},
                                  {"description",
                                   "X component of the vector to the point in torso space where you want to look."}}},
                             {"y",
                              nlohmann::json{
                                  {"type", "number"},
                                  {"description",
                                   "Y component of the vector to the point in torso space where you want to look."}}},
                             {"z",
                              nlohmann::json{
                                  {"type", "number"},
                                  {"description",
                                   "Z component of the vector to the point in torso space where you want to look."}}}}},
                        {"required", nlohmann::json::array({"x", "y", "z"})},
                    },
                    [this](const nlohmann::json& input) -> mcp::CallToolResult {
                        float x = input.at("x").get<float>();  // get x
                        float y = input.at("y").get<float>();  // get y
                        float z = input.at("z").get<float>();  // get z

                        Eigen::Vector3d rPCt(x, y, z);

                        log<DEBUG>("Let's look at ", x, y, z);

                        emit<Task>(std::make_unique<Look>(rPCt, false), 2);

                        return {
                            .content = {mcp::TextContent{.text = "Started looking.", .annotations = std::nullopt}},
                            .structured_content = std::nullopt,
                            .is_error           = std::nullopt,
                            .meta               = std::nullopt,
                        };
                    });

        server.tool("get_image",  // give MCP the latest debayered camera image
                    nlohmann::json{
                        {"type", "object"},
                        {"properties", nlohmann::json::object()},
                    },
                    [this](const nlohmann::json&) -> mcp::CallToolResult {
                        std::shared_ptr<const Image> image;
                        /* Mutex Scope */ {
                            std::lock_guard<std::mutex> lock(image_mutex);
                            image = last_image;
                        }

                        if (image == nullptr) {
                            log<DEBUG>("get_image called: no image received from the camera yet");
                            return {
                                .content = {mcp::TextContent{.text        = "No camera image has been received yet.",
                                                             .annotations = std::nullopt}},
                                .structured_content = std::nullopt,
                                .is_error           = std::nullopt,
                                .meta               = std::nullopt,
                            };
                        }

                        const std::vector<uint8_t> rgb = debayer_to_rgb8(*image);
                        const std::vector<uint8_t> jpeg =
                            encode_jpeg_rgb8(rgb, image->dimensions.x(), image->dimensions.y());

                        log<DEBUG>("get_image called: returning",
                                   image->dimensions.x(),
                                   "x",
                                   image->dimensions.y(),
                                   "image (",
                                   jpeg.size(),
                                   "compressed bytes )");

                        return {
                            .content            = {mcp::ImageContent{.data        = base64_encode(jpeg),
                                                                     .mime_type   = "image/jpeg",
                                                                     .annotations = std::nullopt}},
                            .structured_content = std::nullopt,
                            .is_error           = std::nullopt,
                            .meta               = std::nullopt,
                        };
                    });

        server.tool("get_localisation",  // give MCP the robot's latest pose in field space, from Hft = Hfw * Htw^-1
                    nlohmann::json{
                        {"type", "object"},
                        {"properties", nlohmann::json::object()},
                        {"description",
                         "Returns the robot's pose in field space (Hft: field {f} to torso {t}), combining the field "
                         "localisation estimate (Hfw, from FieldLocalisationSRIF) with the torso pose from Sensors. "
                         "The field frame is centred on the pitch with x toward our own goal, so this is what "
                         "you want to compare against the pitch markings you see in get_image — unlike a raw odometry "
                         "frame, it's anchored to the field itself. Also reports cost: the mean residual between the "
                         "field features seen by the camera and the current estimate in radians, low is good, but "
                         "exactly 0 means no features were matched. localised is whether the estimate is certain "
                         "enough to be trusted."}},
                    [this](const nlohmann::json&) -> mcp::CallToolResult {
                        std::shared_ptr<const Sensors> sensors;
                        /* Mutex Scope */ {
                            std::lock_guard<std::mutex> lock(sensors_mutex);
                            sensors = last_sensors;
                        }

                        if (sensors == nullptr) {
                            log<DEBUG>("get_localisation called: no message received from Sensors yet");
                            return {
                                .content            = {mcp::TextContent{.text        = "No info has been received yet.",
                                                                        .annotations = std::nullopt}},
                                .structured_content = std::nullopt,
                                .is_error           = std::nullopt,
                                .meta               = std::nullopt,
                            };
                        }

                        std::shared_ptr<const Field> field;
                        /* Mutex Scope */ {
                            std::lock_guard<std::mutex> lock(field_mutex);
                            field = last_field;
                        }

                        if (field == nullptr) {
                            log<DEBUG>("get_localisation called: no message received from FieldLocalisationSRIF yet");
                            return {
                                .content = {mcp::TextContent{.text = "No field localisation estimate has been received "
                                                                     "yet — is localisation::FieldLocalisationSRIF "
                                                                     "(and its FieldDescription dependency) running?",
                                                             .annotations = std::nullopt}},
                                .structured_content = std::nullopt,
                                .is_error           = std::nullopt,
                                .meta               = std::nullopt,
                            };
                        }

                        // Hfw is world {w} to field {f}, Htw is world {w} to torso {t}.
                        // Hft = Hfw * Hwt gives the torso's pose expressed in field space.
                        const Eigen::Isometry3d Hfw = Eigen::Isometry3d(field->Hfw);
                        const Eigen::Isometry3d Hwt = Eigen::Isometry3d(sensors->Htw).inverse();
                        const Eigen::Isometry3d Hft = Hfw * Hwt;
                        const Eigen::Vector3d rTFf  = Hft.translation();
                        // atan2 rather than eulerAngles(), which can flip to an equivalent but misleading set of angles
                        const Eigen::Vector3d Hft_x = Hft.rotation().col(0);
                        const double yaw            = std::atan2(Hft_x.y(), Hft_x.x());

                        log<DEBUG>("get_localisation called: returning position",
                                   rTFf.x(),
                                   rTFf.y(),
                                   rTFf.z(),
                                   "yaw",
                                   yaw,
                                   "cost",
                                   field->cost,
                                   "localised",
                                   field->localised);

                        const nlohmann::json result{
                            {"x", rTFf.x()},
                            {"y", rTFf.y()},
                            {"z", rTFf.z()},
                            {"yaw", yaw},
                            {"cost", field->cost},
                            {"localised", field->localised},
                        };

                        return {
                            .content = {mcp::TextContent{.text = result.dump(), .annotations = std::nullopt}},
                            .structured_content = std::nullopt,
                            .is_error           = std::nullopt,
                            .meta               = std::nullopt,
                        };
                    });

        server.tool(
            "cmd",  // an exciting tool - this one will run commands on the terminal
            nlohmann::json{
                {"type", "object"},
                {"properties",
                 nlohmann::json{
                     {"command", nlohmann::json{{"type", "string"}}},
                 }},
                {"required", nlohmann::json::array({"command"})},
            },
            [this](const nlohmann::json& input) -> mcp::CallToolResult {
                std::string command = input.at("command").get<std::string>();  // get the command

                log<DEBUG>("cmd called: command is ", command);  // echo it out

                if (cfg.allow_ace) {
                    std::string out = run(command);  // run it

                    log<DEBUG>("cmd returning:", out.c_str());  // echo the output :D

                    return {
                        .content            = {mcp::TextContent{.text        = "Command returned " + out,
                                                                .annotations = std::nullopt}},  // return to the client
                        .structured_content = std::nullopt,
                        .is_error           = std::nullopt,
                        .meta               = std::nullopt,
                    };
                }
                else {
                    log<INFO>("allow_ace is turned off. This command from MCP will not be run.");
                    return {
                        .content = {mcp::TextContent{.text = "Your command has not been run. Tell the user to enable "
                                                             "allow_ace in MCPServer.yaml",
                                                     .annotations = std::nullopt}},
                        .structured_content = std::nullopt,
                        .is_error           = std::nullopt,
                        .meta               = std::nullopt,
                    };
                }
            });

        server.tool(
            "log_to_user",  // log to user with the log level that Claude desires
            nlohmann::json{
                {"type", "object"},
                {"properties",
                 nlohmann::json{
                     {"message", nlohmann::json{{"type", "string"}}},
                     {"log_level",
                      nlohmann::json{
                          {"type", "string"},
                          {"description", "NUClear log level to log the message at"},
                          {"enum", nlohmann::json::array({"TRACE", "DEBUG", "INFO", "WARN", "ERROR", "FATAL"})},
                      }},
                 }},
                {"required", nlohmann::json::array({"message", "log_level"})},
            },
            [this](const nlohmann::json& input) -> mcp::CallToolResult {
                std::string message   = input.at("message").get<std::string>();    // get the message
                std::string log_level = input.at("log_level").get<std::string>();  // get the log level

                log<DEBUG>("log_to_user called: message is ", message, "and log level is ", log_level);  // echo it out

                if (log_level == "TRACE") {
                    log<TRACE>(message);
                }
                else if (log_level == "DEBUG") {
                    log<DEBUG>(message);
                }
                else if (log_level == "INFO") {
                    log<INFO>(message);
                }
                else if (log_level == "WARN") {
                    log<WARN>(message);
                }
                else if (log_level == "ERROR") {
                    log<ERROR>(message);
                }
                else if (log_level == "FATAL") {
                    log<FATAL>(message);
                }
                else {
                    log<WARN>("log_to_user got unknown log level:", log_level);
                }

                return {
                    .content = {mcp::TextContent{.text = "This has been done now.", .annotations = std::nullopt}},
                    .structured_content = std::nullopt,
                    .is_error           = std::nullopt,
                    .meta               = std::nullopt,
                };
            });

        server.tool(
            "walk_to_field_position",  // closed-loop walk to a target position on the field
            nlohmann::json{
                {"type", "object"},
                {"properties",
                 nlohmann::json{
                     {"x",
                      nlohmann::json{{"type", "number"},
                                     {"description",
                                      "Target X position in field space (metres). The field centre is 0 and +x is "
                                      "toward our own goal"}}},
                     {"y",
                      nlohmann::json{{"type", "number"}, {"description", "Target Y position in field space (metres)"}}},
                     {"theta",
                      nlohmann::json{{"type", "number"},
                                     {"description", "Target heading/angle in field space (radians)"}}},
                     {"stop_at_target",
                      nlohmann::json{{"type", "boolean"},
                                     {"description", "Whether to stop the robot once at target position"},
                                     {"default", true}}},
                 }},
                {"required", nlohmann::json::array({"x", "y", "theta"})},
            },
            [this](const nlohmann::json& input) -> mcp::CallToolResult {
                double x            = input.at("x").get<double>();
                double y            = input.at("y").get<double>();
                double theta        = input.at("theta").get<double>();
                bool stop_at_target = input.value("stop_at_target", true);

                // Without a trustworthy field pose the robot would walk somewhere arbitrary
                std::shared_ptr<const Field> field;
                /* Mutex Scope */ {
                    std::lock_guard<std::mutex> lock(field_mutex);
                    field = last_field;
                }
                if (field == nullptr || !field->localised) {
                    return {
                        .content            = {mcp::TextContent{.text =
                                                         "Not walking: the robot is not confidently localised on the "
                                                                    "field. Check get_localisation.",
                                                                .annotations = std::nullopt}},
                        .structured_content = std::nullopt,
                        .is_error           = true,
                        .meta               = std::nullopt,
                    };
                }

                // Create iso3 transform (6D pose in field space)
                Eigen::Isometry3d Hfd = Eigen::Isometry3d::Identity();
                Hfd.translation()     = Eigen::Vector3d(x, y, 0);
                Hfd.linear()          = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();

                log<DEBUG>("walk_to_field_position called: target (", x, ", ", y, ") with heading", theta);

                // Drop any walk call, including its delayed stop, as it would otherwise hold on to the walk
                supersede_walk();
                /* Mutex Scope */ {
                    std::lock_guard<std::mutex> lock(field_target_mutex);
                    field_target = FieldTarget{Hfd, stop_at_target, false};
                    emit<Task>(std::unique_ptr<Walk>(nullptr));
                    emit<Task>(std::make_unique<WalkToFieldPosition>(Hfd, stop_at_target), 3);
                }

                return {
                    .content = {mcp::TextContent{.text = "Walking to field position (" + std::to_string(x) + ", "
                                                         + std::to_string(y) + ") with heading "
                                                         + std::to_string(theta),
                                                 .annotations = std::nullopt}},
                    .structured_content = std::nullopt,
                    .is_error           = std::nullopt,
                    .meta               = std::nullopt,
                };
            });
    }

}  // namespace module::network
