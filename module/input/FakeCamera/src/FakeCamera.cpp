/*
 * MIT License
 *
 * Copyright (c) 2021 NUbots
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
#include "FakeCamera.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <filesystem>
#include <fmt/format.h>
#include <fstream>
#include <iterator>
#include <yaml-cpp/yaml.h>

#include "extension/Configuration.hpp"

#include "message/output/CompressedImage.hpp"

#include "utility/strutil/strutil.hpp"
#include "utility/support/yaml_expression.hpp"
#include "utility/vision/fourcc.hpp"

namespace module::input {

    using extension::Configuration;

    using message::output::CompressedImage;

    using utility::support::Expression;

    FakeCamera::FakeCamera(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)), config{} {

        on<Configuration, Sync<FakeCamera>>("FakeCamera.yaml").then([this](const Configuration& cfg) {
            this->log_level = cfg["log_level"].as<NUClear::LogLevel>();

            const auto image_folder = cfg["image_folder"].as<std::string>();
            const auto image_prefix = cfg["image_prefix"].as<std::string>();
            const auto lens_prefix  = cfg["lens_prefix"].as<std::string>();

            if ((std::filesystem::is_directory(image_folder) && image_folder != config.image_folder)
                || image_prefix != config.image_prefix || lens_prefix != config.lens_prefix) {
                config.image_folder = image_folder;
                config.image_prefix = image_prefix;
                config.lens_prefix  = lens_prefix;

                // Clear out old images and reset the index
                images.clear();
                image_index = 0;

                // Traverse specified directory and locate all image/lens pairs
                for (const auto& entry : std::filesystem::recursive_directory_iterator(config.image_folder)) {
                    if (utility::strutil::ends_with(entry.path(), std::vector<std::string>{".jpg", ".jpeg"})) {
                        const std::filesystem::path& image_file = entry.path();
                        std::filesystem::path lens_file         = entry.path();

                        // Replace the filename component and change the extension
                        // This will take image000001.jpg and return lens000001.yaml
                        // Assuming image_prefix = "image" and lens_prefix = "lens"
                        lens_file
                            .replace_filename(lens_file.filename().string().replace(0,
                                                                                    config.image_prefix.length(),
                                                                                    config.lens_prefix))
                            .replace_extension("yaml");
                        log<TRACE>(fmt::format("Looking for lens file '{}' for image '{}'",
                                               lens_file.string(),
                                               image_file.string()));
                        if (std::filesystem::exists(lens_file)) {
                            log<TRACE>(fmt::format("Found lens file '{}'", lens_file.string()));
                            images.emplace_back(image_file.string(), lens_file.string());
                        }
                    }
                }
            }
        });

        on<Every<1, Per<std::chrono::seconds>>, Sync<FakeCamera>>().then([this] {
            // Guard against empty images vector or invalid index
            if (images.empty() || image_index >= images.size()) {
                image_index = 0;
                return;
            }

            auto msg = std::make_unique<CompressedImage>();

            // Extract lens parameters from the lens file
            YAML::Node lens        = YAML::LoadFile(images[image_index].second);
            msg->lens.projection   = lens["projection"].as<std::string>();
            msg->lens.focal_length = lens["focal_length"].as<float>();
            msg->lens.fov          = lens["fov"].as<float>();
            msg->lens.centre       = lens["centre"].as<Expression>();
            msg->lens.k            = lens["k"].as<Expression>();

            // Convert Hoc from lens file to Hcw. We are assuming that the observation plane corresponds to the
            // world
            const Eigen::Isometry3d Hoc(Eigen::Matrix4d(lens["Hoc"].as<Expression>()));
            msg->Hcw = Hoc.inverse();

            // Set image properties
            msg->format    = utility::vision::fourcc("JPEG");
            msg->id        = 0;
            msg->name      = "FakeCamera";
            msg->timestamp = NUClear::clock::now();

                    // Load image file into vector
                    std::ifstream image_file(images[image_index].first, std::ios::binary);
                    msg->data.assign(std::istreambuf_iterator<char>(image_file), std::istreambuf_iterator<char>());

            // Extract file dimensions from file data
            int width   = 0;
            int height  = 0;
            int subsamp = 0;
            if (tjDecompressHeader2(decompressor.get(), msg->data.data(), msg->data.size(), &width, &height, &subsamp)
                != 0) {
                log<DEBUG>(fmt::format("Failed to extract image dimensions from JPEG data for '{}'",
                                       images[image_index].first));
                image_index = (image_index + 1) % images.size();
                return;
            }

            // Set the dimensions
            msg->dimensions[0] = width;
            msg->dimensions[1] = height;

            // Normalise the focal length
            msg->lens.focal_length /= static_cast<float>(width);

            emit(msg);

            // Increment the image index and wrap around if we reach the end of the list
            image_index = (image_index + 1) % images.size();
        });
    }

}  // namespace module::input
