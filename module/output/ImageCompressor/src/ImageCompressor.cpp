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
#include "ImageCompressor.hpp"

#include <fmt/format.h>

#include "compressor/turbojpeg/Factory.hpp"

#include "extension/Configuration.hpp"

#include "message/input/Image.hpp"
#include "message/output/CompressedImage.hpp"

#include "utility/vision/fourcc.hpp"

namespace module::output {

    using extension::Configuration;
    using message::input::Image;
    using message::output::CompressedImage;

    ImageCompressor::ImageCompressor(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        on<Configuration>("ImageCompressor.yaml").then("Configure Compressors", [this](const Configuration& config) {
            this->log_level = config["log_level"].as<NUClear::LogLevel>();

            // Clear the compressors and factories
            const std::scoped_lock lock(compressor_mutex);
            compressors.clear();
            cfg.factories.clear();

            for (const auto& entry : config["compressors"].config) {
                if (entry["name"].as<std::string>() == "turbojpeg") {
                    cfg.factories.emplace_back(
                        std::make_shared<compressor::turbojpeg::Factory>(entry["quality"].as<int>()),
                        entry["concurrent"].as<int>());
                }
            }
        });

        on<Trigger<Image>>().then("Compress Image", [this](const Image& image) {
            // Find our list of compressors, and if needed recreate it
            std::shared_ptr<CompressorContext> ctx;

            /* Mutex Scope */ {
                const std::scoped_lock lock(compressor_mutex);
                auto entry = compressors.find(image.id);
                if (entry == compressors.end() || entry->second->width != image.dimensions[0]
                    || entry->second->height != image.dimensions[1] || entry->second->format != image.format) {
                    log<INFO>("Rebuilding compressors for", image.name, "camera");

                    // Replace the existing one with a new one
                    entry = compressors.insert(std::make_pair(image.id, std::make_shared<CompressorContext>())).first;
                    entry->second->width  = image.dimensions[0];
                    entry->second->height = image.dimensions[1];
                    entry->second->format = image.format;

                    for (const auto& factory : cfg.factories) {
                        for (int i = 0; i < factory.second; ++i) {
                            entry->second->compressors.emplace_back(CompressorContext::Compressor{
                                std::make_unique<std::mutex>(),
                                factory.first->make_compressor(image.dimensions[0], image.dimensions[1], image.format),
                            });
                        }
                    }
                }
                ctx = entry->second;
            }

            // Look through our compressors and try to find the first free one
            for (auto& compressor : ctx->compressors) {
                // Attempt to acquire a lock on the mutex, if this succeeds then the context wasn't being used
                const std::unique_lock lock(*compressor.mutex, std::try_to_lock);
                if (lock) {

                    auto msg = std::make_unique<CompressedImage>();

                    // Compress the data
                    msg->data = compressor.compressor->compress(image.data);

                    // The format depends on what kind of data we took in
                    msg->format = utility::vision::compressed_fourcc(image.format);

                    // Copy across the other attributes
                    msg->dimensions        = image.dimensions;
                    msg->id                = image.id;
                    msg->name              = image.name;
                    msg->timestamp         = image.timestamp;
                    msg->Hcw               = image.Hcw;
                    msg->lens.projection   = static_cast<int>(image.lens.projection);
                    msg->lens.focal_length = image.lens.focal_length;
                    msg->lens.fov          = image.lens.fov;
                    msg->lens.centre       = image.lens.centre;
                    msg->lens.k            = image.lens.k;

                    // Emit the compressed image
                    emit(msg);

                    // Successful compression!
                    ++compressed;
                    return;
                }
            }
            // We failed to compress this image
            ++dropped;
        });

        on<Every<1, std::chrono::seconds>>().then("Stats", [this] {
            log<DEBUG>(fmt::format("Receiving {}/s, Compressing {}/s,  Dropping {}/s ({}%)",
                                   compressed + dropped,
                                   compressed,
                                   dropped,
                                   100 * static_cast<double>(compressed) / static_cast<double>(compressed + dropped)));
            compressed = 0;
            dropped    = 0;
        });
    }

}  // namespace module::output
