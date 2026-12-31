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
#ifndef UTILITY_ONNX_ONNXRUNTIME_HPP
#define UTILITY_ONNX_ONNXRUNTIME_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace utility::onnx {

    /// @brief Runs inference with ONNX Runtime on a single-input, single-output model
    class ONNXRuntime {
    public:
        /**
         * @brief Load an ONNX model for inference
         * @details With "auto", the model is loaded with TensorRT and run once on a blank input. If either step
         * fails, for example because no GPU is passed to the container or TensorRT does not support the GPU, the
         * reason is logged at INFO and the model is loaded on the CPU instead.
         * @param onnx_path Path to the ONNX model file
         * @param device_type "cpu", "gpu" to use the TensorRT execution provider, or "auto" to use the GPU when it
         * works and the CPU otherwise
         * @throws std::runtime_error if the model cannot be loaded or device_type is unknown
         */
        explicit ONNXRuntime(const std::string& onnx_path, const std::string& device_type);
        /// @brief Defined in the source file, where the implementation type is complete
        ~ONNXRuntime();

        ONNXRuntime(const ONNXRuntime&)            = delete;
        ONNXRuntime& operator=(const ONNXRuntime&) = delete;

        /// @brief The device the model runs on: "cpu" or "gpu", never "auto"
        [[nodiscard]] const std::string& device() const;

        /// @brief Shape of the model's input tensor, e.g. {1, 3, 640, 640}
        [[nodiscard]] const std::vector<int64_t>& input_shape() const;

        /// @brief Shape of the model's output tensor, e.g. {1, 10, 8400}
        [[nodiscard]] const std::vector<int64_t>& output_shape() const;

        /// @brief Run inference on the model
        /// @param input Input tensor data, must match the input tensor's element count
        /// @return Output tensor data
        std::vector<float> infer(const std::vector<float>& input);

    private:
        /// @brief Create the session and read the model's input and output shapes
        /// @param onnx_path Path to the ONNX model file
        /// @param use_tensorrt Whether to register the TensorRT execution provider
        void load(const std::string& onnx_path, bool use_tensorrt);

        struct Impl;
        /// @brief The ONNX Runtime session and its buffers, hidden here to keep ONNX Runtime out of this header
        std::unique_ptr<Impl> impl;
        /// @brief TensorRT execution provider option names, passed with option_values as separate arrays as its API
        /// needs. See https://onnxruntime.ai/docs/execution-providers/TensorRT-ExecutionProvider.html#configurations
        std::vector<const char*> option_keys = {
            "trt_fp16_enable",
            "trt_engine_cache_enable",
            "trt_engine_cache_path",
            "trt_timing_cache_enable",
            "trt_timing_cache_path",
        };
        /// @brief TensorRT execution provider option values, matching option_keys. The engine cache is relative to the
        /// working directory, so built engines are kept between runs
        std::vector<const char*> option_values = {
            "1",
            "1",
            "trt_cache",
            "1",
            "trt_cache",
        };
    };

}  // namespace utility::onnx

#endif  // UTILITY_ONNX_ONNXRUNTIME_HPP
