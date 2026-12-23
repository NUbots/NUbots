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

#ifndef MODULE_INPUT_WHISTLEDETECTION_HPP
#define MODULE_INPUT_WHISTLEDETECTION_HPP

#include <memory>
#include <nuclear>
#include <vector>

#include "utility/audio/capture.hpp"

namespace module::input {

    class WhistleDetection : public NUClear::Reactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief ALSA device name
            std::string device = "";
            /// @brief Capture sample rate in Hz
            unsigned int sample_rate = 0;
            /// @brief FFT window size (must be a power of two)
            int fft_size = 0;
            /// @brief Lower bound of the whistle frequency band in Hz
            float freq_min = 0.0;
            /// @brief Upper bound of the whistle frequency band in Hz
            float freq_max = 0.0;
            /// @brief Fraction of total spectral power that must lie in the whistle band
            float band_ratio_threshold = 0.0;
            /// @brief Minimum total energy threshold
            float min_total_energy_threshold = 1e-10f;
            /// @brief Minimum absolute in-band power (filters near-silence)
            float min_band_energy = 0.0;
            /// @brief Number of consecutive FFT frames above threshold required to confirm a whistle
            int confirm_frames = 0;
            /// @brief Minimum time between consecutive whistle events in milliseconds
            int cooldown_ms = 0;
            /// @brief Milliseconds to suppress detections after startup (avoids triggering on boot beep)
            int startup_delay = 0;
            /// @brief Whether to use whistle detection or not
            bool use_whistle_detection = false;
        } cfg;

        /// @brief Microphone capture stream, null if the device could not be opened
        std::unique_ptr<utility::audio::CaptureStream> capture = nullptr;

        /// @brief Rolling audio sample buffer used to accumulate frames for FFT
        std::vector<float> sample_buffer;

        /// @brief Number of consecutive FFT frames that have exceeded the detection threshold
        int consecutive_detections{0};

        /// @brief Time of the last emitted Whistle event (used for cooldown)
        NUClear::clock::time_point last_detection;

        /// @brief Time the module was configured (used to suppress detections during startup)
        NUClear::clock::time_point start_time;

        /// @brief Handle for the periodic audio-read reaction
        ReactionHandle audio_handle{};

        /// @brief Run whistle detection on one window of audio: apply a Hann window, compute the power spectrum, and
        /// emit a Whistle message when enough consecutive windows have enough power in the whistle band
        /// @param samples one full FFT window of normalised samples, cfg.fft_size long
        void process_frame(const std::vector<float>& samples);

    public:
        /// @brief Called by the powerplant to build and setup the WhistleDetection reactor.
        explicit WhistleDetection(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::input

#endif  // MODULE_INPUT_WHISTLEDETECTION_HPP
