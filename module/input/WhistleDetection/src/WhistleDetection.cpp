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

#include "WhistleDetection.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>

#include "extension/Configuration.hpp"

#include "message/input/Whistle.hpp"

#include "utility/audio/capture.hpp"
#include "utility/audio/fft.hpp"
#include "utility/nusight/NUhelpers.hpp"

namespace module::input {

    using extension::Configuration;
    using message::input::Whistle;
    using utility::audio::CaptureSettings;
    using utility::audio::CaptureStream;
    using utility::audio::fft;
    using utility::nusight::graph;

    WhistleDetection::WhistleDetection(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        // Sync with the audio reaction: reconfiguring closes and reopens the capture stream, which must
        // never happen while a read on the old stream is in flight on another thread
        on<Configuration, Sync<WhistleDetection>>("WhistleDetection.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.device                     = config["device"].as<std::string>();
            cfg.sample_rate                = config["sample_rate"].as<unsigned int>();
            cfg.fft_size                   = config["fft_size"].as<int>();
            cfg.freq_min                   = config["freq_min"].as<float>();
            cfg.freq_max                   = config["freq_max"].as<float>();
            cfg.band_ratio_threshold       = config["band_ratio_threshold"].as<float>();
            cfg.min_band_energy            = config["min_band_energy"].as<float>();
            cfg.min_total_energy_threshold = config["min_total_energy_threshold"].as<float>();
            cfg.confirm_frames             = config["confirm_frames"].as<int>();
            cfg.cooldown_ms                = config["cooldown_ms"].as<int>();
            cfg.startup_delay              = config["startup_delay"].as<int>();
            cfg.use_whistle_detection      = config["use_whistle_detection"].as<bool>();

            // Reopen the microphone with the new settings. Period = half the FFT window so we accumulate two periods
            // before processing
            capture.reset();
            try {
                capture = std::make_unique<CaptureStream>(CaptureSettings{
                    .device        = cfg.device,
                    .sample_rate   = cfg.sample_rate,
                    .channels      = 1,
                    .period_frames = static_cast<snd_pcm_uframes_t>(cfg.fft_size / 2),
                    .non_blocking  = true,
                });
                sample_buffer.clear();
                consecutive_detections = 0;
                // TODO(HardwareTeam): process_frame uses cfg.sample_rate for the FFT bin width, which is wrong if the
                // hardware gave us a different rate. It should use capture->sample_rate()
                log<INFO>("ALSA capture opened: device=",
                          cfg.device,
                          "rate=",
                          capture->sample_rate(),
                          "Hz channels=",
                          capture->channels(),
                          "fft_size=",
                          cfg.fft_size);
            }
            catch (const std::runtime_error& err) {
                // Usually only happens if the user account isn't in the audio group or doesn't have all the ALSA
                // dependencies installed
                log<WARN>(err.what(), "- whistle detection disabled");
            }

            start_time = NUClear::clock::now();
            log<DEBUG>("Whistle detection startup delay: ", cfg.startup_delay, " ms");
            log<DEBUG>("Current time is ",
                       std::chrono::duration_cast<std::chrono::milliseconds>(start_time.time_since_epoch()).count(),
                       " ms");
        });

        // Poll for audio every 10 ms. Non-blocking reads accumulate into sample_buffer;
        // once a full FFT window is ready, process_frame is called with 50% overlap.
        audio_handle = on<Every<10, std::chrono::milliseconds>, Sync<WhistleDetection>>().then([this] {
            if (capture == nullptr) {
                return;
            }

            // Read up to half a window of frames at a time (each frame is `channels` samples)
            const int read_size = cfg.fft_size / 2;
            const auto channels = capture->channels();
            std::vector<int16_t> raw(static_cast<size_t>(read_size) * channels);
            const snd_pcm_sframes_t frames_read = capture->read(raw.data(), read_size);

            if (frames_read < 0) {
                log<WARN>("ALSA read error (unrecoverable):", snd_strerror(static_cast<int>(frames_read)));
                return;
            }

            // Convert S16_LE to normalised float [-1, 1), taking channel 0 of each frame. Dividing by the magnitude of
            // the most negative sample maps the full int16 range into [-1, 1)
            constexpr float int16_scale = -static_cast<float>(std::numeric_limits<int16_t>::min());
            for (snd_pcm_sframes_t i = 0; i < frames_read; i++) {
                sample_buffer.push_back(static_cast<float>(raw[i * channels]) / int16_scale);
            }

            // Process all available complete windows (50% overlap → hop = fft_size/2)
            while (sample_buffer.size() >= static_cast<size_t>(cfg.fft_size)) {
                process_frame(std::vector<float>(sample_buffer.begin(), sample_buffer.begin() + cfg.fft_size));
                sample_buffer.erase(sample_buffer.begin(), sample_buffer.begin() + cfg.fft_size / 2);
            }
        });
    }

    void WhistleDetection::process_frame(const std::vector<float>& samples) {
        const int N = cfg.fft_size;

        // Apply Hanning window and load into complex vector
        std::vector<std::complex<float>> x(N);
        for (int i = 0; i < N; i++) {
            const float hann =
                0.5f
                * (1.0f
                   - std::cos(2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(N - 1)));
            x[i] = {samples[i] * hann, 0.0f};
        }

        fft(x);

        // Power spectrum over the one-sided range [1, N/2] (skip DC at bin 0)
        const int bins = (N / 2) + 1;

        const float bin_hz = static_cast<float>(cfg.sample_rate) / static_cast<float>(N);
        const int bin_min  = std::max(1, static_cast<int>(cfg.freq_min / bin_hz));
        const int bin_max  = std::min(bins, static_cast<int>(std::ceil(cfg.freq_max / bin_hz)));

        float total_energy = 0.0f;
        float band_energy  = 0.0f;
        for (int i = 1; i < bins; i++) {
            const float power = std::norm(x[i]);  // |x[i]|^2
            total_energy += power;
            if (i >= bin_min && i < bin_max) {
                band_energy += power;
            }
        }

        if (log_level <= NUClear::LogLevel::DEBUG) {
            emit(graph("Whistle/energy/total", total_energy));
            emit(graph("Whistle/energy/band", band_energy));
        }

        // Skip frames that are essentially silence
        if (total_energy < cfg.min_total_energy_threshold) {
            consecutive_detections = 0;
            return;
        }

        const float band_ratio     = band_energy / total_energy;
        const bool above_threshold = (band_ratio > cfg.band_ratio_threshold) && (band_energy > cfg.min_band_energy);

        if (log_level <= NUClear::LogLevel::DEBUG) {
            emit(graph("Whistle/band_ratio", band_ratio));
            emit(graph("Whistle/band_ratio_threshold", cfg.band_ratio_threshold));
        }

        if (above_threshold) {
            consecutive_detections++;
            log<DEBUG>("band_ratio=",
                       band_ratio,
                       "bins",
                       bin_min,
                       "/",
                       bin_max,
                       "consecutive=",
                       consecutive_detections);
        }
        else {
            consecutive_detections = 0;
        }

        emit(graph("Whistle/consecutive_detections", static_cast<float>(consecutive_detections)));

        // Not enough consecutive frames to confirm a whistle yet
        if (consecutive_detections < cfg.confirm_frames) {
            if (log_level <= NUClear::LogLevel::DEBUG) {
                emit(graph("Whistle/confidence", 0.0f));
            }
            return;
        }

        // Hold off during the startup delay, during the cooldown after the last whistle, or if detection is disabled
        const auto now        = NUClear::clock::now();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_detection).count();
        const auto startup_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
        if (elapsed_ms < cfg.cooldown_ms || startup_ms < cfg.startup_delay || !cfg.use_whistle_detection) {
            return;
        }

        const float confidence = std::min(1.0f, band_ratio / cfg.band_ratio_threshold);

        auto msg        = std::make_unique<Whistle>();
        msg->time       = now;
        msg->confidence = confidence;
        emit(std::move(msg));

        if (log_level <= NUClear::LogLevel::DEBUG) {
            emit(graph("Whistle/confidence", confidence));
            emit(graph("Whistle/detected", 1.0f));
        }

        log<INFO>("Whistle detected! confidence=", confidence, "band_ratio=", band_ratio);

        last_detection         = now;
        consecutive_detections = 0;
    }

}  // namespace module::input
