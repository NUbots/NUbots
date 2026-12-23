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

#include "capture.hpp"

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <lame/lame.h>
#include <nuclear>
#include <stdexcept>
#include <vector>

namespace utility::audio {

    namespace {
        /// @brief Throw a runtime_error describing an ALSA failure
        [[noreturn]] void throw_alsa_error(const std::string& what, const std::string& device, const int err) {
            throw std::runtime_error(what + " '" + device + "': " + snd_strerror(err));
        }

        /// @brief Sample rate of the raw audio, shared by recording and mp3 conversion
        constexpr unsigned int SAMPLE_RATE = 44100;
        /// @brief Number of interleaved channels in the raw audio (stereo)
        constexpr unsigned int CHANNELS = 2;
        /// @brief Frames read or encoded at a time
        constexpr size_t FRAMES_PER_CHUNK = 32;
    }  // namespace

    CaptureStream::CaptureStream(const CaptureSettings& settings) {
        // The NUbots-built ALSA looks for its config at /usr/local/share/alsa/ which isn't deployed on the robot.
        // Fall back to the system config so device names resolve. Doesn't override a value that is already set
        setenv("ALSA_CONFIG_PATH", "/usr/share/alsa/alsa.conf", 0);

        snd_pcm_t* handle = nullptr;
        const int mode    = settings.non_blocking ? SND_PCM_NONBLOCK : 0;
        if (const int err = snd_pcm_open(&handle, settings.device.c_str(), SND_PCM_STREAM_CAPTURE, mode); err < 0) {
            throw_alsa_error("Cannot open audio device", settings.device, err);
        }
        pcm.reset(handle);

        snd_pcm_hw_params_t* hw_params = nullptr;
        snd_pcm_hw_params_alloca(&hw_params);
        snd_pcm_hw_params_any(handle, hw_params);
        snd_pcm_hw_params_set_access(handle, hw_params, SND_PCM_ACCESS_RW_INTERLEAVED);
        snd_pcm_hw_params_set_format(handle, hw_params, SND_PCM_FORMAT_S16_LE);

        // The hardware may not support the channel count or rate we ask for, so take the nearest it offers
        actual_channels = settings.channels;
        snd_pcm_hw_params_set_channels_near(handle, hw_params, &actual_channels);
        actual_sample_rate = settings.sample_rate;
        snd_pcm_hw_params_set_rate_near(handle, hw_params, &actual_sample_rate, nullptr);

        if (settings.period_frames > 0) {
            snd_pcm_uframes_t period = settings.period_frames;
            int dir                  = 0;
            snd_pcm_hw_params_set_period_size_near(handle, hw_params, &period, &dir);
        }

        if (const int err = snd_pcm_hw_params(handle, hw_params); err < 0) {
            throw_alsa_error("Cannot set ALSA hardware parameters for", settings.device, err);
        }
        if (const int err = snd_pcm_prepare(handle); err < 0) {
            throw_alsa_error("Cannot prepare ALSA interface for", settings.device, err);
        }
    }

    snd_pcm_sframes_t CaptureStream::read(int16_t* buffer, const snd_pcm_uframes_t frames) {
        const snd_pcm_sframes_t frames_read = snd_pcm_readi(pcm.get(), buffer, frames);

        // No audio waiting yet on a non-blocking stream
        if (frames_read == -EAGAIN) {
            return 0;
        }

        // Try to recover from overruns and suspends, returning the error only if that fails
        if (frames_read < 0) {
            const int err = snd_pcm_recover(pcm.get(), static_cast<int>(frames_read), 0);
            return err < 0 ? err : 0;
        }

        return frames_read;
    }


    void record_audio(const std::string& filename, int duration_seconds, const std::string& device_name) {
        CaptureStream capture(CaptureSettings{
            .device        = device_name,
            .sample_rate   = SAMPLE_RATE,
            .channels      = CHANNELS,
            .period_frames = FRAMES_PER_CHUNK,
        });

        // raw_to_mp3 assumes this rate and channel count, so the mp3 would be garbled if the hardware gave us others
        if (capture.sample_rate() != SAMPLE_RATE || capture.channels() != CHANNELS) {
            throw std::runtime_error("Microphone '" + device_name + "' does not support "
                                     + std::to_string(SAMPLE_RATE) + " Hz stereo capture");
        }

        std::ofstream out_file(filename, std::ios::binary);
        std::vector<int16_t> buffer(FRAMES_PER_CHUNK * CHANNELS);

        const size_t total_frames = static_cast<size_t>(duration_seconds) * SAMPLE_RATE;
        for (size_t recorded = 0; recorded < total_frames;) {
            const auto frames_read = capture.read(buffer.data(), FRAMES_PER_CHUNK);
            if (frames_read < 0) {
                throw std::runtime_error("Failed to record from microphone '" + device_name
                                         + "': " + snd_strerror(static_cast<int>(frames_read)));
            }
            out_file.write(reinterpret_cast<const char*>(buffer.data()),
                           static_cast<std::streamsize>(frames_read * CHANNELS * sizeof(int16_t)));
            recorded += static_cast<size_t>(frames_read);
        }
    }

    void raw_to_mp3(const std::string& input_file, const std::string& output_file) {
        lame_t lame = lame_init();
        lame_set_num_channels(lame, CHANNELS);
        lame_set_in_samplerate(lame, SAMPLE_RATE);
        lame_set_brate(lame, 128);
        lame_set_mode(lame, STEREO);
        lame_set_quality(lame, 2);
        lame_init_params(lame);

        std::vector<short> buffer(FRAMES_PER_CHUNK * CHANNELS);
        std::vector<unsigned char> mp3_buffer(1.25 * FRAMES_PER_CHUNK * CHANNELS + 7200);

        std::ifstream in_file(input_file, std::ios::binary);
        std::ofstream out_file(output_file, std::ios::binary);

        while (!in_file.eof()) {
            in_file.read(reinterpret_cast<char*>(buffer.data()), FRAMES_PER_CHUNK * CHANNELS * 2);
            int bytes_read = in_file.gcount();

            if (bytes_read <= 0) {
                NUClear::log<NUClear::LogLevel::ERROR>("Failed to read from input file");
                break;
            }

            int write_size = lame_encode_buffer_interleaved(lame,
                                                            buffer.data(),
                                                            bytes_read / (2 * CHANNELS),
                                                            mp3_buffer.data(),
                                                            mp3_buffer.size());
            out_file.write(reinterpret_cast<const char*>(mp3_buffer.data()), write_size);
        }

        int flush_size = lame_encode_flush(lame, mp3_buffer.data(), mp3_buffer.size());
        out_file.write(reinterpret_cast<const char*>(mp3_buffer.data()), flush_size);

        in_file.close();
        out_file.close();
        lame_close(lame);
    }

}  // namespace utility::audio
