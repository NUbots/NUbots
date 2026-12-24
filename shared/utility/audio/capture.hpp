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

#ifndef UTILITY_AUDIO_CAPTURE_HPP
#define UTILITY_AUDIO_CAPTURE_HPP

#include <alsa/asoundlib.h>
#include <cstdint>
#include <memory>
#include <string>

namespace utility::audio {

    /// @brief Requested settings for an ALSA capture stream. The hardware may pick the nearest values it supports
    struct CaptureSettings {
        /// @brief ALSA device name, e.g. "default" or "hw:0,0"
        std::string device = "default";
        /// @brief Sample rate in Hz
        unsigned int sample_rate = 44100;
        /// @brief Number of interleaved channels
        unsigned int channels = 1;
        /// @brief Frames per period, or 0 to leave it to the hardware
        snd_pcm_uframes_t period_frames = 0;
        /// @brief Open the device so read returns straight away when no audio is waiting
        bool non_blocking = false;
    };

    /// @brief An open ALSA capture stream of interleaved signed 16 bit little-endian samples. Closes the device when
    /// destroyed
    class CaptureStream {
    public:
        /// @brief Open and configure the capture device
        /// @param settings the requested settings, see CaptureSettings
        /// @throws std::runtime_error if the device cannot be opened or configured
        explicit CaptureStream(const CaptureSettings& settings);

        /// @brief Read up to `frames` frames into `buffer`, which must hold `frames * channels()` samples. Recovers
        /// from overruns and returns 0 if no audio was waiting on a non-blocking stream
        /// @return the number of frames read, or a negative ALSA error code if the stream could not be recovered
        snd_pcm_sframes_t read(int16_t* buffer, snd_pcm_uframes_t frames);

        /// @brief The sample rate the hardware actually gave us, in Hz
        [[nodiscard]] unsigned int sample_rate() const {
            return actual_sample_rate;
        }

        /// @brief The number of channels the hardware actually gave us, which may be more than requested
        [[nodiscard]] unsigned int channels() const {
            return actual_channels;
        }

    private:
        /// @brief Closes the PCM handle when the stream is destroyed
        struct Closer {
            /// @brief Closes the PCM handle
            /// @param pcm The handle to close
            void operator()(snd_pcm_t* pcm) const {
                snd_pcm_close(pcm);
            }
        };

        /// @brief The ALSA PCM handle
        std::unique_ptr<snd_pcm_t, Closer> pcm;
        /// @brief Sample rate negotiated with the hardware, in Hz
        unsigned int actual_sample_rate = 0;
        /// @brief Channel count negotiated with the hardware
        unsigned int actual_channels = 0;
    };

    /**
     * @brief Record stereo audio from a microphone for a set duration, saved as raw 16 bit samples
     * @param filename name of the file to save the audio to
     * @param duration_seconds duration of the audio recording in seconds
     * @param device_name ALSA device to record from
     * @throws std::runtime_error if the device cannot be opened, does not support the format raw_to_mp3 expects, or
     * fails while recording
     */
    void record_audio(const std::string& filename, int duration_seconds, const std::string& device_name = "default");

    /**
     * @brief Convert raw audio recorded by record_audio to mp3
     * @param input_file name of the file to read raw audio from
     * @param output_file name of the file to save the mp3 to
     */
    void raw_to_mp3(const std::string& input_file, const std::string& output_file);

}  // namespace utility::audio

#endif  // UTILITY_AUDIO_CAPTURE_HPP
