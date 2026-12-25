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
#ifndef MODULE_SUPPORT_LOGGING_DATAPLAYBACK_HPP
#define MODULE_SUPPORT_LOGGING_DATAPLAYBACK_HPP

#include <fstream>
#include <memory>
#include <nuclear>

namespace module::support::logging {

    /// @brief Plays back .nbs files as if they were happening in real time
    class DataPlayback : public NUClear::Reactor {
    private:
        // FILE FORMAT
        // TYPE       DATA
        // char[3]    RADIATION SYMBOL {{ 0xE2, 0x98, 0xA2 }}
        // uint32_t   SIZE OF NEXT PACKET
        // uint64_t   TIMESTAMP DATA WAS EMITTED IN MICROSECONDS
        // uint64_t   DATA TYPE HASH

        /// @brief Decodes and emits one message type from the file
        struct Player {
            /// @brief Queues this message to be emitted at the given time
            std::function<void(const NUClear::clock::time_point&, const std::vector<uint8_t>&)> emit;
            /// @brief Whether this message type should be played back
            bool enabled = false;
        };

        /// @brief Registers a player for a message type, which can then be enabled in configuration
        /// @tparam T The message type to play back
        template <typename T>
        void add_player() {
            uint64_t hash = NUClear::util::serialise::Serialise<T>::hash();
            Player p;
            p.emit = [this](const NUClear::clock::time_point& emit_time, const std::vector<uint8_t>& payload) {
                // Deserialise our type
                auto msg = std::make_unique<T>(NUClear::util::serialise::Serialise<T>::deserialise(payload));

                // Emit it after the delay
                emit<Scope::DELAY>(msg, emit_time - NUClear::clock::now());
            };

            // Default to not emitting this type
            p.enabled = false;

            // Add to our players list
            players.insert(std::make_pair(hash, p));
        }

    public:
        /// @brief Called by the powerplant to build and setup the DataPlayback reactor.
        explicit DataPlayback(std::unique_ptr<NUClear::Environment> environment);

    private:
        /// @brief Register the functions that will decode and emit the message types
        void register_players();

        /// @brief The players for each message type, keyed by the message type's hash
        std::map<uint64_t, Player> players;

        /// @brief The reaction that queues up messages to emit, ahead of time
        ReactionHandle playback_handle;

        /// @brief The file being read
        std::unique_ptr<std::ifstream> input_file;

        /// @brief The files to play, in order
        std::vector<std::string> files;

        /// @brief Index of the file being played
        int file_index = 0;

        /// @brief Timestamp of the first message in the file
        std::chrono::microseconds first_timecode{};

        /// @brief How far ahead of time to queue messages for
        std::chrono::milliseconds buffer_time{};

        /// @brief When playback of this file started
        NUClear::clock::time_point start_time;

        /// @brief When the last queued message will be emitted
        NUClear::clock::time_point last_emit_time;

        /// @brief Whether to stop, loop or shut down once all of the files have been played
        enum { SHUTDOWN_ON_END, STOP_ON_END, LOOP_ON_END } on_end = STOP_ON_END;
    };

}  // namespace module::support::logging

#endif  // MODULE_SUPPORT_LOGGING_DATAPLAYBACK_HPP
