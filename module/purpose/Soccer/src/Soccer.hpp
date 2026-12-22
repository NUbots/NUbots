/*
 * MIT License
 *
 * Copyright (c) 2023 NUbots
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
#ifndef MODULE_SOCCER_HPP
#define MODULE_SOCCER_HPP

#include <atomic>
#include <cstdint>
#include <nuclear>

#include "extension/Behaviour.hpp"

#include "message/input/GameState.hpp"

namespace module::purpose {

    struct EnableIdle {};
    struct DisableIdle {
        uint64_t generation = 0;
    };

    class Soccer : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief Whether or not to force the robot to ignore GameController and play
            bool force_playing = false;
            /// @brief Delay in seconds before the robot starts playing after button press
            int disable_idle_delay = 0;
            bool operator_start    = false;
            /// @brief Delay in seconds before the robot can start playing after startup
            int startup_delay = 0;
            /// @brief Whether the robot moves in the Booster firmware's soccer mode. False when walking and kicking
            /// run as low-level policies instead (NUSim), which are only obeyed in custom mode
            bool firmware_soccer_mode = true;
            /// @brief Whether fall recovery runs from startup, instead of waiting for the first button press,
            /// unpenalisation or cleared stop. For NUSim, where nobody presses the robot's button
            bool fall_recovery_from_startup = false;
        } cfg;

        /// @brief Idle state of the robot
        std::atomic_bool idle{false};
        bool configured = false;
        std::atomic<uint64_t> resume_generation{0};

        /// @brief Whether a brief stop ("Stop Play") is currently in effect. Used to detect transitions so the
        /// robot ceases all motion when a stop is called and resumes when it is cleared.
        std::atomic_bool stopped{false};

        /// @brief The last observed game phase, used to detect transitions (e.g. leaving READY so the
        /// robot can switch the Booster into soccer/movement mode)
        message::input::GameState::Phase previous_phase = message::input::GameState::Phase::UNKNOWN_PHASE;

        /// @brief A high-level update rate for the director tree
        static constexpr size_t BEHAVIOUR_UPDATE_RATE = 25;

    public:
        /// @brief Called by the powerplant to build and setup the Soccer reactor.
        explicit Soccer(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::purpose

#endif  // MODULE_SOCCER_HPP
