/*
 * MIT License
 *
 * Copyright (c) 2025 NUbots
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
#include "Soccer.hpp"

#include <fmt/format.h>
#include <string>
#include <vector>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/behaviour/state/MotionPolicyStatus.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/behaviour/state/WalkState.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/input/Buttons.hpp"
#include "message/input/GameEvents.hpp"
#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/input/Whistle.hpp"
#include "message/localisation/Field.hpp"
#include "message/output/Buzzer.hpp"
#include "message/platform/RawSensors.hpp"
#include "message/purpose/FindPurpose.hpp"
#include "message/purpose/Player.hpp"
#include "message/purpose/Purpose.hpp"
#include "message/skill/Look.hpp"
#include "message/skill/Walk.hpp"
#include "message/strategy/FallRecovery.hpp"
#include "message/support/GlobalConfig.hpp"

namespace module::purpose {

    using extension::Configuration;

    using Penalisation   = message::input::GameEvents::Penalisation;
    using Unpenalisation = message::input::GameEvents::Unpenalisation;

    using message::behaviour::state::GetUpPoliciesReady;
    using message::behaviour::state::Stability;
    using message::behaviour::state::WalkPolicyReady;
    using message::behaviour::state::WalkState;
    using message::booster::BoosterMode;
    using message::booster::K1Mode;
    using message::input::ButtonLeftDown;
    using message::input::ButtonLeftUp;
    using message::input::ButtonMiddleDown;
    using message::input::ButtonMiddleUp;
    using message::input::GameEvents;
    using message::input::GameState;
    using message::input::Whistle;
    using message::localisation::ResetFieldLocalisation;
    using message::output::Buzzer;
    using message::platform::ResetWebotsServos;
    using message::purpose::FieldPlayer;
    using message::purpose::FindPurpose;
    using message::purpose::Goalie;
    using message::purpose::Purpose;
    using message::skill::Look;
    using message::skill::Walk;
    using message::strategy::FallRecovery;
    using message::support::GlobalConfig;

    using Phase = message::input::GameState::Phase;

    struct StartSoccer {};

    Soccer::Soccer(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        const auto on_policy_status = [this](const auto& status) {
            if (cfg.operator_start && !status.ready && !idle.exchange(true)) {
                ++resume_generation;
                emit(std::make_unique<EnableIdle>());
            }
        };
        on<Trigger<WalkPolicyReady>, Sync<Soccer>>().then(
            [on_policy_status](const WalkPolicyReady& status) { on_policy_status(status); });
        on<Trigger<GetUpPoliciesReady>, Sync<Soccer>>().then(
            [on_policy_status](const GetUpPoliciesReady& status) { on_policy_status(status); });

        on<Configuration, Sync<Soccer>>("Soccer.yaml").then([this](const Configuration& config) {
            this->log_level                = config["log_level"].as<NUClear::LogLevel>();
            cfg.operator_start             = config["operator_start"].as<bool>(false);
            cfg.force_playing              = config["force_playing"].as<bool>();
            cfg.disable_idle_delay         = config["disable_idle_delay"].as<int>();
            cfg.firmware_soccer_mode       = config["firmware_soccer_mode"].as<bool>();
            cfg.fall_recovery_from_startup = config["fall_recovery_from_startup"].as<bool>();

            if (!configured && cfg.operator_start)
                idle = true;
            configured = true;

            if (cfg.force_playing) {
                emit(std::make_unique<GameState::Phase>(GameState::Phase::PLAYING));
            }
        });

        on<Trigger<Whistle>, With<GameState>>().then([this](const GameState& game_state) {
            log<INFO>("Gamestate is ", game_state.phase);
            if (game_state.phase == Phase::SET && game_state.our_kick_off) {
                log<INFO>("Whistle detected while in SET, starting play");
                emit(std::make_unique<GameState::Phase>(GameState::Phase::PLAYING));
            }
        });

        // Start the Director graph for the soccer scenario!
        on<Startup>().then([this] {
            // At the start of the program, we should be standing, so put the Booster into prep mode
            emit(std::make_unique<BoosterMode>(K1Mode::PREP));
            // Without these emits, modules that need a Stability and WalkState messages may not run
            emit(std::make_unique<Stability>(Stability::UNKNOWN));
            emit(std::make_unique<WalkState>(WalkState::State::STOPPED));
            // Stand idle
            if (cfg.operator_start) {
                idle = true;
            }
            else {
                emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 0);
            }
            // Idle look forward if the head isn't doing anything else
            emit<Task>(std::make_unique<Look>(Eigen::Vector3d::UnitX(), true), 0);
            // In NUSim there is no button press to start fall recovery, so start it ourselves. Not straight away: until
            // the first sensor readings arrive the torso looks fallen, and getting up from standing knocks the robot
            // over
            if (cfg.fall_recovery_from_startup) {
                emit<Scope::DELAY>(std::make_unique<StartSoccer>(), std::chrono::seconds(10));
            }
        });

        on<Trigger<StartSoccer>, With<GameState>>().then([this](const GameState& game_state) {
            if (idle || game_state.stopped)
                return;

            // If we are penalised at startup (eg the binary restarted mid-penalty), stand still until the
            // GameController unpenalises us. The Penalisation event may have fired during the startup delay,
            // before the FindPurpose task existed, so it cannot be relied on to stop us here.
            if (!cfg.force_playing && game_state.self.penalty_reason != GameState::PenaltyReason::UNPENALISED) {
                log<INFO>("Penalised at startup, waiting for unpenalisation before playing");
                return;
            }

            emit<Task>(std::make_unique<FallRecovery>(), 2);
            // This emit starts the tree to play soccer
            emit<Task>(std::make_unique<FindPurpose>(), 1);
        });

        // Keep FindPurpose active during game phases (READY, SET, PLAYING)
        on<Every<BEHAVIOUR_UPDATE_RATE, Per<std::chrono::seconds>>, With<GameState>>().then(
            [this](const GameState& game_state) {
                // Maintain FindPurpose task during active game phases, unless a brief stop is in effect
                // or we are penalised, otherwise this loop would re-add the task the moment the
                // Penalisation handler removes it and the robot would play on while penalised
                if (!cfg.force_playing && !idle && !game_state.stopped
                    && game_state.self.penalty_reason == GameState::PenaltyReason::UNPENALISED
                    && (game_state.phase == GameState::Phase::READY || game_state.phase == GameState::Phase::SET
                        || game_state.phase == GameState::Phase::PLAYING)) {
                    emit<Task>(std::make_unique<FindPurpose>(), 1);
                }
            });

        // Track game phase transitions to drive the Booster movement mode. The robot stands in prep
        // mode until it leaves the READY phase, at which point it needs to move so we switch to soccer.
        on<Trigger<GameState>>().then([this](const GameState& game_state) {
            if ((!cfg.operator_start
                 || (!idle && !game_state.stopped
                     && game_state.self.penalty_reason == GameState::PenaltyReason::UNPENALISED))
                && previous_phase == GameState::Phase::READY && game_state.phase != GameState::Phase::READY) {
                emit(std::make_unique<BoosterMode>(cfg.firmware_soccer_mode ? K1Mode::SOCCER : K1Mode::CUSTOM));
            }
            previous_phase = game_state.phase;

            // Handle a brief stop ("Stop Play"). RoboCup rules require the robot to cease ALL motion
            // immediately and remain still as if in the SET state, with no locomotion permitted - not even
            // getting up. Play resumes in the same state (ball and robots stay in place), so localisation is
            // deliberately NOT reset.
            if (game_state.stopped != stopped) {
                stopped = game_state.stopped;
                if (stopped) {
                    log<INFO>("Brief stop called: standing still");
                    // Tear down the behaviour tree, including fall recovery so the robot does not get up,
                    // and fall back to the low-priority idle stand so the robot stays still in place.
                    emit<Task>(std::unique_ptr<FindPurpose>(nullptr));
                    emit<Task>(std::unique_ptr<FallRecovery>(nullptr));
                    emit(std::make_unique<Stability>(Stability::UNKNOWN));
                }
                // Resume play in the same state, unless paused (idle) or penalised
                else if (!idle && game_state.self.penalty_reason == GameState::PenaltyReason::UNPENALISED) {
                    log<INFO>("Brief stop cleared: resuming play");
                    if (cfg.operator_start) {
                        emit(std::make_unique<BoosterMode>(K1Mode::CUSTOM));
                        emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 0);
                    }
                    emit<Task>(std::make_unique<FindPurpose>(), 1);
                    emit<Task>(std::make_unique<FallRecovery>(), 2);
                }
            }
        });

        on<Provide<FindPurpose>, Every<BEHAVIOUR_UPDATE_RATE, Per<std::chrono::seconds>>, With<GameState>>().then(
            [this](const GameState& game_state) {
                if (game_state.self.goalie) {
                    log<DEBUG>("Playing as a goalie");
                    emit<Task>(std::make_unique<Goalie>());
                }
                else {
                    log<DEBUG>("Playing as a field player");
                    emit<Task>(std::make_unique<FieldPlayer>());
                }
            });

        on<Trigger<Penalisation>, With<GlobalConfig>, With<GameState>>().then(
            [this](const Penalisation& self_penalisation,
                   const GlobalConfig& global_config,
                   const GameState& game_state) {
                // If the robot is penalised, it must stand still
                if (!cfg.force_playing && self_penalisation.context == GameEvents::Context::SELF) {
                    // Once penalised the robot is not allowed to move in any fashion (RoboCup rules
                    // §12.2), so return the Booster to prep (standing) mode regardless of the reason
                    emit(std::make_unique<BoosterMode>(K1Mode::PREP));
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   message::purpose::SoccerPosition::UNKNOWN,
                                                   false,
                                                   false,
                                                   game_state.team.team_colour));
                    emit(std::make_unique<ResetWebotsServos>());
                    emit(std::make_unique<Stability>(Stability::UNKNOWN));
                    emit(std::make_unique<ResetFieldLocalisation>());
                    emit<Task>(std::unique_ptr<FindPurpose>(nullptr));
                    emit<Task>(std::unique_ptr<FallRecovery>(nullptr));
                }
            });

        on<Trigger<Unpenalisation>>().then([this](const Unpenalisation& self_unpenalisation) {
            // If the robot is unpenalised, stop standing still and find its purpose
            if (!cfg.force_playing && !idle && self_unpenalisation.context == GameEvents::Context::SELF) {
                // The robot autonomously re-enters the game, so it needs to move again: back to soccer
                emit(std::make_unique<BoosterMode>(cfg.firmware_soccer_mode ? K1Mode::SOCCER : K1Mode::CUSTOM));
                // If a brief stop is in effect, stay still - the stop-clear handler resumes play instead
                if (!stopped) {
                    if (cfg.operator_start)
                        emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 0);
                    emit<Task>(std::make_unique<FindPurpose>(), 1);
                    emit<Task>(std::make_unique<FallRecovery>(), 2);
                }
            }
        });

        // Left button pauses the soccer scenario
        on<Trigger<ButtonLeftDown>>().then([this] {
            emit<Scope::INLINE>(std::make_unique<ResetFieldLocalisation>());
            ++resume_generation;
            idle = true;
            emit<Scope::INLINE>(std::make_unique<EnableIdle>());
            emit<Scope::INLINE>(std::make_unique<Buzzer>(1000));
        });

        on<Trigger<ButtonLeftUp>>().then([this] { emit<Scope::INLINE>(std::make_unique<Buzzer>(0)); });

        on<Trigger<EnableIdle>>().then([this] {
            // Stop all tasks and stand still
            if (cfg.operator_start) {
                // Keep the zero-velocity Walk task controlling balance while the SDK settles into PREP.
                emit(std::make_unique<BoosterMode>(K1Mode::PREP));
            }
            emit<Task>(std::unique_ptr<FindPurpose>(nullptr));
            emit<Task>(std::unique_ptr<FallRecovery>(nullptr));
            emit(std::make_unique<Stability>(Stability::UNKNOWN));
            log<INFO>("Idle mode enabled");
        });

        // Middle button resumes the soccer scenario
        on<Trigger<ButtonMiddleDown>>().then([this] {
            emit<Scope::INLINE>(std::make_unique<ResetFieldLocalisation>());
            // Restart the Director graph for the soccer scenario after a delay
            auto resume        = std::make_unique<DisableIdle>();
            resume->generation = ++resume_generation;
            emit<Scope::DELAY>(std::move(resume), std::chrono::seconds(cfg.disable_idle_delay));
            emit<Scope::INLINE>(std::make_unique<Buzzer>(1000));
            if (!cfg.operator_start)
                idle = false;
        });

        on<Trigger<ButtonMiddleUp>>().then([this] { emit<Scope::INLINE>(std::make_unique<Buzzer>(0)); });

        on<Trigger<DisableIdle>,
           With<GameState>,
           Optional<With<WalkPolicyReady>>,
           Optional<With<GetUpPoliciesReady>>,
           Sync<Soccer>>()
            .then([this](const DisableIdle& request,
                         const GameState& game_state,
                         const std::shared_ptr<const WalkPolicyReady>& walk,
                         const std::shared_ptr<const GetUpPoliciesReady>& getup) {
                if (request.generation != resume_generation)
                    return;
                if (cfg.operator_start && (!walk || !walk->ready || !getup || !getup->ready)) {
                    log<ERROR>("Start refused: both walk and get-up policies must be loaded");
                    return;
                }
                idle = false;
                // If the robot is not idle nor penalised, restart the Director graph for the soccer scenario!
                if (!idle && !game_state.stopped
                    && game_state.self.penalty_reason == GameState::PenaltyReason::UNPENALISED) {
                    if (cfg.operator_start) {
                        emit(std::make_unique<BoosterMode>(K1Mode::CUSTOM));
                        emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 0);
                    }
                    emit<Task>(std::make_unique<FindPurpose>(), 1);
                    emit<Task>(std::make_unique<FallRecovery>(), 2);
                    log<INFO>("Idle mode disabled");
                }
            });
    }

}  // namespace module::purpose
