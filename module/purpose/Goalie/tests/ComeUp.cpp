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
#include <catch2/catch_test_macros.hpp>
#include <memory>
#include <nuclear>
#include <string>
#include <vector>

#include "Director.hpp"
#include "Goalie.hpp"

#include "extension/Behaviour.hpp"
#include "extension/FileWatch.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/planning/LookAround.hpp"
#include "message/purpose/Player.hpp"
#include "message/strategy/LookAtFeature.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

namespace {

    using ::extension::FileWatch;
    using ::extension::FileWatchRequest;
    using message::actuation::Head;
    using message::input::GameState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robot;
    using message::localisation::Robots;
    using message::planning::LookAround;
    using message::purpose::Attack;
    using message::strategy::LookAtBall;
    using message::strategy::WalkToFieldPosition;
    using message::support::FieldDescription;
    using message::support::GlobalConfig;
    using GoalieTask = message::purpose::Goalie;

    constexpr unsigned int GOALIE_ID   = 2;
    constexpr unsigned int TEAMMATE_ID = 1;
    constexpr double FIELD_LENGTH      = 14.0;

    /// @brief What the goalie asked for, one entry per change
    std::vector<std::string> events;

    /// @brief Loads configuration files as extension::FileWatcher does while modules are being installed
    class Installer : public NUClear::Reactor {
    public:
        explicit Installer(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {
            on<Trigger<FileWatchRequest>, Inline>().then([](const FileWatchRequest& request) {
                FileWatch watch{request.path, FileWatch::NO_OP};
                FileWatch::FileWatchStore::value = &watch;
                auto task                        = request.reaction->get_task();
                FileWatch::FileWatchStore::value = nullptr;
                if (task) {
                    task->run();
                }
            });
        }
    };

    /// @brief Plays the part of the rest of the robot: a still ball in the middle of the field with a teammate behind
    /// it, and the goalie in its goal
    class Match : public ::extension::behaviour::BehaviourReactor {
    public:
        explicit Match(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {
            on<Provide<WalkToFieldPosition>>().then([](const WalkToFieldPosition& walk) {
                // In goal is within 1.5 m of the goal line, which is at x = 7 m
                note(walk.Hfd.translation().x() > FIELD_LENGTH / 2.0 - 1.5 ? "in goal" : "come up");
            });
            // The ball skills move the head themselves, so playing the ball has to win it from the looks
            on<Provide<Attack>, Needs<Head>>().then([] { note("play the ball"); });
            // Asked for along with the walk, which only runs if these can too
            on<Provide<LookAround>>().then([this] { emit<Task>(std::make_unique<Head>()); });
            on<Provide<LookAtBall>>().then([this] { emit<Task>(std::make_unique<Head>()); });
            on<Provide<Head>>().then([] {});

            // One step each time everything has settled
            on<Idle<>>().then([this] {
                constexpr auto LATER = std::chrono::seconds(20);
                switch (step++) {
                    case 0: play(false, 0, true); break;
                    case 1: play(true, 0); break;
                    case 2: play(true, GOALIE_ID); break;
                    case 3: play(false, 0); break;  // the pass is on its way
                    case 4: travel(LATER); break;
                    case 5: play(false, 0); break;
                    default: powerplant.shutdown(); break;
                }
            });
        }

    private:
        /// @brief Add an event, if it isn't the same as the last
        static void note(const std::string& event) {
            if (events.empty() || events.back() != event) {
                events.push_back(event);
            }
        }

        /// @brief Skip ahead in time
        void travel(const NUClear::clock::duration& by) {
            emit<Scope::INLINE>(
                std::make_unique<NUClear::message::TimeTravel>(NUClear::clock::now() + by,
                                                               1.0,
                                                               NUClear::message::TimeTravel::Action::ABSOLUTE));
        }

        /// @brief Update what the goalie knows and ask it to play again
        /// @param has_ball Whether the teammate says it has the ball
        /// @param pass_target Who the teammate says it is passing to (0: nobody)
        /// @param start Whether the game is starting, so what does not change has to be sent too
        void play(bool has_ball, unsigned int pass_target, bool start = false) {
            if (start) {
                auto global       = std::make_unique<GlobalConfig>();
                global->player_id = GOALIE_ID;
                emit<Scope::INLINE>(global);

                auto fd                         = std::make_unique<FieldDescription>();
                fd->dimensions.field_length     = FIELD_LENGTH;
                fd->dimensions.field_width      = 9.0;
                fd->dimensions.goal_width       = 2.5;
                fd->dimensions.goal_area_length = 1.0;
                fd->dimensions.goal_area_width  = 4.0;
                emit<Scope::INLINE>(fd);

                auto field       = std::make_unique<Field>();
                field->Hfw       = Eigen::Isometry3d::Identity();
                field->localised = true;
                emit<Scope::INLINE>(field);

                // The goalie is in its goal
                auto sensors          = std::make_unique<Sensors>();
                Eigen::Isometry3d Hwr = Eigen::Isometry3d::Identity();
                Hwr.translation().x() = 6.0;
                sensors->Hrw          = Hwr.inverse();
                emit<Scope::INLINE>(sensors);

                auto game_state   = std::make_unique<GameState>();
                game_state->phase = GameState::Phase::PLAYING;
                game_state->mode  = GameState::Mode::NORMAL;
                emit<Scope::INLINE>(game_state);
                emit<Scope::INLINE>(std::make_unique<GameState::Phase>(GameState::Phase::PLAYING));
            }

            auto ball  = std::make_unique<Ball>();
            ball->rBWw = Eigen::Vector3d::Zero();
            emit<Scope::INLINE>(ball);

            Robot teammate{};
            teammate.teammate            = true;
            teammate.rRWw                = Eigen::Vector3d(0.3, 0.0, 0.0);
            teammate.purpose.player_id   = TEAMMATE_ID;
            teammate.purpose.active      = true;
            teammate.purpose.has_ball    = has_ball;
            teammate.purpose.pass_target = pass_target;
            auto robots                  = std::make_unique<Robots>();
            robots->robots.push_back(teammate);
            emit<Scope::INLINE>(robots);

            emit<Task>(std::make_unique<GoalieTask>());
        }

        /// @brief The step the test is up to
        int step = 0;
    };

}  // namespace

TEST_CASE("The goalie comes up while a teammate has the ball, plays a pass to it, and goes back", "[Goalie]") {
    NUClear::Configuration config;
    config.default_pool_concurrency = 1;
    NUClear::PowerPlant powerplant(config);
    powerplant.install<NUClear::extension::ChronoController>();
    powerplant.install<module::extension::Director>();
    powerplant.install<Installer>();
    powerplant.install<module::purpose::Goalie>();
    powerplant.install<Match>();
    powerplant.start();

    CHECK(events == std::vector<std::string>{"in goal", "come up", "play the ball", "in goal"});
}
