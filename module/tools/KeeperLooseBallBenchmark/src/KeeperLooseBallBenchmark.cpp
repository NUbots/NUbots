#include "KeeperLooseBallBenchmark.hpp"

#include <cmath>
#include <fmt/format.h>

#include "extension/Configuration.hpp"

#include "message/behaviour/state/Stability.hpp"
#include "message/behaviour/state/WalkState.hpp"
#include "message/input/GameState.hpp"
#include "message/input/NUSimBallCommand.hpp"
#include "message/purpose/Player.hpp"
#include "message/skill/Look.hpp"
#include "message/skill/Walk.hpp"
#include "message/strategy/FallRecovery.hpp"

namespace module::tools {

    using extension::Configuration;
    using message::behaviour::state::Stability;
    using message::behaviour::state::WalkState;
    using message::input::GameState;
    using message::input::NUSimBallCommand;
    using message::input::NUSimGroundTruthState;
    using message::skill::Look;
    using message::skill::Walk;
    using message::strategy::FallRecovery;
    using GoalieTask = message::purpose::Goalie;

    KeeperLooseBallBenchmark::KeeperLooseBallBenchmark(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("KeeperLooseBallBenchmark.yaml").then([this](const Configuration& config) {
            log_level              = config["log_level"].as<NUClear::LogLevel>();
            cfg.goal_x             = config["goal_x"].as<double>();
            cfg.goal_half_width    = config["goal_half_width"].as<double>();
            cfg.ball_radius        = config["ball_radius"].as<double>();
            cfg.area_depth         = config["area_depth"].as<double>();
            cfg.area_half_width    = config["area_half_width"].as<double>();
            cfg.rolling_resistance = config["rolling_resistance"].as<double>();
            cfg.max_time           = config["max_time"].as<double>();
            cfg.settle_time        = config["settle_time"].as<double>();
            cfg.fallen_height      = config["fallen_height"].as<double>();
            cfg.repeats            = config["repeats"].as<int>();
            cfg.csv_path           = config["csv_path"].as<std::string>();
            cfg.scenarios.clear();
            for (const auto& s : config["scenarios"].config) {
                cfg.scenarios.push_back({s["name"].as<std::string>(),
                                         Eigen::Vector2d(s["start"][0].as<double>(), s["start"][1].as<double>()),
                                         Eigen::Vector2d(s["stop"][0].as<double>(), s["stop"][1].as<double>())});
            }
        });

        on<Startup>().then([this] {
            // As Soccer does for a goalie in PLAYING, without a GameController
            emit(std::make_unique<Stability>(Stability::UNKNOWN));
            emit(std::make_unique<WalkState>(WalkState::State::STOPPED));
            emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()), 0);
            emit<Task>(std::make_unique<Look>(Eigen::Vector3d::UnitX(), true), 0);
            auto game_state   = std::make_unique<GameState>();
            game_state->phase = GameState::Phase::PLAYING;
            game_state->mode  = GameState::Mode::NORMAL;
            game_state->self.goalie = true;
            emit(game_state);
            emit(std::make_unique<GameState::Phase>(GameState::Phase::PLAYING));
            emit<Task>(std::make_unique<FallRecovery>(), 2);
            csv.open(cfg.csv_path);
            csv << "trial,scenario,start_x,start_y,stop_x,stop_y,rest_x,rest_y,outcome,t,fell,min_keeper_ball,ball_x,"
                   "ball_y\n";
            phase_since = NUClear::clock::now();
        });

        // Re-evaluate the goalie as Soccer's FindPurpose does
        on<Every<10, Per<std::chrono::seconds>>>().then([this] { emit<Task>(std::make_unique<GoalieTask>(), 1); });

        on<Trigger<NUSimGroundTruthState>, Single>().then([this](const NUSimGroundTruthState& gt) {
            if (!gt.ball_fresh || !gt.robot_fresh || phase == Phase::DONE) {
                return;
            }
            const auto now           = NUClear::clock::now();
            const double t           = std::chrono::duration<double>(now - phase_since).count();
            const Eigen::Vector2d b  = gt.rBSs.head<2>();
            const Eigen::Vector2d vb = gt.vBs.head<2>();
            const Eigen::Vector2d k  = gt.Hst.translation().head<2>();
            const bool down          = gt.Hst.translation().z() < cfg.fallen_height;
            const int n_trials       = cfg.repeats * int(cfg.scenarios.size());

            switch (phase) {
                case Phase::WAIT_START:
                    if (t > 10.0 && !down) {
                        phase       = Phase::SETTLE;
                        phase_since = now;
                    }
                    break;
                case Phase::SETTLE: {
                    // Park the ball far up the field, and let the keeper get back into goal
                    if (t < 0.1) {
                        auto cmd      = std::make_unique<NUSimBallCommand>();
                        cmd->frame    = NUSimBallCommand::Frame::WORLD;
                        cmd->position = Eigen::Vector3d(cfg.goal_x + 6.0, 0.0, -1.0);
                        cmd->velocity = Eigen::Vector3d::Zero();
                        emit(cmd);
                    }
                    const bool home = k.x() < cfg.goal_x + 1.0 && std::abs(k.y()) < 0.8 && !down;
                    if (t > 4.0 && (home || t > cfg.settle_time)) {
                        if (trial >= n_trials) {
                            phase = Phase::DONE;
                            log<INFO>(fmt::format("LOOSE BENCHMARK DONE: {} trials: {} cleared, {} own goals, {} left in "
                                                  "the area; {} with a fall",
                                                  n_trials,
                                                  n_cleared,
                                                  n_own_goal,
                                                  n_left,
                                                  n_falls));
                            csv.flush();
                            break;
                        }
                        current = cfg.scenarios[trial % cfg.scenarios.size()];
                        ++trial;
                        auto cmd      = std::make_unique<NUSimBallCommand>();
                        cmd->frame    = NUSimBallCommand::Frame::WORLD;
                        cmd->position = Eigen::Vector3d(cfg.goal_x + current.start.x(), current.start.y(), -1.0);
                        cmd->velocity = Eigen::Vector3d::Zero();
                        emit(cmd);
                        fell            = false;
                        rested          = false;
                        min_keeper_ball = 1e9;
                        phase           = Phase::PLACED;
                        phase_since     = now;
                        log<INFO>(fmt::format("LOOSE {} {}: ball from ({:.2f}, {:.2f}) to ({:.2f}, {:.2f}) from the goal "
                                              "line; keeper at ({:.2f}, {:.2f})",
                                              trial,
                                              current.name,
                                              current.start.x(),
                                              current.start.y(),
                                              current.stop.x(),
                                              current.stop.y(),
                                              k.x() - cfg.goal_x,
                                              k.y()));
                    }
                    break;
                }
                case Phase::PLACED:
                    // Let the keeper see it, then roll it so it comes to rest at the stop spot
                    if (t > 1.0) {
                        const Eigen::Vector2d d = current.stop - current.start;
                        const double v0         = std::sqrt(2.0 * cfg.rolling_resistance * 9.81 * d.norm());
                        auto cmd                = std::make_unique<NUSimBallCommand>();
                        cmd->frame              = NUSimBallCommand::Frame::WORLD;
                        cmd->position = Eigen::Vector3d(cfg.goal_x + current.start.x(), current.start.y(), -1.0);
                        cmd->velocity = Eigen::Vector3d(d.normalized().x() * v0, d.normalized().y() * v0, 0.0);
                        cmd->rolling  = true;
                        emit(cmd);
                        phase       = Phase::LIVE;
                        phase_since = now;
                    }
                    break;
                case Phase::LIVE: {
                    fell            = fell || down;
                    min_keeper_ball = std::min(min_keeper_ball, (k - b).norm());
                    if (!rested && t > 0.5 && vb.norm() < 0.05) {
                        rested    = true;
                        rest_spot = b;
                    }
                    const double bx = b.x() - cfg.goal_x;
                    if (bx < -cfg.ball_radius && std::abs(b.y()) < cfg.goal_half_width) {
                        finish("own_goal", b, t);
                    }
                    else if (bx > cfg.area_depth || std::abs(b.y()) > cfg.area_half_width || bx < -cfg.ball_radius) {
                        finish("cleared", b, t);
                    }
                    else if (t > cfg.max_time) {
                        finish("left", b, t);
                    }
                    break;
                }
                default: break;
            }
        });
    }

    void KeeperLooseBallBenchmark::finish(const std::string& outcome, const Eigen::Vector2d& ball, double t) {
        n_cleared += outcome == "cleared";
        n_own_goal += outcome == "own_goal";
        n_left += outcome == "left";
        n_falls += fell;
        csv << fmt::format("{},{},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{},{:.1f},{},{:.2f},{:.2f},{:.2f}\n",
                           trial,
                           current.name,
                           current.start.x(),
                           current.start.y(),
                           current.stop.x(),
                           current.stop.y(),
                           rested ? rest_spot.x() - cfg.goal_x : NAN,
                           rested ? rest_spot.y() : NAN,
                           outcome,
                           t,
                           int(fell),
                           min_keeper_ball,
                           ball.x() - cfg.goal_x,
                           ball.y());
        csv.flush();
        log<INFO>(fmt::format("LOOSE {} {}: {} after {:.1f} s{} | totals: {} cleared, {} own goals, {} left",
                              trial,
                              current.name,
                              outcome,
                              t,
                              fell ? " (FELL)" : "",
                              n_cleared,
                              n_own_goal,
                              n_left));
        phase       = Phase::SETTLE;
        phase_since = NUClear::clock::now();
    }

}  // namespace module::tools
