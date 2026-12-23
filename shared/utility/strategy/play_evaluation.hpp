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
#ifndef UTILITY_STRATEGY_PLAY_EVALUATION_HPP
#define UTILITY_STRATEGY_PLAY_EVALUATION_HPP

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

/// Evaluating what to do with the ball: how likely a pass is to arrive, how good a shot is, how safe a dribble is,
/// and how valuable it is to have the ball somewhere. Used by strategy::PlayBall to choose between shooting, passing
/// and dribbling (and where to dribble), and by purpose::Support to choose where to stand to be passed to.
///
/// The ideas are the ones behind passing teams in the Middle Size and Small Size leagues:
///   - A pass is safe when the ball gets to every point of its path before any opponent can, by some margin of time
///     (the interception-time margin of Keepaway and CMDragons). The ball rolls under a constant deceleration; robots
///     walk at a constant speed after a reaction time. The margin is turned into a probability with a logistic.
///   - A pass also has to be on target: the kick's direction error, spread over the distance, against how far the
///     receiver can reach.
///   - Where the ball is worth having: the shot it would give (how much of the goal mouth the kick's accuracy can
///     hit, falling off with distance) and how far up the field it is. Losing it is worth the same to the other team
///     from their side.
///   - Off the ball, robots stand where a pass would be both safe and valuable (the MSL heat maps: pass reach, goal
///     threat, distance from opponents and from teammates, fused).
///
/// Field frame {f}: x towards our own goal, so the goal we attack is at -x. Metres, seconds, radians.
namespace utility::strategy::evaluation {

    using Vec2 = Eigen::Vector2d;

    struct Model {
        /// The ball's rolling deceleration (m/s^2)
        double rolling_decel = 0.5;
        /// A kicked ball slides before it rolls, and loses speed as it does: it goes on as if kicked at this much of
        /// its speed. (A ball already rolling is not affected)
        double kick_roll = 1.0;
        /// Kick speeds the kick policy can play (m/s), and the speed a pass should arrive at
        double kick_speed_min = 2.0;
        /// @brief The fastest kick the policy can play (m/s)
        double kick_speed_max = 7.0;
        /// @brief The speed a pass should arrive at (m/s)
        double pass_arrival_speed = 1.0;
        /// Shot speed (m/s)
        double shot_speed = 6.0;
        /// Standard deviation of a kick's direction (rad), how far a receiver reaches to a pass that is off standing,
        /// and how fast it walks to meet one after a reaction time (so longer, slower passes can be off by more)
        double kick_direction_sd = 0.17;
        /// @brief How far a standing receiver reaches to a pass that is off (m)
        double receive_reach = 0.6;
        /// @brief How fast a receiver walks to meet a pass (m/s)
        double receiver_speed = 0.3;
        /// @brief How long after the kick it sets off (s)
        double receiver_reaction = 0.5;
        /// Opponents: walking speed (m/s), reaction time after a kick (s), and how close to the ball they must get to
        /// touch it (m)
        double opponent_speed = 0.6;
        /// @brief How long after a kick an opponent sets off (s)
        double opponent_reaction = 0.3;
        /// @brief How near the ball an opponent must get to touch it (m)
        double opponent_reach = 0.35;
        /// Dribbling is judged more carefully: how close an opponent need get to take the ball off a dribble, and how
        /// fast it comes
        double dribble_clearance = 0.5;
        /// @brief How fast an opponent comes at a dribble (m/s)
        double dribble_opponent_speed = 0.6;
        /// The opponent nearest the goal we attack, within keeper_zone of its centre, is its keeper: it reaches
        /// further (dives, stretches) and reacts sooner
        double keeper_zone = 1.5;
        /// @brief How far the keeper reaches (m)
        double keeper_reach = 0.7;
        /// @brief How long after a kick the keeper sets off (s)
        double keeper_reaction = 0.15;
        /// Logistic scale (s) turning an interception-time margin into a probability
        double margin_scale = 0.35;
        /// Spacing (m) of the points along a ball path checked for interceptions
        double path_step = 0.25;
        /// A ball is never played past an opponent nearer its line than this (m), and lane_spread more for every metre
        /// it has rolled, as it may be off line. 0: judged only by who gets to it first
        double lane_clearance = 0.0;
        /// @brief Added to lane_clearance per metre the ball has rolled
        double lane_spread = 0.1;

        /// Through balls: the ball is played into space for a teammate to run on to. How fast it runs (m/s), and how
        /// long after the kick it sets off (s)
        double run_speed = 0.8;
        /// @brief How long after the kick the runner sets off (s)
        double run_reaction = 0.5;
        /// The kick speeds tried (m/s), and how far either side of the teammate (rad)
        double through_speed_min = 2.0;
        /// @brief The fastest through ball tried (m/s)
        double through_speed_max = 4.0;
        /// @brief How far either side of the teammate through balls are tried (rad)
        double through_fan = 1.0;
        /// Where the ball stops has to be this far inside the lines (m), so it stays in play if nobody gets to it
        double through_margin = 0.5;

        /// Position value: shots fall off beyond free_shot_distance over shot_distance_scale (m); the value mixes the
        /// shot with progress up the field by progress_weight
        double free_shot_distance = 4.5;
        /// @brief The distance beyond free_shot_distance over which shots fall off (m)
        double shot_distance_scale = 4.0;
        /// @brief How much progress up the field counts beside the shot
        double progress_weight = 0.3;

        /// Field size (m)
        double field_length = 9.0;
        /// @brief Field width (m)
        double field_width = 6.0;
        /// @brief Goal width (m)
        double goal_width = 2.6;
    };

    // ---------------------------------------------------------------------------------------------------------------
    // Ball and robot motion

    /// Time for a ball kicked at v0 to roll distance s, or infinity if it stops first
    inline double ball_time(double v0, double s, double decel) {
        if (s <= 0.0) {
            return 0.0;
        }
        if (decel <= 0.0) {
            return v0 > 0.0 ? s / v0 : std::numeric_limits<double>::infinity();
        }
        const double disc = v0 * v0 - 2.0 * decel * s;
        return disc < 0.0 ? std::numeric_limits<double>::infinity() : (v0 - std::sqrt(disc)) / decel;
    }

    /// How far a ball kicked at v0 rolls
    inline double roll_distance(double v0, double decel) {
        return decel > 0.0 ? v0 * v0 / (2.0 * decel) : std::numeric_limits<double>::infinity();
    }

    /// Where a ball at p rolling with velocity v is after t seconds, slowing at decel until it stops
    inline Vec2 ball_at(const Vec2& p, const Vec2& v, double t, double decel) {
        const double speed = v.norm();
        if (speed < 1e-6) {
            return p;
        }
        const double t_stop = decel > 0.0 ? speed / decel : std::numeric_limits<double>::infinity();
        const double tt     = std::min(t, t_stop);
        return p + v / speed * (speed * tt - 0.5 * decel * tt * tt);
    }

    /// How soon a robot at r, walking at `speed`, can have the ball (be within `reach` of it): the earliest time the
    /// ball, rolling on and slowing, is somewhere the robot can get to by then. With dribbling and receiving the ball
    /// is ours once we are at it, whichever side we come from, so there is no walking round it to line up a kick.
    inline double ownership_time(const Vec2& r,
                                 const Vec2& ball,
                                 const Vec2& ball_vel,
                                 double speed,
                                 double decel,
                                 double reach   = 0.25,
                                 double horizon = 10.0,
                                 double step    = 0.05) {
        for (double t = 0.0; t <= horizon; t += step) {
            const Vec2 b = ball_at(ball, ball_vel, t, decel);
            if (std::max(0.0, (b - r).norm() - reach) / speed <= t) {
                return t;
            }
        }
        return horizon + std::max(0.0, (ball_at(ball, ball_vel, horizon, decel) - r).norm() - reach) / speed;
    }

    /// The kick speed that gets the ball `distance` away still rolling at `arrival`, within the kick's range
    inline double pass_speed(double distance, const Model& m) {
        return std::clamp(
            std::sqrt(m.pass_arrival_speed * m.pass_arrival_speed + 2.0 * m.rolling_decel * std::max(distance, 0.0))
                / m.kick_roll,
            m.kick_speed_min,
            m.kick_speed_max);
    }

    /// When an opponent at `o` could touch a ball at `p`, from the kick
    inline double opponent_time(const Vec2& o, const Vec2& p, const Model& m) {
        return m.opponent_reaction + std::max(0.0, (p - o).norm() - m.opponent_reach) / m.opponent_speed;
    }

    /// Logistic of a time margin: the chance we get there first
    inline double margin_probability(double margin, const Model& m) {
        return 1.0 / (1.0 + std::exp(-margin / m.margin_scale));
    }

    /// No opponent stands in the way of a ball rolling from `from` to `to` (see Model::lane_clearance)
    inline bool lane_clear(const Vec2& from, const Vec2& to, const std::vector<Vec2>& opponents, const Model& m) {
        const double total = (to - from).norm();
        if (m.lane_clearance <= 0.0 || total < 1e-6) {
            return true;
        }
        const Vec2 dir = (to - from) / total;
        return std::none_of(opponents.begin(), opponents.end(), [&](const Vec2& o) {
            const double along = (o - from).dot(dir);
            if (along <= 0.0 || along > total + m.lane_clearance) {
                return false;
            }
            const double off = std::abs((o - from).x() * dir.y() - (o - from).y() * dir.x());
            return off < m.lane_clearance + m.lane_spread * along;
        });
    }

    /// The smallest time margin by which a ball kicked from `from` towards `to` at v0 beats every opponent to the
    /// points of its path up to `to`. Positive: the ball is there first. Infinity with no opponents.
    inline double interception_margin(const Vec2& from,
                                      const Vec2& to,
                                      double v0,
                                      const std::vector<Vec2>& opponents,
                                      const Model& m) {
        double margin      = std::numeric_limits<double>::infinity();
        const double total = (to - from).norm();
        if (opponents.empty() || total < 1e-6) {
            return margin;
        }
        const Vec2 dir = (to - from) / total;
        if (!lane_clear(from, to, opponents, m)) {
            return -std::numeric_limits<double>::infinity();
        }
        for (double s = m.path_step; s <= total + 1e-9; s += m.path_step) {
            const Vec2 p       = from + dir * std::min(s, total);
            const double t_bal = ball_time(v0 * m.kick_roll, std::min(s, total), m.rolling_decel);
            for (const auto& o : opponents) {
                margin = std::min(margin, opponent_time(o, p, m) - t_bal);
            }
        }
        return margin;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Shots and the value of positions

    /// Probability that a kick aimed at the middle of a target `half_angle` either side lands in it
    inline double on_target(double half_angle, double sd) {
        return std::erf(std::max(half_angle, 0.0) / (sd * std::sqrt(2.0)));
    }

    /// The goal we attack, and its posts
    inline Vec2 goal_centre(const Model& m) {
        return {-m.field_length / 2.0, 0.0};
    }

    /// How good a shot from p is with nobody in the way: the goal mouth within the kick's accuracy, falling off with
    /// distance
    inline double shot_quality(const Vec2& p, const Model& m) {
        const Vec2 g = goal_centre(m);
        const Vec2 left(g.x(), m.goal_width / 2.0);
        const Vec2 right(g.x(), -m.goal_width / 2.0);
        const Vec2 a = left - p, b = right - p;
        // Behind the goal line, or level with it: no angle
        if (p.x() <= g.x() + 0.05) {
            return 0.0;
        }
        const double opening = std::abs(std::atan2(a.x() * b.y() - a.y() * b.x(), a.dot(b)));
        const double d       = (g - p).norm();
        return on_target(opening / 2.0, m.kick_direction_sd)
               * std::exp(-std::max(0.0, d - m.free_shot_distance) / m.shot_distance_scale);
    }

    /// How much having the ball at p is worth to us, from 0 to 1
    inline double position_value(const Vec2& p, const Model& m) {
        const double progress = std::clamp(1.0 - (goal_centre(m) - p).norm() / m.field_length, 0.0, 1.0);
        return (1.0 - m.progress_weight) * shot_quality(p, m) + m.progress_weight * progress;
    }

    /// How much the other team having the ball at p is worth to them: our position value from their side
    inline double loss_cost(const Vec2& p, const Model& m) {
        return position_value(Vec2(-p.x(), -p.y()), m);
    }

    struct Shot {
        /// Where in the goal mouth to aim
        Vec2 aim = Vec2::Zero();
        /// Chance of scoring
        double probability = 0.0;
        /// Fraction of the goal mouth no opponent can block in time
        double open = 0.0;
    };

    /// The best shot from p: the aim in the goal mouth with the most room from blockers, and its chance of scoring
    inline Shot best_shot(const Vec2& p, const std::vector<Vec2>& opponents, const Model& m, double inset = 0.2) {
        const Vec2 g       = goal_centre(m);
        const double half  = std::max(m.goal_width / 2.0 - inset, 0.0);
        constexpr int AIMS = 13;
        int open           = 0;
        double best_margin = -std::numeric_limits<double>::infinity();
        Vec2 best_aim      = g;
        std::vector<bool> clear(AIMS);
        std::vector<double> margins(AIMS);
        // The keeper, if there is one, is judged with its own reach and reaction
        std::vector<Vec2> field_players{};
        std::vector<Vec2> keeper{};
        double keeper_distance = m.keeper_zone;
        for (const auto& o : opponents) {
            const double d = (o - g).norm();
            if (d < keeper_distance) {
                keeper_distance = d;
                keeper          = {o};
            }
        }
        for (const auto& o : opponents) {
            if (keeper.empty() || (o - keeper.front()).norm() > 1e-9) {
                field_players.push_back(o);
            }
        }
        Model keeper_model             = m;
        keeper_model.opponent_reach    = m.keeper_reach;
        keeper_model.opponent_reaction = m.keeper_reaction;
        keeper_model.lane_clearance    = 0.0;
        for (int i = 0; i < AIMS; ++i) {
            const Vec2 aim(g.x(), -half + 2.0 * half * i / (AIMS - 1));
            margins[i] = std::min(interception_margin(p, aim, m.shot_speed, field_players, m),
                                  interception_margin(p, aim, m.shot_speed, keeper, keeper_model));
            clear[i]   = margins[i] > 0.0;
            open += clear[i] ? 1 : 0;
        }
        // Aim at the clear point whose neighbours are clearest, so a kick that strays still goes in. Between points
        // about as clear, the one nearest the middle, furthest from the posts
        constexpr double MIDDLE_PREFERENCE = 0.05;
        for (int i = 0; i < AIMS; ++i) {
            if (!clear[i]) {
                continue;
            }
            const Vec2 aim(g.x(), -half + 2.0 * half * i / (AIMS - 1));
            double score = std::min(margins[i], 2.0) - MIDDLE_PREFERENCE * std::abs(aim.y());
            for (int j : {i - 1, i + 1}) {
                score += j >= 0 && j < AIMS ? std::min(margins[j], 2.0) : -1.0;
            }
            if (score > best_margin) {
                best_margin = score;
                best_aim    = aim;
            }
        }
        Shot shot;
        shot.aim         = best_aim;
        shot.open        = static_cast<double>(open) / AIMS;
        shot.probability = shot_quality(p, m) * shot.open;
        return shot;
    }

    /// How much having the ball at p is worth to us with these opponents about: as position_value, with the shot
    /// they leave open (so a keeper in the way makes getting closer worth less)
    inline double position_value(const Vec2& p, const std::vector<Vec2>& opponents, const Model& m) {
        const double progress = std::clamp(1.0 - (goal_centre(m) - p).norm() / m.field_length, 0.0, 1.0);
        return (1.0 - m.progress_weight) * best_shot(p, opponents, m).probability + m.progress_weight * progress;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Defending our goal

    /// Where the last defender stands: between the ball and the middle of our goal, `depth` out from the goal line, but
    /// always on the goal's side of the ball, `gap` from it (or half way, if the ball is nearer the goal than twice
    /// that)
    inline Vec2 defend_spot(const Vec2& ball, double depth, double gap, const Model& m) {
        const Vec2 g(m.field_length / 2.0, 0.0);
        const Vec2 out    = ball - g;
        const double dist = out.norm();
        if (dist < 1e-3) {
            return g;
        }
        const Vec2 u = out / dist;
        // Distance from the goal along that line at which it is `depth` out. Never, for a ball by the goal line
        const double along = -u.x() > 1e-3 ? depth / -u.x() : std::numeric_limits<double>::infinity();
        return g + u * std::min(along, std::max(dist - gap, dist / 2.0));
    }

    /// Where the goalie stands: on the line from the ball to the middle of our goal, `out` from it, where it covers
    /// more of the goal than on the goal line. No nearer the goal line than `line`, nor the posts than
    /// `post_clearance`, and no more than half way to the ball.
    inline Vec2 goalie_spot(const Vec2& ball, double out, double line, double post_clearance, const Model& m) {
        const Vec2 g(m.field_length / 2.0, 0.0);
        const Vec2 to_ball = ball - g;
        const double dist  = to_ball.norm();
        Vec2 spot          = g;
        if (dist > 1e-3) {
            spot += to_ball / dist * std::min(out, dist / 2.0);
        }
        const double y_max = std::max(m.goal_width / 2.0 - post_clearance, 0.0);
        return {std::min(spot.x(), g.x() - line), std::clamp(spot.y(), -y_max, y_max)};
    }

    /// Where the goalie goes to stop a ball rolling at our goal: the nearest point to it of the ball's path, no nearer
    /// the goal line than `line`. std::nullopt if the ball is not on its way in, slower than min_speed, or would stop
    /// or go wide first (by more than `wide`, as its direction is only roughly known).
    inline std::optional<Vec2> save_spot(const Vec2& goalie,
                                         const Vec2& ball,
                                         const Vec2& velocity,
                                         double line,
                                         const Model& m,
                                         double min_speed = 1.0,
                                         double wide      = 0.4) {
        const double speed = velocity.norm();
        const double to_go = m.field_length / 2.0 - ball.x();
        if (speed < min_speed || velocity.x() < 0.1 * speed || to_go <= line) {
            return std::nullopt;
        }
        const Vec2 dir      = velocity / speed;
        const double length = to_go / dir.x();
        if (std::abs(ball.y() + dir.y() * length) > m.goal_width / 2.0 + wide
            || length > roll_distance(speed, m.rolling_decel)) {
            return std::nullopt;
        }
        const double along = std::clamp((goalie - ball).dot(dir), 0.0, (to_go - line) / dir.x());
        return Vec2(ball + dir * along);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Passes and dribbles

    /// Whether p is on the field, `margin` inside the lines
    inline bool on_field(const Vec2& p, const Model& m, double margin = 0.0) {
        return std::abs(p.x()) <= m.field_length / 2.0 - margin && std::abs(p.y()) <= m.field_width / 2.0 - margin;
    }

    struct Pass {
        /// The kick speed (m/s) and the chance the pass arrives
        double speed = 0.0;
        /// @brief The chance the pass arrives
        double probability = 0.0;
        /// Its parts: on target, and not intercepted
        double accuracy = 0.0;
        /// @brief The chance it is not intercepted
        double safety = 0.0;
    };

    /// A pass from the ball at `from` to a receiver at `to`
    inline Pass evaluate_pass(const Vec2& from, const Vec2& to, const std::vector<Vec2>& opponents, const Model& m) {
        Pass pass;
        const double d = (to - from).norm();
        pass.speed     = pass_speed(d, m);
        // Stops short of the receiver: they have to walk to it, which counts against it like an opponent nearer
        const double short_by = d - roll_distance(pass.speed * m.kick_roll, m.rolling_decel);
        const double lateral  = d * std::tan(m.kick_direction_sd);
        // The receiver walks to meet it while it rolls: the time to it, or until it stops if it stops short
        const double travel = std::min(ball_time(pass.speed * m.kick_roll, d, m.rolling_decel),
                                       pass.speed * m.kick_roll / m.rolling_decel);
        const double reach  = m.receive_reach + m.receiver_speed * std::max(0.0, travel - m.receiver_reaction);
        pass.accuracy       = lateral < 1e-6 ? 1.0 : std::erf(reach / (lateral * std::sqrt(2.0)));
        if (short_by > reach) {
            pass.accuracy *= std::exp(-(short_by - reach));
        }
        pass.safety      = margin_probability(interception_margin(from, to, pass.speed, opponents, m), m);
        pass.probability = pass.accuracy * pass.safety;
        return pass;
    }

    struct Through {
        /// The kick, and where the runner gets to the ball
        Vec2 velocity = Vec2::Zero();
        /// @brief Where the runner gets to the ball (m, field frame)
        Vec2 meet = Vec2::Zero();
        /// When (s after the kick), and the chance it is ours
        double time = 0.0;
        /// @brief The chance the ball is ours
        double probability = 0.0;
        /// @brief What the ball being ours there is worth
        double value = -std::numeric_limits<double>::infinity();
    };

    /// The race for a ball kicked from `from` at `velocity`: how much sooner the runner has it than any opponent (s),
    /// and when. Everyone goes to the earliest point of its path they can reach.
    inline std::pair<double, double> race(const Vec2& from,
                                          const Vec2& velocity,
                                          const Vec2& runner,
                                          const std::vector<Vec2>& opponents,
                                          const Model& m) {
        constexpr double STEP    = 0.1;   // s
        constexpr double HORIZON = 12.0;  // s
        const double speed       = velocity.norm() * m.kick_roll;
        const Vec2 dir           = speed > 1e-6 ? Vec2(velocity.normalized()) : Vec2(Vec2::Zero());
        const double stops       = m.rolling_decel > 0.0 ? speed / m.rolling_decel : HORIZON;
        const auto first         = [&](const Vec2& r, double walk, double reaction, double reach) {
            for (double t = STEP; t < HORIZON; t += STEP) {
                const double tt   = std::min(t, stops);
                const Vec2 b      = from + dir * (speed * tt - 0.5 * m.rolling_decel * tt * tt);
                const double free = reach + walk * std::max(0.0, t - reaction);
                if ((b - r).squaredNorm() <= free * free) {
                    return t;
                }
            }
            return HORIZON;
        };
        const double ours = first(runner, m.run_speed, m.run_reaction, 0.2);
        double theirs     = HORIZON + 5.0;
        for (const auto& o : opponents) {
            theirs = std::min(theirs, first(o, m.opponent_speed, m.opponent_reaction, m.opponent_reach));
        }
        return {theirs - ours, ours};
    }

    /// The best ball to play for a teammate at `mate` to run on to: of a fan of directions about it and a few speeds,
    /// the one worth most, by the chance it gets there first (with the kick's direction error either way) times what
    /// having the ball there is worth, less what losing it costs. It never passes an opponent within lane_clearance.
    /// std::nullopt if none has at least min_probability.
    inline std::optional<Through> best_through(const Vec2& from,
                                               const Vec2& mate,
                                               const std::vector<Vec2>& opponents,
                                               const Model& m,
                                               double min_probability,
                                               double loss_weight,
                                               int fan_steps   = 6,
                                               int speed_steps = 5) {
        const Vec2 to_mate = mate - from;
        const double at    = std::atan2(to_mate.y(), to_mate.x());
        std::optional<Through> best{};
        for (int i = -fan_steps; i <= fan_steps; ++i) {
            const double a = at + m.through_fan * i / std::max(fan_steps, 1);
            const Vec2 dir(std::cos(a), std::sin(a));
            for (int j = 0; j < speed_steps; ++j) {
                const double speed = m.through_speed_min
                                     + (m.through_speed_max - m.through_speed_min) * j / std::max(speed_steps - 1, 1);
                const Vec2 velocity = dir * speed;
                const Vec2 rest     = from + dir * roll_distance(speed * m.kick_roll, m.rolling_decel);
                if (!on_field(rest, m, m.through_margin)) {
                    break;  // harder goes further out
                }
                const auto [margin, time] = race(from, velocity, mate, opponents, m);
                if (margin_probability(margin, m) < min_probability) {
                    continue;
                }
                const Vec2 meet = ball_at(from, velocity * m.kick_roll, time, m.rolling_decel);
                if (!lane_clear(from, meet, opponents, m)) {
                    continue;
                }
                double p = 2.0 * margin_probability(margin, m);
                for (const double off : {-m.kick_direction_sd, m.kick_direction_sd}) {
                    const Vec2 stray(speed * std::cos(a + off), speed * std::sin(a + off));
                    p += margin_probability(race(from, stray, mate, opponents, m).first, m);
                }
                p /= 4.0;
                if (p < min_probability) {
                    continue;
                }
                const double value = p * position_value(meet, opponents, m)
                                     - loss_weight * (1.0 - p) * loss_cost((from + meet) / 2.0, m);
                if (!best || value > best->value) {
                    best = Through{velocity, meet, time, p, value};
                }
            }
        }
        return best;
    }

    /// Whether a ball kicked from `from` towards `to` at `speed` could end up in our own goal if nobody stops it,
    /// kicked up to `spread` (rad) off and a little too hard
    inline bool could_go_in_own_goal(const Vec2& from, const Vec2& to, double speed, double spread, const Model& m) {
        const double line = m.field_length / 2.0 - from.x();
        const double a    = std::atan2(to.y() - from.y(), to.x() - from.x());
        const double low  = std::atan2(-m.goal_width / 2.0 - from.y(), std::max(line, 0.01)) - spread;
        const double high = std::atan2(m.goal_width / 2.0 - from.y(), std::max(line, 0.01)) + spread;
        if (a < low || a > high) {
            return false;
        }
        const double nearest_y = std::clamp(from.y(), -m.goal_width / 2.0, m.goal_width / 2.0);
        return roll_distance(1.3 * speed * m.kick_roll, m.rolling_decel) > std::hypot(line, nearest_y - from.y());
    }

    /// The chance a dribble from `from` to `to` keeps the ball: we walk it there at dribble_speed, and the nearest
    /// opponent has to get there first to take it. Turning the ball that way first takes turn_time (s)
    inline double dribble_safety(const Vec2& from,
                                 const Vec2& to,
                                 double dribble_speed,
                                 const std::vector<Vec2>& opponents,
                                 const Model& m,
                                 double turn_time = 0.0) {
        double margin  = std::numeric_limits<double>::infinity();
        const double d = (to - from).norm();
        // The points along the way, reached at dribble speed
        for (double s = m.path_step; s <= d + 1e-9; s += m.path_step) {
            const Vec2 p      = from + (to - from) * (std::min(s, d) / d);
            const double t_us = turn_time + std::min(s, d) / dribble_speed;
            for (const auto& o : opponents) {
                // An opponent standing in the way takes it: no reaction time when it just has to wait
                margin =
                    std::min(margin,
                             std::max(0.0, (p - o).norm() - m.dribble_clearance) / m.dribble_opponent_speed - t_us);
            }
        }
        return std::isinf(margin) ? 1.0 : margin_probability(margin + 0.5 * m.margin_scale, m);
    }

    /// Where the goalie comes up to while we have the ball, as someone to pass back to
    struct GoalieUp {
        double behind   = 3.0;  ///< this far from the ball, on our goal's side of it (m)
        double furthest = 7.0;  ///< no further from our goal than this, to get back in time (m)
        double fan      = 0.9;  ///< looks this far to either side of the line from the ball to our goal (rad)
        double off_line = 0.3;  ///< what a radian off that line costs, against the chance of the pass arriving
        double room     = 1.5;  ///< an opponent nearer than this (m) counts against a place
    };

    /// The place `up.behind` the ball a pass would most likely get to, near the line to our goal so that it is also in
    /// the way if we lose the ball. std::nullopt if the ball is too near our goal for it to be any use: the goalie
    /// then keeps its goal.
    inline std::optional<Vec2> goalie_up_spot(const Vec2& ball,
                                              const std::vector<Vec2>& opponents,
                                              const GoalieUp& up,
                                              const Model& m) {
        const Vec2 own_goal(m.field_length / 2.0, 0.0);
        const Vec2 back = own_goal - ball;
        if (back.norm() < up.behind + 1.0) {
            return std::nullopt;
        }
        constexpr int STEPS = 4;
        const double middle = std::atan2(back.y(), back.x());
        double best         = -std::numeric_limits<double>::infinity();
        std::optional<Vec2> spot{};
        for (int i = -STEPS; i <= STEPS; ++i) {
            const double off = up.fan * i / STEPS;
            Vec2 p           = ball + Vec2(std::cos(middle + off), std::sin(middle + off)) * up.behind;
            const Vec2 out   = p - own_goal;
            if (out.norm() > up.furthest) {
                p = own_goal + out.normalized() * up.furthest;
            }
            if (!on_field(p, m, 0.6)) {
                continue;
            }
            double room = up.room;
            for (const auto& o : opponents) {
                room = std::min(room, (o - p).norm());
            }
            const double score =
                evaluate_pass(ball, p, opponents, m).probability * room / up.room - up.off_line * std::abs(off);
            if (score > best) {
                best = score;
                spot = p;
            }
        }
        return spot;
    }

}  // namespace utility::strategy::evaluation

#endif  // UTILITY_STRATEGY_PLAY_EVALUATION_HPP
