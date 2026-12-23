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
#ifndef MODULE_PURPOSE_SUPPORT_POSITIONS_HPP
#define MODULE_PURPOSE_SUPPORT_POSITIONS_HPP

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <utility>
#include <vector>

#include "utility/strategy/play_evaluation.hpp"

/// Where the supporting players stand in open play.
///
/// When we have the ball they offer a pass up the field. They start from spots ahead of the ball towards the goal we
/// attack and out to either side, at passing distance, which move with the ball. Each robot then moves its own spot to
/// where a pass would do the most good, as the Middle Size League's heat maps do: within `search_radius` of the spot it
/// scores points by the chance a pass from the ball would get there past the opponents, times what having the ball
/// there is worth (utility/strategy/play_evaluation.hpp), plus room from the nearest opponent, less crowding of
/// teammates and the distance from the spot (which keeps the shape and stops the spot jumping about).
///
/// When the opponents have the ball they block its passes instead: each stands in the way of a pass to the opponent it
/// would hurt the most to let have the ball.
///
/// Every robot works out the same spots and the same sharing out of them from the shared positions, so our robots
/// spread out without talking about it. Teammates that do something else, such as another team's robots, are kept clear
/// of.
///
/// Field frame {f}: x towards our own goal, so the goal we attack is at -x.
namespace module::purpose::positions {

    using Vec2 = Eigen::Vector2d;

    struct Config {
        /// How far ahead of the ball (towards the goal we attack) and out to the side the two forward spots are (m)
        double ahead = 2.5;
        /// @brief How far out to the side of the ball the two forward spots are (m)
        double wide = 2.2;
        /// Spots are kept this far inside the touchlines and goal lines (m)
        double field_margin = 0.6;
        /// ...and this far outside the goal area we attack (m)
        double goal_area_margin = 0.4;
        /// ...and at least this far from the ball (m)
        double min_ball_distance = 1.5;

        /// Moving the spot to a better one: searched within search_radius every search_step (m; 0 radius: the spots
        /// as they are). Scored by pass value (chance of arriving times value there), plus space_weight times the
        /// room from the nearest opponent up to space_range, less crowd_weight for the nearest teammate or its
        /// spot within crowd_range (falling off linearly), less anchor_weight per metre from the spot.
        double search_radius = 1.5;
        /// @brief Spacing of the places searched (m)
        double search_step = 0.25;
        /// @brief Added to the score per metre of room from the nearest opponent
        double space_weight = 0.15;
        /// @brief Room beyond this counts for no more (m)
        double space_range = 2.0;
        /// @brief Taken off the score for a teammate, or its spot, in the same place
        double crowd_weight = 0.3;
        /// @brief How far away a teammate has to be to take nothing off (m)
        double crowd_range = 2.0;
        /// @brief Taken off the score per metre from the original spot
        double anchor_weight = 0.08;
        /// What a through ball from the ball for a robot there to run on to is worth, against a pass to its feet: the
        /// better of the two counts. 0: only passes to feet
        double through_weight = 0.0;
        /// No nearer an opponent than this (m), where standing would mean bumping into them. 0: anywhere
        double opponent_clearance = 0.0;

        /// Blocking passes: stand block_distance (m) in front of the opponent that could be passed to, on the line from
        /// the ball. Opponents more than block_behind (m) further from our goal than the ball are left alone. Which
        /// ones to block is by how much them having the ball would hurt us, less block_walk_weight per metre the
        /// nearest supporter has to walk (which also stops it changing its mind on the way).
        double block_distance = 1.0;
        /// @brief How much further from our goal than the ball an opponent can be and still be blocked (m)
        double block_behind = 1.0;
        /// @brief Taken off what blocking an opponent is worth per metre the nearest supporter walks to it
        double block_walk_weight = 0.05;
        /// With nobody left to block: this fraction of the way from the ball to our goal, block_cover_offset (m) to
        /// either side of the line, to leave the line itself to the defender
        double block_cover_fraction = 0.4;
        /// @brief How far to the side of the line from the ball to our goal to stand with nobody to block (m)
        double block_cover_offset = 0.8;
    };

    struct FieldSize {
        /// @brief Field length (m)
        double length = 0.0;
        /// @brief Field width (m)
        double width = 0.0;
        /// @brief How far a goal area comes out from the goal line (m)
        double goal_area_length = 0.0;
        /// @brief Goal area width (m)
        double goal_area_width = 0.0;
        /// @brief Goal width (m)
        double goal_width = 0.0;
    };

    struct Player {
        /// @brief Its player id
        unsigned int id = 0;
        /// @brief Where it is (m, field frame)
        Vec2 position = Vec2::Zero();
    };

    /// A spot moved inside the field, out of the goal area we attack, and away from the ball
    inline Vec2 keep_in(Vec2 s, const Vec2& ball, const Config& cfg, const FieldSize& f) {
        const double hx          = f.length / 2.0 - cfg.field_margin;
        const double hy          = f.width / 2.0 - cfg.field_margin;
        s.x()                    = std::clamp(s.x(), -hx, hx);
        s.y()                    = std::clamp(s.y(), -hy, hy);
        const double goal_area_x = -f.length / 2.0 + f.goal_area_length + cfg.goal_area_margin;
        if (s.x() < goal_area_x && std::abs(s.y()) < f.goal_area_width / 2.0 + cfg.goal_area_margin) {
            s.x() = goal_area_x;
        }
        const Vec2 from_ball = s - ball;
        if (from_ball.norm() < cfg.min_ball_distance) {
            // Out from the ball, across the field if the clamp put the spot on it
            const Vec2 away = from_ball.norm() > 1e-3 ? from_ball.normalized() : Vec2(0.0, ball.y() > 0.0 ? -1.0 : 1.0);
            s               = ball + away * cfg.min_ball_distance;
            s.x()           = std::clamp(s.x(), -hx, hx);
            s.y()           = std::clamp(s.y(), -hy, hy);
        }
        return s;
    }

    /// The spots to offer a pass from for n players, always at least one either side of the ball so that a lone
    /// supporter can take the nearer one. Any more players go further up the field.
    inline std::vector<Vec2> pass_spots(const Vec2& ball, std::size_t n, const Config& cfg, const FieldSize& f) {
        const Vec2 goal(-f.length / 2.0, 0.0);
        const Vec2 to_goal = (goal - ball).norm() > 1e-3 ? (goal - ball).normalized() : Vec2(-1.0, 0.0);
        const Vec2 side(-to_goal.y(), to_goal.x());

        std::vector<Vec2> out{keep_in(ball + to_goal * cfg.ahead + side * cfg.wide, ball, cfg, f),
                              keep_in(ball + to_goal * cfg.ahead - side * cfg.wide, ball, cfg, f)};
        for (std::size_t i = 2; i < n; ++i) {
            out.push_back(keep_in(ball + to_goal * cfg.ahead * static_cast<double>(i), ball, cfg, f));
        }
        return out;
    }

    /// Which spot each player takes: the assignment with the least total squared walking distance. Players are
    /// considered in id order, so every robot that knows the same positions comes to the same answer.
    inline std::map<unsigned int, Vec2> assign(std::vector<Player> players, const std::vector<Vec2>& spots) {
        std::sort(players.begin(), players.end(), [](const Player& a, const Player& b) { return a.id < b.id; });
        std::map<unsigned int, Vec2> out{};
        if (players.empty() || spots.empty()) {
            return out;
        }
        // Brute force: there are at most a handful of players
        std::vector<std::size_t> order(spots.size());
        std::iota(order.begin(), order.end(), 0);
        double best = std::numeric_limits<double>::infinity();
        std::vector<std::size_t> best_order{};
        const std::size_t k = std::min(players.size(), spots.size());
        do {
            double cost = 0.0;
            for (std::size_t i = 0; i < k; ++i) {
                cost += (players[i].position - spots[order[i]]).squaredNorm();
            }
            if (cost < best - 1e-9) {
                best       = cost;
                best_order = order;
            }
        } while (std::next_permutation(order.begin(), order.end()));
        for (std::size_t i = 0; i < k; ++i) {
            out[players[i].id] = spots[best_order[i]];
        }
        return out;
    }

    /// The spots to block the opponents' passes from for the given players, worst threat first
    inline std::vector<Vec2> block_spots(const Vec2& ball,
                                         const std::vector<Vec2>& opponents,
                                         const std::vector<Player>& players,
                                         const Config& cfg,
                                         const FieldSize& f) {
        utility::strategy::evaluation::Model model;
        model.field_length = f.length;
        model.field_width  = f.width;
        model.goal_width   = f.goal_width;

        // The opponent nearest the ball has it, the others could be passed to
        const auto carrier = std::min_element(opponents.begin(), opponents.end(), [&](const Vec2& a, const Vec2& b) {
            return (a - ball).squaredNorm() < (b - ball).squaredNorm();
        });
        std::vector<std::pair<double, Vec2>> threats{};
        for (auto it = opponents.begin(); it != opponents.end(); ++it) {
            if (it == carrier || it->x() < ball.x() - cfg.block_behind) {
                continue;
            }
            // In front of them, but no further than halfway to the ball
            const Vec2 to_ball = ball - *it;
            const double reach = std::min(cfg.block_distance, to_ball.norm() / 2.0);
            const Vec2 spot    = keep_in(*it + to_ball.normalized() * reach, ball, cfg, f);
            double walk        = std::numeric_limits<double>::infinity();
            for (const auto& player : players) {
                walk = std::min(walk, (player.position - spot).norm());
            }
            threats.emplace_back(utility::strategy::evaluation::loss_cost(*it, model) - cfg.block_walk_weight * walk,
                                 spot);
        }
        std::stable_sort(threats.begin(), threats.end(), [](const auto& a, const auto& b) {
            return a.first > b.first;
        });

        std::vector<Vec2> out{};
        for (const auto& [threat, spot] : threats) {
            if (out.size() < players.size()) {
                out.push_back(spot);
            }
        }
        const Vec2 line = Vec2(f.length / 2.0, 0.0) - ball;
        const Vec2 side = line.norm() > 1e-3 ? Vec2(Vec2(-line.y(), line.x()).normalized()) : Vec2(0.0, 1.0);
        for (std::size_t i = 0; out.size() < players.size(); ++i) {
            const double sign = i % 2 == 0 ? 1.0 : -1.0;
            const Vec2 spot   = ball + line * cfg.block_cover_fraction
                              + side * sign * cfg.block_cover_offset * static_cast<double>(i / 2 + 1);
            out.push_back(keep_in(spot, ball, cfg, f));
        }
        return out;
    }

    /// How good a spot p is to be passed to from the ball (see Config). `others` are teammates and their spots
    inline double spot_score(const Vec2& p,
                             const Vec2& seed,
                             const Vec2& ball,
                             const std::vector<Vec2>& opponents,
                             const std::vector<Vec2>& others,
                             const utility::strategy::evaluation::Model& model,
                             const Config& cfg) {
        namespace eval        = utility::strategy::evaluation;
        const eval::Pass pass = eval::evaluate_pass(ball, p, opponents, model);
        double score          = pass.probability * eval::position_value(p, model);
        if (cfg.through_weight > 0.0) {
            constexpr double LEAST = 0.6, LOSS = 0.3;
            if (const auto t = eval::best_through(ball, p, opponents, model, LEAST, LOSS, 3, 3)) {
                score = std::max(score, cfg.through_weight * t->value);
            }
        }
        double room = cfg.space_range;
        for (const auto& o : opponents) {
            room = std::min(room, (o - p).norm());
        }
        score += cfg.space_weight * room / cfg.space_range;
        score -= room < cfg.opponent_clearance ? 1.0 : 0.0;
        double nearest = cfg.crowd_range;
        for (const auto& o : others) {
            nearest = std::min(nearest, (o - p).norm());
        }
        score -= cfg.crowd_weight * (1.0 - nearest / cfg.crowd_range);
        return score - cfg.anchor_weight * (p - seed).norm();
    }

    /// The best point within search_radius of a spot (kept in as keep_in does)
    inline Vec2 refine(const Vec2& seed,
                       const Vec2& ball,
                       const std::vector<Vec2>& opponents,
                       const std::vector<Vec2>& others,
                       const Config& cfg,
                       const FieldSize& f) {
        if (cfg.search_radius <= 0.0 || cfg.search_step <= 0.0) {
            return seed;
        }
        utility::strategy::evaluation::Model model;
        model.field_length = f.length;
        model.field_width  = f.width;
        model.goal_width   = f.goal_width;

        Vec2 best         = seed;
        double best_score = spot_score(seed, seed, ball, opponents, others, model, cfg);
        const int n       = static_cast<int>(std::floor(cfg.search_radius / cfg.search_step));
        for (int i = -n; i <= n; ++i) {
            for (int j = -n; j <= n; ++j) {
                const Vec2 offset(i * cfg.search_step, j * cfg.search_step);
                if (offset.norm() > cfg.search_radius + 1e-9) {
                    continue;
                }
                const Vec2 p = keep_in(seed + offset, ball, cfg, f);
                if ((p - (seed + offset)).norm() > 1e-6) {
                    continue;  // off the field, in the goal area or on the ball: kept in elsewhere already
                }
                const double score = spot_score(p, seed, ball, opponents, others, model, cfg);
                if (score > best_score + 1e-9) {
                    best_score = score;
                    best       = p;
                }
            }
        }
        return best;
    }

}  // namespace module::purpose::positions

#endif  // MODULE_PURPOSE_SUPPORT_POSITIONS_HPP
