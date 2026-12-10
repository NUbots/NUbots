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
#ifndef MODULE_PURPOSE_SUPPORT_PASS_OPTIONS_HPP
#define MODULE_PURPOSE_SUPPORT_PASS_OPTIONS_HPP

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <vector>

/// Where the players without the ball stand in open play, so that the one with it has someone to pass to. The spots
/// move with the ball: two ahead of it towards the goal we attack and out to either side, at passing distance, and a
/// safety behind it while it is in our own half. Every robot works out the same spots and the same assignment of
/// players to them from the shared positions, so they spread out without talking about it.
///
/// Field frame {f}: x towards our own goal, so the goal we attack is at -x.
namespace module::purpose::pass_options {

    using Vec2 = Eigen::Vector2d;

    struct Config {
        /// How far ahead of the ball (towards the goal we attack) and out to the side the two forward spots are (m)
        double ahead = 2.5;
        double wide  = 2.2;
        /// How far behind the ball (towards our own goal) the safety spot is (m)
        double behind = 2.5;
        /// The safety is used while the ball is further towards our own goal than this x (m; 0 is the halfway line)
        double safety_from_x = 0.0;
        /// Spots are kept this far inside the touchlines and goal lines (m)
        double field_margin = 0.6;
        /// ...and this far outside the goal area we attack (m)
        double goal_area_margin = 0.4;
        /// ...and at least this far from the ball (m)
        double min_ball_distance = 1.5;
    };

    struct FieldSize {
        double length           = 0.0;
        double width            = 0.0;
        double goal_area_length = 0.0;
        double goal_area_width  = 0.0;
    };

    struct Player {
        unsigned int id = 0;
        Vec2 position   = Vec2::Zero();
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

    /// The spots for n players without the ball, most wanted first
    inline std::vector<Vec2> spots(const Vec2& ball, std::size_t n, const Config& cfg, const FieldSize& f) {
        if (n == 0) {
            return {};
        }
        const Vec2 goal(-f.length / 2.0, 0.0);
        const Vec2 own_goal(f.length / 2.0, 0.0);
        const Vec2 to_goal = (goal - ball).norm() > 1e-3 ? Vec2((goal - ball).normalized()) : Vec2(-1.0, 0.0);
        const Vec2 side(-to_goal.y(), to_goal.x());

        Vec2 a = keep_in(ball + to_goal * cfg.ahead + side * cfg.wide, ball, cfg, f);
        Vec2 b = keep_in(ball + to_goal * cfg.ahead - side * cfg.wide, ball, cfg, f);
        // The one towards the middle of the field first: it has more room and more angles
        if (std::abs(b.y()) < std::abs(a.y())) {
            std::swap(a, b);
        }
        const Vec2 to_own   = (own_goal - ball).norm() > 1e-3 ? Vec2((own_goal - ball).normalized()) : Vec2(1.0, 0.0);
        const Vec2 safety   = keep_in(ball + to_own * cfg.behind, ball, cfg, f);
        const bool our_half = ball.x() > cfg.safety_from_x;

        std::vector<Vec2> out{a};
        if (n >= 2) {
            out.push_back(our_half ? safety : b);
        }
        if (n >= 3) {
            out.push_back(our_half ? b : safety);
        }
        // Any more go further up the field, in the middle
        for (std::size_t i = 3; i < n; ++i) {
            out.push_back(keep_in(ball + to_goal * cfg.ahead * double(i - 1), ball, cfg, f));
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

}  // namespace module::purpose::pass_options

#endif  // MODULE_PURPOSE_SUPPORT_PASS_OPTIONS_HPP
