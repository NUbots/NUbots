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
#ifndef MODULE_STRATEGY_WALKTOFIELDPOSITION_KEEP_OUT_HPP
#define MODULE_STRATEGY_WALKTOFIELDPOSITION_KEEP_OUT_HPP

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace module::strategy::keep_out {

    /// @brief Where the rules keep us out of while the opponents take a restart. All in the field frame, in which our
    /// goal is at +x.
    struct Zone {
        /// @brief The ball, and the distance to keep from it (m)
        Eigen::Vector2d ball = Eigen::Vector2d::Zero();
        /// @brief Distance to keep from the ball (m)
        double radius = 0.0;
        /// @brief Whether our own penalty area is out of bounds (the ball is in it), and the opponents' (their goal
        /// kick)
        bool own_area = false;
        /// @brief Whether the opponents' penalty area is out of bounds (their goal kick)
        bool opponent_area = false;
        /// @brief Whether we must also stay in front of the ball, i.e. no nearer our goal line (their penalty kick)
        bool behind_ball = false;

        /// @brief Field length (m)
        double field_length = 0.0;
        /// @brief Field width (m)
        double field_width = 0.0;
        /// @brief How far a penalty area comes out from the goal line (m)
        double area_length = 0.0;
        /// @brief Penalty area width (m)
        double area_width = 0.0;
        /// @brief Goal width (m)
        double goal_width = 0.0;
        /// @brief Distance to keep outside a penalty area (m)
        double area_margin = 0.0;
    };

    /// @brief Whether p is on our goal line between the posts, where the rules always let us stand
    inline bool on_goal_line(const Zone& z, const Eigen::Vector2d& p) {
        return std::abs(p.x() - z.field_length / 2.0) < 0.15 && std::abs(p.y()) < z.goal_width / 2.0;
    }

    /// @brief Whether the rules let us stand at p
    inline bool legal(const Zone& z, const Eigen::Vector2d& p) {
        if (on_goal_line(z, p)) {
            return true;
        }
        const double area_x = z.field_length / 2.0 - z.area_length - z.area_margin;
        const bool in_width = std::abs(p.y()) < z.area_width / 2.0 + z.area_margin;
        return (p - z.ball).norm() >= z.radius && !(z.own_area && in_width && p.x() > area_x)
               && !(z.opponent_area && in_width && p.x() < -area_x) && !(z.behind_ball && p.x() > z.ball.x());
    }

    /// @brief The nearest place to target on the field where the rules let us stand
    /// @param goalie Whether we are the goalie, who goes to the goal line rather than leave its penalty area
    inline Eigen::Vector2d nearest_legal(const Zone& z, const Eigen::Vector2d& target, bool goalie) {
        if (legal(z, target)) {
            return target;
        }
        const double post = std::max(0.0, z.goal_width / 2.0 - 0.3);
        const Eigen::Vector2d line(z.field_length / 2.0, std::clamp(target.y(), -post, post));
        if (goalie && z.own_area) {
            return line;
        }

        Eigen::Vector2d best = line;
        double best_distance = std::numeric_limits<double>::max();
        // Search the field, as the zones overlap each other and the field's edge
        constexpr double STEP = 0.1;
        for (double x = -z.field_length / 2.0; x <= z.field_length / 2.0; x += STEP) {
            for (double y = -z.field_width / 2.0; y <= z.field_width / 2.0; y += STEP) {
                const Eigen::Vector2d p(x, y);
                const double distance = (p - target).squaredNorm();
                if (distance < best_distance && !on_goal_line(z, p) && legal(z, p)) {
                    best          = p;
                    best_distance = distance;
                }
            }
        }
        return best;
    }

    /// @brief The nearest place to p that is no more than border outside the field's lines
    inline Eigen::Vector2d on_field(const Eigen::Vector2d& p, double field_length, double field_width, double border) {
        const Eigen::Vector2d half(field_length / 2.0 + border, field_width / 2.0 + border);
        return p.cwiseMax(-half).cwiseMin(half);
    }

    /// @brief Where to walk to from a touchline when the teams walk on: straight in until entry inside it, and only
    /// then to the target, so robots that line up beside each other don't cross in front of one another
    /// @param entry How far inside the touchline a robot goes before it turns off (m)
    inline Eigen::Vector2d walk_on(const Eigen::Vector2d& robot,
                                   const Eigen::Vector2d& target,
                                   double field_width,
                                   double entry) {
        // (aimed at further in than where it turns off, so it doesn't slow down to stop there)
        constexpr double BEYOND = 0.5;
        const double turn_off   = field_width / 2.0 - entry;
        if (std::abs(robot.y()) <= turn_off) {
            return target;
        }
        return {robot.x(), std::copysign(turn_off - BEYOND, robot.y())};
    }

    /// @brief How far outside the lines a target may be: border when it is beside a ball that is on the field, to stand
    /// behind it at a throw-in or corner. Any other target off the field is brought back inside the lines (negative),
    /// as leaving the field is a penalty and a robot sent to stand on the line wobbles over it. Those on the field are
    /// left.
    /// @param ball Where the ball is, if it is ours to walk up to
    inline double border_at(const Eigen::Vector2d& target,
                            const std::optional<Eigen::Vector2d>& ball,
                            double field_length,
                            double field_width,
                            double border) {
        // (the ball's own size and some error in where it is seen, and how near one stands to play it)
        constexpr double ON_LINE = 0.3;
        constexpr double BESIDE  = 1.0;
        const bool playable      = ball && on_field(*ball, field_length, field_width, ON_LINE) == *ball;
        constexpr double INSIDE  = 0.3;
        if (playable && (target - *ball).norm() < BESIDE) {
            return border;
        }
        return on_field(target, field_length, field_width, 0.0) == target ? 0.0 : -INSIDE;
    }

    /// @brief Where to walk next to get from robot to target without going near the ball: target itself if the way is
    /// clear, straight out if we are too close already, otherwise a step around the ball
    inline Eigen::Vector2d way_round(const Zone& z, const Eigen::Vector2d& robot, const Eigen::Vector2d& target) {
        const Eigen::Vector2d from = robot - z.ball;
        const Eigen::Vector2d path = target - robot;
        const double along         = std::clamp(-from.dot(path) / std::max(path.squaredNorm(), 1e-9), 0.0, 1.0);
        // The way is clear if it doesn't get closer to the ball than allowed or, when we are too close already, than we
        // are
        constexpr double SLACK = 0.1;
        if ((from + along * path).norm() >= std::min(z.radius - SLACK, from.norm() - 1e-6) || on_goal_line(z, target)) {
            return target;
        }
        if (from.norm() < z.radius - SLACK) {
            return from.norm() > 1e-3 ? Eigen::Vector2d(z.ball + from.normalized() * z.radius) : target;
        }
        const Eigen::Vector2d to = target - z.ball;
        const double turn        = std::atan2(from.x() * to.y() - from.y() * to.x(), from.dot(to));
        const double step        = std::clamp(turn, -0.6, 0.6);
        const double angle       = std::atan2(from.y(), from.x()) + step;
        // Far enough out that the straight line there stays outside
        const double distance = z.radius / std::cos(step / 2.0);
        return z.ball + distance * Eigen::Vector2d(std::cos(angle), std::sin(angle));
    }

    /// @brief Where a robot that is outside the lines walks to come back in, or std::nullopt if it is on the field:
    /// straight in, but from behind a ball by the line, sideways past it first, so as not to walk through it
    /// @param ball The ball, if it is known
    inline std::optional<Eigen::Vector2d> come_in(const Eigen::Vector2d& robot,
                                                  const std::optional<Eigen::Vector2d>& ball,
                                                  double field_length,
                                                  double field_width) {
        constexpr double OUT    = 0.05;  // (m) over the line before it counts
        constexpr double INSIDE = 0.4;   // (m) how far in to come
        constexpr double PAST   = 0.6;   // (m) how far to the side of the ball to come in
        const Eigen::Vector2d half(field_length / 2.0, field_width / 2.0);
        if (on_field(robot, field_length, field_width, OUT) == robot) {
            return std::nullopt;
        }
        Eigen::Vector2d in = on_field(robot, field_length, field_width, -INSIDE);
        if (ball && (robot - *ball).norm() < 2.0 * PAST) {
            // Which line it is over, and which way along it to go: the side we are on, or away from a corner
            const int over  = std::abs(robot.y()) - half.y() > std::abs(robot.x()) - half.x() ? 1 : 0;
            const int along = 1 - over;
            const double by = robot[along] - (*ball)[along];
            double side     = by < 0.0 ? -1.0 : 1.0;
            if (std::abs((*ball)[along] + side * PAST) > half[along] - INSIDE) {
                side = (*ball)[along] > 0.0 ? -1.0 : 1.0;
            }
            // (a little further than it has to be, to be past it before turning in)
            in[along] = (*ball)[along] + side * std::max(PAST, side * by);
            if (side * by < PAST - 0.15) {
                in[over] = robot[over];
            }
        }
        return in;
    }

}  // namespace module::strategy::keep_out

#endif  // MODULE_STRATEGY_WALKTOFIELDPOSITION_KEEP_OUT_HPP
