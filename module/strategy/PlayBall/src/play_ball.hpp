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
#ifndef MODULE_STRATEGY_PLAYBALL_PLAY_BALL_HPP
#define MODULE_STRATEGY_PLAYBALL_PLAY_BALL_HPP

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

/// The ball-playing state machine of strategy::PlayBall, free of NUClear so it can be tested on its own. It decides,
/// one control step at a time, whether the robot walks (to the ball) or runs one of skill::Walk's ball-skill policies,
/// and with what command. Only the hand-overs the policies were trained on are used where it can be helped:
///
///   walk -> receive        walking up to a ball at rest, or a pass rolling in
///   receive -> dribble     once the ball has settled at the feet
///   dribble -> kick        a shot at goal, or a pass to a teammate
///   kick -> walk           after the kick lockout (untrained, but the only way back to the ball)
///   receive/dribble -> walk when the ball gets away
///
/// Everything is in the field frame {f} (x towards our own goal, so the goal we attack is at -x), in metres, seconds
/// and radians.
namespace module::strategy::play_ball {

    using Vec2 = Eigen::Vector2d;

    enum class Phase { APPROACH, RECEIVE, DRIBBLE, KICK };

    inline const char* name(Phase phase) {
        switch (phase) {
            case Phase::APPROACH: return "APPROACH";
            case Phase::RECEIVE: return "RECEIVE";
            case Phase::DRIBBLE: return "DRIBBLE";
            case Phase::KICK: return "KICK";
        }
        return "?";
    }

    /// Wrap an angle to [-pi, pi]
    inline double wrap(double a) {
        return std::atan2(std::sin(a), std::cos(a));
    }

    /// Bearing of a vector
    inline double bearing(const Vec2& v) {
        return std::atan2(v.y(), v.x());
    }

    /// A vector rotated from the field into the robot's yaw frame (x forward, y left)
    inline Vec2 to_local(const Vec2& v, double yaw) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        return {c * v.x() + s * v.y(), -s * v.x() + c * v.y()};
    }

    /// Where a ball rolling with velocity v from p comes to rest, under a constant rolling deceleration
    inline Vec2 rest_point(const Vec2& p, const Vec2& v, double decel) {
        const double speed = v.norm();
        if (speed < 1e-6 || decel <= 0.0) {
            return p;
        }
        return p + v * (speed / (2.0 * decel));
    }

    /// The kick speed that gets the ball `distance` away still rolling at `arrival` m/s, within [min, max]
    inline double pass_speed(double distance, double arrival, double decel, double min, double max) {
        return std::clamp(std::sqrt(arrival * arrival + 2.0 * decel * std::max(distance, 0.0)), min, max);
    }

    /// Closest approach of a ball rolling from p at velocity v to the point q, ignoring deceleration: the distance and
    /// the time to it (negative if it is behind the ball's motion)
    inline std::pair<double, double> closest_approach(const Vec2& p, const Vec2& v, const Vec2& q) {
        const double v2 = v.squaredNorm();
        if (v2 < 1e-9) {
            return {(q - p).norm(), 0.0};
        }
        const double t = (q - p).dot(v) / v2;
        return {(p + v * t - q).norm(), t};
    }

    /// Distance from q to the segment a-b
    inline double segment_distance(const Vec2& a, const Vec2& b, const Vec2& q) {
        const Vec2 ab   = b - a;
        const double l2 = ab.squaredNorm();
        if (l2 < 1e-12) {
            return (q - a).norm();
        }
        const double t = std::clamp((q - a).dot(ab) / l2, 0.0, 1.0);
        return (a + ab * t - q).norm();
    }

    struct Config {
        /// Approach: the walk aims approach_offset behind the ball, coming at it from between the robot's own
        /// direction and the goal's (approach_goal_weight 0: straight at the ball, 1: as much from behind it as
        /// towards it)
        double approach_offset      = 0.3;
        double approach_goal_weight = 0.6;
        /// Walking into a ball at rest hands over to receive once it is this close, in front and inside this cone
        double pickup_distance       = 0.7;
        double pickup_cone           = 0.6;
        double pickup_max_ball_speed = 1.0;

        /// A pass rolling in: faster than this, coming closer, passing within incoming_radius of the robot within
        /// incoming_horizon seconds, from no further than incoming_max_distance. A pass that will pass further away,
        /// but within intercept_reach, is walked to: the robot goes to where the ball's path passes closest (or where
        /// it will stop, if sooner), facing the ball
        double incoming_min_speed    = 0.6;
        double incoming_radius       = 0.5;
        double incoming_horizon      = 6.0;
        double incoming_max_distance = 9.0;
        double intercept_reach       = 2.5;

        /// Receive hands over to dribble once the ball has stayed within zone_radius of `zone` (robot yaw frame) and
        /// slower than trap_speed for settle_time, or (nothing rolling in) is close and slow after takeover_time
        Vec2 zone                = Vec2(0.18, 0.0);
        double zone_radius       = 0.22;
        double trap_speed        = 0.3;
        double settle_time       = 0.4;
        double takeover_distance = 0.6;
        double takeover_speed    = 0.5;
        double takeover_time     = 0.8;
        /// Receive gives up: the ball is further than miss_distance and closing slower than miss_closing_speed
        /// (miss_grace after the start), or receive_timeout has passed with no settle
        double miss_distance      = 1.0;
        double miss_closing_speed = 0.15;
        double miss_grace         = 0.5;
        double receive_timeout    = 5.0;

        /// Dribble speed (ball velocity, 0.4 to 1.8 m/s), and the distance at which the ball counts as lost
        double dribble_speed = 0.8;
        double lost_distance = 1.0;

        /// The ball must be this close, and within kick_cone of the heading, to kick it
        double kick_reach = 0.45;
        double kick_cone  = 0.7;
        /// Kick speed limits the policy was trained over, and the angle off the heading that kicks faster than
        /// power_speed must stay within (CONTROLLER_INTERFACE.md section 2)
        double kick_speed_min = 2.0;
        double kick_speed_max = 7.0;
        double kick_max_angle = 2.356;
        double power_speed    = 4.5;
        double power_angle    = 0.785;
        /// After a kick the robot stands this long (the kick policy finishes its swing and stands) before walking
        double kick_lockout = 1.2;

        /// Shoot when the ball is within shoot_range of the goal centre and the shot is within shot_max_angle of the
        /// heading, at shot_speed, aimed goal_aim_inset inside the nearer post
        double shoot_range    = 4.0;
        double shot_speed     = 6.0;
        double shot_max_angle = 0.6;
        double goal_aim_inset = 0.5;

        /// Passing: only after min_possession seconds of dribbling, to a teammate pass_min_distance to
        /// pass_max_distance away, within pass_max_angle of the heading, with no robot within lane_radius of the line
        /// to them. They must be at least pass_min_progress metres closer to the goal than the ball, unless the robot
        /// has dribbled for max_dribble_time, when any such teammate will do. The pass arrives at pass_arrival_speed,
        /// against rolling_decel (m/s^2)
        bool pass_enabled         = true;
        double min_possession     = 1.0;
        double max_dribble_time   = 6.0;
        double pass_min_distance  = 1.5;
        double pass_max_distance  = 6.5;
        double pass_max_angle     = 1.0;
        double pass_min_progress  = 0.75;
        double lane_radius        = 0.5;
        double pass_arrival_speed = 1.0;
        double rolling_decel      = 0.5;
    };

    struct Teammate {
        unsigned int id = 0;
        Vec2 position   = Vec2::Zero();
    };

    struct World {
        Vec2 robot      = Vec2::Zero();
        double yaw      = 0.0;
        bool ball_valid = false;
        Vec2 ball       = Vec2::Zero();
        Vec2 ball_vel   = Vec2::Zero();
        /// Centre of the goal we attack, and its width
        Vec2 goal         = Vec2::Zero();
        double goal_width = 0.0;
        std::vector<Teammate> teammates{};
        std::vector<Vec2> opponents{};

        double ball_distance() const {
            return (ball - robot).norm();
        }
        Vec2 ball_local() const {
            return to_local(ball - robot, yaw);
        }
        /// How fast the ball comes towards the robot (negative: going away)
        double ball_closing() const {
            const Vec2 d = robot - ball;
            return d.norm() < 1e-6 ? 0.0 : ball_vel.dot(d.normalized());
        }
    };

    struct Decision {
        Phase phase = Phase::APPROACH;
        /// APPROACH: the pose to walk to
        Vec2 walk_position  = Vec2::Zero();
        double walk_heading = 0.0;
        /// Ball skills: the ball velocity asked for, field frame and robot yaw frame (the policy input)
        Vec2 command_field = Vec2::Zero();
        Vec2 command_local = Vec2::Zero();
        /// The robot has the ball, or a pass is on its way to it, or it is kicking: keep it the attacker
        bool committed = false;
        /// A pass is rolling in (RECEIVE)
        bool incoming = false;
        /// APPROACH: walking to meet a pass that would miss the feet
        bool intercepting = false;
        /// KICK: a shot at goal, or the teammate passed to (0 for a shot)
        bool shot                = false;
        unsigned int pass_target = 0;
    };

    class Logic {
    public:
        explicit Logic(const Config& config = {}) : cfg(config) {}

        void configure(const Config& config) {
            cfg = config;
        }
        const Config& config() const {
            return cfg;
        }
        Phase phase() const {
            return state;
        }

        /// Back to walking to the ball, as after a fall or when the task restarts
        void reset() {
            enter(Phase::APPROACH);
        }

        /// Where a ball rolling towards the robot is best met: the point of its path nearest the robot, or where it
        /// stops if that comes first. std::nullopt if the ball is not coming this way.
        std::optional<Vec2> meeting_point(const World& w) const {
            if (!w.ball_valid || w.ball_vel.norm() < cfg.incoming_min_speed || w.ball_closing() <= 0.0
                || w.ball_distance() > cfg.incoming_max_distance) {
                return std::nullopt;
            }
            const auto [miss, t] = closest_approach(w.ball, w.ball_vel, w.robot);
            if (t <= 0.0 || t > cfg.incoming_horizon) {
                return std::nullopt;
            }
            const Vec2 rest   = rest_point(w.ball, w.ball_vel, cfg.rolling_decel);
            const double roll = (rest - w.ball).norm();
            const double near = w.ball_vel.norm() * t;  // distance along the path to the nearest point
            return near < roll ? Vec2(w.ball + w.ball_vel * t) : rest;
        }

        /// Whether a pass is rolling in to within `radius` of the robot
        bool pass_incoming(const World& w, double radius) const {
            const auto meet = meeting_point(w);
            return meet && (*meet - w.robot).norm() < radius;
        }
        bool pass_incoming(const World& w) const {
            return pass_incoming(w, cfg.incoming_radius);
        }

        /// The ball is close enough, and far enough in front, to kick
        bool kickable(const World& w) const {
            const Vec2 b = w.ball_local();
            return w.ball_valid && b.x() > 0.0 && b.norm() < cfg.kick_reach && std::abs(bearing(b)) < cfg.kick_cone;
        }

        /// Where to aim a shot: goal_aim_inset inside the post nearer the robot's line, so a shot along the heading
        /// is kept
        Vec2 shot_aim(const World& w) const {
            const double half = std::max(w.goal_width / 2.0 - cfg.goal_aim_inset, 0.0);
            const double y    = std::clamp(w.ball.y(), w.goal.y() - half, w.goal.y() + half);
            return {w.goal.x(), y};
        }

        /// The shot, if one is on: the ball velocity to kick at
        std::optional<Vec2> shot(const World& w) const {
            if ((w.ball - w.goal).norm() > cfg.shoot_range) {
                return std::nullopt;
            }
            const Vec2 dir     = (shot_aim(w) - w.ball).normalized();
            const double angle = std::abs(wrap(bearing(dir) - w.yaw));
            if (angle > cfg.shot_max_angle) {
                return std::nullopt;
            }
            const double speed = angle > cfg.power_angle ? std::min(cfg.shot_speed, cfg.power_speed) : cfg.shot_speed;
            return dir * speed;
        }

        /// Whether the line from a to b is clear of every robot but `except`
        bool lane_clear(const World& w, const Vec2& a, const Vec2& b, unsigned int except) const {
            for (const auto& o : w.opponents) {
                if (segment_distance(a, b, o) < cfg.lane_radius) {
                    return false;
                }
            }
            for (const auto& m : w.teammates) {
                if (m.id != except && segment_distance(a, b, m.position) < cfg.lane_radius) {
                    return false;
                }
            }
            return true;
        }

        /// The teammate to pass to, if one is open, preferring the one furthest up the field
        std::optional<Teammate> pass_target(const World& w, double possession) const {
            if (!cfg.pass_enabled || possession < cfg.min_possession) {
                return std::nullopt;
            }
            const bool any_will_do    = possession >= cfg.max_dribble_time;
            const double ball_to_goal = (w.goal - w.ball).norm();
            std::optional<Teammate> best{};
            double best_progress = -1e9;
            for (const auto& m : w.teammates) {
                const Vec2 d        = m.position - w.ball;
                const double dist   = d.norm();
                const double angle  = std::abs(wrap(bearing(d) - w.yaw));
                const double gained = ball_to_goal - (w.goal - m.position).norm();
                if (dist < cfg.pass_min_distance || dist > cfg.pass_max_distance || angle > cfg.pass_max_angle
                    || (!any_will_do && gained < cfg.pass_min_progress) || !lane_clear(w, w.ball, m.position, m.id)) {
                    continue;
                }
                if (gained > best_progress) {
                    best_progress = gained;
                    best          = m;
                }
            }
            return best;
        }

        /// The ball velocity to kick a pass to `m` at
        Vec2 pass_velocity(const World& w, const Teammate& m) const {
            const Vec2 d       = m.position - w.ball;
            const double angle = std::abs(wrap(bearing(d) - w.yaw));
            double speed =
                pass_speed(d.norm(), cfg.pass_arrival_speed, cfg.rolling_decel, cfg.kick_speed_min, cfg.kick_speed_max);
            if (angle > cfg.power_angle) {
                speed = std::min(speed, cfg.power_speed);
            }
            return d.normalized() * speed;
        }

        /// One control step of dt seconds
        Decision tick(const World& w, double dt) {
            phase_time += dt;
            if (!w.ball_valid && state != Phase::KICK) {
                enter(Phase::APPROACH);
            }

            switch (state) {
                case Phase::APPROACH: {
                    if (pass_incoming(w)) {
                        enter(Phase::RECEIVE);
                        incoming = true;
                    }
                    else {
                        const Vec2 b = w.ball_local();
                        if (w.ball_valid && b.x() > 0.0 && b.norm() < cfg.pickup_distance
                            && std::abs(bearing(b)) < cfg.pickup_cone
                            && w.ball_vel.norm() < cfg.pickup_max_ball_speed) {
                            enter(Phase::RECEIVE);
                        }
                    }
                    break;
                }
                case Phase::RECEIVE: {
                    if (incoming && (w.ball_distance() < cfg.zone_radius + cfg.zone.x() || w.ball_closing() < 0.0)) {
                        incoming = false;  // it has arrived (or gone by): an ordinary receive from here
                    }
                    const Vec2 b        = w.ball_local();
                    const bool in_zone  = b.x() > 0.0 && (b - cfg.zone).norm() < cfg.zone_radius;
                    settle              = in_zone && w.ball_vel.norm() < cfg.trap_speed ? settle + dt : 0.0;
                    const bool takeover = !incoming && phase_time > cfg.takeover_time
                                          && w.ball_distance() < cfg.takeover_distance
                                          && w.ball_vel.norm() < cfg.takeover_speed;
                    const bool missed = phase_time > cfg.miss_grace && w.ball_distance() > cfg.miss_distance
                                        && w.ball_closing() < cfg.miss_closing_speed
                                        && !pass_incoming(w, cfg.intercept_reach);
                    if (settle >= cfg.settle_time || takeover) {
                        enter(Phase::DRIBBLE);
                    }
                    else if (missed || phase_time > cfg.receive_timeout) {
                        enter(Phase::APPROACH);
                    }
                    break;
                }
                case Phase::DRIBBLE: {
                    if (w.ball_distance() > cfg.lost_distance) {
                        enter(Phase::APPROACH);
                        break;
                    }
                    if (kickable(w)) {
                        if (const auto v = shot(w)) {
                            enter(Phase::KICK);
                            kick_velocity = *v;
                            kick_shot     = true;
                            kick_target   = 0;
                        }
                        else if (const auto m = pass_target(w, phase_time)) {
                            const Vec2 v = pass_velocity(w, *m);
                            enter(Phase::KICK);
                            kick_velocity = v;
                            kick_shot     = false;
                            kick_target   = m->id;
                        }
                    }
                    break;
                }
                case Phase::KICK: {
                    if (phase_time > cfg.kick_lockout) {
                        enter(Phase::APPROACH);
                    }
                    break;
                }
            }

            Decision out;
            out.phase     = state;
            out.incoming  = incoming;
            out.committed = state != Phase::APPROACH;
            switch (state) {
                case Phase::APPROACH: {
                    // A pass that will miss the feet: walk to meet it, facing it
                    if (const auto meet = meeting_point(w); meet && (*meet - w.robot).norm() < cfg.intercept_reach) {
                        out.walk_position = *meet;
                        out.walk_heading  = bearing(-w.ball_vel);
                        out.intercepting  = true;
                        break;
                    }
                    // Come at the ball from between the robot's direction and the goal's, so the dribble starts
                    // roughly goalward without a long walk round the ball
                    const Vec2 to_ball = w.ball - w.robot;
                    const Vec2 to_goal = w.goal - w.ball;
                    Vec2 u             = Vec2::Zero();
                    if (to_ball.norm() > 1e-3) {
                        u += to_ball.normalized();
                    }
                    if (to_goal.norm() > 1e-3) {
                        u += cfg.approach_goal_weight * to_goal.normalized();
                    }
                    if (u.norm() < 0.2) {
                        u = to_ball.norm() > 1e-3 ? to_ball.normalized() : Vec2(std::cos(w.yaw), std::sin(w.yaw));
                    }
                    u.normalize();
                    out.walk_position = w.ball - u * cfg.approach_offset;
                    // Face the ball once close; before that, the direction of approach
                    out.walk_heading = to_ball.norm() > 1e-3 && to_ball.norm() < 1.5 ? bearing(to_ball) : bearing(u);
                    break;
                }
                case Phase::RECEIVE: break;  // zero command: trap and hold
                case Phase::DRIBBLE: {
                    out.command_field = (shot_aim(w) - w.ball).normalized() * cfg.dribble_speed;
                    break;
                }
                case Phase::KICK: {
                    out.command_field = kick_velocity;
                    out.shot          = kick_shot;
                    out.pass_target   = kick_target;
                    break;
                }
            }
            // Walking to meet a pass is as much playing the ball as receiving it
            out.committed     = out.committed || out.intercepting;
            out.command_local = to_local(out.command_field, w.yaw);
            return out;
        }

        /// Seconds since the current phase began
        double time_in_phase() const {
            return phase_time;
        }

    private:
        void enter(Phase next) {
            if (next != state) {
                phase_time = 0.0;
            }
            state    = next;
            settle   = 0.0;
            incoming = false;
        }

        Config cfg;
        Phase state              = Phase::APPROACH;
        double phase_time        = 0.0;
        double settle            = 0.0;
        bool incoming            = false;
        Vec2 kick_velocity       = Vec2::Zero();
        bool kick_shot           = false;
        unsigned int kick_target = 0;
    };

}  // namespace module::strategy::play_ball

#endif  // MODULE_STRATEGY_PLAYBALL_PLAY_BALL_HPP
