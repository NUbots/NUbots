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
/// A fast 2D match simulator for tuning the ball-play behaviour. The decisions are the robot's own code, compiled in
/// from its modules (PlayBall's state machine, play evaluation, FieldPlayer's roles, Support's positions). Only the
/// body is a model: what the walk and each ball-skill policy do with a command, measured in NUSim (see Skills). See
/// README.md.
///
///   soccer2d [games=N] [seed=S] [seconds=T] [n=3] [skill.<name>=v] [home.<name>=v] [away.<name>=v] [trace=file]
///
/// Everything is simulated in the home team's field frame (home attacks -x). The away team sees it turned by 180
/// degrees.
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <map>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "module/purpose/FieldPlayer/src/roles.hpp"
#include "module/purpose/Support/src/positions.hpp"
#include "module/strategy/PlayBall/src/play_ball.hpp"

#include "utility/strategy/play_evaluation.hpp"

namespace pb   = module::strategy::play_ball;
namespace eval = utility::strategy::evaluation;
using Vec2     = Eigen::Vector2d;

namespace {

    /// Every pass and what became of it, if SOCCER2D_PASSES names a file
    std::FILE* pass_log = nullptr;
    /// Every contact, and what the two were doing, if SOCCER2D_CONTACTS names one
    std::FILE* contact_log = nullptr;

    constexpr double DT = 0.04, LENGTH = 14.0, WIDTH = 9.0, GOAL = 2.5, AREA_L = 3.0, AREA_W = 6.0, CIRCLE = 1.5;

    /// The field, for the shared positions
    utility::strategy::evaluation::Model field_model() {
        utility::strategy::evaluation::Model m;
        m.field_length = LENGTH;
        m.field_width  = WIDTH;
        m.goal_width   = GOAL;
        return m;
    }

    /// What the policies do, not what they are asked to do
    struct Skills {
        double walk_speed = 0.9, walk_lag = 0.35, turn_speed = 1.3, turn_lag = 0.2;
        double dribble_lag = 0.45, dribble_gain = 0.85, dribble_radius = 1.0, dribble_spin = 0.8;
        double dribble_loss   = 0.02;  ///< chance per second of losing the ball, with nobody near
        double dribble_tackle = 0.5;   ///< and with each other robot at it
        double kick_sd = 0.11, kick_speed_sd = 0.10, kick_delay = 0.5, kick_miss = 0.04;
        double kick_gain = 1.05, kick_gain_drop = 0.06;  ///< ball speed over command at 3 m/s, and less per m/s above
        double kick_wild = 0.08, kick_wild_sd = 0.8;     ///< some kicks go anywhere
        double kick_fast = 0.35;                         ///< and this many more per m/s of dribble above 0.6
        /// Struck straight from the walk: direction, those that miss or go anywhere (walking slowly, and more at full
        /// speed), falls at full speed, and how long it takes, plus so long a metre
        double block_range = 0.6;  ///< how near the ball an opponent spoils a kick (m)
        double blocked     = 0.85,
               knocked     = 0.4;  ///< a kick with an opponent at the ball fails, a dribble into one loses it
        double strike_sd = 0.16, strike_bad = 0.03, strike_bad_fast = 0.1, strike_fall = 0.02, strike_delay = 0.35,
               strike_pace = 0.95;
        double trap = 0.95, trap_reach = 0.35, trap_speed = 3.7;
        double first = 0.78, first_sd = 0.08, first_gain = 1.1;  ///< first-time passes that come off, out of receive
        double decel      = 0.58;
        double kick_roll  = 0.79;  ///< a kicked ball rolls on as if kicked at this much of its speed
        double start      = 0.4;   ///< a robot that stands takes this long to walk off (s)
        double body       = 0.45;  ///< centres nearer than this touch
        double fall_speed = 0.9;   ///< chance of falling per contact, per m/s of closing speed
        double fall_rate = 0.0005, down_time = 3.0;
        /// How far off other robots are seen (m, each axis), and how long an error lasts (s): NUSim's robots see an
        /// opponent about 0.35 m wrong from the ball, for a while at a time. As fresh errors each step, standing off
        /// cut contacts far more than it does there
        double see_noise = 0.3, see_time = 1.0;
        double latency    = 0.12;
        double save_reach = 0.45;
    };

    /// A team's settings: the robot's, by their names in the headers, and a few of FieldPlayer's and Goalie's
    struct Tactics {
        pb::Config play{};
        module::purpose::positions::Config spots{};
        double own_walk_speed = 0.7, switch_margin = 0.6, tie = 0.5, opponents_margin = 0.5, lone_hysteresis = 0.5;
        double obstacle = 0.8, stop_distance = 0.5, closing_gain = 1.5, min_closing = 0.45, beside = 1.0,
               defend_depth = 3.0, defend_gap = 1.0, goalie_out = 1.0, goalie_saves = 1.0;
        double planner_radius = 1.0;
        double first_time     = 0.0;  ///< play_ball::Config::first_time
        double through        = 0.0;  ///< play_ball::Config::through
        double goalie_up      = 0.0;  ///< the goalie comes up to be passed to while we have the ball
        double goalie_up_hold = 1.0;  ///< and stays up this long after we last had it (s)
        utility::strategy::evaluation::GoalieUp up{};
        double follow = 0.0;  ///< a pass stays its receiver's while it rolls, up to this long (s)
        /// Plays like the scripted opponent instead: straight at the ball, then a hard kick at the goal
        double chaser = 0.0, chaser_kick = 2.6, chaser_sd = 0.4, chaser_prep = 1.0, chaser_walk = 1.0;
    };

    using Setters = std::map<std::string, std::function<double&(Tactics&)>>;
    const Setters& setters() {
#define P(name)                                                   \
    {                                                             \
        #name, [](Tactics & t) -> double& { return t.play.name; } \
    }
#define M(name)                                                                 \
    {                                                                           \
        "model." #name, [](Tactics& t) -> double& { return t.play.model.name; } \
    }
#define S(name)                                                            \
    {                                                                      \
        "spots." #name, [](Tactics& t) -> double& { return t.spots.name; } \
    }
#define T(name)                                              \
    {                                                        \
        #name, [](Tactics & t) -> double& { return t.name; } \
    }
#define U(name)                                                      \
    {                                                                \
        "up." #name, [](Tactics& t) -> double& { return t.up.name; } \
    }
        static const Setters all{T(goalie_up),
                                 T(goalie_up_hold),
                                 U(behind),
                                 U(furthest),
                                 U(fan),
                                 U(off_line),
                                 U(room),
                                 {"first_time", [](Tactics& t) -> double& { return t.first_time; }},
                                 {"through", [](Tactics& t) -> double& { return t.through; }},
                                 T(follow),
                                 P(through_min_probability),
                                 P(through_gain),
                                 P(through_space),
                                 P(chase_speed),
                                 P(strike_announce_distance),
                                 P(strike_near),
                                 P(strike_far),
                                 P(strike_cone),
                                 P(strike_max_ball_speed),
                                 P(strike_max_angle),
                                 P(strike_pressure),
                                 P(strike_race),
                                 P(strike_shot_min),
                                 P(space_min_probability),
                                 P(strike_timeout),
                                 P(strike_finish),
                                 M(lane_clearance),
                                 M(lane_spread),
                                 M(run_speed),
                                 M(run_reaction),
                                 M(through_speed_min),
                                 M(through_speed_max),
                                 M(through_fan),
                                 M(through_margin),
                                 S(through_weight),
                                 S(opponent_clearance),
                                 P(kick_max_angle),
                                 P(power_speed),
                                 P(power_angle),
                                 P(first_time_speed_min),
                                 P(first_time_speed_max),
                                 P(first_time_max_angle),
                                 P(first_time_direction_sd),
                                 P(trap_success),
                                 P(trapped_time),
                                 P(first_time_lockout),
                                 P(approach_opponent_weight),
                                 P(approach_opponent_distance),
                                 P(approach_line_weight),
                                 P(approach_line_distance),
                                 P(cut_off_lead),
                                 P(hold_off_distance),
                                 P(hold_off_time),
                                 P(hold_off_range),
                                 P(hold_off_lead),
                                 P(hold_off_pickup),
                                 P(give_up_lead),
                                 P(hold_off_own_goal),
                                 P(hold_off_ahead),
                                 P(hold_off_slack),
                                 P(hold_off_stay),
                                 P(kick_good_near),
                                 P(kick_good_far),
                                 P(kick_good_side),
                                 P(kick_good_ball_speed),
                                 P(kick_good_wait),
                                 P(own_goal_spread),
                                 P(clear_distance),
                                 P(clear_pressure),
                                 P(clear_speed),
                                 P(approach_offset),
                                 P(approach_goal_weight),
                                 P(pickup_distance),
                                 P(pickup_cone),
                                 P(pickup_max_ball_speed),
                                 P(incoming_min_speed),
                                 P(incoming_radius),
                                 P(incoming_cone),
                                 P(incoming_horizon),
                                 P(incoming_max_distance),
                                 P(intercept_reach),
                                 P(intercept_speed),
                                 P(zone_radius),
                                 P(trap_speed),
                                 P(settle_time),
                                 P(takeover_distance),
                                 P(takeover_speed),
                                 P(takeover_time),
                                 P(takeover_angle),
                                 P(miss_distance),
                                 P(miss_closing_speed),
                                 P(miss_grace),
                                 P(receive_timeout),
                                 P(dribble_speed),
                                 P(dribble_fast_speed),
                                 P(fast_clearance),
                                 P(lost_distance),
                                 P(dribble_horizon),
                                 P(dribble_fan),
                                 P(dribble_fan_step),
                                 P(field_margin),
                                 P(dribble_stickiness),
                                 P(dribble_turn_time),
                                 P(dribble_pass_weight),
                                 P(dribble_contact_cost),
                                 P(dribble_contact_distance),
                                 P(release_distance),
                                 P(release_angle),
                                 P(release_margin),
                                 P(kick_reach),
                                 P(kick_cone),
                                 P(kick_max_ball_speed),
                                 P(kick_stand_cone),
                                 P(kick_stand_time),
                                 P(kick_lockout),
                                 P(kick_gone_distance),
                                 P(kick_timeout),
                                 P(shot_take),
                                 P(shot_min),
                                 P(shoot_distance),
                                 P(pass_discount),
                                 P(dribble_discount),
                                 P(loss_weight),
                                 P(pass_gain),
                                 P(pass_early_bonus),
                                 P(pass_early_distance),
                                 P(pass_free_bonus),
                                 P(pass_free_distance),
                                 P(pass_min_probability),
                                 P(pass_possession),
                                 P(min_possession),
                                 P(pressure_distance),
                                 P(pressed_possession),
                                 P(pass_min_distance),
                                 P(pass_max_distance),
                                 P(first_time_min_probability),
                                 P(first_time_gain),
                                 P(first_time_lead),
                                 P(first_time_success),
                                 P(restart_switch_margin),
                                 P(restart_announce_distance),
                                 P(restart_max_angle),
                                 P(restart_clearance),
                                 P(restart_min_distance),
                                 P(restart_max_wait),
                                 P(penalty_patience),
                                 P(other_touch_distance),
                                 P(no_touch_timeout),
                                 P(aim_speed),
                                 P(aim_tolerance),
                                 P(aim_timeout),
                                 P(aim_settle),
                                 P(aim_abandon_probability),
                                 P(ready_timeout),
                                 P(pass_ready_timeout),
                                 P(shot_aim_tolerance),
                                 P(shot_aim_settle),
                                 P(shot_aim_timeout),
                                 P(aim_give_up),
                                 P(pressed_tolerance),
                                 P(face_tolerance),
                                 P(face_timeout),
                                 P(reface_angle),
                                 P(expect_grace),
                                 P(off_heading_error),
                                 M(rolling_decel),
                                 M(kick_roll),
                                 M(kick_speed_min),
                                 M(kick_speed_max),
                                 M(pass_arrival_speed),
                                 M(shot_speed),
                                 M(kick_direction_sd),
                                 M(receive_reach),
                                 M(receiver_speed),
                                 M(receiver_reaction),
                                 M(opponent_speed),
                                 M(opponent_reaction),
                                 M(opponent_reach),
                                 M(dribble_clearance),
                                 M(dribble_opponent_speed),
                                 M(margin_scale),
                                 M(keeper_zone),
                                 M(keeper_reach),
                                 M(keeper_reaction),
                                 M(free_shot_distance),
                                 M(shot_distance_scale),
                                 M(progress_weight),
                                 S(ahead),
                                 S(wide),
                                 S(field_margin),
                                 S(goal_area_margin),
                                 S(min_ball_distance),
                                 S(search_radius),
                                 S(search_step),
                                 S(space_weight),
                                 S(space_range),
                                 S(crowd_weight),
                                 S(crowd_range),
                                 S(anchor_weight),
                                 S(block_distance),
                                 S(block_behind),
                                 S(block_walk_weight),
                                 S(block_cover_fraction),
                                 S(block_cover_offset),
                                 T(own_walk_speed),
                                 T(switch_margin),
                                 T(tie),
                                 T(opponents_margin),
                                 T(lone_hysteresis),
                                 T(obstacle),
                                 T(stop_distance),
                                 T(closing_gain),
                                 T(min_closing),
                                 T(beside),
                                 T(defend_depth),
                                 T(defend_gap),
                                 T(goalie_out),
                                 T(goalie_saves),
                                 T(planner_radius),
                                 T(chaser),
                                 T(chaser_kick),
                                 T(chaser_sd),
                                 T(chaser_prep),
                                 T(chaser_walk)};
        return all;
    }

    std::map<std::string, double*> skill_names(Skills& s) {
#define K(name) \
    { #name, &s.name }
        return {K(walk_speed),     K(walk_lag),        K(turn_speed),   K(turn_lag),     K(dribble_lag),
                K(dribble_gain),   K(dribble_radius),  K(dribble_spin), K(dribble_loss), K(kick_sd),
                K(kick_gain),      K(kick_speed_sd),   K(kick_delay),   K(kick_miss),    K(trap),
                K(kick_gain_drop), K(dribble_tackle),  K(kick_wild),    K(kick_wild_sd), K(first),
                K(first_sd),       K(first_gain),      K(trap_reach),   K(trap_speed),   K(decel),
                K(body),           K(fall_speed),      K(fall_rate),    K(down_time),    K(see_noise),
                K(see_time),       K(latency),         K(save_reach),   K(kick_fast),    K(strike_sd),
                K(strike_bad),     K(strike_bad_fast), K(strike_fall),  K(strike_delay), K(strike_pace),
                K(kick_roll),      K(start),           K(blocked),      K(block_range),  K(knocked)};
    }

    struct Stats {
        double goals[2]{}, shots[2]{}, passes[2]{}, completed[2]{}, contacts[2]{}, team_contacts[2]{}, falls[2]{},
            off_field[2]{}, dribbled[2]{}, possession[2]{}, crowded[2]{}, restarts[2]{}, first[2]{}, lost[2]{};
        void add(const Stats& o) {
            for (int i = 0; i < 2; ++i) {
                for (auto f : {&Stats::goals,
                               &Stats::shots,
                               &Stats::passes,
                               &Stats::completed,
                               &Stats::contacts,
                               &Stats::team_contacts,
                               &Stats::falls,
                               &Stats::off_field,
                               &Stats::dribbled,
                               &Stats::possession,
                               &Stats::crowded,
                               &Stats::restarts,
                               &Stats::first,
                               &Stats::lost}) {
                    (this->*f)[i] += (o.*f)[i];
                }
            }
        }
    };

    struct Robot {
        int team        = 0;
        unsigned int id = 1;
        bool goalie     = false;
        Vec2 p = Vec2::Zero(), v = Vec2::Zero();
        double yaw = 0.0, w = 0.0, down = 0.0, kick_at = -1.0, trap_retry = 0.0, prep = 0.0, spot_until = -1.0;
        Vec2 spot = Vec2::Zero();
        pb::Logic logic{};
        pb::Decision d{};
        bool playing = false, attacking = false, owner = false, lone = false, their_ball = false, was_committed = false;
        double told_at = -99.0, passed_at = -99.0, ours_at = -99.0;
        Vec2 dribble_v = Vec2::Zero();
        // The team message, as it was `latency` ago
        unsigned int pass_target = 0, ready_for = 0;
        std::optional<Vec2> pass_spot{};
        double standing = 0.0, strike_speed = 0.0, lane_then = 0.0;
        bool striking = false;
        bool has_ball = false;
        std::vector<Vec2> see_errors{};
    };

    double wrap(double a) {
        return pb::wrap(a);
    }

    class Match {
    public:
        Match(const Skills& sk, const Tactics (&tac)[2], int n, unsigned int seed, std::FILE* trace)
            : k(sk), t{tac[0], tac[1]}, rng(seed), trace(trace) {
            for (int team = 0; team < 2; ++team) {
                for (int i = 0; i < n; ++i) {
                    Robot r;
                    r.team                  = team;
                    r.id                    = i + 1;
                    r.goalie                = i == 1;
                    t[team].play.first_time = t[team].first_time > 0.5;
                    t[team].play.through    = t[team].through > 0.5;
                    r.logic.configure(t[team].play);
                    robots.push_back(r);
                }
            }
            kick_off(seed % 2);
        }

        Stats run(double seconds) {
            for (now = 0.0; now < seconds; now += DT) {
                step();
                if (trace != nullptr && ++frame % 1 == 0) {
                    dump();
                }
            }
            return stats;
        }

    private:
        Skills k;
        Tactics t[2];
        std::mt19937 rng;
        std::FILE* trace;
        std::vector<Robot> robots;
        Vec2 ball = Vec2::Zero(), vball = Vec2::Zero();
        double now = 0.0, last_touch_time = -9.0, restart_until = -1.0;
        int last_touch = -1, frame = 0, restart_team = -1, pass_from = -1;
        bool kickoff = false, direct = false, goal_kick = false;
        Vec2 restart_spot = Vec2::Zero();
        std::map<std::pair<int, int>, double> contact_until{};
        /// The pass on its way, for pass_log
        struct {
            int kind = 0, to = 0, striking = 0;
            double p = 0.0, at = 0.0, speed = 0.0, nearest = 0.0, lane_then = 0.0, lane_now = 0.0, off = 0.0;
            Vec2 from = Vec2::Zero();
        } kicked;

        /// How near an opponent of `team` is to the line of the first 2 m of a kick along dir
        double lane(int team, const Vec2& dir) const {
            double best = 9.0;
            for (const auto& o : robots) {
                if (o.team == team || o.down > 0.0) {
                    continue;
                }
                const double s = std::clamp((o.p - ball).dot(dir), 0.0, 2.0);
                best           = std::min(best, (o.p - ball - dir * s).norm());
            }
            return best;
        }
        Stats stats{};

        double normal(double sd) {
            return sd <= 0.0 ? 0.0 : std::normal_distribution<double>(0.0, sd)(rng);
        }
        /// How far off r sees robot number `seen` this step
        Vec2 see_error(Robot& r, std::size_t seen) {
            const double keep = k.see_time > 0.0 ? std::exp(-DT / k.see_time) : 0.0;
            const double sd   = k.see_noise * std::sqrt(1.0 - keep * keep);
            r.see_errors.resize(robots.size(), Vec2::Zero());
            r.see_errors[seen] = keep * r.see_errors[seen] + Vec2(normal(sd), normal(sd));
            return r.see_errors[seen];
        }
        double uniform() {
            return std::uniform_real_distribution<double>(0.0, 1.0)(rng);
        }
        /// The field as team sees it: each attacks -x
        static Vec2 view(const Vec2& p, int team) {
            return team == 0 ? p : Vec2(-p);
        }
        static double view(double a, int team) {
            return team == 0 ? a : wrap(a + M_PI);
        }

        void kick_off(int team) {
            ball = vball = Vec2::Zero();
            begin_restart(team, true, false);
            for (auto& r : robots) {
                const bool ours = r.team == team;
                Vec2 p          = r.goalie    ? Vec2(LENGTH / 2 - 0.4, 0.0)
                                  : r.id == 1 ? Vec2(ours ? 0.6 : 2.2, 0.0)
                                              : Vec2(ours ? 1.0 : 2.6, 2.4 + 0.5 * r.id);
                r.p             = view(p, r.team);
                r.yaw           = view(M_PI, r.team);
                r.v.setZero();
                r.down    = 0.0;
                r.kick_at = -1.0;
                r.logic.reset();
            }
            last_touch = -1;
        }

        void begin_restart(int team, bool kick, bool is_direct) {
            restart_team  = team;
            restart_until = now + 25.0;
            restart_spot  = ball;
            kickoff       = kick;
            direct        = is_direct;
            goal_kick     = false;
            pass_from     = -1;
            stats.restarts[team] += 1;
        }

        void touch(int i) {
            const int team = robots[i].team;
            if (pass_log != nullptr && pass_from >= 0 && now > kicked.at) {
                std::fprintf(pass_log,
                             "%d %d %.2f %d %.2f %.2f %.2f %.2f %.2f %.2f %d %d %.2f %d\n",
                             robots[pass_from].team,
                             kicked.kind,
                             kicked.p,
                             pass_from == i ? 2 : robots[pass_from].team == team,
                             now - kicked.at,
                             (ball - kicked.from).norm(),
                             kicked.speed,
                             kicked.nearest,
                             kicked.lane_then,
                             kicked.lane_now,
                             kicked.to,
                             static_cast<int>(robots[i].id),
                             kicked.off,
                             kicked.striking);
            }
            if (pass_from >= 0 && pass_from != i) {
                if (robots[pass_from].team == team) {
                    stats.completed[team] += 1;
                }
                pass_from = -1;
            }
            if (last_touch >= 0 && robots[last_touch].team != team) {
                stats.lost[1 - team] += 1;
            }
            last_touch      = i;
            last_touch_time = now;
            if (restart_team >= 0 && (ball - restart_spot).norm() > 0.4) {
                restart_team = -1;
            }
        }

        double own_time(const Vec2& p, int team) {
            return eval::ownership_time(p,
                                        ball,
                                        vball.norm() > 0.3 ? vball : Vec2(Vec2::Zero()),
                                        t[team].own_walk_speed,
                                        0.5);
        }

        /// FieldPlayer and Goalie: who does what, then where to walk or what to ask PlayBall
        void decide(Robot& r) {
            const Tactics& c = t[r.team];
            const Vec2 b = view(ball, r.team), me = view(r.p, r.team);
            const bool set_play = restart_team == r.team && !kickoff;
            const bool goalie_plays =
                set_play ? goal_kick : b.x() > LENGTH / 6.0 - (r.goalie && r.attacking ? 1.0 : 0.0);
            const bool goalie_up = std::any_of(robots.begin(), robots.end(), [&](const Robot& o) {
                return o.team == r.team && o.goalie && o.down <= 0.0;
            });
            std::vector<std::pair<unsigned int, double>> times;
            std::vector<unsigned int> owners;
            std::vector<module::purpose::positions::Player> mates;
            std::vector<Vec2> opponents;
            double ours = 1e9, theirs = 1e9;
            bool mate_has_ball = false;
            int spare          = 0;
            for (auto& o : robots) {
                if (o.down > 0.0 && o.team == r.team) {
                    continue;
                }
                const Vec2 p = view(o.p, r.team) + (&o == &r ? Vec2(Vec2::Zero()) : see_error(r, &o - robots.data()));
                const double time = own_time(view(p, r.team), r.team);
                if (o.team != r.team) {
                    opponents.push_back(p);
                    theirs = std::min(theirs, time + 0.3);
                    continue;
                }
                ours = std::min(ours, time);
                if (&o != &r && o.has_ball && (p - b).norm() < (me - b).norm()) {
                    mate_has_ball = true;
                }
                if (&o != &r && o.pass_target == r.id && (p - b).norm() < (me - b).norm()) {
                    r.told_at = now;
                }
                if (!o.goalie || goalie_plays || o.has_ball) {
                    times.emplace_back(o.id, time);
                    if (o.owner) {
                        owners.push_back(o.id);
                    }
                }
                if (!o.goalie) {
                    mates.push_back({o.id, p});
                }
            }
            const unsigned int fastest = module::purpose::roles::choose_attacker(times, owners, c.switch_margin, c.tie);
            const bool restart = restart_team >= 0, our_restart = restart_team == r.team;
            const bool expecting =
                module::purpose::roles::pass_on_its_way(now - r.told_at, vball.norm(), 3.0, std::max(c.follow, 3.0));
            const bool passed =
                c.follow > 0.0 && !expecting
                && module::purpose::roles::pass_on_its_way(now - r.passed_at, vball.norm(), 0.0, c.follow);
            bool attack = expecting || (!mate_has_ball && (r.was_committed || (fastest == r.id && !passed)));
            // (one that has come up plays the passes it gets, wherever that is)
            const bool plays_out = c.goalie_up > 0.5 && (expecting || (r.was_committed && !mate_has_ball));
            if (r.goalie && !goalie_plays && !plays_out) {
                attack = false;
            }
            if (set_play && goal_kick && goalie_up && !expecting) {
                attack = r.goalie;
            }
            r.attacking = attack;
            if (restart && !our_restart) {
                attack = false;
            }
            r.owner   = attack;
            r.playing = attack;
            if (attack) {
                play(r, opponents, our_restart);
                return;
            }
            r.has_ball = r.was_committed = false;
            r.pass_target = r.ready_for = 0;
            r.pass_spot.reset();
            r.logic.reset();

            Vec2 to = me;
            if (r.goalie) {
                const double y = std::clamp(b.y(), -GOAL / 2 + 0.35, GOAL / 2 - 0.35);
                to             = b.x() < 0.0 ? Vec2(LENGTH / 2 - 0.2, 0.0)
                                             : Vec2(LENGTH / 2 - 0.15 * std::pow(y / (GOAL / 2 - 0.35), 2), y);
                if (c.goalie_out > 0.0) {
                    to = utility::strategy::evaluation::goalie_spot(b, c.goalie_out, 0.2, 0.35, field_model());
                }
                if (mate_has_ball) {
                    r.ours_at = now;
                }
                if (c.goalie_up > 0.5 && !restart && now - r.ours_at < c.goalie_up_hold) {
                    to = utility::strategy::evaluation::goalie_up_spot(b, opponents, c.up, field_model()).value_or(to);
                }
                if (c.goalie_saves > 0.5) {
                    if (const auto save =
                            utility::strategy::evaluation::save_spot(me, b, view(vball, r.team), 0.2, field_model())) {
                        to = *save;
                    }
                }
            }
            else {
                r.their_ball = module::purpose::roles::opponents_first(ours, theirs, c.opponents_margin, r.their_ball);
                std::vector<module::purpose::positions::Player> supporters;
                Vec2 back(-1e9, 0.0);
                unsigned int back_id = 0;
                for (const auto& m : mates) {
                    if (m.id == fastest && !(restart && !our_restart)) {
                        continue;
                    }
                    supporters.push_back(m);
                    if (m.position.x() > back.x()) {
                        back    = m.position;
                        back_id = m.id;
                    }
                }
                spare  = static_cast<int>(supporters.size());
                r.lone = spare > 1
                         || module::purpose::roles::lone_player_defends(b.x(),
                                                                        LENGTH,
                                                                        r.their_ball || (restart && !our_restart),
                                                                        c.lone_hysteresis,
                                                                        r.lone);
                if (back_id == r.id && r.lone) {
                    to = utility::strategy::evaluation::defend_spot(b, c.defend_depth, c.defend_gap, field_model());
                }
                else {
                    if (spare > 1) {
                        supporters.erase(std::remove_if(supporters.begin(),
                                                        supporters.end(),
                                                        [&](const auto& m) { return m.id == back_id; }),
                                         supporters.end());
                    }
                    const module::purpose::positions::FieldSize f{LENGTH, WIDTH, 1.0, 4.0, GOAL};
                    const auto spots =
                        r.their_ball && !opponents.empty()
                            ? module::purpose::positions::block_spots(b, opponents, supporters, c.spots, f)
                            : module::purpose::positions::pass_spots(b, supporters.size(), c.spots, f);
                    const auto mine = module::purpose::positions::assign(supporters, spots);
                    if (const auto it = mine.find(r.id); it != mine.end()) {
                        std::vector<Vec2> others;
                        for (const auto& m : mates) {
                            if (m.id != r.id) {
                                others.push_back(m.position);
                            }
                        }
                        // (looked for a few times a second: it is most of the work, and moves slowly)
                        if (now >= r.spot_until || r.their_ball) {
                            r.spot_until = r.their_ball ? now : now + 0.24;
                            r.spot =
                                r.their_ball
                                    ? it->second
                                    : module::purpose::positions::refine(it->second, b, opponents, others, c.spots, f);
                        }
                        to = r.spot;
                    }
                }
            }
            if (restart && !our_restart) {
                const Vec2 from   = to - b;
                const double keep = CIRCLE + 0.5;
                if (from.norm() < keep) {
                    to = b + (from.norm() > 0.05 ? Vec2(from.normalized()) : Vec2(1.0, 0.0)) * keep;
                }
                if (kickoff) {
                    to.x() = std::max(to.x(), 0.3);
                }
            }
            walk(r, view(to, r.team), std::atan2(ball.y() - r.p.y(), ball.x() - r.p.x()), 0.3);
        }

        void play(Robot& r, const std::vector<Vec2>& opponents, bool our_restart) {
            const Tactics& c = t[r.team];
            if (c.chaser > 0.5) {
                const Vec2 goal   = view(Vec2(-LENGTH / 2, 0.0), r.team);
                const Vec2 u      = (goal - ball).normalized();
                const bool behind = (ball - r.p).normalized().dot(u) > 0.8;
                r.prep            = behind && (ball - r.p).norm() < 0.45 && vball.norm() < 0.5 ? r.prep + DT : 0.0;
                if (r.prep > c.chaser_prep && r.kick_at < 0.0) {
                    r.prep    = 0.0;
                    r.kick_at = now + 0.2;
                    r.d.command_field =
                        view(Vec2(pb::heading(pb::bearing(u) + normal(c.chaser_sd)) * c.chaser_kick), r.team);
                    r.d.shot  = true;
                    r.d.phase = pb::Phase::KICK;
                }
                walk(r, ball - u * (behind ? 0.15 : 0.5), pb::bearing(ball - r.p), 0.0);
                r.has_ball = (ball - r.p).norm() < 0.5;
                return;
            }
            pb::World w;
            w.robot        = view(r.p, r.team);
            w.yaw          = view(r.yaw, r.team);
            w.ball_valid   = true;
            w.ball         = view(ball, r.team) + Vec2(normal(k.see_noise / 3), normal(k.see_noise / 3));
            w.ball_vel     = view(vball, r.team);
            w.field_length = LENGTH;
            w.field_width  = WIDTH;
            w.goal_width   = GOAL;
            w.self_id      = r.id;
            w.opponents    = opponents;
            for (const auto& o : robots) {
                if (o.team != r.team || o.id == r.id || o.down > 0.0) {
                    continue;
                }
                w.teammates.push_back(
                    {o.id, view(o.p, r.team), o.pass_target, o.ready_for, o.has_ball, o.pass_spot, o.goalie});
                if (o.pass_target == r.id && (o.p - ball).norm() < (r.p - ball).norm()) {
                    w.expect_from = o.id;
                    w.expect_spot = o.pass_spot;
                }
            }
            if (our_restart && w.expect_from == 0) {
                w.restart = kickoff  ? pb::World::Restart::KICK_OFF
                            : direct ? pb::World::Restart::DIRECT
                                     : pb::World::Restart::INDIRECT;
            }
            const pb::Phase before = r.logic.phase();
            r.d                    = r.logic.tick(w, DT);
            r.was_committed        = r.d.committed;
            r.has_ball             = r.d.has_ball;
            r.pass_target          = r.d.pass_target;
            r.ready_for            = r.d.ready_for;
            r.pass_spot            = r.d.pass_spot;
            switch (r.d.phase) {
                case pb::Phase::APPROACH:
                    walk(r, view(r.d.walk_position, r.team), view(r.d.walk_heading, r.team), 0.0);
                    break;
                case pb::Phase::RECEIVE: walk(r, r.p, r.yaw, 0.05); break;
                case pb::Phase::DRIBBLE: dribble(r); break;
                case pb::Phase::KICK:
                    if (before != pb::Phase::KICK) {
                        const double d = (ball - r.p).norm();
                        r.striking     = r.d.striking;
                        r.lane_then    = lane(r.team, view(r.d.command_field, r.team).normalized());
                        r.strike_speed = r.v.norm();
                        r.kick_at      = now + (r.striking ? k.strike_delay + k.strike_pace * d : k.kick_delay);
                        r.trap_retry   = r.kick_at + 0.1;
                    }
                    if (r.striking && r.kick_at > now) {  // on to the ball, at the pace it was walking
                        const Vec2 to_ball = ball - r.p;
                        const double gap   = to_ball.norm() - 0.25;
                        r.v = gap > 0.0 ? Vec2(to_ball.normalized() * std::min(0.8, 2.0 * gap)) : Vec2(Vec2::Zero());
                        r.w = std::clamp(2.0 * wrap(pb::bearing(to_ball) - r.yaw), -k.turn_speed, k.turn_speed);
                        break;
                    }
                    walk(r, r.p, r.yaw, 0.05);
                    break;
            }
        }

        /// The walk with its planner: at the target, slowing to arrive, round and never quickly at other robots
        void walk(Robot& r, const Vec2& to, double heading, double stop) {
            const Tactics& c = t[r.team];
            const Vec2 e     = to - r.p;
            Vec2 v           = e.norm() < std::max(stop, 0.02)
                                   ? Vec2(Vec2::Zero())
                                   : Vec2(e.normalized()
                                * std::min(k.walk_speed * (c.chaser > 0.5 ? c.chaser_walk : 1.0), 1.5 * e.norm()));
            for (const auto& o : robots) {
                if (&o == &r || v.norm() < 1e-3) {
                    continue;
                }
                const Vec2 d      = o.p + 0.4 * o.v - r.p;
                const double dist = d.norm();
                if (dist < 1e-3 || dist > 2.0) {
                    continue;
                }
                const Vec2 u = d / dist, side = v.normalized() - u * u.dot(v.normalized());
                const double closing = v.dot(u);
                if (closing > 0.0 && dist < 1.6 && e.norm() > dist - 0.3) {
                    const double off = std::abs(d.x() * v.y() - d.y() * v.x()) / v.norm();
                    if (off < c.obstacle) {  // round it, on the side already nearer
                        const Vec2 tangent = side.norm() > 0.05 ? Vec2(side.normalized()) : Vec2(-u.y(), u.x());
                        v = (v.normalized() + tangent * 1.2 * (1.0 - off / c.obstacle)).normalized() * v.norm();
                    }
                }
                const bool at_target = (to - d - r.p).norm() < c.beside;
                const double allowed =
                    std::max(at_target ? c.min_closing : 0.0, c.closing_gain * (dist - c.stop_distance));
                if (v.dot(u) > allowed && v.dot(u) > 0.5 * v.norm()) {
                    v -= (v.dot(u) - allowed) * u;
                }
            }
            // Slower sideways and backwards, and nothing while turning a long way
            const double err   = wrap(heading - r.yaw);
            const double along = v.norm() > 1e-6 ? std::abs(wrap(std::atan2(v.y(), v.x()) - r.yaw)) : 0.0;
            v *= 1.0 - 0.35 * std::min(along / M_PI_2, 1.0);
            r.standing = r.v.norm() > 0.1 || v.norm() < 0.2 ? 0.0 : r.standing + DT;
            if (r.standing > 0.0 && r.standing < k.start) {
                v.setZero();
            }
            r.v += (v - r.v) * std::min(DT / k.walk_lag, 1.0);
            const double turn = std::clamp(2.0 * err, -k.turn_speed, k.turn_speed);
            r.w += (turn - r.w) * std::min(DT / k.turn_lag, 1.0);
        }

        void dribble(Robot& r) {
            const Vec2 want    = view(r.d.command_field, r.team) * k.dribble_gain;
            const double speed = want.norm(), at = std::max(r.dribble_v.norm(), 0.05);
            double err = speed > 1e-6 ? wrap(pb::bearing(want) - r.yaw) : 0.0;
            // Turns on the move are held to the planner's radius; aiming turns on the spot
            const double rate =
                r.d.aiming ? k.dribble_spin
                           : std::min(k.dribble_spin, at / std::max(k.dribble_radius, t[r.team].planner_radius));
            r.w                  = std::clamp(2.0 * err, -rate, rate);
            const double forward = speed * std::max(0.15, std::cos(err));
            const Vec2 v         = pb::heading(r.yaw) * forward;
            r.v += (v - r.v) * std::min(DT / k.dribble_lag, 1.0);
            r.dribble_v        = r.v;
            const bool nearest = std::none_of(robots.begin(), robots.end(), [&](const Robot& o) {
                return &o != &r && o.down <= 0.0 && o.playing && o.d.phase == pb::Phase::DRIBBLE
                       && (o.p - ball).norm() < (r.p - ball).norm();
            });
            if (nearest && (ball - r.p).norm() < 0.75) {
                double risk = k.dribble_loss * (1.0 + std::pow(speed / 1.0, 3));
                for (const auto& o : robots) {
                    if (&o != &r && o.down <= 0.0 && (o.p - ball).norm() < 0.5) {
                        risk += k.dribble_tackle;
                    }
                }
                if (uniform() < risk * DT) {
                    vball        = pb::heading(r.yaw + normal(0.8)) * (0.8 + uniform());
                    r.trap_retry = now + 1.0;
                    touch(index(r));
                }
                else if (now > r.trap_retry) {
                    const Vec2 at_feet = r.p + pb::heading(r.yaw) * 0.25;
                    vball              = r.v + (at_feet - ball) * 3.0;
                    touch(index(r));
                    stats.dribbled[r.team] += r.v.norm() * DT;
                }
            }
        }

        int index(const Robot& r) const {
            return static_cast<int>(&r - robots.data());
        }

        void kicks() {
            for (auto& r : robots) {
                if (r.kick_at < 0.0 || now < r.kick_at) {
                    continue;
                }
                r.kick_at         = -1.0;
                const double fast = std::clamp((r.strike_speed - 0.45) / 0.45, 0.0, 1.0);
                const double bad  = r.striking ? k.strike_bad + k.strike_bad_fast * fast
                                               : k.kick_wild + k.kick_fast * std::max(0.0, r.v.norm() - 0.6);
                if (r.striking && uniform() < k.strike_fall * fast) {
                    fall(r);
                    continue;
                }
                const bool crowded = std::any_of(robots.begin(), robots.end(), [&](const Robot& o) {
                    return o.team != r.team && o.down <= 0.0 && (o.p - ball).norm() < k.block_range;
                });
                if (crowded && uniform() < k.blocked) {
                    vball = pb::heading(pb::bearing(view(r.d.command_field, r.team)) + normal(1.0)) * (1.5 * uniform());
                    r.trap_retry = now + 0.6;
                    touch(index(r));
                    continue;
                }
                if ((ball - r.p).norm() > 0.6 || uniform() < (r.striking ? bad / 2 : k.kick_miss)) {
                    continue;
                }
                const Vec2 c       = view(r.d.command_field, r.team);
                const double gain  = k.kick_gain - k.kick_gain_drop * std::max(0.0, c.norm() - 3.0);
                const double speed = c.norm() * gain * k.kick_roll * std::max(0.3, 1.0 + normal(k.kick_speed_sd));
                const double sd    = uniform() < bad ? k.kick_wild_sd : r.striking ? k.strike_sd : k.kick_sd;
                const double off   = std::abs(wrap(pb::bearing(c) - r.yaw));
                vball = pb::heading(pb::bearing(c) + normal(sd * (r.striking ? 1.0 : 1.0 + 0.5 * off))) * speed;
                ball += vball * DT;
                touch(index(r));
                r.trap_retry = now + 1.0;
                if (r.d.shot) {
                    stats.shots[r.team] += 1;
                }
                else {
                    stats.passes[r.team] += 1;
                    pass_from        = index(r);
                    r.passed_at      = r.d.pass_target != 0 ? now : -99.0;
                    kicked.kind      = static_cast<int>(r.d.choice.kind) + (r.d.pass_spot ? 10 : 0);
                    kicked.p         = r.d.choice.pass_probability;
                    kicked.at        = now;
                    kicked.from      = ball;
                    kicked.speed     = speed;
                    kicked.to        = static_cast<int>(r.d.pass_target);
                    kicked.lane_then = r.lane_then;
                    kicked.lane_now  = lane(r.team, c.normalized());
                    kicked.off       = std::abs(wrap(pb::bearing(vball) - pb::bearing(c)));
                    kicked.striking  = r.striking;
                    kicked.nearest   = 9.0;
                    for (const auto& o : robots) {
                        kicked.nearest =
                            o.team != r.team ? std::min(kicked.nearest, (o.p - ball).norm()) : kicked.nearest;
                    }
                }
                if (restart_team == r.team) {
                    restart_team = -1;
                }
            }
        }

        void contacts() {
            for (std::size_t i = 0; i < robots.size(); ++i) {
                Robot& a = robots[i];
                if (a.down <= 0.0 && uniform() < k.fall_rate * DT) {
                    fall(a);
                }
                for (std::size_t j = i + 1; j < robots.size(); ++j) {
                    Robot& b          = robots[j];
                    const Vec2 d      = b.p - a.p;
                    const double dist = std::max(d.norm(), 1e-3);
                    if (dist >= k.body) {
                        continue;
                    }
                    const Vec2 u         = d / dist;
                    const double closing = std::max(0.0, (a.v - b.v).dot(u));
                    double& until        = contact_until[{static_cast<int>(i), static_cast<int>(j)}];
                    if (now > until) {
                        if (contact_log != nullptr) {
                            const auto what = [](const Robot& r) {
                                return r.goalie && !r.playing ? 9 : r.playing ? static_cast<int>(r.d.phase) : 8;
                            };
                            std::fprintf(contact_log,
                                         "%d %d %d %d %.2f %.2f %.2f %.2f %d %d\n",
                                         a.team,
                                         b.team,
                                         what(a),
                                         what(b),
                                         closing,
                                         a.v.dot(u),
                                         -b.v.dot(u),
                                         (ball - a.p).norm(),
                                         a.down > 0.0,
                                         b.down > 0.0);
                        }
                        for (Robot* r : {&a, &b}) {
                            (a.team == b.team ? stats.team_contacts : stats.contacts)[r->team] +=
                                a.team == b.team ? 0.5 : 1.0;
                            if (r->down <= 0.0 && uniform() < k.fall_speed * closing) {
                                fall(*r);
                            }
                        }
                    }
                    if (now > until && closing > 0.15) {
                        for (Robot* r : {&a, &b}) {
                            if (r->playing && r->d.phase == pb::Phase::DRIBBLE && (ball - r->p).norm() < 0.6
                                && uniform() < k.knocked) {
                                vball         = pb::heading(r->yaw + normal(1.2)) * (0.4 + uniform());
                                r->trap_retry = now + 0.8;
                            }
                        }
                    }
                    until = now + 1.0;
                    a.p -= u * (k.body - dist) / 2;
                    b.p += u * (k.body - dist) / 2;
                    if (closing > 0.0) {
                        a.v -= u * closing / 2;
                        b.v += u * closing / 2;
                    }
                }
            }
        }

        void fall(Robot& r) {
            r.down = k.down_time;
            r.v.setZero();
            r.w        = 0.0;
            r.kick_at  = -1.0;
            r.has_ball = r.was_committed = r.owner = false;
            r.pass_target = r.ready_for = 0;
            r.logic.reset();
            stats.falls[r.team] += 1;
        }

        /// The rolling ball against feet: trapped by a receiver, saved or knocked on by anyone else
        void feet() {
            for (std::size_t i = 0; i < robots.size(); ++i) {
                Robot& r = robots[i];
                if (r.down > 0.0 || now < r.trap_retry || (r.playing && r.d.phase == pb::Phase::DRIBBLE)) {
                    continue;
                }
                const Vec2 d         = ball - r.p;
                const double speed   = vball.norm();
                const bool receiving = r.playing && t[r.team].chaser < 0.5 && r.d.phase == pb::Phase::RECEIVE;
                const double reach   = receiving ? k.trap_reach : r.goalie && speed > 1.5 ? k.save_reach : 0.2;
                if (d.norm() > reach) {
                    continue;
                }
                if (receiving && r.d.first_time && speed > 0.5) {
                    const Vec2 c = view(r.d.command_field, r.team);
                    touch(static_cast<int>(i));
                    stats.first[r.team] += 1;
                    vball = uniform() < k.first ? Vec2(pb::heading(pb::bearing(c) + normal(k.first_sd)) * c.norm()
                                                       * k.first_gain * k.kick_roll)
                                                : Vec2(pb::heading(pb::bearing(vball) + normal(1.2)) * speed * 0.6);
                    (r.d.shot ? stats.shots : stats.passes)[r.team] += 1;
                    pass_from    = r.d.shot ? -1 : static_cast<int>(i);
                    r.trap_retry = now + 1.0;
                    continue;
                }
                if (receiving && speed < k.trap_speed && uniform() < k.trap) {
                    vball = (r.p + pb::heading(r.yaw) * 0.22 - ball) * 1.0;
                }
                else if (receiving && speed < 0.3) {
                    continue;
                }
                else if (speed > 0.3 || r.v.norm() > 0.2) {
                    const Vec2 n = d.norm() > 1e-3 ? Vec2(d.normalized()) : pb::heading(r.yaw);
                    vball        = n * std::max(0.25 * speed, 0.3) + r.v + Vec2(normal(0.2), normal(0.2));
                    r.trap_retry = now + 0.4;
                }
                else {
                    continue;
                }
                touch(static_cast<int>(i));
            }
        }

        void referee() {
            if (restart_team >= 0) {
                if (now > restart_until) {
                    restart_team = -1;
                }
                return;
            }
            if (std::abs(ball.x()) < LENGTH / 2 && std::abs(ball.y()) < WIDTH / 2) {
                return;
            }
            const int by = last_touch >= 0 ? robots[last_touch].team : 0;
            if (std::abs(ball.x()) >= LENGTH / 2) {
                const int end = ball.x() < 0.0 ? 0 : 1;  // the goal home attacks is at -x
                if (std::abs(ball.y()) < GOAL / 2) {
                    stats.goals[end] += 1;
                    kick_off(1 - end);
                    return;
                }
                const double s = ball.x() < 0.0 ? -1.0 : 1.0, y = ball.y() > 0.0 ? 1.0 : -1.0;
                if (by == end) {
                    ball = Vec2(s * (LENGTH / 2 - 1.0), y * 1.2);
                    vball.setZero();
                    begin_restart(1 - end, false, true);
                    goal_kick = true;
                }
                else {
                    ball = Vec2(s * LENGTH / 2, y * WIDTH / 2);
                    vball.setZero();
                    begin_restart(end, false, true);
                }
            }
            else {
                ball.y() = ball.y() > 0.0 ? WIDTH / 2 : -WIDTH / 2;
                vball.setZero();
                begin_restart(1 - by, false, false);
            }
            for (auto& r : robots) {
                r.logic.reset();
                r.kick_at = -1.0;
                r.told_at = r.passed_at = -99.0;
                r.was_committed         = false;
            }
        }

        void step() {
            for (auto& r : robots) {
                if (r.down > 0.0) {
                    r.down -= DT;
                    continue;
                }
                decide(r);
            }
            kicks();
            for (auto& r : robots) {
                r.p += r.v * DT;
                r.yaw = wrap(r.yaw + r.w * DT);
                if (std::abs(r.p.x()) > LENGTH / 2 + 0.6 || std::abs(r.p.y()) > WIDTH / 2 + 0.6) {
                    stats.off_field[r.team] += DT;
                }
            }
            contacts();
            feet();
            ball += vball * DT;
            const double s = vball.norm();
            vball *= s > k.decel * DT ? (s - k.decel * DT) / s : 0.0;
            if (last_touch >= 0 && now - last_touch_time < 3.0) {
                stats.possession[robots[last_touch].team] += DT;
            }
            for (int team = 0; team < 2; ++team) {
                int near = 0;
                for (const auto& r : robots) {
                    near += r.team == team && r.down <= 0.0 && (r.p - ball).norm() < 0.6;
                }
                stats.crowded[team] += near > 1 ? DT : 0.0;
            }
            referee();
        }

        void dump() {
            std::fprintf(trace, "%.2f %.2f %.2f %d", now, ball.x(), ball.y(), restart_team);
            for (const auto& r : robots) {
                std::fprintf(trace,
                             " %.2f %.2f %.2f %d",
                             r.p.x(),
                             r.p.y(),
                             r.yaw,
                             r.down > 0.0 ? 9
                             : r.playing  ? static_cast<int>(r.d.phase)
                                          : 8);
            }
            std::fprintf(trace, " %.0f %.0f\n", stats.goals[0], stats.goals[1]);
        }
    };

}  // namespace

int main(int argc, char** argv) {
    if (const char* path = std::getenv("SOCCER2D_PASSES")) {
        pass_log = std::fopen(path, "a");
        std::setvbuf(pass_log, nullptr, _IOLBF, 4096);  // whole lines, as several processes may share it
    }
    if (const char* path = std::getenv("SOCCER2D_CONTACTS")) {
        contact_log = std::fopen(path, "a");
        std::setvbuf(contact_log, nullptr, _IOLBF, 4096);
    }
    Skills skills;
    Tactics tactics[2];
    int games = 100, n = 3;
    unsigned int seed = 1;
    double seconds    = 600.0;
    std::string trace_file;
    auto names = skill_names(skills);
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto eq         = arg.find('=');
        const std::string key = arg.substr(0, eq), value = eq == std::string::npos ? "" : arg.substr(eq + 1);
        const std::string rest = key.size() > 5 ? key.substr(5) : "";
        if (key == "games") {
            games = std::stoi(value);
        }
        else if (key == "seed") {
            seed = static_cast<unsigned int>(std::stoul(value));
        }
        else if (key == "seconds") {
            seconds = std::stod(value);
        }
        else if (key == "n") {
            n = std::stoi(value);
        }
        else if (key == "trace") {
            trace_file = value;
        }
        else if (key.rfind("skill.", 0) == 0 && names.count(key.substr(6)) != 0) {
            *names.at(key.substr(6)) = std::stod(value);
        }
        else if ((key.rfind("home.", 0) == 0 || key.rfind("away.", 0) == 0) && setters().count(rest) != 0) {
            setters().at(rest)(tactics[key[0] == 'h' ? 0 : 1]) = std::stod(value);
        }
        else {
            std::cerr << "unknown setting " << arg << "\n";
            return 2;
        }
    }
    std::FILE* trace = trace_file.empty() ? nullptr : std::fopen(trace_file.c_str(), "w");
    const int workers =
        trace != nullptr
            ? 1
            : std::max(
                1,
                std::min(games, std::getenv("SOCCER2D_THREADS") ? std::atoi(std::getenv("SOCCER2D_THREADS")) : 4));
    std::vector<Stats> results(games);
    std::vector<std::thread> pool;
    for (int worker = 0; worker < workers; ++worker) {
        pool.emplace_back([&, worker] {
            for (int g = worker; g < games; g += workers) {
                results[g] = Match(skills, tactics, n, seed + g, trace).run(seconds);
            }
        });
    }
    for (auto& thread : pool) {
        thread.join();
    }
    if (trace != nullptr) {
        std::fclose(trace);
    }
    Stats all;
    double wins = 0.0, losses = 0.0, diff2 = 0.0, diff = 0.0;
    for (const auto& s : results) {
        all.add(s);
        const double d = s.goals[0] - s.goals[1];
        wins += d > 0;
        losses += d < 0;
        diff += d;
        diff2 += d * d;
    }
    const double mean = diff / games, sem = std::sqrt(std::max(0.0, diff2 / games - mean * mean) / games);
    std::printf("{\"games\":%d,\"wins\":%.0f,\"losses\":%.0f,\"goal_diff\":%.3f,\"goal_diff_sem\":%.3f",
                games,
                wins,
                losses,
                mean,
                sem);
    const std::pair<const char*, double(Stats::*)[2]> fields[] = {{"goals", &Stats::goals},
                                                                  {"shots", &Stats::shots},
                                                                  {"passes", &Stats::passes},
                                                                  {"completed", &Stats::completed},
                                                                  {"contacts", &Stats::contacts},
                                                                  {"team_contacts", &Stats::team_contacts},
                                                                  {"falls", &Stats::falls},
                                                                  {"off_field_s", &Stats::off_field},
                                                                  {"dribbled_m", &Stats::dribbled},
                                                                  {"possession_s", &Stats::possession},
                                                                  {"crowded_s", &Stats::crowded},
                                                                  {"restarts", &Stats::restarts},
                                                                  {"first_time", &Stats::first},
                                                                  {"turnovers", &Stats::lost}};
    for (const auto& [name, f] : fields) {
        std::printf(",\"%s\":[%.2f,%.2f]", name, (all.*f)[0] / games, (all.*f)[1] / games);
    }
    std::printf("}\n");
    return 0;
}
