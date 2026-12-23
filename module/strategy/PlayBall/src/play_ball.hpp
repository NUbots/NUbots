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
#include <limits>
#include <optional>
#include <vector>

#include "utility/strategy/play_evaluation.hpp"

/// The ball-playing state machine of strategy::PlayBall, free of NUClear so it can be tested on its own. It decides,
/// one control step at a time, whether the robot walks (to the ball) or runs one of skill::RLSkills' ball-skill
/// policies, and with what command. Only the hand-overs the policies were trained on are used where it can be helped:
///
///   walk -> receive        walking up to a ball at rest, or a pass rolling in
///   receive -> dribble     once the ball has settled at the feet
///   dribble -> kick        a shot at goal, or a pass to a teammate
///   kick -> walk           after the kick lockout (untrained, but the only way back to the ball)
///   receive/dribble -> walk when the ball gets away
///
/// What to do with the ball is decided by utility::strategy::evaluation (see play_evaluation.hpp): every step of the
/// dribble scores a shot, a pass to each teammate and a dribble in each of a fan of directions, by their chance of
/// working times what the ball would be worth afterwards, less what losing it would cost.
///
/// Everything is in the field frame {f} (x towards our own goal, so the goal we attack is at -x), in metres, seconds
/// and radians.
namespace module::strategy::play_ball {

    namespace eval = utility::strategy::evaluation;
    using Vec2     = Eigen::Vector2d;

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

    /// A unit vector along a bearing
    inline Vec2 heading(double a) {
        return {std::cos(a), std::sin(a)};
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

    struct Config {
        /// The models the decisions are made with (field size comes from the World each step)
        eval::Model model{};

        /// Approach: the walk aims approach_offset behind the ball, coming at it from between the robot's own
        /// direction and the goal's (approach_goal_weight 0: straight at the ball, 1: as much from behind it as
        /// towards it)
        double approach_offset = 0.3;
        /// @brief How much the approach comes from behind the ball towards the goal, 0 to 1
        double approach_goal_weight = 0.6;
        /// An opponent within approach_opponent_distance (m) of the ball: come at it from the other side, this much
        double approach_opponent_weight = 1.0;
        /// @brief How near the ball an opponent is approached from the other side of (m)
        double approach_opponent_distance = 0.8;
        /// A ball within approach_line_distance (m) of a line is come at from outside, this much, and only picked up
        /// facing back in, so it isn't pushed out
        double approach_line_weight = 2.0;
        /// @brief How near a line the ball is approached from outside (m)
        double approach_line_distance = 0.8;
        /// An opponent taking the ball towards our goal can't be caught from behind: go to a point between the ball and
        /// our goal, this far ahead of the ball per metre we are from it. 0: always straight at the ball
        double cut_off_lead = 1.0;
        /// An opponent that has the ball and is nearer it than us isn't walked into: from our goal's side we stand this
        /// far (m) from the ball, in the way of a shot, until it comes loose or for hold_off_time (s). 0: straight at
        /// it
        double hold_off_distance = 0.0;
        /// @brief The longest an opponent with the ball is stood off from (s)
        double hold_off_time = 3.0;
        /// An opponent this near the ball (m) is stood off from, if no further from it than us less hold_off_lead (m).
        /// Below 0, also one that far behind us, who would get there at about the same time
        double hold_off_range = 0.5;
        /// @brief How much nearer the ball than us an opponent must be to be stood off from (m)
        double hold_off_lead = 0.2;
        /// Whether a ball being stood off from is left even when it is close enough to dribble
        double hold_off_pickup = 0.0;
        /// With the ball this near our goal (m) it is challenged for all the same
        double hold_off_own_goal = 0.0;
        /// Stand in front of where the ball will be this much later (s), as it is dribbled, rather than where it is:
        /// going to where it is ends up trailing beside a dribbler
        double hold_off_ahead = 0.0;
        /// Once stood off from, an opponent is still taken to have the ball this much further from it (m), for
        /// hold_off_stay (s) after it was last within hold_off_range: a dribbled ball runs ahead of them, and where we
        /// see them jumps about. A ball we are nearer to is gone for all the same.
        double hold_off_slack = 0.0;
        /// @brief How long an opponent is still taken to have the ball after it was last within hold_off_range (s)
        double hold_off_stay = 0.5;
        /// A dribble is given up to an opponent this much nearer the ball than us (m), to stand off instead. 0: never
        double give_up_lead = 0.0;
        /// Walking up to a still or slow ball hands over to the dribble once it is this close, in front and inside this
        /// cone: the states the dribble was trained to take over from the walk in
        double pickup_distance = 0.7;
        /// @brief How far off the heading the ball can be to start dribbling it (rad)
        double pickup_cone = 0.35;
        /// @brief The fastest a ball can be rolling to start dribbling it (m/s)
        double pickup_max_ball_speed = 0.7;

        /// A pass rolling in: faster than this, coming closer, passing within incoming_radius of the robot within
        /// incoming_horizon seconds, from no further than incoming_max_distance. A pass that will pass further away,
        /// but within intercept_reach, is walked to: the robot goes to where the ball's path passes closest (or where
        /// it will stop, if sooner), facing the ball. One the robot does not face to within incoming_cone is turned to
        /// first. The radius, cone and distance are about what the receive policy was trained on.
        double incoming_min_speed = 0.6;
        /// @brief How near the robot a pass must be going to go to be received where it stands (m)
        double incoming_radius = 0.35;
        /// @brief How far off the heading the ball can be before the robot turns to face it first (rad)
        double incoming_cone = 0.4;
        /// @brief How soon a pass must get here to count as rolling in (s)
        double incoming_horizon = 6.0;
        /// @brief How far away a pass can be and count as rolling in (m)
        double incoming_max_distance = 7.0;
        /// @brief How far the robot goes to meet a pass that would miss it (m)
        double intercept_reach = 2.5;
        /// How fast the robot is counted on to walk to a rolling ball, setting off from a stand (m/s)
        double intercept_speed = 0.5;

        /// Receive hands over to dribble once the ball has stayed within zone_radius of `zone` (robot yaw frame) and
        /// slower than trap_speed for settle_time, or (nothing rolling in) is close and slow after takeover_time
        Vec2 zone = Vec2(0.18, 0.0);
        /// @brief How far from `zone` the ball can be and count as trapped (m)
        double zone_radius = 0.22;
        /// @brief The fastest the ball can be rolling and count as trapped (m/s)
        double trap_speed = 0.3;
        /// @brief How long the ball must stay trapped before the dribble takes over (s)
        double settle_time = 0.4;
        /// @brief How near the ball must be for the dribble to take over when nothing is rolling in (m)
        double takeover_distance = 0.6;
        /// @brief The fastest the ball can be rolling for that (m/s)
        double takeover_speed = 0.5;
        /// @brief How long the robot must have been receiving for that (s)
        double takeover_time = 0.8;
        /// @brief How far off the heading the ball can be for that (rad)
        double takeover_angle = 0.6;
        /// Receive gives up: the ball is further than miss_distance and closing slower than miss_closing_speed
        /// (miss_grace after the start), or receive_timeout has passed with no settle
        double miss_distance = 1.0;
        /// @brief A ball beyond miss_distance has to be coming at least this fast to be waited for (m/s)
        double miss_closing_speed = 0.15;
        /// @brief How long after starting to receive before a pass can be given up as missed (s)
        double miss_grace = 0.5;
        /// @brief The longest a pass is received for without being trapped (s)
        double receive_timeout = 5.0;

        /// Dribble speed (ball velocity, 0.4 to 1.8 m/s); dribble_fast_speed with no opponent within fast_clearance
        /// of the ball. The ball counts as lost beyond lost_distance.
        double dribble_speed = 0.8;
        /// @brief Dribble speed with no opponent near (ball velocity, m/s)
        double dribble_fast_speed = 1.2;
        /// @brief How far from the ball every opponent must be to dribble fast (m)
        double fast_clearance = 2.5;
        /// @brief How far the ball can get from the robot before the dribble has lost it (m)
        double lost_distance = 1.0;
        /// The dribble directions scored: dribble_fan either side of the goal's direction, every dribble_fan_step,
        /// looking dribble_horizon ahead, kept field_margin inside the lines. The direction being dribbled in gets
        /// dribble_stickiness added, so it does not flick between near-equal ones.
        double dribble_horizon = 1.5;
        /// @brief How far either side of the goal's direction dribbles are scored (rad)
        double dribble_fan = 1.83;
        /// @brief The angle between the directions scored (rad)
        double dribble_fan_step = 0.26;
        /// @brief How far inside the lines a dribble is kept (m)
        double field_margin = 0.4;
        /// @brief Added to the value of the direction being dribbled in
        double dribble_stickiness = 0.03;
        /// Turning the ball takes this long (s) a radian off the heading, which opponents have to close in. 0: not
        /// counted
        double dribble_turn_time = 0.0;
        /// What a dribble leads to also counts the best pass to feet there would be from its end, this much. 0: only
        /// the shot and the ground gained
        double dribble_pass_weight = 0.0;
        /// Not into other robots: a direction that takes the robot within dribble_contact_distance (m) of one costs up
        /// to this much of its value, however likely it is to keep the ball
        double dribble_contact_cost = 0.0;
        /// @brief How near another robot a dribble can go before it costs anything (m)
        double dribble_contact_distance = 0.8;
        /// Letting the ball go before being closed down: with an opponent within release_distance (m) of the ball it is
        /// played at once, without turning to aim, up to release_angle (rad) off the heading: the best of a shot, a
        /// pass and into space that is worth more than dribbling on, less release_margin. 0: never
        double release_distance = 0.0;
        /// @brief How far off the heading the ball can be let go (rad)
        double release_angle = 0.8;
        /// @brief How much less than dribbling on letting it go can be worth
        double release_margin = 0.0;

        /// The ball must be this close, and within kick_cone of the heading, to kick it
        double kick_reach = 0.45;
        /// Where the ball is struck cleanly from (m, robot yaw frame) and how slow it has to be (m/s): waited for when
        /// aiming a pass or shot, for up to kick_good_wait (s) once faced, and not with an opponent at the ball
        double kick_good_near = 0.12;
        /// @brief The furthest ahead the ball is struck cleanly from (m)
        double kick_good_far = 0.34;
        /// @brief The furthest to either side the ball is struck cleanly from (m)
        double kick_good_side = 0.08;
        /// @brief The fastest the ball can be rolling to be struck cleanly (m/s)
        double kick_good_ball_speed = 0.6;
        /// @brief The longest a clean strike is waited for once faced (s)
        double kick_good_wait = 1.5;
        /// @brief How far off the heading the ball can be and still be kicked (rad)
        double kick_cone = 0.7;
        /// The kick policy's trained range: no kick further than kick_max_angle off the heading, none faster than
        /// power_speed beyond power_angle. Kicks off the heading are less accurate: the direction error grows by
        /// off_heading_error per radian off it.
        double kick_max_angle = 2.356;
        /// @brief The fastest kick beyond power_angle (m/s)
        double power_speed = 4.5;
        /// @brief How far off the heading any kick speed can be played (rad)
        double power_angle = 0.785;
        /// @brief Direction error added per radian the kick is off the heading (rad)
        double off_heading_error = 0.5;
        /// The states the kick was trained to start from: a dribble, the ball rolling no faster than
        /// kick_max_ball_speed, or standing (not walking) with the ball within kick_stand_cone of the heading. So a
        /// kick from the walk (our restarts) waits until the robot has stood for kick_stand_time.
        double kick_max_ball_speed = 1.2;
        /// @brief How far off the heading the ball can be to be kicked from standing (rad)
        double kick_stand_cone = 0.4;
        /// @brief How long the robot must have stood before a kick from standing (s)
        double kick_stand_time = 0.5;
        /// Striking the ball straight from the walk up to it, with no dribble or standing first: once it is strike_near
        /// to strike_far (m) away, within strike_cone (rad) of the heading and rolling slower than
        /// strike_max_ball_speed (m/s), in any direction up to strike_max_angle off the heading. strike_far 0: never.
        /// An opponent within strike_pressure (m) of the ball leaves no time to dribble: then the ball is always struck
        /// if it can be.
        double strike_near = 0.35;
        /// @brief The furthest the ball is struck from in the walk (m). 0: never
        double strike_far = 0.0;
        /// @brief How far off the heading the ball can be for a strike (rad)
        double strike_cone = 0.3;
        /// @brief The fastest the ball can be rolling for a strike (m/s)
        double strike_max_ball_speed = 0.5;
        /// @brief How far off the heading a strike can send the ball (rad)
        double strike_max_angle = 2.2;
        /// It takes a while for the ball to leave: 0.35 s, and about as long again as the walk there. It is only struck
        /// if that is this much sooner (s) than any opponent can be at the ball. -10: whoever is near
        double strike_race = -10.0;
        /// @brief How near the ball an opponent leaves no time to dribble, so it is struck if it can be (m)
        double strike_pressure = 2.0;
        /// The least chance of scoring a strike at goal is taken with
        double strike_shot_min = 0.2;
        /// ...and of one of us getting to it first when it is struck into space
        double space_min_probability = 0.5;
        /// How long a strike is given to reach the ball (s), and how long after it has gone the robot stands (s)
        double strike_timeout = 2.5;
        /// @brief How long the robot stands after a strike's ball has gone (s)
        double strike_finish = 0.4;
        /// After a kick the robot stands this long (the kick policy finishes its swing and stands) before walking
        double kick_lockout = 1.2;
        /// The kick policy takes its time over some strikes, so after the lockout it carries on until the ball is
        /// kick_gone_distance (m) from the robot, for up to kick_timeout (s) in all. 0: only the lockout
        double kick_gone_distance = 0.7;
        /// @brief The longest a kick is given in all (s)
        double kick_timeout = 1.2;

        /// Deciding: a shot good enough to take whatever else is on, the discount on what a pass and a dribble lead
        /// to (later is less certain), how much what losing the ball costs counts, how much better than the best
        /// dribble a pass must be, and how long the ball must be held before passing or shooting
        double shot_take = 0.65;
        /// A shot is never taken with less chance than shot_min; within shoot_distance of the goal (about the penalty
        /// area) it is taken whenever it has that much
        double shot_min = 0.15;
        /// @brief How near the goal any shot with a chance of at least shot_min is taken (m)
        double shoot_distance = 3.5;
        /// @brief What the value of where a pass leads is multiplied by, as later is less certain
        double pass_discount = 0.95;
        /// @brief What the value of where a dribble leads is multiplied by
        double dribble_discount = 0.9;
        /// @brief How much what losing the ball would cost counts
        double loss_weight = 0.6;
        /// @brief How much more than the best dribble a pass must be worth
        double pass_gain = 0.0;
        /// With an opponent within pass_early_distance of the ball (m), a pass is worth this much more, to have it gone
        /// before they are here. 0: no more than otherwise
        double pass_early_bonus = 0.0;
        /// @brief How near the ball an opponent makes passing early worth more (m)
        double pass_early_distance = 1.8;
        /// Added to a pass's value when choosing it over dribbling, if no opponent is within pass_free_distance of the
        /// receiver: a free teammate is passed to a little sooner than the values alone say
        double pass_free_bonus = 0.12;
        /// @brief How far from every opponent a receiver is free (m)
        double pass_free_distance = 1.5;
        /// A pass is not started with less chance of arriving than pass_min_probability. It needs the ball held only
        /// for pass_possession, as it is aimed first anyway
        double pass_min_probability = 0.5;
        /// @brief How long the ball must be held before a pass is started (s)
        double pass_possession = 0.4;
        /// @brief How long the ball must be held before a shot (s)
        double min_possession = 1.0;
        /// An opponent within pressure_distance of the ball leaves no time: then the ball need only be held for
        /// pressed_possession, a shot from further out need only beat the best dribble, and it is kicked once faced
        double pressure_distance = 0.8;
        /// @brief How long the ball must be held before passing or shooting when pressed (s)
        double pressed_possession = 0.4;
        /// Through balls: played for a teammate to run on to, if at least through_min_probability likely to be ours,
        /// and worth through_gain more than the best pass to its feet
        bool through = false;
        /// @brief The least chance of being ours a through ball is played with
        double through_min_probability = 0.7;
        /// @brief How much more than the best pass to feet a through ball must be worth
        double through_gain = 0.0;
        /// ...and with no opponent within this of the ball (m), who would be in the way before it is kicked
        double through_space = 0.0;
        /// A rolling ball is walked to where it can first be reached, rather than to where it is, at this speed (m/s).
        /// 0: to where it is
        double chase_speed = 0.0;
        /// The pass a strike will be is told to its receiver once this near the ball (m), so it can set off
        double strike_announce_distance = 0.0;
        /// Teammates are passed to only from pass_min_distance to pass_max_distance away
        double pass_min_distance = 2.0;
        /// @brief The furthest teammate that is passed to (m)
        double pass_max_distance = 8.0;

        /// Our restarts (kick-off, throw-in, corner, goal kick, free kick) are one scripted kick, as the HSL rules
        /// let the kicker touch the ball only once until another player has. The ball is held until a teammate at
        /// least restart_min_distance away is known, then passed to the one likeliest to get it, aimed as any pass is
        /// but whatever its chance. From a direct restart (corner, goal kick, direct free kick) a shot worth
        /// shot_take is taken instead; from a kick-off or throw-in a goal cannot be scored directly. After
        /// restart_max_wait with no teammate (ball holding is 5 s at most) the usual choice takes over. After the
        /// kick, the kicker keeps off the ball until another robot has been within other_touch_distance of it, or
        /// for no_touch_timeout.
        double restart_min_distance = 1.5;
        /// @brief The longest a restart waits for a teammate to pass to (s)
        double restart_max_wait = 4.0;
        /// Our penalty is one kick from standing, once the ball is well placed, or after this long at the ball (s) from
        /// wherever it can be kicked
        double penalty_patience = 5.0;
        /// How much likelier (chance of arriving) a pass to another teammate must be to change receiver
        double restart_switch_margin = 0.25;
        /// The receiver is told of the pass once the kicker is this near the ball. Told sooner, it would stop where it
        /// is rather than get to where it can be passed to.
        double restart_announce_distance = 1.5;
        /// No pass that could go in our own goal if the receiver misses it, kicked up to this far off (rad)
        double own_goal_spread = 0.3;
        /// With the ball within clear_distance (m) of our goal and an opponent within clear_pressure (m) of the ball,
        /// it is kicked clear at clear_speed (m/s), rather than turned with to aim a pass. clear_distance 0: never
        double clear_distance = 4.0;
        /// @brief How near the ball an opponent must be for it to be cleared (m)
        double clear_pressure = 1.2;
        /// @brief How fast the ball is cleared (m/s)
        double clear_speed = 5.0;
        /// A restart is kicked up to this far off the heading (rad), so there is less to walk round the ball
        double restart_max_angle = 0.5;
        /// Walking round the ball to take a restart, this far is kept from it (m)
        double restart_clearance = 0.6;
        /// @brief How near the ball another robot has touched it (m)
        double other_touch_distance = 0.4;
        /// @brief The longest the kicker of a restart keeps off the ball (s)
        double no_touch_timeout = 10.0;

        /// Before passing, the robot turns with the ball to face the receiver at the slowest dribble speed, so the
        /// pass is aimed and everyone can see who it is for. It kicks once within aim_tolerance of the pass direction
        /// (or after aim_timeout, if the kick can be played from there), and gives the pass up if its chance of
        /// arriving falls below aim_abandon_probability.
        double aim_speed = 0.4;
        /// @brief How near the pass direction the robot must face to kick (rad)
        double aim_tolerance = 0.2;
        /// @brief How long a pass is aimed before it is kicked from wherever it can be (s)
        double aim_timeout = 3.0;
        /// It must have faced the receiver this long before it kicks, so that it has stopped turning
        double aim_settle = 0.2;
        /// @brief The chance of arriving below which a pass being aimed is given up
        double aim_abandon_probability = 0.35;
        /// A shot is aimed too. Pressed, it is kicked as soon as the robot faces it to within pressed_tolerance. The
        /// robot turns with the ball to face where it will shoot, and kicks once within shot_aim_tolerance of it for
        /// shot_aim_settle, or after shot_aim_timeout
        double shot_aim_tolerance = 0.17;
        /// @brief How long a shot must have been faced before it is kicked (s)
        double shot_aim_settle = 0.5;
        /// @brief How long a shot is aimed before it is kicked anyway (s)
        double shot_aim_timeout = 3.0;
        /// @brief How near the direction the robot must face to kick when pressed (rad)
        double pressed_tolerance = 0.4;
        /// The pass waits for the receiver to say it is ready (team message), for up to ready_timeout
        double ready_timeout = 4.0;
        /// An open-play pass waits only this long, so it goes before it is closed down, and not at all when pressed.
        /// (ready_timeout is for our restarts, which nobody can close down.)
        double pass_ready_timeout = 1.2;
        /// Aiming that has not led to a kick after this long is given up, and the ball walked up to again: it may have
        /// ended up beside or behind the feet, where it can't be kicked
        double aim_give_up = 6.0;

        /// Told a pass is coming, the receiver turns on the spot to face the ball (within face_tolerance), then
        /// waits in the receive policy for it. It gives up waiting expect_grace after the passer stops announcing
        /// it with nothing rolling in.
        double face_tolerance = 0.3;
        /// @brief The longest the receiver turns to face the ball before waiting for the pass anyway (s)
        double face_timeout = 2.5;
        /// @brief How far off the heading the ball can get before a waiting receiver turns to it again (rad)
        double reface_angle = 0.7;
        /// @brief How long a pass is still waited for after it was last announced (s)
        double expect_grace = 1.0;

        /// Playing a pass on first time (to a teammate or at the goal) rather than trapping it, with the first-time
        /// pass policy. It is chosen while the pass rolls in, at least first_time_lead (s) before it arrives, over
        /// trapping it if it is worth first_time_gain more and has first_time_min_probability of working. The policy
        /// sends the ball at first_time_speed_min to first_time_speed_max (m/s), up to first_time_max_angle either side
        /// of where the pass came from. It gets the ball away with chance first_time_success, with a direction error of
        /// first_time_direction_sd.
        bool first_time = false;
        /// @brief How long before the pass arrives playing it on must be chosen (s)
        double first_time_lead = 0.6;
        /// @brief How much more than trapping it playing it on must be worth
        double first_time_gain = 0.05;
        /// @brief The least chance of working a pass is played on with
        double first_time_min_probability = 0.6;
        /// @brief The slowest the first-time policy sends the ball (m/s)
        double first_time_speed_min = 2.0;
        /// @brief The fastest it sends the ball (m/s)
        double first_time_speed_max = 4.0;
        /// @brief How far either side of where the pass came from it can send the ball (rad)
        double first_time_max_angle = 1.4;
        /// @brief The chance that it gets the ball away
        double first_time_success = 0.8;
        /// @brief Standard deviation of the direction it sends the ball in (rad)
        double first_time_direction_sd = 0.2;
        /// What it is compared with: a pass is trapped with chance trap_success, and can be played on trapped_time (s)
        /// after it arrives, if no opponent has got to it by then
        double trap_success = 0.92;
        /// @brief How long after a pass arrives it can be played on if it is trapped (s)
        double trapped_time = 2.0;
        /// After the ball has left, the policy finishes for this long (s) before the robot walks
        double first_time_lockout = 0.5;
    };

    struct Teammate {
        /// @brief Its player id
        unsigned int id = 0;
        /// @brief Where it is (m, field frame)
        Vec2 position = Vec2::Zero();
        /// From its team messages: the teammate it is about to pass to, and the one it is ready for a pass from
        unsigned int pass_target = 0;
        /// @brief The teammate it is ready for a pass from (0: none)
        unsigned int ready_for = 0;
        /// It says it has the ball (dribbling or kicking it)
        bool has_ball = false;
        /// Where the pass it is about to play is to be run on to, if it is a through ball
        std::optional<Vec2> pass_spot{};
        /// It keeps goal, so it doesn't run on to through balls
        bool goalie = false;
    };

    struct World {
        /// @brief Where this robot is (m, field frame)
        Vec2 robot = Vec2::Zero();
        /// @brief Which way this robot faces (rad, field frame)
        double yaw = 0.0;
        /// @brief Whether the ball's position is known
        bool ball_valid = false;
        /// @brief Where the ball is (m, field frame)
        Vec2 ball = Vec2::Zero();
        /// @brief The ball's velocity (m/s, field frame)
        Vec2 ball_vel = Vec2::Zero();
        /// The field: length, width and goal width
        double field_length = 9.0;
        /// @brief Field width (m)
        double field_width = 6.0;
        /// @brief Goal width (m)
        double goal_width = 2.6;
        /// @brief The other robots in our team
        std::vector<Teammate> teammates{};
        /// @brief Where the opponents are (m, field frame)
        std::vector<Vec2> opponents{};
        /// This robot's player id
        unsigned int self_id = 0;
        /// The teammate about to pass to this robot (0: none): it gets ready to receive instead of going to the ball
        unsigned int expect_from = 0;
        /// ...and where to run on to it, if it is a through ball
        std::optional<Vec2> expect_spot{};
        /// Our restart under way, the ball not yet played
        enum class Restart { NONE, KICK_OFF, INDIRECT, DIRECT, PENALTY } restart = Restart::NONE;

        /// Centre of the goal we attack
        [[nodiscard]] Vec2 goal() const {
            return {-field_length / 2.0, 0.0};
        }
        [[nodiscard]] double ball_distance() const {
            return (ball - robot).norm();
        }
        [[nodiscard]] Vec2 ball_local() const {
            return to_local(ball - robot, yaw);
        }
        /// How fast the ball comes towards the robot (negative: going away)
        [[nodiscard]] double ball_closing() const {
            const Vec2 d = robot - ball;
            return d.norm() < 1e-6 ? 0.0 : ball_vel.dot(d.normalized());
        }
    };

    /// What to do with the ball, and what each option was worth
    struct Choice {
        enum class Kind { SHOOT, PASS, DRIBBLE, CLEAR, SPACE } kind = Kind::DRIBBLE;
        /// SHOOT / PASS / CLEAR / SPACE: the ball velocity to kick at, and the teammate passed to
        Vec2 kick_velocity = Vec2::Zero();
        /// @brief The teammate passed to (0: none)
        unsigned int pass_target = 0;
        /// The direction to dribble in, and how fast
        double dribble_heading = 0.0;
        /// @brief How fast to dribble (ball velocity, m/s)
        double dribble_speed = 0.0;
        /// Expected values: the shot (its chance of scoring), the best pass and the best dribble
        double shoot_value = 0.0;
        /// @brief Expected value of the best pass
        double pass_value = -1.0;
        /// @brief Expected value of the best dribble
        double dribble_value = -1.0;
        /// The best pass's chance of arriving
        double pass_probability = 0.0;
        /// Where the best pass is run on to, if it is a through ball
        std::optional<Vec2> pass_spot{};
        /// The ball velocity of the best pass, whichever option was chosen
        Vec2 pass_velocity = Vec2::Zero();
        /// The ball velocity of the best shot, whichever option was chosen
        Vec2 shot_velocity = Vec2::Zero();
    };

    struct Decision {
        /// @brief What the robot is doing with the ball
        Phase phase = Phase::APPROACH;
        /// APPROACH: the pose to walk to
        Vec2 walk_position = Vec2::Zero();
        /// @brief APPROACH: which way to face there (rad, field frame)
        double walk_heading = 0.0;
        /// Ball skills: the ball velocity asked for, field frame and robot yaw frame (the policy input)
        Vec2 command_field = Vec2::Zero();
        /// @brief The same velocity in the robot yaw frame, which is the policy input (m/s)
        Vec2 command_local = Vec2::Zero();
        /// The robot has the ball, or a pass is on its way to it, or it is kicking: keep it the attacker
        bool committed = false;
        /// A pass is rolling in (RECEIVE)
        bool incoming = false;
        /// RECEIVE: playing the pass on first time, to pass_target or as a shot, rather than trapping it
        bool first_time = false;
        /// APPROACH: walking to meet a pass that would miss the feet
        bool intercepting = false;
        /// DRIBBLE: turning to face a receiver before passing to it (pass_target)
        bool aiming = false;
        /// APPROACH: keeping off the ball after a restart kick until another robot has played it
        bool waiting = false;
        /// @brief APPROACH: standing in front of an opponent that has the ball, rather than going for it
        bool standing_off = false;
        /// RECEIVE: the teammate this robot is ready for a pass from (0: none)
        unsigned int ready_for = 0;
        /// DRIBBLE or KICK: this robot has the ball, which teammates are told so only one plays it
        bool has_ball = false;
        /// KICK: straight from the walk up to the ball
        bool striking = false;
        /// KICK: a shot at goal, or the teammate passed to (0 for a shot)
        bool shot = false;
        /// @brief The teammate passed to (0: none)
        unsigned int pass_target = 0;
        /// Where pass_target should run on to the pass, if it is a through ball
        std::optional<Vec2> pass_spot{};
        /// DRIBBLE and KICK: the choice that was made, with the values of the options
        Choice choice{};
    };

    class Logic {
    public:
        explicit Logic(const Config& config = {}) : cfg(config) {}

        void configure(const Config& config) {
            cfg = config;
        }
        [[nodiscard]] const Config& config() const {
            return cfg;
        }
        [[nodiscard]] Phase phase() const {
            return state;
        }

        /// Back to walking to the ball, as after a fall or when the task restarts
        void reset() {
            enter(Phase::APPROACH);
            aim_target    = 0;
            scripted_pass = false;
            kick_restart  = false;
            no_touch      = false;
            restart_mate  = 0;
            restart_time  = 0.0;
            stand_time    = 0.0;
            penalty_aim.reset();
            dribble_heading.reset();
        }

        /// The models, with this world's field
        [[nodiscard]] eval::Model model(const World& w) const {
            eval::Model m  = cfg.model;
            m.field_length = w.field_length;
            m.field_width  = w.field_width;
            m.goal_width   = w.goal_width;
            return m;
        }

        /// Where a ball rolling towards the robot is best met: the point of its path nearest the robot, or where it
        /// stops if that comes first. If the ball would be past there before the robot arrives, the point further along
        /// (on the field) where the robot has the most time to spare. std::nullopt if the ball is not coming this way.
        [[nodiscard]] std::optional<Vec2> meeting_point(const World& w) const {
            if (!w.ball_valid || w.ball_vel.norm() < cfg.incoming_min_speed || w.ball_closing() <= 0.0
                || w.ball_distance() > cfg.incoming_max_distance) {
                return std::nullopt;
            }
            const auto [miss, t] = closest_approach(w.ball, w.ball_vel, w.robot);
            if (t <= 0.0 || t > cfg.incoming_horizon) {
                return std::nullopt;
            }
            const Vec2 rest    = rest_point(w.ball, w.ball_vel, cfg.model.rolling_decel);
            const double roll  = (rest - w.ball).norm();
            const double near  = w.ball_vel.norm() * t;  // distance along the path to the nearest point
            const Vec2 nearest = near < roll ? Vec2(w.ball + w.ball_vel * t) : rest;

            const eval::Model m = model(w);
            const double speed  = w.ball_vel.norm();
            const Vec2 dir      = w.ball_vel / speed;
            // Time left over at the point s along the path: the ball's, less the robot's to get onto it
            const auto spare = [&](double s) {
                const double walk = (w.ball + dir * s - w.robot).norm();
                return eval::ball_time(speed, s, m.rolling_decel) - walk / cfg.intercept_speed;
            };
            double best_spare = spare(std::min(near, roll));
            Vec2 best         = nearest;
            if (best_spare < 0.0) {
                constexpr double STEP = 0.1;
                for (double s = near + STEP; s < roll; s += STEP) {
                    const Vec2 p = w.ball + dir * s;
                    if (!eval::on_field(p, m)) {
                        break;
                    }
                    if (const double time = spare(s); time > best_spare) {
                        best_spare = time;
                        best       = p;
                        if (time >= 0.0) {
                            break;  // soon enough: no need to give the ball more ground
                        }
                    }
                }
            }
            return best;
        }

        /// Whether a pass is rolling in to within `radius` of the robot
        [[nodiscard]] bool pass_incoming(const World& w, double radius) const {
            const auto meet = meeting_point(w);
            return meet && (*meet - w.robot).norm() < radius;
        }
        [[nodiscard]] bool pass_incoming(const World& w) const {
            return pass_incoming(w, cfg.incoming_radius);
        }

        /// The ball is close enough, far enough in front and slow enough to kick from the dribble
        [[nodiscard]] bool kickable(const World& w) const {
            const Vec2 b = w.ball_local();
            return w.ball_valid && b.x() > 0.0 && b.norm() < cfg.kick_reach && std::abs(bearing(b)) < cfg.kick_cone
                   && w.ball_vel.norm() < cfg.kick_max_ball_speed;
        }

        /// The ball is where the kick policy strikes it cleanly: a step in front of the feet, hardly to one side, and
        /// nearly still. Aiming waits for this, while there is time.
        [[nodiscard]] bool well_placed(const World& w) const {
            const Vec2 b = w.ball_local();
            return kickable(w) && b.x() > cfg.kick_good_near && b.x() < cfg.kick_good_far
                   && std::abs(b.y()) < cfg.kick_good_side && w.ball_vel.norm() < cfg.kick_good_ball_speed;
        }

        /// An opponent is close enough to the ball that there is no time to take over it
        [[nodiscard]] bool pressed(const World& w) const {
            return std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                return (o - w.ball).norm() < cfg.pressure_distance;
            });
        }

        /// The robot faces the ball, near enough to how the receive policy was trained to meet a pass
        [[nodiscard]] bool facing_ball(const World& w) const {
            return std::abs(wrap(bearing(w.ball - w.robot) - w.yaw)) < cfg.incoming_cone;
        }

        /// The kick that sends the ball along `dir` (field) at up to `speed`, within what the kick policy was
        /// trained on, or std::nullopt if the direction is too far off the heading. Also gives the model with the
        /// kick's direction error for that angle.
        [[nodiscard]] std::optional<std::pair<Vec2, eval::Model>> kick(const World& w,
                                                                       const Vec2& dir,
                                                                       double speed) const {
            const double angle = std::abs(wrap(bearing(dir) - w.yaw));
            if (angle > cfg.kick_max_angle) {
                return std::nullopt;
            }
            if (angle > cfg.power_angle) {
                speed = std::min(speed, cfg.power_speed);
            }
            eval::Model m       = model(w);
            m.kick_direction_sd = cfg.model.kick_direction_sd * (1.0 + cfg.off_heading_error * angle);
            return std::make_pair(Vec2(dir.normalized() * speed), m);
        }

        /// What to do with the ball, `possession` seconds after taking it
        [[nodiscard]] Choice choose(const World& w, double possession) const {
            const eval::Model m = model(w);
            Choice c;

            // The shot
            const eval::Shot shot = eval::best_shot(w.ball, w.opponents, m);
            Vec2 shot_velocity    = Vec2::Zero();
            if (const auto k = kick(w, shot.aim - w.ball, m.shot_speed)) {
                // Off the heading the shot is less accurate: score it with that kick's model
                const eval::Shot aimed = eval::best_shot(w.ball, w.opponents, k->second);
                c.shoot_value          = aimed.probability;
                shot_velocity          = k->first;
                c.shot_velocity        = shot_velocity;
            }

            double pass_worth = c.pass_value;  // with the bonus for a free receiver
            // An opponent on its way here: better to have passed before it is
            const bool closing_in = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                return (o - w.ball).norm() < cfg.pass_early_distance;
            });
            const double early    = closing_in ? cfg.pass_early_bonus : 0.0;
            // Passes: the chance of arriving times the value at the receiver, less the cost of losing it on the way
            for (const auto& mate : w.teammates) {
                const Vec2 d = mate.position - w.ball;
                if (d.norm() < cfg.pass_min_distance || d.norm() > cfg.pass_max_distance
                    || !eval::on_field(mate.position, m)) {
                    continue;
                }
                // The robot turns to face the receiver before it kicks (see aim_*): scored as a kick straight ahead
                const eval::Pass pass = eval::evaluate_pass(w.ball, mate.position, w.opponents, m);
                const Vec2 velocity   = d.normalized() * pass.speed;
                const double value =
                    cfg.pass_discount * pass.probability * eval::position_value(mate.position, w.opponents, m)
                    - cfg.loss_weight * (1.0 - pass.probability) * eval::loss_cost((w.ball + mate.position) / 2.0, m);
                const bool free    = std::none_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                    return (o - mate.position).norm() < cfg.pass_free_distance;
                });
                const double worth = value + (free ? cfg.pass_free_bonus : 0.0) + early;
                if (pass.probability >= cfg.pass_min_probability && worth > pass_worth
                    && safe_at_the_back(w, w.ball, mate.position, pass.speed)) {
                    pass_worth         = worth;
                    c.pass_value       = value;
                    c.pass_probability = pass.probability;
                    c.pass_target      = mate.id;
                    c.kick_velocity    = velocity;
                    c.pass_velocity    = velocity;
                    c.pass_spot.reset();
                }
            }
            // ...or into space for one of them to run on to
            if (cfg.through) {
                for (const auto& mate : w.teammates) {
                    const auto t = through_ball(w, mate);
                    if (t && cfg.pass_discount * t->value > pass_worth + cfg.through_gain) {
                        pass_worth         = cfg.pass_discount * t->value;
                        c.pass_value       = pass_worth;
                        c.pass_probability = t->probability;
                        c.pass_target      = mate.id;
                        c.kick_velocity    = t->velocity;
                        c.pass_velocity    = t->velocity;
                        c.pass_spot        = t->meet;
                    }
                }
            }

            // Dribbles: a fan of directions around the goal's, scored the same way a dribble_horizon ahead
            double nearest = std::numeric_limits<double>::infinity();
            for (const auto& o : w.opponents) {
                nearest = std::min(nearest, (o - w.ball).norm());
            }
            c.dribble_speed        = nearest > cfg.fast_clearance ? cfg.dribble_fast_speed : cfg.dribble_speed;
            const double to_goal   = bearing(w.goal() - w.ball);
            const int steps        = static_cast<int>(std::round(cfg.dribble_fan / cfg.dribble_fan_step));
            double best_preference = -std::numeric_limits<double>::infinity();
            for (int i = -steps; i <= steps; ++i) {
                const double a = to_goal + i * cfg.dribble_fan_step;
                const Vec2 to  = w.ball + heading(a) * cfg.dribble_horizon;
                if (!eval::on_field(to, m, cfg.field_margin)) {
                    continue;
                }
                const double turn = cfg.dribble_turn_time * std::abs(wrap(a - w.yaw));
                const double keep = eval::dribble_safety(w.ball, to, c.dribble_speed, w.opponents, m, turn);
                double there      = eval::position_value(to, w.opponents, m);
                if (cfg.dribble_pass_weight > 0.0) {
                    for (const auto& mate : w.teammates) {
                        const double pass_distance = (mate.position - to).norm();
                        if (!mate.goalie && pass_distance > cfg.pass_min_distance
                            && pass_distance < cfg.pass_max_distance) {
                            there = std::max(there,
                                             cfg.dribble_pass_weight
                                                 * eval::evaluate_pass(to, mate.position, w.opponents, m).probability
                                                 * eval::position_value(mate.position, m));
                        }
                    }
                }
                double bump = 0.0;
                if (cfg.dribble_contact_cost > 0.0) {
                    const auto near = [&](const Vec2& o) {
                        // (one it moves away from doesn't count)
                        const double s = std::clamp((o - w.ball).dot(heading(a)), 0.0, cfg.dribble_horizon);
                        if (s > 0.0) {
                            const double gap = (w.ball + heading(a) * s - o).norm();
                            bump             = std::max(bump, 1.0 - gap / cfg.dribble_contact_distance);
                        }
                    };
                    std::for_each(w.opponents.begin(), w.opponents.end(), near);
                    for (const auto& mate : w.teammates) {
                        near(mate.position);
                    }
                }
                const double value = cfg.dribble_discount * keep * there - cfg.dribble_contact_cost * bump
                                     - cfg.loss_weight * (1.0 - keep) * eval::loss_cost(w.ball, m);
                // The direction being dribbled in is preferred a little when choosing the direction, but the value
                // compared with shooting and passing is the direction's own
                const bool current =
                    dribble_heading && std::abs(wrap(a - *dribble_heading)) < cfg.dribble_fan_step / 2.0 + 1e-9;
                const double preference = value + (current ? cfg.dribble_stickiness : 0.0);
                if (preference > best_preference) {
                    best_preference   = preference;
                    c.dribble_value   = value;
                    c.dribble_heading = a;
                }
            }
            if (c.dribble_value < -0.99) {
                // Nowhere in the fan stays on the field (at the line, or the robot is): back towards the middle,
                // scored the same way so a poor shot or pass still has to beat it
                c.dribble_heading = bearing(-w.ball);
                const Vec2 to     = w.ball + heading(c.dribble_heading) * cfg.dribble_horizon;
                const double keep = eval::dribble_safety(w.ball, to, c.dribble_speed, w.opponents, m);
                c.dribble_value   = cfg.dribble_discount * keep * eval::position_value(to, w.opponents, m)
                                  - cfg.loss_weight * (1.0 - keep) * eval::loss_cost(w.ball, m);
            }


            // The decision. A good enough shot is taken; otherwise the best of the three, a pass only if it is
            // clearly better than keeping the ball
            const bool close = (w.goal() - w.ball).norm() < cfg.shoot_distance;
            // (never over a pass worth more: dribbling closer always looks better, which is what close and
            // shot_take are for, but a pass to a teammate better placed is better)
            const bool hurried = pressed(w);
            const bool settled = possession >= (hurried ? cfg.pressed_possession : cfg.min_possession);
            if (settled && c.shoot_value >= cfg.shot_min && c.shoot_value >= c.pass_value
                && (close || c.shoot_value >= cfg.shot_take || (hurried && c.shoot_value >= c.dribble_value))) {
                c.kind          = Choice::Kind::SHOOT;
                c.kick_velocity = shot_velocity;
                c.pass_target   = 0;
            }
            else if ((settled || possession >= cfg.pass_possession) && pass_worth > c.dribble_value + cfg.pass_gain) {
                c.kind = Choice::Kind::PASS;
            }
            else {
                c.kind = Choice::Kind::DRIBBLE;
            }
            return c;
        }

        /// The best ball for `mate` to run on to, that could not go in our own goal
        [[nodiscard]] std::optional<eval::Through> through_ball(const World& w, const Teammate& mate) const {
            const double d         = (mate.position - w.ball).norm();
            const bool closed_down = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                return (o - w.ball).norm() < cfg.through_space;
            });
            if (mate.goalie || closed_down || d < 1.0 || d > cfg.pass_max_distance) {
                return std::nullopt;
            }
            const auto t = eval::best_through(w.ball,
                                              mate.position,
                                              w.opponents,
                                              model(w),
                                              cfg.through_min_probability,
                                              cfg.loss_weight);
            return t && safe_at_the_back(w, w.ball, w.ball + t->velocity, t->velocity.norm()) ? t : std::nullopt;
        }

        /// Where a rolling ball is first got to, going to meet it at chase_speed
        [[nodiscard]] Vec2 catch_point(const World& w) const {
            constexpr double ROLLING = 0.3;  // m/s
            if (cfg.chase_speed <= 0.0 || w.ball_vel.norm() < ROLLING) {
                return w.ball;
            }
            const double t =
                eval::ownership_time(w.robot, w.ball, w.ball_vel, cfg.chase_speed, cfg.model.rolling_decel);
            const Vec2 p = eval::ball_at(w.ball, w.ball_vel, t, cfg.model.rolling_decel);
            return {std::clamp(p.x(), -w.field_length / 2.0, w.field_length / 2.0),
                    std::clamp(p.y(), -w.field_width / 2.0, w.field_width / 2.0)};
        }

        /// Getting the ball away from our goal with an opponent at it: the kick, of those that can be made without
        /// turning first, that is clearest of the opponents and goes most up the field. std::nullopt if there is no
        /// need, or none that gets past them and could not go in our own goal.
        [[nodiscard]] std::optional<Choice> clearance(const World& w) const {
            const eval::Model m = model(w);
            const Vec2 own_goal(m.field_length / 2.0, 0.0);
            const bool under_pressure = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                return (o - w.ball).norm() < cfg.clear_pressure;
            });
            if (!under_pressure || (w.ball - own_goal).norm() > cfg.clear_distance || !kickable(w)) {
                return std::nullopt;
            }
            constexpr int DIRECTIONS = 32;
            constexpr double REACH   = 3.0;  // m: how far it has to get past them
            constexpr double FORWARD = 0.6;  // s of margin that straight up the field is worth
            constexpr double TURN    = 0.3;  // ...a radian off the heading costs
            constexpr double OFF     = 0.4;  // ...and going out of play, which gives the ball away
            double best_score        = -std::numeric_limits<double>::infinity();
            std::optional<Choice> best{};
            for (int i = 0; i < DIRECTIONS; ++i) {
                const Vec2 dir = heading(2.0 * M_PI * i / DIRECTIONS);
                const auto k   = kick(w, dir, cfg.clear_speed);
                // (never back towards our goal line)
                if (!k || dir.x() > 0.1) {
                    continue;
                }
                const double speed  = k->first.norm();
                const double margin = eval::interception_margin(w.ball, w.ball + dir * REACH, speed, w.opponents, m);
                if (margin <= 0.0 || !safe_at_the_back(w, w.ball, w.ball + dir * REACH, speed)) {
                    continue;
                }
                const bool stays   = eval::on_field(rest_point(w.ball, k->first * m.kick_roll, m.rolling_decel), m);
                const double score = std::min(margin, 1.0) - FORWARD * dir.x()
                                     - TURN * std::abs(wrap(bearing(dir) - w.yaw)) - (stays ? 0.0 : OFF);
                if (score > best_score) {
                    best_score          = score;
                    best                = Choice{};
                    best->kind          = Choice::Kind::CLEAR;
                    best->kick_velocity = k->first;
                }
            }
            return best;
        }

        /// The ball played into space: the kick, of those in any direction and of a few speeds, whose ball one of us is
        /// likeliest to get to first, somewhere worth having it. std::nullopt if none gets past the opponents.
        [[nodiscard]] std::optional<Choice> into_space(const World& w, double max_angle) const {
            const eval::Model m      = model(w);
            constexpr int DIRECTIONS = 32;
            constexpr double INSIDE  = 0.5;  // m: it has to stop this far inside the lines
            const double walk        = cfg.model.opponent_speed;
            std::optional<Choice> best{};
            double best_value = -std::numeric_limits<double>::infinity();
            for (int i = 0; i < DIRECTIONS; ++i) {
                const Vec2 dir = heading(2.0 * M_PI * i / DIRECTIONS);
                if (std::abs(wrap(bearing(dir) - w.yaw)) > max_angle) {
                    continue;
                }
                for (const double speed : {2.5, 3.0, 3.5, 4.5}) {
                    const Vec2 rest = rest_point(w.ball, dir * speed * m.kick_roll, m.rolling_decel);
                    if (!eval::on_field(rest, m, INSIDE) || !safe_at_the_back(w, w.ball, rest, speed)) {
                        continue;
                    }
                    // Past the opponents near its start
                    const double past =
                        eval::margin_probability(eval::interception_margin(w.ball, rest, speed, w.opponents, m), m);
                    // Then whoever gets to where it stops first: this robot sets off once it has kicked
                    double ours   = (w.robot - rest).norm() / walk + cfg.strike_finish;
                    double theirs = std::numeric_limits<double>::infinity();
                    for (const auto& mate : w.teammates) {
                        ours = std::min(ours, (mate.position - rest).norm() / walk);
                    }
                    for (const auto& o : w.opponents) {
                        theirs = std::min(theirs, (o - rest).norm() / walk);
                    }
                    constexpr double SCALE = 1.0;  // s
                    const double first     = std::isinf(theirs) ? 1.0 : 1.0 / (1.0 + std::exp((ours - theirs) / SCALE));
                    const double p         = past * first;
                    const double value     = cfg.pass_discount * p * eval::position_value(rest, w.opponents, m)
                                         - cfg.loss_weight * (1.0 - p) * eval::loss_cost(rest, m);
                    if (value > best_value) {
                        best_value             = value;
                        best                   = Choice{};
                        best->kind             = Choice::Kind::SPACE;
                        best->kick_velocity    = dir * speed;
                        best->pass_value       = value;
                        best->pass_probability = p;
                    }
                }
            }
            return best;
        }

        /// The ball can be struck from here, straight from the walk
        [[nodiscard]] bool strikeable(const World& w) const {
            const double d = w.ball_distance();
            return w.ball_valid && d > cfg.strike_near && d < cfg.strike_far
                   && std::abs(bearing(w.ball_local())) < cfg.strike_cone
                   && w.ball_vel.norm() < cfg.strike_max_ball_speed
                   && std::none_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                          constexpr double SWING = 0.35;  // s
                          constexpr double PACE  = 0.95;  // s per metre
                          constexpr double AT_IT = 0.45;  // m
                          constexpr double WALK  = 0.7;   // m/s
                          const double theirs    = std::max(0.0, (o - w.ball).norm() - AT_IT) / WALK;
                          return theirs - (SWING + PACE * d) < cfg.strike_race;
                      });
        }

        /// What to strike the ball at, straight from the walk up to it, or std::nullopt to dribble it instead
        [[nodiscard]] std::optional<Choice> strike(const World& w) const {
            if (!strikeable(w)) {
                return std::nullopt;
            }
            return best_kick(w, cfg.strike_max_angle, 0.0);
        }

        /// The ball is about to be closed down while it is dribbled: what to play at once instead, if anything
        [[nodiscard]] std::optional<Choice> release(const World& w) const {
            const bool closing = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                return (o - w.ball).norm() < cfg.release_distance;
            });
            return closing && kickable(w) ? best_kick(w, cfg.release_angle, cfg.release_margin) : std::nullopt;
        }

        /// The best kick that can be made from here, up to max_angle off the heading: a shot, a pass, or into space
        /// with an opponent near. std::nullopt if dribbling is worth more than it by `margin`.
        [[nodiscard]] std::optional<Choice> best_kick(const World& w, double max_angle, double margin) const {
            const Choice c       = choose(w, std::numeric_limits<double>::infinity());
            const auto reachable = [&](const Vec2& v) {
                return v.norm() > 1e-3 && std::abs(wrap(bearing(v) - w.yaw)) < max_angle;
            };
            const bool no_time = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                return (o - w.ball).norm() < cfg.strike_pressure;
            });
            const bool pass    = c.pass_target != 0 && reachable(c.pass_velocity);
            const bool shot    = c.shoot_value >= cfg.strike_shot_min && reachable(c.shot_velocity);
            Choice out         = c;
            if (shot && (!pass || c.shoot_value >= c.pass_value)
                && (no_time || c.shoot_value >= cfg.shot_take || c.shoot_value >= c.dribble_value)) {
                out.kind          = Choice::Kind::SHOOT;
                out.kick_velocity = c.shot_velocity;
                out.pass_target   = 0;
                return out;
            }
            const auto space = into_space(w, max_angle);
            if (pass && (no_time || c.pass_value + cfg.pass_free_bonus > c.dribble_value)
                && (!space || c.pass_value + cfg.pass_free_bonus > space->pass_value)) {
                out.kind          = Choice::Kind::PASS;
                out.kick_velocity = c.pass_velocity;
                return out;
            }
            if (space && no_time && space->pass_probability >= cfg.space_min_probability
                && space->pass_value + margin > c.dribble_value) {
                Choice s        = *space;
                s.shoot_value   = c.shoot_value;
                s.dribble_value = c.dribble_value;
                return s;
            }
            return std::nullopt;
        }

        /// The chance an opponent does not get to p within t seconds
        [[nodiscard]] double left_alone(const World& w, const Vec2& p, double t) const {
            const eval::Model m = model(w);
            double margin       = std::numeric_limits<double>::infinity();
            for (const auto& o : w.opponents) {
                margin = std::min(
                    margin,
                    m.opponent_reaction + std::max(0.0, (o - p).norm() - m.dribble_clearance) / m.opponent_speed - t);
            }
            return std::isinf(margin) ? 1.0 : eval::margin_probability(margin, m);
        }

        /// Whether to play the pass rolling in on first time, and where to: std::nullopt to trap it
        [[nodiscard]] std::optional<Choice> first_time_choice(const World& w) const {
            if (!cfg.first_time || !pass_incoming(w) || !facing_ball(w)) {
                return std::nullopt;
            }
            const double arrives = eval::ball_time(w.ball_vel.norm(),
                                                   std::max(0.0, w.ball_distance() - cfg.zone.x()),
                                                   cfg.model.rolling_decel);
            if (arrives < cfg.first_time_lead || std::isinf(arrives)) {
                return std::nullopt;
            }
            const eval::Model trapped = model(w);
            eval::Model m             = trapped;
            m.kick_direction_sd       = cfg.first_time_direction_sd;
            m.kick_speed_min          = cfg.first_time_speed_min;
            m.kick_speed_max          = cfg.first_time_speed_max;
            m.shot_speed              = cfg.first_time_speed_max;
            const Vec2 from           = w.robot;
            const double came_from    = bearing(-w.ball_vel);
            const auto playable       = [&](const Vec2& d) {
                return std::abs(wrap(bearing(d) - came_from)) < cfg.first_time_max_angle;
            };
            const auto pass_value = [&](const Vec2& to, double p, const eval::Model& with) {
                return cfg.pass_discount * p * eval::position_value(to, w.opponents, with)
                       - cfg.loss_weight * (1.0 - p) * eval::loss_cost((from + to) / 2.0, with);
            };

            Choice best{};
            double best_value     = -std::numeric_limits<double>::infinity();
            const eval::Shot shot = eval::best_shot(from, w.opponents, m);
            // (the ball must get there: a first-time shot is no harder than the policy's hardest pass)
            if (const Vec2 d = shot.aim - from;
                playable(d) && eval::roll_distance(m.shot_speed * m.kick_roll, m.rolling_decel) > 1.5 * d.norm()) {
                const double p = cfg.first_time_success * shot.probability;
                if (p >= cfg.first_time_min_probability) {
                    best.kind          = Choice::Kind::SHOOT;
                    best.kick_velocity = d.normalized() * m.shot_speed;
                    best.shoot_value   = p;
                    best_value         = p;
                }
            }
            // Trapped, the ball is worth the best of what can be done with it then
            double after = std::max(eval::position_value(from, w.opponents, trapped),
                                    eval::best_shot(from, w.opponents, trapped).probability);
            for (const auto& mate : w.teammates) {
                const Vec2 d = mate.position - from;
                if (d.norm() < cfg.pass_min_distance || d.norm() > cfg.pass_max_distance
                    || !eval::on_field(mate.position, m)) {
                    continue;
                }
                after                 = std::max(after,
                                 pass_value(mate.position,
                                            eval::evaluate_pass(from, mate.position, w.opponents, trapped).probability,
                                            trapped));
                const eval::Pass pass = eval::evaluate_pass(from, mate.position, w.opponents, m);
                const double p        = cfg.first_time_success * pass.probability;
                const double value    = pass_value(mate.position, p, m);
                if (playable(d) && p >= cfg.first_time_min_probability && value > best_value
                    && safe_at_the_back(w, from, mate.position, pass.speed)) {
                    best                  = Choice{};
                    best.kind             = Choice::Kind::PASS;
                    best.pass_target      = mate.id;
                    best.kick_velocity    = d.normalized() * pass.speed;
                    best.pass_value       = value;
                    best.pass_probability = p;
                    best_value            = value;
                }
            }
            const double keep = cfg.trap_success * left_alone(w, from, arrives + cfg.trapped_time);
            const double trap =
                cfg.pass_discount * keep * after - cfg.loss_weight * (1.0 - keep) * eval::loss_cost(from, trapped);
            return best_value > trap + cfg.first_time_gain ? std::make_optional(best) : std::nullopt;
        }

        /// Told of a through ball that is still to be kicked, and not yet where it is to be run on to
        [[nodiscard]] bool running_on(const World& w) const {
            constexpr double THERE   = 0.4;  // m
            constexpr double ROLLING = 0.6;  // m/s
            return w.expect_from != 0 && w.expect_spot && w.ball_vel.norm() < ROLLING
                   && (*w.expect_spot - w.robot).norm() > THERE;
        }

        /// A teammate says it has the ball and is at least as near it as this robot: only one robot plays the ball,
        /// so this one keeps off it
        static bool teammate_on_ball(const World& w) {
            const double mine = w.ball_distance();
            for (const auto& mate : w.teammates) {
                const double theirs = (mate.position - w.ball).norm();
                if (mate.has_ball && (theirs < mine || (theirs == mine && mate.id > w.self_id))) {
                    return true;
                }
            }
            return false;
        }

        /// Where to get in the way of an opponent that has the ball when we are on the wrong side of it, or
        /// std::nullopt if none has, we are between it and our goal already, or it is far from our goal
        [[nodiscard]] std::optional<Vec2> cut_off(const World& w) const {
            const Vec2 out     = Vec2(w.field_length / 2.0, 0.0) - w.ball;
            const double d     = w.ball_distance();
            const double reach = out.norm();
            const bool theirs  = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                const double od = (o - w.ball).norm();
                return od < cfg.approach_opponent_distance && od < d;
            });
            if (cfg.cut_off_lead <= 0.0 || !theirs || reach < 1e-3 || w.ball.x() < -w.field_length / 6.0) {
                return std::nullopt;
            }
            const Vec2 u               = out / reach;
            constexpr double GOAL_SIDE = 0.3;  // m
            constexpr double NEAREST   = 0.6;  // m
            if ((w.robot - w.ball).dot(u) > GOAL_SIDE) {
                return std::nullopt;
            }
            return Vec2(w.ball + u * std::min(std::max(cfg.cut_off_lead * d, NEAREST), reach / 2.0));
        }

        /// Where to stand off an opponent that has the ball when we are on our goal's side of it, or std::nullopt if
        /// none has it or we are as near it
        [[nodiscard]] std::optional<Vec2> hold_off(const World& w) const {
            const Vec2 out     = Vec2(w.field_length / 2.0, 0.0) - w.ball;
            const double reach = out.norm();
            const double d     = w.ball_distance();
            const bool theirs  = std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                const double od = (o - w.ball).norm();
                return od < cfg.hold_off_range + (standing_off > 0.0 ? cfg.hold_off_slack : 0.0)
                       && od < d - cfg.hold_off_lead;
            });
            if (cfg.hold_off_distance <= 0.0 || w.restart != World::Restart::NONE || !theirs || reach < 1e-3
                || reach < cfg.hold_off_own_goal) {
                return std::nullopt;
            }
            constexpr double FASTEST = 1.2;  // m/s: a dribble. Anything quicker is a kick, or a bad estimate
            const double speed       = w.ball_vel.norm();
            const Vec2 going         = speed > FASTEST ? Vec2(w.ball_vel * FASTEST / speed) : w.ball_vel;
            const Vec2 ball          = w.ball + going * cfg.hold_off_ahead;
            const Vec2 to_goal       = Vec2(w.field_length / 2.0, 0.0) - ball;
            const double left        = std::max(to_goal.norm(), 1e-3);
            return Vec2(ball + to_goal / left * std::min(cfg.hold_off_distance, left / 2.0));
        }

        /// Whether the ball is an opponent's that we are standing off from, so not to be dribbled or struck
        [[nodiscard]] bool left_to_them(const World& w) const {
            return cfg.hold_off_pickup > 0.0 && holding < cfg.hold_off_time && hold_off(w).has_value();
        }

        /// Which way is back onto the field from a ball near a line: 0 further than approach_line_distance from them
        /// all, growing to 1 at a line. The goal we attack doesn't count: over that line is where it should go.
        [[nodiscard]] Vec2 inward(const World& w) const {
            const auto near = [&](double gap) { return std::clamp(1.0 - gap / cfg.approach_line_distance, 0.0, 1.0); };
            const double half_l = w.field_length / 2.0;
            const double half_w = w.field_width / 2.0;
            const bool at_goal  = std::abs(w.ball.y()) < w.goal_width / 2.0;
            return {(at_goal ? 0.0 : near(half_l + w.ball.x())) - near(half_l - w.ball.x()),
                    near(half_w + w.ball.y()) - near(half_w - w.ball.y())};
        }

        /// Whether taking the ball now would push it out over a line. With an opponent at it there is no time to go
        /// round.
        [[nodiscard]] bool would_push_out(const World& w) const {
            constexpr double OUTWARDS = -0.3;
            const Vec2 in             = inward(w);
            return in.norm() > 1e-3 && !pressed(w) && in.normalized().dot(heading(w.yaw)) < OUTWARDS;
        }

        /// Where to walk next to get to `target`, close to the ball, without walking into the ball: round it at
        /// restart_clearance until the target is on this side of it
        [[nodiscard]] Vec2 round_ball(const World& w, const Vec2& target) const {
            constexpr double STEP = 0.7;  // rad
            const double at       = bearing(w.robot - w.ball);
            const double turn     = wrap(bearing(target - w.ball) - at);
            return std::abs(turn) < STEP
                       ? target
                       : Vec2(w.ball + cfg.restart_clearance * heading(at + std::copysign(STEP, turn)));
        }

        /// Whether a pass can't end up in our own goal if the receiver misses it
        [[nodiscard]] bool safe_at_the_back(const World& w, const Vec2& from, const Vec2& to, double speed) const {
            return !eval::could_go_in_own_goal(from, to, speed, cfg.own_goal_spread, model(w));
        }

        /// The same for a pass from where the ball is to `to`, at the speed it would be played
        [[nodiscard]] bool safe_pass(const World& w, const Vec2& to) const {
            return safe_at_the_back(w, w.ball, to, eval::pass_speed((to - w.ball).norm(), model(w)));
        }

        /// Whether a pass to `mate` is of a length passes are received from
        [[nodiscard]] bool in_range(const World& w, const Teammate& mate) const {
            const double d = (mate.position - w.ball).norm();
            return d >= cfg.restart_min_distance && d <= cfg.pass_max_distance;
        }

        /// Our restart, with no shot worth taking directly from it: the teammate to pass
        /// straight to (the likeliest to get it, at least restart_min_distance from the ball; the one already chosen
        /// unless another is clearly likelier), or 0 for none
        [[nodiscard]] unsigned int direct_restart_target(const World& w) const {
            if (w.restart == World::Restart::NONE || w.restart == World::Restart::PENALTY
                || (w.restart == World::Restart::DIRECT
                    && eval::best_shot(w.ball, w.opponents, model(w)).probability >= cfg.shot_take)
                || no_touch) {
                return 0;
            }
            // The one the pass is likeliest to reach. Beyond the distance passes are received from, the nearer the
            // better, and only with nobody nearer
            const eval::Model m = model(w);
            unsigned int best   = 0;
            double best_score   = -std::numeric_limits<double>::infinity();
            for (const auto& mate : w.teammates) {
                const double d = (mate.position - w.ball).norm();
                if (d < cfg.restart_min_distance
                    || !safe_at_the_back(w, w.ball, mate.position, eval::pass_speed(d, m))) {
                    continue;
                }
                const double score =
                    (d <= cfg.pass_max_distance ? eval::evaluate_pass(w.ball, mate.position, w.opponents, m).probability
                                                : -d)
                    + (mate.id == restart_mate ? cfg.restart_switch_margin : 0.0);
                if (score > best_score) {
                    best_score = score;
                    best       = mate.id;
                }
            }
            return best;
        }

        /// One control step of dt seconds
        Decision tick(const World& w, double dt) {
            phase_time += dt;
            if (!w.ball_valid && state != Phase::KICK) {
                enter(Phase::APPROACH);
            }

            const double left = std::max(0.0, standing_off - dt);
            standing_off      = 0.0;
            standing_off      = hold_off(w) ? cfg.hold_off_stay : left;

            Choice choice{};
            switch (state) {
                case Phase::APPROACH: {
                    if (no_touch) {
                        break;
                    }
                    yielding = w.expect_from == 0 && teammate_on_ball(w);
                    if (yielding) {
                        break;
                    }
                    // Our restart: pass straight to a teammate, walking up to the ball already
                    // lined up on it, the receiver told from the start so it is ready by the time the kicker is
                    // (the time at the ball: how long the walk up to it takes has nothing to do with the receiver)
                    restart_time = w.restart == World::Restart::NONE                   ? 0.0
                                   : w.ball_distance() < cfg.restart_announce_distance ? restart_time + dt
                                                                                       : restart_time;
                    // Our penalty: one kick at the goal from standing, lined up on the corner chosen on the way
                    if (w.restart != World::Restart::PENALTY) {
                        penalty_aim.reset();
                    }
                    else {
                        if (!penalty_aim) {
                            penalty_aim = eval::best_shot(w.ball, w.opponents, model(w)).aim;
                        }
                        const Vec2 d     = *penalty_aim - w.ball;
                        const bool lined = std::abs(wrap(bearing(d) - w.yaw)) < cfg.shot_aim_tolerance;
                        // (after penalty_patience, from wherever it can be kicked)
                        const bool placed = well_placed(w) || (restart_time > cfg.penalty_patience && kickable(w));
                        stand_time        = lined && placed ? stand_time + dt : 0.0;
                        if (stand_time >= cfg.kick_stand_time) {
                            Choice c{};
                            c.kind          = Choice::Kind::SHOOT;
                            c.shoot_value   = eval::best_shot(w.ball, w.opponents, model(w)).probability;
                            c.kick_velocity = d.normalized() * model(w).shot_speed;
                            c.shot_velocity = c.kick_velocity;
                            kick_choice     = c;
                            kick_restart    = true;
                            enter(Phase::KICK);
                        }
                        break;
                    }
                    restart_mate    = direct_restart_target(w);
                    restart_patient = false;
                    if (restart_mate != 0) {
                        const auto mate = std::find_if(w.teammates.begin(), w.teammates.end(), [&](const Teammate& t) {
                            return t.id == restart_mate;
                        });
                        const Vec2 d    = mate->position - w.ball;
                        // Waited long enough: a robot that has settled a little too far from the ball, or a little too
                        // far off its line, kicks from as wide as the policy can rather than stand there
                        restart_patient  = restart_time > cfg.ready_timeout + cfg.restart_max_wait;
                        const double off = std::abs(wrap(bearing(d) - w.yaw));
                        const bool lined = off < (restart_patient ? cfg.kick_max_angle
                                                                  : cfg.restart_max_angle + 0.5 * cfg.aim_tolerance);
                        // With nobody in range, someone is waited for first
                        const bool ready = in_range(w, *mate)
                                               ? mate->ready_for == w.self_id || restart_time > cfg.ready_timeout
                                               : restart_patient;
                        // The kick was trained from standing or from a dribble, not from the walk: stop at the ball
                        // first, which can be done while the receiver gets ready
                        const bool at_ball =
                            lined && kickable(w) && std::abs(bearing(w.ball_local())) < cfg.kick_stand_cone;
                        stand_time = at_ball ? stand_time + dt : 0.0;
                        const bool strike_it =
                            off < (restart_patient ? cfg.strike_max_angle : cfg.restart_max_angle) && strikeable(w);
                        if (ready && ((at_ball && stand_time >= cfg.kick_stand_time) || strike_it)) {
                            Choice c{};
                            c.kind        = Choice::Kind::PASS;
                            c.pass_target = restart_mate;
                            c.pass_probability =
                                eval::evaluate_pass(w.ball, mate->position, w.opponents, model(w)).probability;
                            c.kick_velocity = d.normalized() * eval::pass_speed(d.norm(), model(w));
                            if (const auto k = kick(w, d, c.kick_velocity.norm())) {
                                c.kick_velocity = k->first;
                            }
                            kick_choice  = c;
                            kick_restart = true;
                            restart_mate = 0;
                            enter(Phase::KICK);
                            striking = strike_it;
                        }
                        break;  // not picked up and dribbled: kicked from the walk
                    }
                    // (a pass not faced yet is turned to first, by the walk: see meeting_point below)
                    if (pass_incoming(w) && facing_ball(w)) {
                        enter(Phase::RECEIVE);
                        incoming = true;
                    }
                    else if (running_on(w)) {
                        // Told of a through ball: on the way to where it will be (see below)
                        running = true;
                    }
                    else if (w.expect_from != 0 && !(running && w.ball_vel.norm() > cfg.incoming_min_speed)) {
                        // Told a pass is coming: face the ball, then wait for it in the receive policy (after
                        // face_timeout, facing or not, so the passer is not kept waiting)
                        facing_time += dt;
                        if (std::abs(wrap(bearing(w.ball - w.robot) - w.yaw)) < cfg.face_tolerance
                            || facing_time > cfg.face_timeout) {
                            enter(Phase::RECEIVE);
                            waiting_for = w.expect_from;
                        }
                    }
                    else {
                        const Vec2 b = w.ball_local();
                        if (const auto c =
                                w.restart == World::Restart::NONE && !left_to_them(w) ? strike(w) : std::nullopt) {
                            // One touch, straight from the walk
                            kick_choice = *c;
                            enter(Phase::KICK);
                            striking = true;
                        }
                        else if (w.ball_valid && b.x() > 0.0 && b.norm() < cfg.pickup_distance
                                 && std::abs(bearing(b)) < cfg.pickup_cone
                                 && w.ball_vel.norm() < cfg.pickup_max_ball_speed && !would_push_out(w)
                                 && !left_to_them(w)) {
                            // Straight into the dribble, without stopping: it was trained to take a still or slow ball
                            // over from the walk, the receive policy only to trap one rolling in
                            enter(Phase::DRIBBLE);
                        }
                    }
                    break;
                }
                case Phase::RECEIVE: {
                    if (waiting_for != 0) {
                        if (w.ball_valid && w.ball_closing() > cfg.incoming_min_speed) {
                            waiting_for = 0;  // the pass is on its way: receive it as any pass rolling in
                            incoming    = true;
                            phase_time  = 0.0;
                        }
                        else {
                            expect_lost = w.expect_from == 0 ? expect_lost + dt : 0.0;
                            if (expect_lost > cfg.expect_grace) {
                                enter(Phase::APPROACH);
                            }
                            // The passer has turned the ball well away from where it faces: turn to it again
                            else if (std::abs(wrap(bearing(w.ball - w.robot) - w.yaw)) > cfg.reface_angle) {
                                enter(Phase::APPROACH);
                            }
                            break;
                        }
                    }
                    if (first_time) {
                        // Playing it on: kept to once started, as changing policy as the ball arrives does neither
                        if (w.ball_closing() < -cfg.trap_speed) {
                            first_time_gone += dt;
                        }
                        if (first_time_gone > cfg.first_time_lockout || phase_time > cfg.receive_timeout) {
                            enter(Phase::APPROACH);
                            break;
                        }
                        // It stayed at the feet: carry on as if it had been trapped
                        if (first_time_gone > 0.0 || w.ball_distance() > cfg.takeover_distance
                            || w.ball_vel.norm() > cfg.trap_speed) {
                            break;
                        }
                        first_time = false;
                        incoming   = false;
                    }
                    else if (incoming) {
                        if (const auto c = first_time_choice(w)) {
                            kick_choice     = *c;
                            first_time      = true;
                            first_time_gone = 0.0;
                            break;
                        }
                    }
                    if (!incoming && teammate_on_ball(w)) {
                        enter(Phase::APPROACH);  // a teammate has it: not two robots on the ball
                        break;
                    }
                    if (incoming && (w.ball_distance() < cfg.zone_radius + cfg.zone.x() || w.ball_closing() < 0.0)) {
                        incoming = false;  // it has arrived (or gone by): an ordinary receive from here
                    }
                    const Vec2 b       = w.ball_local();
                    const bool in_zone = b.x() > 0.0 && (b - cfg.zone).norm() < cfg.zone_radius;
                    settle             = in_zone && w.ball_vel.norm() < cfg.trap_speed ? settle + dt : 0.0;
                    // (only with the ball in front: dribbling off a ball beside the robot knocks it away)
                    const bool takeover = !incoming && phase_time > cfg.takeover_time
                                          && w.ball_distance() < cfg.takeover_distance
                                          && w.ball_vel.norm() < cfg.takeover_speed
                                          && std::abs(wrap(bearing(w.ball - w.robot) - w.yaw)) < cfg.takeover_angle;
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
                    if (w.ball_distance() > cfg.lost_distance || teammate_on_ball(w)) {
                        enter(Phase::APPROACH);
                        break;
                    }
                    aiming_time = aim_target != 0 || shot_aiming ? aiming_time + dt : 0.0;
                    if (aiming_time > cfg.aim_give_up) {
                        enter(Phase::APPROACH);
                        break;
                    }
                    // Held only once it is at the feet: a loose ball is dribbled up to first
                    if (w.ball_distance() < cfg.kick_reach) {
                        possession += dt;
                    }
                    choice          = choose(w, possession);
                    dribble_heading = choice.dribble_heading;
                    // Trouble in front of our goal: get rid of it, whatever was being lined up
                    if (w.restart == World::Restart::NONE) {
                        if (const auto away = clearance(w)) {
                            kick_choice = *away;
                            enter(Phase::KICK);
                            break;
                        }
                    }
                    // An opponent has got to it first: leave it to them and stand off, rather than push into them
                    if (cfg.give_up_lead > 0.0 && w.restart == World::Restart::NONE && hold_off(w)
                        && std::any_of(w.opponents.begin(), w.opponents.end(), [&](const Vec2& o) {
                               return (o - w.ball).norm() < w.ball_distance() - cfg.give_up_lead;
                           })) {
                        enter(Phase::APPROACH);
                        break;
                    }
                    // About to be closed down: let it go while there is time
                    if (w.restart == World::Restart::NONE && possession >= cfg.pressed_possession) {
                        if (const auto away = release(w)) {
                            kick_choice = *away;
                            enter(Phase::KICK);
                            break;
                        }
                    }
                    // The restart is over, so its pass is now one like any other, dropped if it won't get there
                    if (w.restart == World::Restart::NONE) {
                        scripted_pass = false;
                    }
                    // Our restart, scripted: one kick. A good enough shot from a direct one; otherwise a pass to the
                    // nearest teammate far enough away, holding the ball until there is one
                    if (w.restart != World::Restart::NONE && w.expect_from == 0 && phase_time < cfg.restart_max_wait
                        && aim_target == 0) {
                        if (w.restart == World::Restart::DIRECT && choice.shoot_value >= cfg.shot_take && kickable(w)) {
                            kick_choice      = choice;
                            kick_choice.kind = Choice::Kind::SHOOT;
                            kick_restart     = true;
                            enter(Phase::KICK);
                            break;
                        }
                        double nearest = std::numeric_limits<double>::infinity();
                        for (const auto& mate : w.teammates) {
                            const double d = (mate.position - w.ball).norm();
                            if (d >= cfg.restart_min_distance && d < nearest && safe_pass(w, mate.position)) {
                                nearest    = d;
                                aim_target = mate.id;
                            }
                        }
                        if (aim_target == 0) {
                            choice.kind          = Choice::Kind::DRIBBLE;
                            choice.dribble_speed = 0.0;
                            break;
                        }
                        aim_time      = 0.0;
                        aim_faced     = 0.0;
                        scripted_pass = true;
                    }
                    // A shot, turning to face it first unless pressed. Once turning, keep to it unless it has become
                    // too poor or a pass clearly better, so the robot does not dither between the two
                    const bool shot_on = choice.kind == Choice::Kind::SHOOT
                                         || (shot_aiming && choice.shoot_value >= cfg.shot_min
                                             && choice.shoot_value + cfg.pass_gain >= choice.pass_value);
                    if (shot_on && !scripted_pass && w.restart == World::Restart::NONE) {
                        // (choose() only shoots over passes worth less, so this drops an aim only for a better shot)
                        aim_target = 0;
                        if (!shot_aiming) {
                            shot_aiming   = true;
                            shot_aim_time = 0.0;
                            shot_settle   = 0.0;
                        }
                        shot_aim_time += dt;
                        const double off = std::abs(wrap(bearing(choice.shot_velocity) - w.yaw));
                        shot_settle      = off < cfg.shot_aim_tolerance ? shot_settle + dt : 0.0;

                        choice.kind            = Choice::Kind::SHOOT;
                        choice.kick_velocity   = choice.shot_velocity;
                        choice.pass_target     = 0;
                        choice.dribble_heading = bearing(choice.shot_velocity);
                        choice.dribble_speed   = cfg.aim_speed;
                        const bool faced =
                            pressed(w) ? off < cfg.pressed_tolerance
                                       : shot_settle >= cfg.shot_aim_settle || shot_aim_time > cfg.shot_aim_timeout;
                        placing = faced ? placing + dt : 0.0;
                        if (faced && kickable(w) && (well_placed(w) || pressed(w) || placing > cfg.kick_good_wait)) {
                            kick_choice = choice;
                            enter(Phase::KICK);
                        }
                        break;
                    }
                    shot_aiming = false;
                    // A pass: aim it at the receiver first. Once aiming, keep to that receiver unless its pass has
                    // become too risky (a better shot still wins)
                    if (choice.kind == Choice::Kind::PASS && aim_target == 0) {
                        aim_target = choice.pass_target;
                        aim_time   = 0.0;
                        aim_faced  = 0.0;
                    }
                    if (aim_target != 0) {
                        const auto mate = std::find_if(w.teammates.begin(), w.teammates.end(), [&](const Teammate& t) {
                            return t.id == aim_target;
                        });
                        const auto through = cfg.through && !scripted_pass && mate != w.teammates.end()
                                                     && choice.pass_target == aim_target && choice.pass_spot
                                                 ? choice.pass_spot
                                                 : std::nullopt;
                        const double p =
                            mate == w.teammates.end()
                                ? 0.0
                                : (through ? choice.pass_probability
                                           : eval::evaluate_pass(w.ball, mate->position, w.opponents, model(w))
                                                 .probability);
                        if (mate == w.teammates.end() || (!through && !safe_pass(w, mate->position))
                            || (!scripted_pass
                                && (p < cfg.aim_abandon_probability
                                    || (mate->position - w.ball).norm() < 0.75 * cfg.pass_min_distance))) {
                            aim_target    = 0;
                            scripted_pass = false;
                            break;
                        }
                        aim_time += dt;
                        const Vec2 d            = through ? choice.pass_velocity : Vec2(mate->position - w.ball);
                        const double off        = std::abs(wrap(bearing(d) - w.yaw));
                        choice.kind             = Choice::Kind::PASS;
                        choice.pass_target      = aim_target;
                        choice.pass_probability = p;
                        choice.kick_velocity =
                            through ? d : Vec2(d.normalized() * eval::pass_speed(d.norm(), model(w)));
                        choice.pass_spot       = through;
                        choice.dribble_heading = bearing(d);
                        choice.dribble_speed   = cfg.aim_speed;
                        aim_faced              = off < cfg.aim_tolerance ? aim_faced + dt : 0.0;
                        const bool hurried     = !scripted_pass && pressed(w);
                        const bool aimed       = aim_faced >= cfg.aim_settle || (hurried && off < cfg.pressed_tolerance)
                                           || (aim_time > cfg.aim_timeout && off < cfg.kick_max_angle);
                        const bool ready = mate->ready_for == w.self_id || hurried || through
                                           || aim_time > (scripted_pass ? cfg.ready_timeout : cfg.pass_ready_timeout);
                        placing = aimed && ready ? placing + dt : 0.0;
                        if (aimed && ready && kickable(w)
                            && (well_placed(w) || hurried || placing > cfg.kick_good_wait)) {
                            // Within the kick's trained range for this angle
                            if (const auto k = kick(w, d, choice.kick_velocity.norm())) {
                                choice.kick_velocity = k->first;
                            }
                            kick_choice   = choice;
                            kick_restart  = scripted_pass;
                            aim_target    = 0;
                            scripted_pass = false;
                            enter(Phase::KICK);
                        }
                    }
                    break;
                }
                case Phase::KICK: {
                    if (!kick_from) {
                        kick_from = w.ball;
                    }
                    constexpr double MOVED = 0.15;  // m
                    // A strike starts some way from the ball, so it has gone once it has been hit
                    constexpr double HIT = 1.5;  // m/s
                    kick_gone            = kick_gone || !w.ball_valid
                                || (striking ? w.ball_vel.norm() > HIT || w.ball_distance() > cfg.strike_far + 0.4
                                             : w.ball_distance() > cfg.kick_gone_distance);
                    gone_time = kick_gone ? gone_time + dt : 0.0;
                    if (striking ? gone_time > cfg.strike_finish || phase_time > cfg.strike_timeout
                                 : phase_time > cfg.kick_lockout && (kick_gone || phase_time > cfg.kick_timeout)) {
                        if (kick_restart) {
                            // Missed altogether, the restart is still ours to take
                            no_touch      = !w.ball_valid || (w.ball - *kick_from).norm() > MOVED;
                            no_touch_time = 0.0;
                            kick_restart  = false;
                        }
                        enter(Phase::APPROACH);
                    }
                    break;
                }
            }

            // After a restart kick, keep off the ball until someone else has played it
            if (no_touch) {
                no_touch_time += dt;
                bool touched = no_touch_time > cfg.no_touch_timeout;
                for (const auto& mate : w.teammates) {
                    touched = touched || (mate.position - w.ball).norm() < cfg.other_touch_distance;
                }
                for (const auto& o : w.opponents) {
                    touched = touched || (o - w.ball).norm() < cfg.other_touch_distance;
                }
                if (touched) {
                    no_touch = false;
                }
                else if (state == Phase::APPROACH) {
                    // Stand where it is, watching the ball
                    Decision out;
                    out.phase         = state;
                    out.walk_position = w.robot;
                    out.walk_heading  = bearing(w.ball - w.robot);
                    out.waiting       = true;
                    return out;
                }
            }

            Decision out;
            out.phase     = state;
            out.incoming  = incoming;
            out.committed = state != Phase::APPROACH || w.expect_from != 0;
            out.has_ball  = state == Phase::DRIBBLE || state == Phase::KICK;
            out.ready_for =
                state == Phase::RECEIVE && (waiting_for != 0 || incoming) ? std::max(waiting_for, w.expect_from) : 0;
            switch (state) {
                case Phase::APPROACH: {
                    if (yielding) {
                        // A teammate has the ball: stand off it, watching
                        out.walk_position = w.robot;
                        out.walk_heading  = bearing(w.ball - w.robot);
                        out.waiting       = true;
                        break;
                    }
                    if (penalty_aim) {
                        // Walking up behind the ball on the line to the corner, then standing, ready to kick
                        const double face = bearing(*penalty_aim - w.ball);
                        out.walk_position =
                            stand_time > 0.0 ? w.robot : round_ball(w, w.ball - cfg.approach_offset * heading(face));
                        out.walk_heading = stand_time > 0.0 ? w.yaw : face;
                        break;
                    }
                    if (restart_mate != 0) {
                        // Walking up behind the ball on the line to the receiver, which is told of the pass
                        const auto mate = std::find_if(w.teammates.begin(), w.teammates.end(), [&](const Teammate& t) {
                            return t.id == restart_mate;
                        });
                        if (mate != w.teammates.end()) {
                            const Vec2 u = (mate->position - w.ball).normalized();
                            // Lined up at the ball: stand, ready to kick
                            // (facing as far from the receiver as can be kicked, towards where we come from)
                            const double off  = std::clamp(wrap(bearing(w.ball - w.robot) - bearing(u)),
                                                          -cfg.restart_max_angle,
                                                          cfg.restart_max_angle);
                            const double face = wrap(bearing(u) + off);
                            out.walk_position =
                                stand_time > 0.0
                                    ? w.robot
                                    : round_ball(
                                        w,
                                        w.ball - (restart_patient ? 0.5 : 1.0) * cfg.approach_offset * heading(face));
                            out.walk_heading = stand_time > 0.0 ? w.yaw : face;
                            const bool announce =
                                in_range(w, *mate) && w.ball_distance() < cfg.restart_announce_distance;
                            out.pass_target = announce ? restart_mate : 0;
                            out.aiming      = announce;
                            break;
                        }
                    }
                    if (running_on(w)) {
                        out.walk_position = *w.expect_spot;
                        out.walk_heading  = bearing(*w.expect_spot - w.robot);
                        break;
                    }
                    if (w.expect_from != 0 && !pass_incoming(w)
                        && !(running && w.ball_vel.norm() > cfg.incoming_min_speed)) {
                        // Turning on the spot to face the ball the pass will come from
                        out.walk_position = w.robot;
                        out.walk_heading  = bearing(w.ball - w.robot);
                        break;
                    }
                    // A pass that will miss the feet: walk to meet it, facing it
                    if (const auto meet = meeting_point(w); meet && (*meet - w.robot).norm() < cfg.intercept_reach) {
                        out.walk_position = *meet;
                        out.walk_heading  = bearing(-w.ball_vel);
                        out.intercepting  = true;
                        break;
                    }
                    // Behind an opponent running at our goal with it: get in its way, rather than chase it
                    if (const auto between = cut_off(w)) {
                        out.walk_position = *between;
                        out.walk_heading  = bearing(w.ball - w.robot);
                        break;
                    }
                    // In front of an opponent that has it: in the way, but not into them, unless they just stand there
                    const auto stand = hold_off(w);
                    holding          = !stand ? std::max(0.0, holding - dt) : holding + dt;
                    if (stand && holding < cfg.hold_off_time) {
                        out.standing_off  = true;
                        out.walk_position = *stand;
                        out.walk_heading  = bearing(w.ball - w.robot);
                        break;
                    }
                    // Come at the ball from between the robot's direction and the goal's, so the dribble starts
                    // roughly goalward without a long walk round the ball
                    const Vec2 ball    = catch_point(w);
                    const Vec2 to_ball = ball - w.robot;
                    const Vec2 to_goal = w.goal() - ball;
                    Vec2 u             = Vec2::Zero();
                    if (to_ball.norm() > 1e-3) {
                        u += to_ball.normalized();
                    }
                    if (to_goal.norm() > 1e-3) {
                        u += cfg.approach_goal_weight * to_goal.normalized();
                    }
                    // An opponent at the ball: from the other side of it, not into them
                    for (const auto& o : w.opponents) {
                        const Vec2 d = o - w.ball;
                        if (d.norm() > 1e-3 && d.norm() < cfg.approach_opponent_distance) {
                            u += cfg.approach_opponent_weight * d.normalized();
                        }
                    }
                    const Vec2 in = inward(w);
                    u += cfg.approach_line_weight * in;
                    if (u.norm() < 0.2) {
                        u = to_ball.norm() > 1e-3 ? to_ball.normalized() : heading(w.yaw);
                    }
                    u.normalize();
                    out.walk_position = ball - u * cfg.approach_offset;
                    if (would_push_out(w) && to_ball.norm() < 1.0) {
                        // Round to the outside of it, not through it
                        out.walk_position = round_ball(w, out.walk_position);
                    }
                    // Face the ball once close; before that, the direction of approach
                    out.walk_heading = to_ball.norm() > 1e-3 && to_ball.norm() < 1.5 ? bearing(to_ball) : bearing(u);
                    // About to strike it as a pass: tell the receiver, so it is ready, or on its way
                    if (w.restart == World::Restart::NONE && w.ball_distance() < cfg.strike_announce_distance) {
                        World at = w;
                        at.robot =
                            w.ball - heading(bearing(w.ball - w.robot)) * 0.5 * (cfg.strike_near + cfg.strike_far);
                        at.yaw = bearing(w.ball - w.robot);
                        if (const auto c = strike(at); c && c->kind == Choice::Kind::PASS) {
                            out.pass_target = c->pass_target;
                            out.pass_spot   = c->pass_spot;
                        }
                    }
                    break;
                }
                case Phase::RECEIVE: {
                    // Zero command: trap and hold. Otherwise where to send it first time
                    if (first_time) {
                        out.first_time    = true;
                        out.command_field = kick_choice.kick_velocity;
                        out.shot          = kick_choice.kind == Choice::Kind::SHOOT;
                        out.pass_target   = kick_choice.pass_target;
                        out.choice        = kick_choice;
                    }
                    break;
                }
                case Phase::DRIBBLE: {
                    out.command_field = heading(choice.dribble_heading) * choice.dribble_speed;
                    out.choice        = choice;
                    out.aiming        = aim_target != 0 || shot_aiming;
                    out.pass_target   = aim_target;
                    out.pass_spot     = aim_target != 0 ? choice.pass_spot : std::nullopt;
                    break;
                }
                case Phase::KICK: {
                    out.command_field = kick_choice.kick_velocity;
                    out.shot          = kick_choice.kind == Choice::Kind::SHOOT;
                    out.pass_target   = out.shot ? 0 : kick_choice.pass_target;
                    out.pass_spot     = out.pass_target != 0 ? kick_choice.pass_spot : std::nullopt;
                    out.striking      = striking;
                    out.choice        = kick_choice;
                    break;
                }
            }
            // Walking to meet a pass is as much playing the ball as receiving it
            out.committed     = out.committed || out.intercepting;
            out.command_local = to_local(out.command_field, w.yaw);
            return out;
        }

        /// Seconds since the current phase began
        [[nodiscard]] double time_in_phase() const {
            return phase_time;
        }

    private:
        void enter(Phase next) {
            if (next != state) {
                phase_time = 0.0;
            }
            if (next != Phase::DRIBBLE) {
                aim_target    = 0;
                scripted_pass = false;
            }
            state       = next;
            possession  = 0.0;
            shot_aiming = false;
            placing     = 0.0;
            aiming_time = 0.0;
            stand_time  = 0.0;
            settle      = 0.0;
            waiting_for = 0;
            expect_lost = 0.0;
            facing_time = 0.0;
            incoming    = false;
            first_time  = false;
            kick_from.reset();
            kick_gone = false;
            gone_time = 0.0;
            striking  = false;
            running   = next == Phase::APPROACH && running;
        }

        /// @brief The settings
        Config cfg;
        /// @brief The current phase
        Phase state = Phase::APPROACH;
        /// @brief How long it has lasted (s)
        double phase_time = 0.0;
        /// @brief RECEIVE: how long the ball has been trapped (s)
        double settle = 0.0;
        /// How long the robot has been aiming a pass or shot without kicking
        double aiming_time = 0.0;
        /// @brief RECEIVE: a pass is rolling in
        bool incoming = false;
        /// Playing the pass on first time, and how long the ball has been going away since
        bool first_time = false;
        /// @brief How long the ball has been going away since it was played on (s)
        double first_time_gone = 0.0;
        /// The direction being dribbled in, for stickiness
        std::optional<double> dribble_heading{};
        /// The kick under way, and where the ball was when it started
        Choice kick_choice{};
        /// @brief Where the ball was when the kick started (m, field frame)
        std::optional<Vec2> kick_from{};
        /// @brief Whether the ball has gone from the kick
        bool kick_gone = false;
        /// It is a strike straight from the walk, and how long ago the ball went (s)
        bool striking = false;
        /// @brief How long ago the ball went (s)
        double gone_time = 0.0;
        /// The receiver being aimed at (0: none), and for how long
        unsigned int aim_target = 0;
        /// @brief How long it has been aimed at (s)
        double aim_time = 0.0;
        /// How long the robot has faced the receiver
        double aim_faced = 0.0;
        /// Turning with the ball to face a shot, for how long, and how long it has faced it
        bool shot_aiming = false;
        /// @brief How long the robot has been turning to face the shot (s)
        double shot_aim_time = 0.0;
        /// @brief How long it has faced the shot (s)
        double shot_settle = 0.0;
        /// How long a kick that is aimed has waited for the ball to be well placed
        double placing = 0.0;
        /// How long we have stood off an opponent that has the ball
        double holding = 0.0;
        /// How much longer an opponent is taken to have the ball at the wider range (s)
        double standing_off = 0.0;
        /// How long the ball has been at the feet in this dribble
        double possession = 0.0;
        /// How long the robot has stood lined up at the ball for a restart kick
        double stand_time = 0.0;
        /// The pass being aimed is the scripted restart pass: played whatever its chance
        bool scripted_pass = false;
        /// The kick under way is a restart's, and after it the kicker keeps off the ball (for how long so far)
        bool kick_restart = false;
        /// @brief Whether the kicker of a restart is keeping off the ball
        bool no_touch = false;
        /// @brief For how long so far (s)
        double no_touch_time = 0.0;
        /// RECEIVE: waiting, facing the ball, for a pass from this teammate (0: not waiting), and how long since it
        /// last announced it
        unsigned int waiting_for = 0;
        /// @brief How long since the pass being waited for was last announced (s)
        double expect_lost = 0.0;
        /// APPROACH: a teammate has the ball, so this robot keeps off it
        bool yielding = false;
        /// APPROACH: the teammate our restart will be passed straight to (0: none), and how long the restart has
        /// been on
        unsigned int restart_mate = 0;
        /// ...and it has been waited to line up on it for long enough
        bool restart_patient = false;
        /// @brief How long our restart has been on (s)
        double restart_time = 0.0;
        /// APPROACH: where in the goal our penalty is aimed
        std::optional<Vec2> penalty_aim{};
        /// How long it has been turning to face the ball for an announced pass
        double facing_time = 0.0;
        /// APPROACH: told of a through ball, and running on to it
        bool running = false;
    };

}  // namespace module::strategy::play_ball

#endif  // MODULE_STRATEGY_PLAYBALL_PLAY_BALL_HPP
