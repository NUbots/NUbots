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
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "../src/play_ball.hpp"

using Catch::Approx;
using namespace module::strategy::play_ball;
namespace eval = utility::strategy::evaluation;

namespace {

    /// A 14 x 9 m field: we attack the goal at -x
    World world_with_ball(const Vec2& robot, double yaw, const Vec2& ball, const Vec2& ball_vel = Vec2::Zero()) {
        World w;
        w.robot        = robot;
        w.yaw          = yaw;
        w.ball_valid   = true;
        w.ball         = ball;
        w.ball_vel     = ball_vel;
        w.field_length = 14.0;
        w.field_width  = 9.0;
        w.goal_width   = 2.5;
        return w;
    }

    /// Run the logic for `seconds` in a world that does not change
    Decision run(Logic& logic, const World& w, double seconds, double dt = 0.04) {
        Decision d;
        for (double t = 0.0; t < seconds; t += dt) {
            d = logic.tick(w, dt);
        }
        return d;
    }

}  // namespace

TEST_CASE("A rolling ball comes to rest where friction stops it", "[PlayBall]") {
    const Vec2 p = rest_point(Vec2(0, 0), Vec2(1.8, 0), 0.9);
    REQUIRE(p.x() == Approx(1.8));  // v^2 / 2a
    REQUIRE(p.y() == Approx(0.0));
    REQUIRE(rest_point(Vec2(1, 2), Vec2::Zero(), 0.9) == Vec2(1, 2));
}

TEST_CASE("Commands are turned into the robot's yaw frame", "[PlayBall]") {
    const Vec2 v = to_local(Vec2(1.0, 0.0), M_PI / 2.0);  // facing +y, a command along +x is to the right
    REQUIRE(v.x() == Approx(0.0).margin(1e-9));
    REQUIRE(v.y() == Approx(-1.0));
}

TEST_CASE("The robot walks to the ball, then dribbles it once it is close and in front", "[PlayBall]") {
    Logic logic;
    // Robot at the centre facing the goal (-x), ball 2 m ahead
    Decision d = logic.tick(world_with_ball(Vec2(0, 0), M_PI, Vec2(-2, 0)), 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE_FALSE(d.committed);
    // The walk aims behind the ball, on the robot's side of it
    REQUIRE(d.walk_position.x() > -2.0);
    REQUIRE(d.walk_position.x() < -1.0);

    d = logic.tick(world_with_ball(Vec2(-1.5, 0), M_PI, Vec2(-2, 0)), 0.04);
    REQUIRE(d.phase == Phase::DRIBBLE);
    REQUIRE(d.committed);
}

TEST_CASE("A ball behind the robot is not picked up", "[PlayBall]") {
    Logic logic;
    const Decision d = logic.tick(world_with_ball(Vec2(0, 0), M_PI, Vec2(0.4, 0)), 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
}

TEST_CASE("A settled ball is dribbled towards the goal", "[PlayBall]") {
    Logic logic;
    const World w    = world_with_ball(Vec2(0, 0), M_PI, Vec2(-0.18, 0));
    const Decision d = run(logic, w, 0.6);
    REQUIRE(d.phase == Phase::DRIBBLE);
    // Towards -x in the field, so straight ahead for a robot facing -x
    REQUIRE(d.command_field.x() < 0.0);
    // Nobody about: the fast dribble
    REQUIRE(d.command_local.x() == Approx(logic.config().dribble_fast_speed));
    REQUIRE(d.command_local.y() == Approx(0.0).margin(1e-6));
}

TEST_CASE("A dribble in range of the goal ends in a shot at it", "[PlayBall]") {
    Logic logic;
    const World w = world_with_ball(Vec2(-4.0, 0), M_PI, Vec2(-4.2, 0));
    run(logic, w, 1.5);
    REQUIRE(logic.phase() == Phase::KICK);
    const Decision d = logic.tick(w, 0.04);
    REQUIRE(d.shot);
    REQUIRE(d.command_field.norm() == Approx(logic.config().model.shot_speed));
    REQUIRE(d.command_field.x() < 0.0);
    // The robot stands through the kick lockout, then walks again
    REQUIRE(run(logic, w, logic.config().kick_lockout - logic.time_in_phase() - 0.1).phase == Phase::KICK);
    REQUIRE(logic.tick(w, 0.2).phase != Phase::KICK);
}

TEST_CASE("Given longer, a kick carries on until the ball has gone, but not for ever", "[PlayBall]") {
    Config cfg;
    cfg.kick_timeout = 3.0;
    Logic logic(cfg);
    const World w = world_with_ball(Vec2(-4.0, 0), M_PI, Vec2(-4.2, 0));
    run(logic, w, 1.5);
    REQUIRE(logic.phase() == Phase::KICK);
    REQUIRE(run(logic, w, cfg.kick_lockout + 0.5).phase == Phase::KICK);
    REQUIRE(run(logic, w, cfg.kick_timeout - logic.time_in_phase() + 0.1).phase != Phase::KICK);
}

TEST_CASE("Once the ball has gone the kick is over after the lockout", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(-4.0, 0), M_PI, Vec2(-4.2, 0));
    run(logic, w, 1.5);
    REQUIRE(logic.phase() == Phase::KICK);
    w.ball = Vec2(-5.5, 0.0);
    REQUIRE(run(logic, w, logic.config().kick_lockout - logic.time_in_phase() - 0.1).phase == Phase::KICK);
    REQUIRE(logic.tick(w, 0.2).phase != Phase::KICK);
}

TEST_CASE("A restart kick that misses the ball altogether is taken again", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(0.2, 0), M_PI, Vec2(0.0, 0));
    w.restart = World::Restart::INDIRECT;
    w.teammates.push_back({4, Vec2(-1.5, 0.0)});
    run(logic, w, 0.6);
    REQUIRE(logic.phase() == Phase::KICK);
    const Decision d = run(logic, w, logic.config().kick_timeout - logic.time_in_phase() + 0.1);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE_FALSE(d.waiting);
}

TEST_CASE("An open teammate further up the field is passed to", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(1.0, 0), M_PI, Vec2(0.8, 0));
    w.teammates.push_back({3, Vec2(-3.0, 1.2)});  // well ahead and to the right of the robot (facing -x, +y is right)
    w.teammates.push_back({4, Vec2(3.0, 0.0)});   // behind: never a pass forward
    // Not straight away: the robot keeps the ball for min_possession first
    run(logic, w, 0.5);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    // Then it aims at the receiver; in a world that stands still it never comes round, so it kicks at the aim
    // timeout
    run(logic, w, 1.0 + logic.config().aim_timeout);
    REQUIRE(logic.phase() == Phase::KICK);
    const Decision d = logic.tick(w, 0.04);
    REQUIRE_FALSE(d.shot);
    REQUIRE(d.pass_target == 3);
    // Along the line to the teammate, at the speed that gets it there at arrival_speed
    const Vec2 to_mate = Vec2(-3.0, 1.2) - w.ball;
    REQUIRE(d.command_field.normalized().dot(to_mate.normalized()) == Approx(1.0));
    REQUIRE(d.command_field.norm() == Approx(eval::pass_speed(to_mate.norm(), logic.config().model)));
    REQUIRE(d.choice.pass_value > d.choice.dribble_value);
}

TEST_CASE("A pass is not played through another robot", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(1.0, 0), M_PI, Vec2(0.8, 0));
    w.teammates.push_back({3, Vec2(-2.5, 0.0)});
    w.opponents.emplace_back(-1.0, 0.1);
    run(logic, w, 2.0);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
}

TEST_CASE("A dribble goes round an opponent in the way", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(1.0, 0), M_PI, Vec2(0.8, 0));
    w.opponents.emplace_back(-0.5, 0.0);  // straight between the ball and the goal
    const Decision d = run(logic, w, 0.6);
    REQUIRE(d.phase == Phase::DRIBBLE);
    REQUIRE(std::abs(wrap(bearing(d.command_field) - M_PI)) > 0.2);
}

TEST_CASE("A shot at a blocked goal is worth little", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(-3.8, 0.0), M_PI, Vec2(-4.0, 0.0));
    // A wall of opponents across the goal mouth
    for (double y = -1.2; y <= 1.21; y += 0.4) {
        w.opponents.emplace_back(-6.3, y);
    }
    REQUIRE(logic.choose(w, 2.0).shoot_value < 0.05);
    w.opponents.clear();
    REQUIRE(logic.choose(w, 2.0).shoot_value > logic.config().shot_take);
}

TEST_CASE("A pass rolling in is received, and a missed one is walked after", "[PlayBall]") {
    Logic logic;
    // Ball 4 m away rolling straight at the robot
    World w          = world_with_ball(Vec2(0, 0), 0.0, Vec2(4.0, 0.2), Vec2(-2.5, 0.0));
    const Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.incoming);
    REQUIRE(d.committed);

    // It rolls by and stops 3 m behind
    w.ball     = Vec2(-3.0, 0.2);
    w.ball_vel = Vec2::Zero();
    REQUIRE(run(logic, w, 1.0).phase == Phase::APPROACH);
}

TEST_CASE("A ball rolling elsewhere is not a pass to this robot", "[PlayBall]") {
    Logic logic;
    const World w = world_with_ball(Vec2(0, 0), 0.0, Vec2(4.0, 3.0), Vec2(-2.5, 0.0));
    REQUIRE(logic.tick(w, 0.04).phase == Phase::APPROACH);
}

TEST_CASE("A lost dribble goes back to walking", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(0, 0), M_PI, Vec2(-0.18, 0));
    run(logic, w, 0.6);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    w.ball = Vec2(-2.0, 0.0);
    REQUIRE(logic.tick(w, 0.04).phase == Phase::APPROACH);
}

TEST_CASE("A pass that would miss the feet is walked to, then received", "[PlayBall]") {
    Logic logic;
    // Rolling along y = 1.5, 1.5 m to the robot's left: too far to receive standing, with time to walk there
    World w    = world_with_ball(Vec2(0, 0), 0.0, Vec2(6.0, 1.5), Vec2(-2.5, 0.0));
    Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.intercepting);
    REQUIRE(d.committed);
    REQUIRE(d.walk_position.x() == Approx(0.0).margin(1e-6));
    REQUIRE(d.walk_position.y() == Approx(1.5));
    REQUIRE(std::abs(d.walk_heading) == Approx(0.0).margin(1e-6));  // facing the ball, which comes from +x

    // On its line now: receive it
    w.robot = Vec2(0.0, 1.3);
    w.ball  = Vec2(2.0, 1.5);
    d       = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.incoming);
}

TEST_CASE("A slow pass is met where it stops", "[PlayBall]") {
    Logic logic;
    // 1 m/s stops after 1 m (0.5 m/s^2), well short of the robot 4 m away
    const World w   = world_with_ball(Vec2(0, 0), 0.0, Vec2(4.0, 0.0), Vec2(-1.0, 0.0));
    const auto meet = logic.meeting_point(w);
    REQUIRE(meet.has_value());
    REQUIRE(meet->x() == Approx(3.0));
}

TEST_CASE("A ball that beats the robot to the nearest point is met further along its path", "[PlayBall]") {
    Logic logic;
    // As in NUSim: the goalie went for the nearest point of a ball rolling at the goal, which was past it by then
    const Vec2 robot(6.86, -0.51);
    const World w   = world_with_ball(robot, M_PI, Vec2(4.57, -1.47), Vec2(1.4, 1.3));
    const auto meet = logic.meeting_point(w);
    REQUIRE(meet.has_value());
    const Vec2 dir       = w.ball_vel.normalized();
    const double nearest = (robot - w.ball).dot(dir);
    const double along   = (*meet - w.ball).dot(dir);
    REQUIRE(along > nearest + 0.05);
    REQUIRE(meet->x() <= 7.0);

    // With time in hand the nearest point is still the one
    const World early = world_with_ball(Vec2(4.0, 0.3), M_PI, Vec2(0.0, 0.0), Vec2(2.5, 0.0));
    REQUIRE((*logic.meeting_point(early) - Vec2(4.0, 0.0)).norm() < 1e-6);
}

TEST_CASE("With an opponent at the ball by our goal it is kicked clear, not lined up", "[PlayBall]") {
    // As in NUSim: turning by our goal to aim a short pass at a teammate beside us, with an opponent on the ball
    World w = world_with_ball(Vec2(6.0, -0.4), M_PI, Vec2(5.8, -0.4), Vec2(0, 0));
    w.teammates.push_back({1, Vec2(5.8, -2.2)});
    w.opponents     = {Vec2(5.4, -0.9)};
    const auto away = Logic{}.clearance(w);
    REQUIRE(away.has_value());
    REQUIRE(away->kind == Choice::Kind::CLEAR);
    REQUIRE(away->kick_velocity.x() < 0.0);
    REQUIRE(away->kick_velocity.norm() > 3.0);

    Logic logic;
    bool kicked = false;
    for (int i = 0; i < 40 && !kicked; ++i) {
        kicked = logic.tick(w, 0.04).phase == Phase::KICK;
    }
    REQUIRE(kicked);

    // Not without an opponent there, nor up the field, nor facing our own goal
    World alone     = w;
    alone.opponents = {Vec2(0.0, 0.0)};
    REQUIRE_FALSE(Logic{}.clearance(alone).has_value());
    World upfield     = world_with_ball(Vec2(-1.8, 0.0), M_PI, Vec2(-2.0, 0.0));
    upfield.opponents = {Vec2(-2.4, 0.5)};
    REQUIRE_FALSE(Logic{}.clearance(upfield).has_value());
    World facing_in     = world_with_ball(Vec2(5.0, 0.0), 0.0, Vec2(5.2, 0.0));
    facing_in.opponents = {Vec2(5.0, 1.0)};
    if (const auto kick = Logic{}.clearance(facing_in)) {
        REQUIRE(kick->kick_velocity.x() <= 0.1 * kick->kick_velocity.norm() + 1e-9);
    }
}

TEST_CASE("A ball on the line is come at from outside and not pushed out", "[PlayBall]") {
    // As in NUSim: a ball left on the touchline, the robot coming from the field, facing out
    Logic logic;
    World w        = world_with_ball(Vec2(5.0, 4.0), M_PI / 2.0, Vec2(5.0, 4.45), Vec2(0, 0));
    double nearest = 10.0;
    bool dribbled  = false;
    for (int i = 0; i < 400 && !dribbled; ++i) {
        const Decision d = logic.tick(w, 0.04);
        dribbled         = d.phase == Phase::DRIBBLE;
        if (dribbled) {
            break;
        }
        REQUIRE(d.phase == Phase::APPROACH);
        const Vec2 step = d.walk_position - w.robot;
        w.robot += step.normalized() * std::min(0.02, step.norm());
        w.yaw   = wrap(w.yaw + std::clamp(wrap(d.walk_heading - w.yaw), -0.05, 0.05));
        nearest = std::min(nearest, (w.robot - w.ball).norm());
    }
    // Picked up facing along the line or back in, not having walked through the ball
    REQUIRE(dribbled);
    REQUIRE(heading(w.yaw).y() < 0.31);
    REQUIRE(nearest > 0.2);

    // With an opponent at the ball it is taken as it is
    World pressed     = world_with_ball(Vec2(5.0, 4.0), M_PI / 2.0, Vec2(5.0, 4.45), Vec2(0, 0));
    pressed.opponents = {Vec2(5.5, 4.5)};
    REQUIRE_FALSE(Logic{}.would_push_out(pressed));
    REQUIRE(Logic{}.would_push_out(world_with_ball(Vec2(5.0, 4.0), M_PI / 2.0, Vec2(5.0, 4.45), Vec2(0, 0))));
}

TEST_CASE("A restart's pass is dropped if the restart ends and it won't get there", "[PlayBall]") {
    // As in NUSim: the restart ran out while a pass was being aimed, which was then played with a 1% chance
    Logic logic;
    World w = world_with_ball(Vec2(0.0, 0.0), M_PI, Vec2(-0.2, 0.0), Vec2(0, 0));
    logic.tick(w, 0.04);  // on the ball already when it is called
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    w.restart = World::Restart::DIRECT;
    w.teammates.push_back({3, Vec2(-0.2, 4.0)});  // off to the side, so it takes a while to turn to
    REQUIRE(logic.tick(w, 0.04).pass_target == 3);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    // Over, with opponents in the way
    w.restart   = World::Restart::NONE;
    w.opponents = {Vec2(-0.2, 1.3), Vec2(-0.2, 2.6)};
    for (int i = 0; i < 100; ++i) {
        const Decision d = logic.tick(w, 0.04);
        REQUIRE_FALSE((d.phase == Phase::KICK && d.pass_target == 3));
        w.yaw   = wrap(w.yaw + std::clamp(wrap(M_PI / 2.0 - w.yaw), -0.05, 0.05));  // turning to it all the same
        w.robot = w.ball - 0.2 * heading(w.yaw);
    }
}

TEST_CASE("Behind an opponent with the ball, the robot gets between it and our goal", "[PlayBall]") {
    Logic logic;
    // The opponent brings it at our goal (+x), us a metre behind
    World w          = world_with_ball(Vec2(1.8, 0.5), 0.0, Vec2(3.0, 0.5), Vec2(0.6, 0.0));
    w.opponents      = {Vec2(2.7, 0.5)};
    const Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.walk_position.x() > w.ball.x() + 0.5);
    REQUIRE(d.walk_position.x() < 7.0);

    // On our goal's side of it already, or with nobody on the ball: to the ball
    World between = w;
    between.robot = Vec2(4.5, 0.4);
    REQUIRE_FALSE(logic.cut_off(between).has_value());
    World loose     = w;
    loose.opponents = {};
    REQUIRE_FALSE(logic.cut_off(loose).has_value());
}

TEST_CASE("A shot waits for the ball to be well placed, but not for long nor under pressure", "[PlayBall]") {
    // In front of an open goal, facing it, with the ball to one side of the feet
    const auto time_to_kick = [](const Vec2& ball, const std::vector<Vec2>& opponents) {
        Logic logic;
        World w     = world_with_ball(Vec2(-4.5, 0.0), M_PI, Vec2(-4.5, 0.0) + ball, Vec2(0, 0));
        w.opponents = opponents;
        for (int i = 0; i < 300; ++i) {
            const Decision d = logic.tick(w, 0.04);
            if (d.phase == Phase::KICK) {
                return i * 0.04;
            }
            if (d.aiming) {
                // Turning to face the shot
                w.yaw = wrap(w.yaw + std::clamp(wrap(bearing(d.command_field) - w.yaw), -0.02, 0.02));
            }
        }
        return 99.0;
    };
    const double good    = time_to_kick(Vec2(-0.25, 0.0), {});
    const double side    = time_to_kick(Vec2(-0.30, 0.10), {});
    const double pressed = time_to_kick(Vec2(-0.30, 0.10), {Vec2(-4.2, 0.6)});
    REQUIRE(good < 5.0);
    REQUIRE(side > good + 1.0);
    REQUIRE(side < good + 2.5);
    REQUIRE(pressed < side);
}

TEST_CASE("An opponent that has the ball is stood off from for a while, then challenged", "[PlayBall]") {
    Config cfg;
    cfg.hold_off_distance = 0.8;
    cfg.hold_off_time     = 1.5;
    Logic logic(cfg);
    // The opponent at the ball, us between it and our goal
    World w         = world_with_ball(Vec2(2.0, 0.0), M_PI, Vec2(0, 0));
    w.opponents     = {Vec2(-0.3, 0.0)};
    const auto held = [&](const Decision& d) {
        return d.standing_off && (d.walk_position - Vec2(0.8, 0.0)).norm() < 1e-6;
    };
    REQUIRE(held(run(logic, w, 1.0)));
    REQUIRE_FALSE(held(run(logic, w, 1.0)));
    // Loose: gone for at once
    Logic fresh(cfg);
    w.opponents = {Vec2(-1.5, 0.0)};
    REQUIRE_FALSE(held(run(fresh, w, 0.4)));
}

TEST_CASE("An opponent that has the ball near our goal is challenged, not stood off from", "[PlayBall]") {
    Config cfg;
    cfg.hold_off_distance = 0.8;
    cfg.hold_off_time     = 60.0;
    cfg.hold_off_own_goal = 4.0;
    // The opponent at the ball, us between it and our goal
    const auto held = [&](double ball_x) {
        Logic logic(cfg);
        World w     = world_with_ball(Vec2(ball_x + 2.0, 0.0), M_PI, Vec2(ball_x, 0));
        w.opponents = {Vec2(ball_x - 0.3, 0.0)};
        return (run(logic, w, 1.0).walk_position - Vec2(ball_x + 0.8, 0.0)).norm() < 1e-6;
    };
    REQUIRE(held(0.0));
    REQUIRE_FALSE(held(4.0));
}

TEST_CASE("A dribbling opponent is stood off in front of where it is going", "[PlayBall]") {
    Config cfg;
    cfg.hold_off_distance = 1.0;
    cfg.hold_off_time     = 60.0;
    cfg.hold_off_ahead    = 0.5;
    Logic logic(cfg);
    World w      = world_with_ball(Vec2(2.5, 0.0), M_PI, Vec2(0, 0));
    w.ball_vel   = Vec2(0.4, 0.0);
    w.opponents  = {Vec2(-0.3, 0.0)};
    const Vec2 p = run(logic, w, 0.2).walk_position;
    REQUIRE(p.x() == Approx(1.2).margin(1e-6));
    REQUIRE(p.y() == Approx(0.0).margin(1e-6));
}

TEST_CASE("A ball that runs ahead of a dribbling opponent is still theirs for a moment, unless we are nearer it",
          "[PlayBall]") {
    Config cfg;
    cfg.hold_off_distance = 1.0;
    cfg.hold_off_time     = 60.0;
    cfg.hold_off_range    = 0.45;
    cfg.hold_off_lead     = 0.0;
    cfg.hold_off_slack    = 0.4;
    cfg.hold_off_stay     = 0.5;
    const auto held       = [](const Decision& d) { return (d.walk_position - Vec2(1.0, 0.0)).norm() < 1e-6; };
    Logic logic(cfg);
    World w     = world_with_ball(Vec2(1.0, 0.0), M_PI, Vec2(0, 0));
    w.opponents = {Vec2(-0.3, 0.0)};
    REQUIRE(held(run(logic, w, 0.4)));
    w.opponents = {Vec2(-0.7, 0.0)};
    REQUIRE(held(run(logic, w, 0.3)));
    REQUIRE_FALSE(held(run(logic, w, 0.5)));
    // Nearer it than they are: gone for at once
    w.opponents = {Vec2(-0.3, 0.0)};
    REQUIRE(held(run(logic, w, 0.4)));
    w.robot     = Vec2(0.6, 0.0);
    w.opponents = {Vec2(-0.7, 0.0)};
    REQUIRE_FALSE(held(run(logic, w, 0.1)));
}

TEST_CASE("A pass is worth more with an opponent on its way", "[PlayBall]") {
    Config cfg;
    World w                 = world_with_ball(Vec2(0.25, 0.0), M_PI, Vec2(0, 0));
    w.teammates             = {Teammate{}};
    w.teammates[0].id       = 3;
    w.teammates[0].position = Vec2(1.0, 3.0);
    w.opponents             = {Vec2(-1.5, 0.0)};
    cfg.pass_gain           = 0.3;
    REQUIRE(Logic(cfg).choose(w, 9.0).kind == Choice::Kind::DRIBBLE);
    cfg.pass_early_bonus = 5.0;
    REQUIRE(Logic(cfg).choose(w, 9.0).kind == Choice::Kind::PASS);
    // Nobody near: no hurry
    w.opponents = {Vec2(-6.0, 0.0)};
    REQUIRE(Logic(cfg).choose(w, 9.0).kind == Choice::Kind::DRIBBLE);
}

TEST_CASE("A ball at our feet is left to an opponent that is on it, and taken once they go", "[PlayBall]") {
    Config cfg;
    cfg.hold_off_distance = 0.8;
    cfg.hold_off_time     = 60.0;
    cfg.hold_off_range    = 0.45;
    cfg.hold_off_lead     = 0.0;
    cfg.hold_off_pickup   = 1.0;
    Logic logic(cfg);
    World w     = world_with_ball(Vec2(0.45, 0.0), M_PI, Vec2(0, 0));
    w.opponents = {Vec2(-0.3, 0.0)};
    REQUIRE(run(logic, w, 1.0).phase == Phase::APPROACH);
    w.opponents = {Vec2(-3.0, 0.0)};
    REQUIRE(run(logic, w, 1.0).phase == Phase::DRIBBLE);
}

TEST_CASE("A throw-in is still taken by a robot that has settled off its line", "[PlayBall]") {
    Logic logic;
    // Too far off the line to the receiver to kick at first, and not getting any nearer it
    World w                 = world_with_ball(Vec2(0.35, 0.0), M_PI, Vec2(0, 0));
    w.restart               = World::Restart::INDIRECT;
    w.teammates             = {Teammate{}};
    w.teammates[0].id       = 3;
    w.teammates[0].position = Vec2(-1.5, 3.0);
    REQUIRE(run(logic, w, 2.0).phase == Phase::APPROACH);
    double kicked = 2.0;
    while (kicked < 20.0 && logic.tick(w, 0.04).phase != Phase::KICK) {
        kicked += 0.04;
    }
    const Config cfg;
    REQUIRE(kicked == Approx(cfg.ready_timeout + cfg.restart_max_wait).margin(1.0));
}

TEST_CASE("At our kick-off the ball is passed, even sideways, and never shot", "[PlayBall]") {
    Logic logic;
    // On the centre spot facing the goal, a teammate out to the side and level with the ball
    World w   = world_with_ball(Vec2(0.2, 0), M_PI, Vec2(0.0, 0));
    w.restart = World::Restart::KICK_OFF;
    w.teammates.push_back({4, Vec2(0.0, 2.5)});
    w.opponents.emplace_back(-1.8, 0.5);  // outside the centre circle
    w.self_id = 5;
    // It walks round to line up on the receiver, telling everyone who the pass is for
    const Decision lining_up = logic.tick(w, 0.04);
    REQUIRE(lining_up.phase == Phase::APPROACH);
    REQUIRE(lining_up.aiming);
    REQUIRE(lining_up.pass_target == 4);
    // (no further round than it has to: a restart is kicked up to restart_max_angle off the heading)
    REQUIRE(std::abs(wrap(lining_up.walk_heading - M_PI / 2.0)) < logic.config().restart_max_angle + 1e-6);
    // Lined up, the receiver ready: passed, not shot, once it has stood at the ball
    w.robot                  = Vec2(0.0, -logic.config().approach_offset);
    w.yaw                    = M_PI / 2.0;
    w.teammates[0].ready_for = 5;
    REQUIRE(logic.tick(w, 0.04).phase == Phase::APPROACH);
    const Decision d = run(logic, w, logic.config().kick_stand_time);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE_FALSE(d.shot);
    REQUIRE(d.pass_target == 4);
    w.robot                  = Vec2(0.2, 0);
    w.yaw                    = M_PI;
    w.teammates[0].ready_for = 0;

    // The same, not at a kick-off: it keeps the ball
    Logic open_play;
    w.restart = World::Restart::NONE;
    run(open_play, w, 1.5);
    REQUIRE(open_play.phase() == Phase::DRIBBLE);
}

TEST_CASE("A pass is aimed: kicked once the robot faces the receiver", "[PlayBall]") {
    Logic logic;
    // Facing the goal, a teammate out to the left side
    World w = world_with_ball(Vec2(0.2, 0), M_PI, Vec2(0.0, 0));
    w.teammates.push_back({4, Vec2(-2.0, -2.8)});
    w.opponents.emplace_back(-1.0, 0.0);  // pressing: dribbling on is risky
    Decision d = run(logic, w, 1.5);
    REQUIRE(d.phase == Phase::DRIBBLE);
    REQUIRE(d.aiming);
    // Turning towards the receiver with the ball
    REQUIRE(d.command_field.normalized().dot(Vec2(-2.0, -2.8).normalized()) == Approx(1.0));
    // Now facing it: the pass goes
    w.yaw   = bearing(Vec2(-2.0, -2.8));
    w.robot = w.ball - heading(w.yaw) * 0.2;
    d       = run(logic, w, logic.config().aim_settle + 0.05);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE(d.pass_target == 4);
}

TEST_CASE("Near the goal a fair shot is taken rather than dribbling closer", "[PlayBall]") {
    Logic logic;
    // 3.2 m out, a keeper on the line covering one side
    World w = world_with_ball(Vec2(-3.6, 0.0), M_PI, Vec2(-3.8, 0.0));
    w.opponents.emplace_back(-6.8, 0.4);
    const Choice c = logic.choose(w, 2.0);
    REQUIRE(c.shoot_value >= logic.config().shot_min);
    REQUIRE(c.kind == Choice::Kind::SHOOT);
}

TEST_CASE("A hopeless long shot is not taken just because nothing else is better", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(5.0, 4.0), 0.0, Vec2(5.2, 4.0));
    w.opponents.emplace_back(4.0, 3.5);
    const Choice c = logic.choose(w, 2.0);
    REQUIRE(c.kind != Choice::Kind::SHOOT);
}

TEST_CASE("After a restart kick the kicker keeps off the ball until someone else plays it", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(0.2, 0), M_PI, Vec2(0.0, 0));
    w.restart = World::Restart::INDIRECT;
    w.teammates.push_back({4, Vec2(-1.5, 0.0)});  // straight ahead: kicked at once
    run(logic, w, 0.6);
    REQUIRE(logic.phase() == Phase::KICK);
    // The pass has gone; the ball rolls back to the kicker's feet
    w.restart = World::Restart::NONE;
    w.ball    = Vec2(-1.2, 0.0);
    run(logic, w, 0.2);
    w.ball     = Vec2(-0.2, 0.0);
    Decision d = run(logic, w, logic.config().kick_lockout + 0.5);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.waiting);
    // The teammate gets to it: free again
    w.teammates[0].position = Vec2(-0.4, 0.1);
    d                       = logic.tick(w, 0.04);
    REQUIRE_FALSE(d.waiting);
}

TEST_CASE("A direct restart near the goal is shot, a throw-in there is passed", "[PlayBall]") {
    World w = world_with_ball(Vec2(-4.4, 0), M_PI, Vec2(-4.6, 0));
    w.teammates.push_back({4, Vec2(-4.0, 2.5)});
    w.restart = World::Restart::DIRECT;
    Logic direct;
    run(direct, w, 0.6);
    REQUIRE(direct.phase() == Phase::KICK);
    REQUIRE(direct.tick(w, 0.04).shot);

    w.restart = World::Restart::INDIRECT;
    Logic indirect;
    const Decision d = run(indirect, w, 0.6);
    REQUIRE_FALSE(d.shot);
    REQUIRE(d.pass_target == 4);
}

TEST_CASE("A penalty is one kick from standing at the side the keeper leaves open", "[PlayBall]") {
    // Not yet at the ball: walked up to behind it, never dribbled
    World w = world_with_ball(Vec2(-1.0, 0), M_PI, Vec2(-2.5, 0));
    w.teammates.push_back({4, Vec2(-1.0, 2.5)});
    w.opponents.push_back(Vec2(-4.4, 0.4));
    w.restart = World::Restart::PENALTY;
    Logic logic;
    Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.walk_position.x() > w.ball.x());
    REQUIRE(d.pass_target == 0);
    // Behind the ball, facing where it is to go: stands first, then shoots
    const double face = d.walk_heading;
    w.yaw             = face;
    w.robot           = w.ball - 0.25 * Vec2(std::cos(face), std::sin(face));
    d                 = run(logic, w, 0.5 * logic.config().kick_stand_time);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE((d.walk_position - w.robot).norm() == Approx(0.0).margin(1e-9));
    d = run(logic, w, logic.config().kick_stand_time);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE(d.shot);
    REQUIRE(d.command_field.y() < 0.0);
}

TEST_CASE("Told a pass is coming, the robot faces the ball, then waits ready in the receive policy", "[PlayBall]") {
    Logic logic;
    // The ball 3 m away at the passer's feet; this robot faces away from it
    World w       = world_with_ball(Vec2(0, 0), M_PI, Vec2(3.0, 0.0));
    w.self_id     = 4;
    w.expect_from = 5;
    w.teammates.push_back({5, Vec2(3.2, 0.0), 4, 0});
    Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.committed);
    // Turning on the spot, not walking to the ball
    REQUIRE((d.walk_position - w.robot).norm() == Approx(0.0).margin(1e-9));
    REQUIRE(std::abs(d.walk_heading) == Approx(0.0).margin(1e-6));

    // Facing it now: into the receive policy, ready for the pass
    w.yaw = 0.0;
    d     = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.ready_for == 5);
    // It waits, however long, while the pass is still announced
    d = run(logic, w, 4.0);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.ready_for == 5);

    // The pass is kicked: rolling in, received
    w.ball_vel = Vec2(-2.0, 0.0);
    d          = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.incoming);
}

TEST_CASE("A receiver that is no longer told of a pass, with nothing coming, goes back to the ball", "[PlayBall]") {
    Logic logic;
    World w       = world_with_ball(Vec2(0, 0), 0.0, Vec2(3.0, 0.0));
    w.self_id     = 4;
    w.expect_from = 5;
    REQUIRE(logic.tick(w, 0.04).phase == Phase::RECEIVE);
    w.expect_from = 0;
    REQUIRE(run(logic, w, logic.config().expect_grace + 0.2).phase == Phase::APPROACH);
}

TEST_CASE("The passer waits for its receiver to be ready", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(0.2, 0), M_PI, Vec2(0.0, 0));
    w.self_id = 5;
    w.restart = World::Restart::KICK_OFF;
    w.teammates.push_back({4, Vec2(-2.0, 0.0), 0, 0});  // straight ahead, not ready yet
    Decision d = run(logic, w, 1.0);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.aiming);
    REQUIRE(d.pass_target == 4);
    // Ready: the pass goes
    w.teammates[0].ready_for = 5;
    d                        = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE(d.pass_target == 4);
}

TEST_CASE("A robot that can be at the ball first owns it, a rolling ball followed along its path", "[PlayEvaluation]") {
    namespace e = utility::strategy::evaluation;
    // Still ball: distance less reach over speed
    REQUIRE(e::ownership_time(Vec2(2.25, 0), Vec2(0, 0), Vec2::Zero(), 0.5, 0.5) == Approx(4.0).margin(0.06));
    // A ball rolling towards a robot gets there sooner than it could walk to where the ball is now
    const double meet = e::ownership_time(Vec2(4.0, 0), Vec2(0, 0), Vec2(1.5, 0), 0.5, 0.5);
    REQUIRE(meet < 3.75 / 0.5);
    // ...and away from one, later
    REQUIRE(e::ownership_time(Vec2(-4.0, 0), Vec2(0, 0), Vec2(1.5, 0), 0.5, 0.5) > 3.75 / 0.5);
}

TEST_CASE("A slow ball beside the robot is not taken over to dribble", "[PlayBall]") {
    Logic logic;
    // Stopped 0.35 m to the robot's left, out of the trap zone
    World w = world_with_ball(Vec2(0, 0), 0.0, Vec2(0.05, 0.35));
    for (int i = 0; i < 50; ++i) {
        REQUIRE(logic.tick(w, 0.04).phase != Phase::DRIBBLE);
    }
}

TEST_CASE("A waiting receiver turns to the ball again when the passer moves it well off", "[PlayBall]") {
    Logic logic;
    World w       = world_with_ball(Vec2(0, 0), 0.0, Vec2(3.0, 0.0));
    w.self_id     = 4;
    w.expect_from = 5;
    REQUIRE(logic.tick(w, 0.04).phase == Phase::RECEIVE);
    w.ball = Vec2(2.0, 2.0);  // 45 degrees off
    REQUIRE(logic.tick(w, 0.04).phase == Phase::APPROACH);
}

TEST_CASE("Only one robot plays the ball: a nearer teammate that has it is left to it", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(0, 0), 0.0, Vec2(0.3, 0.0));
    w.self_id = 3;
    Teammate mate{4, Vec2(0.5, 0.1), 0, 0, true};  // dribbling, nearer the ball
    w.teammates.push_back(mate);
    for (int i = 0; i < 50; ++i) {
        const Decision d = logic.tick(w, 0.04);
        REQUIRE(d.phase == Phase::APPROACH);
        REQUIRE(d.waiting);
        REQUIRE(!d.has_ball);
    }
    // It loses the ball: this robot plays it
    w.teammates[0].has_ball = false;
    REQUIRE(run(logic, w, 1.5).phase != Phase::APPROACH);
}

TEST_CASE("A robot dribbling gives the ball up to a nearer teammate that has it", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(0, 0), M_PI, Vec2(-0.2, 0.0));
    w.self_id = 3;
    run(logic, w, 1.0);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    REQUIRE(logic.tick(w, 0.04).has_ball);
    w.teammates.push_back({4, Vec2(-0.35, 0.05), 0, 0, true});
    REQUIRE(logic.tick(w, 0.04).phase == Phase::APPROACH);
}

TEST_CASE("Our kick-off is passed straight to a teammate, walking up already lined up on it", "[PlayBall]") {
    Logic logic;
    // The robot 1 m from the ball, off the line to the receiver
    World w   = world_with_ball(Vec2(1.0, 1.0), M_PI, Vec2(0.0, 0.0));
    w.self_id = 5;
    w.restart = World::Restart::KICK_OFF;
    w.teammates.push_back({4, Vec2(-1.5, -1.5), 0, 0});
    Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    // Told from the start, and walking to behind the ball on the line from the receiver
    REQUIRE(d.pass_target == 4);
    const Vec2 u = Vec2(-1.5, -1.5).normalized();
    REQUIRE((d.walk_position - (-u * logic.config().approach_offset)).norm() == Approx(0.0).margin(1e-6));
    REQUIRE(wrap(d.walk_heading - std::atan2(u.y(), u.x())) == Approx(0.0).margin(1e-6));

    // At the ball, lined up, but the receiver not ready yet: it waits
    w.robot = -u * logic.config().approach_offset;
    w.yaw   = std::atan2(u.y(), u.x());
    d       = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    // Standing at the ball, which is what the kick was trained from
    REQUIRE((d.walk_position - w.robot).norm() == Approx(0.0).margin(1e-6));
    // Ready: kicked, no pick up and dribble first
    w.teammates[0].ready_for = 5;
    d                        = run(logic, w, logic.config().kick_stand_time);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE(d.pass_target == 4);
    REQUIRE(d.command_field.normalized().dot(u) == Approx(1.0).margin(0.05));
}

TEST_CASE("A shot is turned to first, and kicked once the robot has faced it", "[PlayBall]") {
    Logic logic;
    // In range of the goal, the ball at the feet, but facing sideways
    World w    = world_with_ball(Vec2(-4.2, 0.2), -M_PI / 2.0, Vec2(-4.2, 0.0));
    Decision d = run(logic, w, 2.0);
    REQUIRE(d.phase == Phase::DRIBBLE);
    REQUIRE(d.aiming);
    REQUIRE(d.pass_target == 0);
    REQUIRE(d.command_field.norm() == Approx(logic.config().aim_speed));
    REQUIRE(d.command_field.x() < 0.0);
    // Facing the goal: not kicked at once, but after it has settled
    w = world_with_ball(Vec2(-4.0, 0.0), M_PI, Vec2(-4.2, 0.0));
    d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::DRIBBLE);
    d = run(logic, w, logic.config().shot_aim_settle);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE(d.shot);
}

TEST_CASE("Pressed by an opponent, a shot is taken as soon as it is faced", "[PlayBall]") {
    const World open = world_with_ball(Vec2(-4.0, 0.0), M_PI, Vec2(-4.2, 0.0));
    World pressed    = open;
    pressed.opponents.emplace_back(-3.6, 0.4);  // behind the ball, out of the way of the shot
    Logic patient;
    Logic hurried;
    REQUIRE(run(patient, open, 0.6).phase == Phase::DRIBBLE);
    REQUIRE(run(hurried, pressed, 0.6).phase == Phase::KICK);
}

TEST_CASE("From further out the ball is dribbled closer rather than shot", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(-0.6, 0.0), M_PI, Vec2(-0.8, 0.0));  // 6.2 m out
    w.opponents.emplace_back(-6.8, 0.0);
    const Choice c = logic.choose(w, 5.0);
    REQUIRE(c.shoot_value < logic.config().shot_take);
    REQUIRE(c.kind == Choice::Kind::DRIBBLE);
}

TEST_CASE("A dribble gives an opponent ahead a wide berth", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(0.2, 0.0), M_PI, Vec2(0.0, 0.0));
    w.opponents.emplace_back(-1.5, 0.1);
    const Choice c = logic.choose(w, 0.1);
    const Vec2 to  = w.ball + heading(c.dribble_heading) * logic.config().dribble_horizon;
    REQUIRE((to - w.opponents[0]).norm() > 0.8);
    REQUIRE(std::abs(wrap(c.dribble_heading - M_PI)) < M_PI / 2.0);  // round it, not back from it
}

TEST_CASE("The ball is not kicked while it rolls faster than the kick was trained for", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(-4.0, 0.0), M_PI, Vec2(-4.2, 0.0));
    REQUIRE(logic.kickable(w));
    w.ball_vel = Vec2(-1.5, 0.0);
    REQUIRE_FALSE(logic.kickable(w));
}

TEST_CASE("A pass the robot does not face is turned to before the receive policy takes over", "[PlayBall]") {
    Logic logic;
    // Rolling straight at the robot, which faces 90 degrees away from it
    World w    = world_with_ball(Vec2(0.0, 0.0), M_PI / 2.0, Vec2(-3.0, 0.0), Vec2(2.0, 0.0));
    Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(std::abs(wrap(d.walk_heading - M_PI)) < 0.01);
    w.yaw = M_PI;
    d     = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::RECEIVE);
}

TEST_CASE("Aiming with the ball where it can't be kicked is given up", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(-1.0, 0), M_PI, Vec2(-1.3, 0));
    w.teammates.push_back({3, Vec2(-4.0, 1.0)});
    logic.tick(w, 0.04);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    // The ball slips beside the feet, and stays there
    w.ball        = Vec2(-1.0, 0.2);
    bool given_up = false;
    for (double t = 0.0; t < logic.config().aim_give_up + 3.0; t += 0.04) {
        logic.tick(w, 0.04);
        given_up = given_up || logic.phase() == Phase::APPROACH;
    }
    REQUIRE(given_up);
}

TEST_CASE("A goal kick is walked up to lined up on the receiver, as a kick-off is", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(6.6, 0), M_PI, Vec2(6.0, 0));
    w.restart = World::Restart::DIRECT;
    w.teammates.push_back({3, Vec2(3.0, 0.0)});
    const Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.pass_target == 3);
}

TEST_CASE("A free teammate is passed to sooner than one with an opponent near it", "[PlayBall]") {
    // The same pass, worth the same: only the bonus for being free tells them apart
    Config cfg;
    cfg.pass_free_bonus = 5.0;
    World w             = world_with_ball(Vec2(0, 0), M_PI, Vec2(-0.2, 0));
    w.teammates.push_back({3, Vec2(3.0, 0.0)});  // behind: not worth a pass on value alone
    REQUIRE(Logic(cfg).choose(w, 2.0).kind == Choice::Kind::PASS);
    cfg.pass_free_bonus = 0.0;
    REQUIRE(Logic(cfg).choose(w, 2.0).kind == Choice::Kind::DRIBBLE);
    cfg.pass_free_bonus = 5.0;
    w.opponents.push_back(Vec2(3.8, 0.8));  // marking it, out of the pass's way
    REQUIRE(Logic(cfg).choose(w, 2.0).kind == Choice::Kind::DRIBBLE);
}

TEST_CASE("A pass is given up when its receiver comes too close", "[PlayBall]") {
    Config cfg;
    cfg.pass_free_bonus = 5.0;  // so that it is chosen
    Logic logic(cfg);
    World w = world_with_ball(Vec2(0, 0), M_PI, Vec2(-0.2, 0));
    w.teammates.push_back({3, Vec2(0.5, 3.0)});
    REQUIRE(run(logic, w, 0.8).aiming);
    w.teammates[0].position = Vec2(-0.2, 0.7);
    REQUIRE_FALSE(run(logic, w, 0.2).aiming);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
}

namespace {

    /// A pass rolling in from ahead of a robot facing the goal at -x, that has started receiving it
    World pass_from_ahead(const Vec2& robot) {
        World w = world_with_ball(robot, M_PI, robot + Vec2(-4.0, 0.0), Vec2(2.8, 0.0));
        return w;
    }

    Config first_time_config() {
        Config c;
        c.first_time = true;
        return c;
    }

}  // namespace

TEST_CASE("With nobody near, a pass is trapped rather than played on first time", "[PlayBall]") {
    Logic logic(first_time_config());
    World w = pass_from_ahead(Vec2(0.0, 0.0));
    w.teammates.push_back({3, Vec2(-2.5, 2.5)});
    const Decision d = run(logic, w, 0.2);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE_FALSE(d.first_time);
    REQUIRE(d.command_field.norm() == Approx(0.0));
}

TEST_CASE("About to be closed down, a pass is played on first time to a free teammate", "[PlayBall]") {
    Logic logic(first_time_config());
    World w = pass_from_ahead(Vec2(0.0, 0.0));
    w.teammates.push_back({3, Vec2(-2.0, 2.0)});
    w.opponents.push_back(Vec2(0.9, -0.6));
    Decision d = run(logic, w, 0.2);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.first_time);
    REQUIRE_FALSE(d.shot);
    REQUIRE(d.pass_target == 3);
    // Within what the policy was trained on
    REQUIRE(d.command_field.norm() > logic.config().first_time_speed_min - 1e-9);
    REQUIRE(d.command_field.norm() < logic.config().first_time_speed_max + 1e-9);

    // Kept to as the ball arrives, though the opponent has gone
    w.opponents.clear();
    w.ball = Vec2(-0.6, 0.0);
    d      = logic.tick(w, 0.04);
    REQUIRE(d.first_time);

    // The ball has left: walking again shortly after
    w.ball     = Vec2(-0.8, 0.8);
    w.ball_vel = Vec2(-1.8, 1.8);
    d          = run(logic, w, logic.config().first_time_lockout + 0.1);
    REQUIRE(d.phase == Phase::APPROACH);
}

TEST_CASE("A pass is not played on first time where the policy can't send it", "[PlayBall]") {
    Logic logic(first_time_config());
    World w = pass_from_ahead(Vec2(0.0, 0.0));
    w.opponents.push_back(Vec2(0.9, -0.6));
    // Straight on, away from where the pass came from
    w.teammates.push_back({3, Vec2(3.5, 0.0)});
    REQUIRE_FALSE(run(logic, w, 0.2).first_time);
}

TEST_CASE("A first-time pass that stayed at the feet is dribbled as a trapped one is", "[PlayBall]") {
    Logic logic(first_time_config());
    World w = pass_from_ahead(Vec2(0.0, 0.0));
    w.teammates.push_back({3, Vec2(-2.0, 2.0)});
    w.opponents.push_back(Vec2(0.9, -0.6));
    REQUIRE(run(logic, w, 0.2).first_time);
    w.ball     = Vec2(-0.2, 0.0);
    w.ball_vel = Vec2::Zero();
    REQUIRE(run(logic, w, 1.0).phase == Phase::DRIBBLE);
}

TEST_CASE("Our restart goes to the teammate a pass is likeliest to reach, not one out of range", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(5.0, 0.0), M_PI, Vec2(4.0, 0.0));
    w.self_id = 2;
    w.restart = World::Restart::DIRECT;
    w.teammates.push_back({3, Vec2(-6.0, 0.0)});  // 10 m away
    // Nobody to pass to yet: it is left to come nearer, and the ball isn't kicked to it or dribbled
    Decision d = run(logic, w, logic.config().ready_timeout + 1.0);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.pass_target == 0);
    w.teammates.push_back({1, Vec2(-1.0, 2.0)});
    REQUIRE(logic.tick(w, 0.04).pass_target == 1);
    // The nearest one, with an opponent on it, is not the best
    w.teammates.push_back({4, Vec2(1.5, -2.0)});
    w.opponents.push_back(Vec2(1.9, -1.6));
    REQUIRE(logic.tick(w, 0.04).pass_target == 1);
}

TEST_CASE("Walking up to our restart, the receiver is told of the pass only once we are at the ball", "[PlayBall]") {
    Logic logic;
    World w   = world_with_ball(Vec2(0.0, 0.0), M_PI, Vec2(-7.0, 4.5));
    w.self_id = 1;
    w.restart = World::Restart::DIRECT;
    w.teammates.push_back({3, Vec2(-4.0, 1.0)});
    // However long the walk takes
    Decision d = run(logic, w, 15.0);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.pass_target == 0);
    w.robot = Vec2(-7.1, 4.8);
    w.yaw   = bearing(Vec2(-4.0, 1.0) - w.ball);
    d       = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.pass_target == 3);
    // And it is waited for
    REQUIRE(run(logic, w, 1.0).phase == Phase::APPROACH);
    w.teammates[0].ready_for = 1;
    REQUIRE(run(logic, w, 0.2).phase == Phase::KICK);
}

TEST_CASE("Taking a corner, the robot walks round the ball, not through it", "[PlayBall]") {
    Logic logic;
    // The receiver is out in front of the goal, so the kicker's place is beyond the ball from where it comes
    World w   = world_with_ball(Vec2(-5.5, 1.5), 0.0, Vec2(-7.0, 4.5));
    w.self_id = 3;
    w.restart = World::Restart::DIRECT;
    w.teammates.push_back({1, Vec2(-4.5, 1.0)});
    double nearest = 10.0;
    for (int i = 0; i < 500 && (w.robot - w.ball).norm() > 0.01; ++i) {
        const Decision d = logic.tick(w, 0.04);
        if (d.phase == Phase::KICK || (d.walk_position - w.robot).norm() < 0.01) {
            break;
        }
        const Vec2 step = d.walk_position - w.robot;
        w.robot += step.normalized() * std::min(step.norm(), 0.7 * 0.04);
        w.yaw   = d.walk_heading;
        nearest = std::min(nearest, w.ball_distance());
    }
    REQUIRE(nearest > logic.config().approach_offset - 0.05);
    // It got to where it can kick from, facing within what a restart is kicked at
    REQUIRE(w.ball_distance() < 0.4);
    REQUIRE(std::abs(wrap(bearing(Vec2(-4.5, 1.0) - w.ball) - w.yaw)) < logic.config().restart_max_angle + 0.1);
}

TEST_CASE("The ball is never passed where a miss would put it in our own goal", "[PlayBall]") {
    // As goals went in against HTWK: under pressure near our corner, the goalie the only one free
    const auto passed_back = [](const double spread) {
        Logic logic;
        Config c          = logic.config();
        c.own_goal_spread = spread;
        logic.configure(c);
        World w   = world_with_ball(Vec2(5.3, 3.0), 0.0, Vec2(5.5, 3.0));
        w.self_id = 3;
        w.teammates.push_back({2, Vec2(6.7, 0.7)});
        w.opponents.emplace_back(4.4, 2.6);
        return logic.choose(w, 5.0).pass_target == 2;
    };
    REQUIRE_FALSE(passed_back(0.3));
    // (what stops it is the rule: it is a likely enough pass)
    REQUIRE(passed_back(-4.0));
}

namespace {
    /// Strikes from the walk and through balls on
    Config striker() {
        Config c;
        c.strike_far              = 0.9;
        c.through                 = true;
        c.chase_speed             = 0.8;
        c.model.lane_clearance    = 0.6;
        c.model.opponent_reaction = -0.5;
        return c;
    }
}  // namespace

TEST_CASE("A shot is struck straight from the walk up to the ball", "[PlayBall]") {
    Logic logic(striker());
    const World w    = world_with_ball(Vec2(-4.0, 0.3), M_PI, Vec2(-4.7, 0.3));
    const Decision d = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::KICK);
    REQUIRE(d.striking);
    REQUIRE(d.shot);
    // It walks again soon after the ball has gone, rather than standing out the kick's lockout
    World gone    = w;
    gone.ball_vel = Vec2(-5.0, 0.0);
    REQUIRE(run(logic, gone, logic.config().strike_finish + 0.1).phase != Phase::KICK);
}

TEST_CASE("A ball that is rolling fast, or off to one side, is not struck from the walk", "[PlayBall]") {
    Logic logic(striker());
    REQUIRE_FALSE(logic.strike(world_with_ball(Vec2(-4.0, 0.3), M_PI, Vec2(-4.7, 0.3), Vec2(0.0, 0.9))));
    REQUIRE_FALSE(logic.strike(world_with_ball(Vec2(-4.0, 0.3), M_PI - 0.6, Vec2(-4.7, 0.3))));
}

TEST_CASE("A through ball is played into space ahead of a teammate that gets there first", "[PlayBall]") {
    Logic logic(striker());
    World w   = world_with_ball(Vec2(2.5, 0.0), M_PI, Vec2(2.0, 0.0));
    w.self_id = 1;
    w.teammates.push_back({3, Vec2(-0.5, 2.0)});
    w.opponents.emplace_back(-1.0, -2.5);
    const auto t = logic.through_ball(w, w.teammates[0]);
    REQUIRE(t);
    // Further up the field than the teammate is, and stopping on the field
    REQUIRE(t->meet.x() < -0.5);
    const Vec2 rest = rest_point(w.ball, t->velocity, logic.config().model.rolling_decel);
    REQUIRE(eval::on_field(rest, logic.model(w), 0.4));
    REQUIRE(eval::race(w.ball, t->velocity, w.teammates[0].position, w.opponents, logic.model(w)).first > 0.0);
    // The goalie is not asked to run on to one
    w.teammates[0].goalie = true;
    REQUIRE_FALSE(logic.through_ball(w, w.teammates[0]));
}

TEST_CASE("No pass is played through an opponent", "[PlayBall]") {
    Logic logic(striker());
    World w   = world_with_ball(Vec2(2.5, 0.0), M_PI, Vec2(2.0, 0.0));
    w.self_id = 1;
    w.teammates.push_back({3, Vec2(-2.0, 0.0)});
    w.opponents.emplace_back(1.0, 0.2);  // in the way of every pass straight to it
    const eval::Model m = logic.model(w);
    REQUIRE(eval::evaluate_pass(w.ball, w.teammates[0].position, w.opponents, m).probability < 0.01);
    if (const auto t = logic.through_ball(w, w.teammates[0])) {
        REQUIRE(eval::lane_clear(w.ball, t->meet, w.opponents, m));
        const Vec2 dir = t->velocity.normalized(), o = w.opponents[0] - w.ball;
        REQUIRE(std::abs(o.x() * dir.y() - o.y() * dir.x()) > m.lane_clearance);
    }
}

TEST_CASE("Told of a through ball, a robot runs to where it will be and then after the ball", "[PlayBall]") {
    Logic logic(striker());
    World w       = world_with_ball(Vec2(-0.5, 2.0), M_PI, Vec2(2.0, 0.0));
    w.self_id     = 3;
    w.expect_from = 1;
    w.expect_spot = Vec2(-3.0, 2.0);
    Decision d    = run(logic, w, 1.0);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE((d.walk_position - *w.expect_spot).norm() < 1e-6);
    REQUIRE(d.committed);
    // It has been kicked, and rolls past: to where it can be caught, not to where it is
    w.ball     = Vec2(0.5, 1.0);
    w.ball_vel = Vec2(-2.2, 0.4);
    d          = logic.tick(w, 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE(d.walk_position.x() < w.robot.x());
}

TEST_CASE("The ball is not struck when an opponent would be at it first", "[PlayBall]") {
    Config c      = striker();
    c.strike_race = 0.0;
    Logic logic(c);
    World w = world_with_ball(Vec2(-4.0, 0.3), M_PI, Vec2(-4.7, 0.3));
    w.opponents.emplace_back(-4.9, 1.0);
    REQUIRE_FALSE(logic.strikeable(w));
    w.opponents[0] = Vec2(-5.0, 2.8);
    REQUIRE(logic.strikeable(w));
}

TEST_CASE("The robot does not dribble into an opponent it can go round", "[PlayBall]") {
    Config c               = striker();
    c.dribble_contact_cost = 0.5;
    Logic logic(c);
    World w = world_with_ball(Vec2(0.2, 0.0), M_PI, Vec2(0.0, 0.0));
    w.opponents.emplace_back(-1.0, 0.0);
    const Choice choice = logic.choose(w, 0.0);
    const Vec2 dir = heading(choice.dribble_heading), o = w.opponents[0] - w.ball;
    REQUIRE((o.dot(dir) <= 0.0 || std::abs(o.x() * dir.y() - o.y() * dir.x()) > 0.6));
}

TEST_CASE("Passes are kicked hard enough for a ball that slides before it rolls", "[PlayBall]") {
    eval::Model m;
    m.rolling_decel    = 0.58;
    m.kick_roll        = 0.79;
    const double speed = eval::pass_speed(5.0, m);
    // Still rolling at pass_arrival_speed once it is there
    const double rolls = speed * m.kick_roll;
    REQUIRE(rolls * rolls - 2.0 * m.rolling_decel * 5.0 == Approx(m.pass_arrival_speed * m.pass_arrival_speed));
}
