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

namespace {

    /// A 14 x 9 m field: we attack the goal at -x
    World world_with_ball(const Vec2& robot, double yaw, const Vec2& ball, const Vec2& ball_vel = Vec2::Zero()) {
        World w;
        w.robot      = robot;
        w.yaw        = yaw;
        w.ball_valid = true;
        w.ball       = ball;
        w.ball_vel   = ball_vel;
        w.goal       = Vec2(-7.0, 0.0);
        w.goal_width = 2.5;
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

TEST_CASE("A pass is kicked hard enough to arrive at the asked speed, within the kick's range", "[PlayBall]") {
    // sqrt(1.2^2 + 2 * 0.9 * 4) = 2.94
    REQUIRE(pass_speed(4.0, 1.2, 0.9, 2.0, 7.0) == Approx(std::sqrt(1.44 + 7.2)));
    REQUIRE(pass_speed(0.5, 1.2, 0.9, 2.0, 7.0) == Approx(2.0));
    REQUIRE(pass_speed(50.0, 1.2, 0.9, 2.0, 7.0) == Approx(7.0));
}

TEST_CASE("Commands are turned into the robot's yaw frame", "[PlayBall]") {
    const Vec2 v = to_local(Vec2(1.0, 0.0), M_PI / 2.0);  // facing +y, a command along +x is to the right
    REQUIRE(v.x() == Approx(0.0).margin(1e-9));
    REQUIRE(v.y() == Approx(-1.0));
}

TEST_CASE("The robot walks to the ball, then receives it once it is close and in front", "[PlayBall]") {
    Logic logic;
    // Robot at the centre facing the goal (-x), ball 2 m ahead
    Decision d = logic.tick(world_with_ball(Vec2(0, 0), M_PI, Vec2(-2, 0)), 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
    REQUIRE_FALSE(d.committed);
    // The walk aims behind the ball, on the robot's side of it
    REQUIRE(d.walk_position.x() > -2.0);
    REQUIRE(d.walk_position.x() < -1.0);

    d = logic.tick(world_with_ball(Vec2(-1.5, 0), M_PI, Vec2(-2, 0)), 0.04);
    REQUIRE(d.phase == Phase::RECEIVE);
    REQUIRE(d.committed);
    REQUIRE(d.command_local.norm() == Approx(0.0));
}

TEST_CASE("A ball behind the robot is not picked up", "[PlayBall]") {
    Logic logic;
    const Decision d = logic.tick(world_with_ball(Vec2(0, 0), M_PI, Vec2(0.4, 0)), 0.04);
    REQUIRE(d.phase == Phase::APPROACH);
}

TEST_CASE("A settled ball is dribbled towards the goal", "[PlayBall]") {
    Logic logic;
    const World w = world_with_ball(Vec2(0, 0), M_PI, Vec2(-0.18, 0));
    REQUIRE(logic.tick(w, 0.04).phase == Phase::RECEIVE);
    const Decision d = run(logic, w, 0.6);
    REQUIRE(d.phase == Phase::DRIBBLE);
    // Towards -x in the field, so straight ahead for a robot facing -x
    REQUIRE(d.command_field.x() < 0.0);
    REQUIRE(d.command_local.x() == Approx(logic.config().dribble_speed));
    REQUIRE(d.command_local.y() == Approx(0.0).margin(1e-6));
}

TEST_CASE("A dribble in range of the goal ends in a shot at it", "[PlayBall]") {
    Logic logic;
    const World w = world_with_ball(Vec2(-4.0, 0), M_PI, Vec2(-4.2, 0));
    run(logic, w, 1.0);
    REQUIRE(logic.phase() == Phase::KICK);
    const Decision d = logic.tick(w, 0.04);
    REQUIRE(d.shot);
    REQUIRE(d.command_field.norm() == Approx(logic.config().shot_speed));
    REQUIRE(d.command_field.x() < 0.0);
    // The robot stands through the kick lockout, then walks again
    REQUIRE(run(logic, w, logic.config().kick_lockout - logic.time_in_phase() - 0.1).phase == Phase::KICK);
    REQUIRE(logic.tick(w, 0.2).phase != Phase::KICK);
}

TEST_CASE("An open teammate further up the field is passed to", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(1.0, 0), M_PI, Vec2(0.8, 0));
    w.teammates.push_back({3, Vec2(-2.0, 1.5)});  // ahead and to the right of the robot (facing -x, +y is right)
    w.teammates.push_back({4, Vec2(3.0, 0.0)});   // behind: never a pass forward
    // Not straight away: the robot keeps the ball for min_possession first
    run(logic, w, 0.5);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    run(logic, w, 1.0);
    REQUIRE(logic.phase() == Phase::KICK);
    const Decision d = logic.tick(w, 0.04);
    REQUIRE_FALSE(d.shot);
    REQUIRE(d.pass_target == 3);
    // Along the line to the teammate, at the speed that gets it there at arrival_speed
    const Vec2 to_mate = Vec2(-2.0, 1.5) - w.ball;
    REQUIRE(d.command_field.normalized().dot(to_mate.normalized()) == Approx(1.0));
    REQUIRE(d.command_field.norm()
            == Approx(
                pass_speed(to_mate.norm(), logic.config().pass_arrival_speed, logic.config().rolling_decel, 2.0, 7.0)));
}

TEST_CASE("A pass is not played through another robot", "[PlayBall]") {
    Logic logic;
    World w = world_with_ball(Vec2(1.0, 0), M_PI, Vec2(0.8, 0));
    w.teammates.push_back({3, Vec2(-2.5, 0.0)});
    w.opponents.push_back(Vec2(-1.0, 0.1));
    run(logic, w, 2.0);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
}

TEST_CASE("After dribbling for long enough, any open teammate will do", "[PlayBall]") {
    Logic logic;
    // Facing a little to the right of the goal, with the ball at the feet
    World w = world_with_ball(Vec2(1.0, 0), M_PI - 0.5, Vec2(0.8, 0));
    w.teammates.push_back({2, Vec2(0.3, 1.6)});  // about as far from the goal as the ball: too little progress
    run(logic, w, logic.config().max_dribble_time - 0.5);
    REQUIRE(logic.phase() == Phase::DRIBBLE);
    run(logic, w, 1.0);
    REQUIRE(logic.phase() == Phase::KICK);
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
    // Rolling along y = 1.5, 1.5 m to the robot's left: too far to receive standing
    World w    = world_with_ball(Vec2(0, 0), 0.0, Vec2(4.0, 1.5), Vec2(-2.5, 0.0));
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
