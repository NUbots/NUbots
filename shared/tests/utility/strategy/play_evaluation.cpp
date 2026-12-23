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
#include "utility/strategy/play_evaluation.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using Catch::Approx;
using namespace utility::strategy::evaluation;

namespace {
    /// The NUSim field: 14 x 9 m, 2.5 m goal
    Model nusim() {
        Model m;
        m.field_length = 14.0;
        m.field_width  = 9.0;
        m.goal_width   = 2.5;
        return m;
    }
}  // namespace

TEST_CASE("A rolling ball takes longer the further it goes, and stops", "[PlayEvaluation]") {
    // 2 m/s under 0.5 m/s^2 rolls 4 m
    REQUIRE(roll_distance(2.0, 0.5) == Approx(4.0));
    REQUIRE(ball_time(2.0, 0.0, 0.5) == Approx(0.0));
    REQUIRE(ball_time(2.0, 4.0, 0.5) == Approx(4.0));
    REQUIRE(ball_time(2.0, 2.0, 0.5) < ball_time(2.0, 3.0, 0.5));
    REQUIRE(std::isinf(ball_time(2.0, 4.5, 0.5)));
}

TEST_CASE("A pass is kicked to arrive at the asked speed, within the kick's range", "[PlayEvaluation]") {
    Model m;
    m.pass_arrival_speed = 1.2;
    m.rolling_decel      = 0.9;
    REQUIRE(pass_speed(4.0, m) == Approx(std::sqrt(1.44 + 7.2)));
    REQUIRE(pass_speed(0.5, m) == Approx(m.kick_speed_min));
    REQUIRE(pass_speed(50.0, m) == Approx(m.kick_speed_max));
}

TEST_CASE("An open pass is likely to arrive, a short one more than a long one", "[PlayEvaluation]") {
    const Model m         = nusim();
    const Pass short_pass = evaluate_pass(Vec2(0, 0), Vec2(-2.5, 0), {}, m);
    const Pass long_pass  = evaluate_pass(Vec2(0, 0), Vec2(-8.0, 0), {}, m);
    REQUIRE(short_pass.safety == Approx(1.0));
    REQUIRE(short_pass.probability > 0.8);
    REQUIRE(long_pass.probability < short_pass.probability);
}

TEST_CASE("An opponent near the lane makes a pass unsafe, one well away does not", "[PlayEvaluation]") {
    const Model m = nusim();
    const Vec2 from(0, 0), to(-4.0, 0);
    const Pass blocked = evaluate_pass(from, to, {Vec2(-2.0, 0.2)}, m);
    const Pass clear   = evaluate_pass(from, to, {Vec2(-2.0, 3.5)}, m);
    REQUIRE(blocked.safety < 0.2);
    REQUIRE(clear.safety > 0.9);
    // An opponent next to the receiver gets there before a slow pass
    const Pass marked = evaluate_pass(from, to, {Vec2(-4.3, 0.5)}, m);
    REQUIRE(marked.safety < 0.5);
}

TEST_CASE("Shots are better closer and more central", "[PlayEvaluation]") {
    const Model m = nusim();
    REQUIRE(shot_quality(Vec2(-5.0, 0), m) > shot_quality(Vec2(-1.0, 0), m));
    REQUIRE(shot_quality(Vec2(-5.0, 0), m) > shot_quality(Vec2(-6.5, 4.0), m));
    REQUIRE(shot_quality(Vec2(-7.5, 0), m) == Approx(0.0));
    REQUIRE(position_value(Vec2(-5.0, 0), m) > position_value(Vec2(0, 0), m));
    REQUIRE(loss_cost(Vec2(5.0, 0), m) == Approx(position_value(Vec2(-5.0, 0), m)));
}

TEST_CASE("A shot aims away from a goalkeeper", "[PlayEvaluation]") {
    const Model m    = nusim();
    const Shot clear = best_shot(Vec2(-4.0, 0), {}, m);
    REQUIRE(clear.open == Approx(1.0));
    const Shot kept = best_shot(Vec2(-4.0, 0), {Vec2(-6.7, 0.4)}, m);
    REQUIRE(kept.open < 1.0);
    REQUIRE(kept.aim.y() < 0.0);
    REQUIRE(kept.probability < clear.probability);
}

TEST_CASE("A dribble at an opponent is less safe than one away from it", "[PlayEvaluation]") {
    const Model m = nusim();
    const Vec2 from(0, 0);
    const std::vector<Vec2> opp{Vec2(-1.5, 0)};
    REQUIRE(dribble_safety(from, Vec2(-1.5, 0), 0.8, opp, m) < 0.2);
    REQUIRE(dribble_safety(from, Vec2(-1.0, 1.1), 0.8, opp, m) > dribble_safety(from, Vec2(-1.5, 0), 0.8, opp, m));
    REQUIRE(dribble_safety(from, Vec2(-1.5, 0), 0.8, {}, m) == Approx(1.0));
}

TEST_CASE("A keeper in the way makes a place near the goal worth less", "[PlayEvaluation]") {
    const Model m = nusim();
    const Vec2 p(-4.5, 0.0);
    REQUIRE(position_value(p, {}, m) == Approx(position_value(p, m)).margin(0.02));
    REQUIRE(position_value(p, {Vec2(-6.6, 0.0)}, m) < position_value(p, {}, m));
}

TEST_CASE("A shot at an empty goal is aimed at its middle", "[PlayEvaluation]") {
    const Model m;
    const Vec2 p = goal_centre(m) + Vec2(3.0, 0.5);
    REQUIRE(best_shot(p, {}, m).aim.y() == Approx(0.0).margin(1e-9));
}

TEST_CASE("Which kicks could go in our own goal", "[play_evaluation]") {
    Model m;
    m.field_length = 14.0;
    m.goal_width   = 2.5;
    const Vec2 from(5.0, 2.5);
    // At it, and just wide of it
    REQUIRE(could_go_in_own_goal(from, Vec2(6.7, 0.7), 2.2, 0.3, m));
    REQUIRE(could_go_in_own_goal(from, Vec2(7.0, 1.4), 2.2, 0.3, m));
    // Along the goal line, away from it, and too far away to roll there
    REQUIRE_FALSE(could_go_in_own_goal(from, Vec2(5.0, -2.5), 2.2, 0.3, m));
    REQUIRE_FALSE(could_go_in_own_goal(from, Vec2(2.0, 0.0), 2.2, 0.3, m));
    REQUIRE_FALSE(could_go_in_own_goal(Vec2(-3.0, 0.0), Vec2(-1.0, 0.0), 2.0, 0.3, m));
}

TEST_CASE("The last defender stands between the ball and our goal, on the field", "[PlayEvaluation]") {
    Model m;
    m.field_length = 14.0;
    m.field_width  = 9.0;
    // The ball up the field: `depth` out, on the line to it
    const Vec2 far = defend_spot(Vec2(-1.0, 2.0), 3.0, 1.0, m);
    REQUIRE(far.x() == Approx(4.0));
    REQUIRE(far.y() == Approx(2.0 * 3.0 / 8.0));
    // The ball beside our penalty area: still our goal's side of it, not out past the touchline
    for (const Vec2& ball : {Vec2(5.0, 4.0), Vec2(6.9, 4.4), Vec2(7.0, -4.4), Vec2(6.5, 0.2), Vec2(7.0, 0.0)}) {
        const Vec2 p = defend_spot(ball, 3.0, 1.0, m);
        REQUIRE(on_field(p, m));
        REQUIRE((p - Vec2(7.0, 0.0)).norm() <= (ball - Vec2(7.0, 0.0)).norm());
    }
}

TEST_CASE("The goalie stands out from its line towards the ball, between the posts", "[PlayEvaluation]") {
    Model m;
    m.field_length    = 14.0;
    m.goal_width      = 2.5;
    const Vec2 middle = goalie_spot(Vec2(0.0, 0.0), 0.8, 0.2, 0.35, m);
    REQUIRE(middle.x() == Approx(6.2));
    REQUIRE(middle.y() == Approx(0.0).margin(1e-9));
    // By the goal line the goalie is at the post, not beside it or behind the line
    const Vec2 post = goalie_spot(Vec2(7.0, 4.0), 1.5, 0.2, 0.35, m);
    REQUIRE(post.x() == Approx(6.8));
    REQUIRE(post.y() == Approx(0.9));
    // Not past a ball that is close
    REQUIRE(goalie_spot(Vec2(6.0, 0.0), 1.5, 0.2, 0.35, m).x() == Approx(6.5));
}

TEST_CASE("The goalie comes up behind our ball, clear of opponents and not too far from its goal", "[PlayEvaluation]") {
    Model m;
    m.field_length = 14.0;
    m.field_width  = 9.0;
    m.goal_width   = 2.5;
    GoalieUp up;
    up.behind   = 3.0;
    up.furthest = 5.5;
    // Nobody near: straight back towards our goal
    const auto open = goalie_up_spot(Vec2(0.0, 0.0), {}, up, m);
    REQUIRE(open.has_value());
    REQUIRE(open->x() == Approx(3.0));
    REQUIRE(open->y() == Approx(0.0).margin(1e-9));
    // An opponent in the way: out to one side of them
    const auto round = goalie_up_spot(Vec2(0.0, 0.0), {Vec2(1.5, 0.0)}, up, m);
    REQUIRE(round.has_value());
    REQUIRE(std::abs(round->y()) > 0.8);
    // The ball far up the field: no further from our goal than that
    const auto far = goalie_up_spot(Vec2(-6.0, 0.0), {}, up, m);
    REQUIRE(far.has_value());
    REQUIRE((*far - Vec2(7.0, 0.0)).norm() == Approx(5.5));
    // The ball by our goal: it stays in it
    REQUIRE_FALSE(goalie_up_spot(Vec2(5.0, 0.0), {}, up, m).has_value());
}

TEST_CASE("The goalie gets in front of a ball going in, and not one going wide or stopping short", "[PlayEvaluation]") {
    Model m;
    m.field_length = 14.0;
    m.goal_width   = 2.5;
    const Vec2 goalie(6.1, 0.0);
    // Out to the side of the goalie, going in by the post
    const Vec2 ball(1.5, 1.0);
    const auto save = save_spot(goalie, ball, Vec2(5.0, 0.0), 0.2, m);
    REQUIRE(save.has_value());
    REQUIRE(save->x() == Approx(6.1));
    REQUIRE(save->y() == Approx(1.0));
    REQUIRE_FALSE(save_spot(goalie, ball, Vec2(5.0, 1.5), 0.2, m).has_value());   // wide
    REQUIRE_FALSE(save_spot(goalie, ball, Vec2(1.5, 0.0), 0.2, m).has_value());   // stops short
    REQUIRE_FALSE(save_spot(goalie, ball, Vec2(-5.0, 0.0), 0.2, m).has_value());  // going away
}
