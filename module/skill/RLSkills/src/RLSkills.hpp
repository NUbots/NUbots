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
#ifndef MODULE_SKILL_RLSKILLS_HPP
#define MODULE_SKILL_RLSKILLS_HPP

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <nuclear>
#include <optional>
#include <string>

#include "ball_skill/BallTrack.hpp"
#include "ball_skill/Camera.hpp"
#include "ball_skill/CommandLimits.hpp"
#include "ball_skill/Observation.hpp"
#include "ball_skill/Policy.hpp"
#include "ball_skill/TorsoTrack.hpp"

#include "extension/Behaviour.hpp"

#include "message/actuation/ServoTarget.hpp"
#include "message/behaviour/state/Stability.hpp"
#include "message/input/Sensors.hpp"

namespace module::skill {

    /// @brief Plays the ball with the mjlab K1 policies. Each skill is its own Task with its own Provider, so the
    /// Director picks which one runs. They share a module as they share an observation: each was trained to take over
    /// from another with the last steps and action still in it.
    class RLSkills : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Number of joints commanded, in the Booster SDK's JointIndexK1 order
        static constexpr std::size_t JOINT_COUNT = ball_skill::JOINT_COUNT;
        /// @brief Rate the policies were trained to run at (Hz)
        static constexpr int POLICY_RATE = 50;

        /// @brief Stores configuration values
        struct Config {
            /// @brief Whether to take the ball from a simulator's ground truth while it is on, rather than from vision
            bool use_ground_truth = false;
            /// @brief Radius of the ball, for placing a vision detection's ray on its centre (m)
            double ball_radius = 0.0;
            /// @brief How old a sighting can be for the ball to count as seen
            NUClear::clock::duration max_age{};
            /// @brief How long after its image a sighting is first used, to make a simulator's ball as late as the
            /// robot's
            NUClear::clock::duration sighting_delay{};
            /// @brief The camera the policies were trained with
            ball_skill::Camera camera{};
            /// @brief The ball velocities the policies were trained on
            ball_skill::CommandLimits limits{};
            /// @brief Lowest position each joint is sent to (rad), in JointIndexK1 order
            std::array<double, JOINT_COUNT> joint_lower{};
            /// @brief Highest position each joint is sent to (rad), in JointIndexK1 order
            std::array<double, JOINT_COUNT> joint_upper{};
            /// @brief Fastest the head may be moved, as the ground kick can exceed the head motors' rating (rad/s)
            double head_rate_limit = 0.0;
            /// @brief Time to blend in from the measured pose for a skill that does not take over from a policy (s)
            double handoff_blend = 0.0;
            /// @brief How recent the last servo targets must be for a skill to continue from them
            NUClear::clock::duration handover_window{};
        } cfg;

        /// @brief Adds the Providers for a skill
        /// @tparam Skill The skill's Task
        /// @param name The skill's name, which is its policy's key in the configuration's models
        /// @param command Gets the ball velocity to command from the Task, within what the policy was trained on
        template <typename Skill>
        void add_skill(const std::string& name, const std::function<Eigen::Vector2d(const Skill&)>& command);

        /// @brief Steps a skill's policy and emits its joint targets as a Body Task
        /// @param name The skill's name
        /// @param command Ball velocity command in the robot's yaw frame (m/s)
        /// @param sensors The robot's sensors
        /// @param servo_targets The servo targets the robot was last sent, if there have been any
        void step(const std::string& name,
                  const Eigen::Vector2d& command,
                  const message::input::Sensors& sensors,
                  const std::shared_ptr<const message::actuation::ServoTargets>& servo_targets);

        /// @brief Sets a skill up to follow whatever was running before it
        /// @param policy The skill's policy
        /// @param servo_targets The servo targets the robot was last sent, if there have been any
        void take_over(const ball_skill::Policy& policy,
                       const std::shared_ptr<const message::actuation::ServoTargets>& servo_targets);

        /// @brief Takes a sighting of the ball
        /// @param rBWw The ball in the world (m)
        /// @param time When its image was taken
        void add_sighting(const Eigen::Vector3d& rBWw, const NUClear::clock::time_point& time);

        /// @brief Uses the waiting sightings that are at least cfg.sighting_delay old
        void take_sightings();

        /// @brief Gets the ball observation (x, y, z, visible) in the policies' camera frame for this step
        [[nodiscard]] std::array<float, ball_skill::BALL_DIM> ball_observation(const message::input::Sensors& sensors);

        /// @brief Each skill's policy, by the skill's name. A skill whose policy did not load is not in it.
        std::map<std::string, std::unique_ptr<ball_skill::Policy>> policies{};

        /// @brief The last steps the policies observed, kept from one skill to the next
        ball_skill::Observation observation{};
        /// @brief Previous raw output of the policies, in JointIndexK1 order
        std::array<float, JOINT_COUNT> last_action{};
        /// @brief The ball observation last seen, held while the ball is out of view
        std::array<float, ball_skill::BALL_DIM> last_ball_seen = ball_skill::NO_BALL;
        /// @brief Where the torso has been, to put each sighting where it was from the robot
        ball_skill::TorsoTrack torso_track{};
        /// @brief The ball's sightings over the last while, for the policies that take its path
        ball_skill::BallTrack ball_track{};
        /// @brief A sighting of the ball
        struct Sighting {
            /// @brief The ball in the world (m)
            Eigen::Vector3d rBWw;
            /// @brief When its image was taken
            NUClear::clock::time_point time;
        };
        /// @brief Sightings not old enough to use yet, oldest first
        std::deque<Sighting> waiting_sightings{};
        /// @brief Latest sighting: x, y from the torso when its image was taken in the world's axes, z above the ground
        /// (m)
        std::optional<Eigen::Vector3d> ball_sighting{};
        /// @brief When the latest sighting's image was taken
        NUClear::clock::time_point ball_time{};

        /// @brief When the skills started, or last recovered from a fall, for blending in
        NUClear::clock::time_point running_since{};
        /// @brief When a skill last stepped
        NUClear::clock::time_point last_step{};
        /// @brief Whether to blend in from the measured pose
        bool blend_in = false;
        /// @brief Step counter, logged with every observation
        std::uint64_t tick = 0;

    public:
        explicit RLSkills(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_RLSKILLS_HPP
