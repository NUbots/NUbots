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
#include <memory>
#include <nuclear>
#include <optional>
#include <string>

#include "ball_skill.hpp"
#include "ball_skill_policy.hpp"

#include "message/input/Sensors.hpp"

#include "utility/skill/WalkReactor.hpp"

namespace module::skill {

    /// The mjlab K1 walk together with the six ball skills: provides skill::Walk, exactly as module::skill::Walk does,
    /// and skill::BallSkill. Both live in one reactor so a switch between them can carry the last joint targets over as
    /// the next policy's previous action, and a switch between ball skills keeps their shared observation history. Use
    /// this or module::skill::Walk in a role, never both. See README.md.
    class RLSkills : public utility::skill::WalkReactor {
    public:
        explicit RLSkills(std::unique_ptr<NUClear::Environment> environment);

    private:
        /// Loads the ball-skill ONNX files
        void load_ball_skills();

        /// The ball observation (x, y, z, visible) in the policies' camera frame for this tick
        [[nodiscard]] std::array<float, ball_skill::BALL_DIM> ball_observation(const message::input::Sensors& sensors);

        /// Ball-skill configuration, from BallSkills.yaml
        struct BallConfig {
            /// ONNX file of each skill, in BallSkill::Type order
            std::array<std::string, ball_skill::KIND_COUNT> model_paths{};
            std::string device = "cpu";
            /// Gains used if a file's metadata gains are placeholders, JointIndexK1 order
            std::array<double, JOINT_COUNT> fallback_kp{};
            std::array<double, JOINT_COUNT> fallback_kd{};
            /// Where the ball observation comes from
            enum class Source { VISION, LOCALISATION } source = Source::LOCALISATION;
            /// Ball radius (m), for placing a vision detection's ray on the ball centre
            double ball_radius = 0.0785;
            /// A ball estimate older than this is not seen this tick
            NUClear::clock::duration max_age{};
            /// Localisation only: advance the estimate by its velocity over its age
            bool predict = true;
            ball_skill::Camera camera{};
            ball_skill::CommandLimits limits{};
            /// Head joint speed limit (rad/s), as the ground kick can exceed the head motor's rating
            double head_rate_limit = 7.85;
        } ball_cfg;

        /// The loaded ball-skill policies, in BallSkill::Type order; empty where the file failed to load
        std::array<std::unique_ptr<ball_skill::Policy>, ball_skill::KIND_COUNT> ball_policies{};

        /// Ball-skill observation history, kept across switches between ball skills
        ball_skill::History ball_history{};
        /// Previous raw ball-skill output, JointIndexK1 order
        std::array<float, JOINT_COUNT> ball_last_action{};
        /// The ball observation last seen, held while the ball is out of view
        std::array<float, ball_skill::BALL_DIM> last_ball_seen = ball_skill::NO_BALL;
        /// Latest ball estimate in the world {w}, and when it was measured
        std::optional<Eigen::Vector3d> ball_rBWw{};
        Eigen::Vector3d ball_vBw = Eigen::Vector3d::Zero();
        NUClear::clock::time_point ball_time{};
        /// The ball skill running now, -1 for none
        int ball_kind = -1;
        /// When the current ball-skill task started, and whether it blends in from the measured pose
        NUClear::clock::time_point ball_since{};
        bool ball_blend = false;
        /// Ball-skill tick counter, for the trace
        std::uint64_t ball_tick = 0;
    };

}  // namespace module::skill

#endif  // MODULE_SKILL_RLSKILLS_HPP
