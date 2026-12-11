#ifndef MODULE_TOOLS_KEEPERLOOSEBALLBENCHMARK_HPP
#define MODULE_TOOLS_KEEPERLOOSEBALLBENCHMARK_HPP

#include <Eigen/Core>
#include <fstream>
#include <nuclear>
#include <string>
#include <vector>

#include "extension/Behaviour.hpp"

namespace module::tools {

    /// Rolls the ball slowly into spots around the goal in NUSim (beside or behind the keeper, on the goal line) and
    /// scores whether it is cleared out of the penalty area, scored as an own goal, or left there. It runs the whole
    /// goalie (purpose::Goalie in PLAYING, as Soccer would for a goalie) on whatever vision and localisation the role
    /// has. Launch NUSim with `--keyframe goalie`.
    class KeeperLooseBallBenchmark : public ::extension::behaviour::BehaviourReactor {
    private:
        struct Scenario {
            std::string name;
            /// Where the ball starts and where it should come to rest, x from our goal line into the field (m), y as
            /// NUSim's world
            Eigen::Vector2d start;
            Eigen::Vector2d stop;
        };
        struct Config {
            double goal_x          = -7.0;
            double goal_half_width = 1.25;
            double ball_radius     = 0.11;
            /// The penalty area: cleared once the ball is out of it
            double area_depth      = 3.0;
            double area_half_width = 3.0;
            /// |a| / g the ball rolls out with in NUSim, to choose the launch speed for a rest spot
            double rolling_resistance = 0.06;
            double max_time           = 25.0;
            double settle_time        = 15.0;
            double fallen_height      = 0.35;
            int repeats               = 2;
            std::string csv_path      = "keeper_loose.csv";
            std::vector<Scenario> scenarios;
        } cfg;

        enum class Phase { WAIT_START, SETTLE, PLACED, LIVE, DONE };
        Phase phase = Phase::WAIT_START;
        NUClear::clock::time_point phase_since{};

        int trial = 0;
        Scenario current{};
        bool fell        = false;
        bool rested      = false;
        Eigen::Vector2d rest_spot{};
        double min_keeper_ball = 1e9;
        int n_cleared = 0, n_own_goal = 0, n_left = 0, n_falls = 0;
        std::ofstream csv;

        void finish(const std::string& outcome, const Eigen::Vector2d& ball, double t);

    public:
        explicit KeeperLooseBallBenchmark(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::tools

#endif  // MODULE_TOOLS_KEEPERLOOSEBALLBENCHMARK_HPP
