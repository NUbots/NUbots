/*
 * MIT License
 *
 * Copyright (c) 2014 NUbots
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

#ifndef MODULES_INPUT_GAMECONTROLLERDATA_HPP
#define MODULES_INPUT_GAMECONTROLLERDATA_HPP

namespace module::input::gamecontroller {
    /// @brief Maximum number of players per team in a GameController packet
    constexpr const size_t MAX_NUM_PLAYERS = 20;
    /// @brief Header that starts every GameController packet
    constexpr const std::array<char, 4> RECEIVE_HEADER = {'R', 'G', 'm', 'e'};
    /// @brief GameController packet version we can parse
    constexpr const size_t SUPPORTED_VERSION = 20;
    /// @brief Header that starts every reply packet we send to the GameController
    constexpr const std::array<char, 4> RETURN_HEADER = {'R', 'G', 'r', 't'};
    /// @brief Reply packet version we send
    constexpr const size_t RETURN_VERSION = 4;

#pragma pack(push, 1)
    /// @brief State of the game
    enum class State : uint8_t { INITIAL = 0, READY = 1, SET = 2, PLAYING = 3, FINISHED = 4 };

    /// @brief Phase of the game
    enum class GamePhase : uint8_t {
        NORMAL           = 0,
        PENALTY_SHOOTOUT = 1,
        EXTRA_TIME       = 2,
        TIMEOUT          = 3,
    };

    /// @brief Set play that is in progress
    enum class SetPlay : uint8_t {
        NONE               = 0,
        DIRECT_FREE_KICK   = 1,
        INDIRECT_FREE_KICK = 2,
        PENALTY_KICK       = 3,
        THROW_IN           = 4,
        GOAL_KICK          = 5,
        CORNER_KICK        = 6,
    };

    /// @brief Colour of a team's jerseys
    enum class TeamColour : uint8_t {
        BLUE   = 0,
        RED    = 1,
        YELLOW = 2,
        BLACK  = 3,
        WHITE  = 4,
        GREEN  = 5,
        ORANGE = 6,
        PURPLE = 7,
        BROWN  = 8,
        GRAY   = 9,
    };

    /// @brief Why a player is penalised, if they are
    enum class PenaltyState : uint8_t {
        UNPENALISED             = 0,
        ILLEGAL_POSITIONING     = 1,
        MOTION_IN_SET           = 2,
        MOTION_IN_STOP          = 3,
        LOCAL_GAME_STUCK        = 4,
        INCAPABLE_ROBOT         = 5,
        PICK_UP                 = 6,
        BALL_HOLDING            = 7,
        LEAVING_THE_FIELD       = 8,
        PLAYING_WITH_ARMS_HANDS = 9,
        PLAYER_PUSHING          = 10,
        CAUTIONED               = 11,
        SENT_OFF                = 12,
        SUBSTITUTE              = 13,
    };

    /// @brief A player's penalty information
    struct Robot {
        /// @brief Penalty state of the player
        PenaltyState penalty_state{};
        /// @brief Estimate of time until the player is unpenalised [s]
        uint8_t penalised_time_left = 0;
        /// @brief Number of cautions (yellow cards)
        uint8_t cautions = 0;
    };

    /// @brief A team's state in the game
    struct Team {
        /// @brief Unique team number
        uint8_t team_id = 0;
        /// @brief Colour of the field players
        TeamColour field_player_colour{};
        /// @brief Colour of the goalkeeper
        TeamColour goalkeeper_colour{};
        /// @brief Player number of the goalkeeper, between 0 and MAX_NUM_PLAYERS
        uint8_t goalkeeper = 0;
        /// @brief Team's score
        uint8_t score = 0;
        /// @brief Penalty shot counter
        uint8_t penalty_shot = 0;
        /// @brief Penalty shot results, one bit per shot, set for a success
        uint16_t single_shots = 0;
        /// @brief Remaining team message budget
        uint16_t message_budget = 0;
        /// @brief The team's players
        std::array<Robot, MAX_NUM_PLAYERS> players;
    };

    /// @brief Packet the GameController broadcasts with the state of the game
    struct GameControllerPacket {
        /// @brief Header to identify the structure, RECEIVE_HEADER
        std::array<char, 4> header{};
        /// @brief Version of the data structure
        uint8_t version = 0;
        /// @brief Number incremented with each packet sent
        uint8_t packet_number = 0;
        /// @brief Number of players on a team
        uint8_t players_per_team = 0;
        /// @brief Type of the competition (small/middle/large)
        uint8_t competition_type = 0;
        /// @brief 1 if play is currently stopped, 0 otherwise
        uint8_t stopped = 0;
        /// @brief Phase of the game
        GamePhase game_phase{};
        /// @brief State of the game
        State state{};
        /// @brief Active set play
        SetPlay set_play{};
        /// @brief True in the first half of the game
        bool first_half = false;
        /// @brief Team number of the next team to kick off or take a free kick
        uint8_t kicking_team = 0;
        /// @brief Estimate of seconds remaining in the half
        int16_t secs_remaining = 0;
        /// @brief Seconds shown as secondary time
        int16_t secondary_time = 0;
        /// @brief Both teams in the game
        std::array<Team, 2> teams;
    };

    /// @brief Packet we send back to the GameController with this robot's state
    struct GameControllerReplyPacket {
        /// @brief Header to identify the structure, RETURN_HEADER
        std::array<char, 4> header{};
        /// @brief Version of the data structure, RETURN_VERSION
        uint8_t version = 0;
        /// @brief Player number, starting from 1
        uint8_t player = 0;
        /// @brief Team number
        uint8_t team = 0;
        /// @brief 1 if fallen, 0 if upright
        uint8_t fallen = 0;
        /// @brief Robot's pose on the field as x, y [mm] and heading theta [rad]
        std::array<float, 3> pose{};
        /// @brief Seconds since the ball was last seen, or -1 if it has never been seen
        float ball_age = 0.0f;
        /// @brief Ball position relative to the robot [mm]
        std::array<float, 2> ball{};
    };
#pragma pack(pop)

    /// @brief Prints a player's penalty information, for debugging
    /// @param stream The stream to print to
    /// @param robot The player to print
    /// @return The stream
    inline std::ostream& operator<<(std::ostream& stream, const Robot& robot) {
        stream << "\t\tPenalty state......: " << static_cast<uint>(robot.penalty_state) << '\n'
               << "\t\tPenalised time left: " << static_cast<uint>(robot.penalised_time_left) << '\n'
               << "\t\tYellow Card Count..: " << static_cast<uint>(robot.cautions) << '\n';
        return stream;
    }

    /// @brief Prints a team's state, for debugging
    /// @param stream The stream to print to
    /// @param team The team to print
    /// @return The stream
    inline std::ostream& operator<<(std::ostream& stream, const Team& team) {
        stream << "Team id: " << static_cast<uint>(team.team_id) << '\n'
               << "\tField player colour: " << static_cast<uint>(team.field_player_colour) << '\n'
               << "\tGoalkeeper colour..: " << static_cast<uint>(team.goalkeeper_colour) << '\n'
               << "\tGoalkeeper.........: " << static_cast<uint>(team.goalkeeper) << '\n'
               << "\tScore..............: " << static_cast<uint>(team.score) << '\n'
               << "\tPenalty shot.......: " << static_cast<uint>(team.penalty_shot) << '\n'
               << "\tSingle shots.......: " << static_cast<uint>(team.single_shots) << '\n'
               << "\tMessage budget.....: " << static_cast<uint>(team.message_budget) << '\n';

        for (uint i = 0; i < team.players.size(); i++) {
            stream << "\tRobot " << i + 1 << ":" << '\n' << team.players[i] << '\n';
        }
        return stream;
    }

    /// @brief Prints a GameController packet, for debugging
    /// @param stream The stream to print to
    /// @param packet The packet to print
    /// @return The stream
    inline std::ostream& operator<<(std::ostream& stream, const GameControllerPacket& packet) {
        stream << "Version.............: " << static_cast<uint>(packet.version) << '\n'
               << "Packet number.......: " << static_cast<uint>(packet.packet_number) << '\n'
               << "Players per team....: " << static_cast<uint>(packet.players_per_team) << '\n'
               << "Competition type....: " << static_cast<uint>(packet.competition_type) << '\n'
               << "Stopped.............: " << static_cast<uint>(packet.stopped) << '\n'
               << "Game phase..........: " << static_cast<uint>(packet.game_phase) << '\n'
               << "State...............: " << static_cast<uint>(packet.state) << '\n'
               << "Set play............: " << static_cast<uint>(packet.set_play) << '\n'
               << "First half..........: " << std::boolalpha << packet.first_half << '\n'
               << "Kicking team........: " << static_cast<uint>(packet.kicking_team) << '\n'
               << "Seconds remaining...: " << static_cast<uint>(packet.secs_remaining) << '\n'
               << "Secondary time......: " << static_cast<uint>(packet.secondary_time) << '\n'
               << packet.teams[0] << '\n'
               << packet.teams[1] << '\n';
        return stream;
    }
}  // namespace module::input::gamecontroller

#endif  // MODULES_INPUT_GAMECONTROLLERDATA_HPP
