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
    constexpr const size_t MAX_NUM_PLAYERS             = 20;
    constexpr const std::array<char, 4> RECEIVE_HEADER = {'R', 'G', 'm', 'e'};
    constexpr const size_t SUPPORTED_VERSION           = 20;  // GameControllerPacket version we can parse
    constexpr const std::array<char, 4> RETURN_HEADER  = {'R', 'G', 'r', 't'};
    constexpr const size_t RETURN_VERSION              = 4;

#pragma pack(push, 1)
    enum class State : uint8_t { INITIAL = 0, READY = 1, SET = 2, PLAYING = 3, FINISHED = 4 };

    enum class GamePhase : uint8_t {
        NORMAL           = 0,
        PENALTY_SHOOTOUT = 1,
        EXTRA_TIME       = 2,
        TIMEOUT          = 3,
    };

    enum class SetPlay : uint8_t {
        NONE               = 0,
        DIRECT_FREE_KICK   = 1,
        INDIRECT_FREE_KICK = 2,
        PENALTY_KICK       = 3,
        THROW_IN           = 4,
        GOAL_KICK          = 5,
        CORNER_KICK        = 6,
    };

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

    struct Robot {
        PenaltyState penalty_state;   // penalty state of the player
        uint8_t penalised_time_left;  // estimate of time till unpenalised (seconds)
        uint8_t cautions;             // number of cautions (yellow cards)
    };

    struct Team {
        uint8_t team_id;                             // unique team number
        TeamColour field_player_colour;              // colour of the field players (TEAM_BLUE, etc)
        TeamColour goalkeeper_colour;                // colour of the goalkeeper (TEAM_BLUE, etc)
        uint8_t goalkeeper;                          // player number of the goalkeeper (0-MAX_NUM_PLAYERS)
        uint8_t score;                               // team's score
        uint8_t penalty_shot;                        // penalty shot counter
        uint16_t single_shots;                       // bits represent penalty shot success
        uint16_t message_budget;                     // remaining team message budget.
        std::array<Robot, MAX_NUM_PLAYERS> players;  // the team's players
    };

    struct GameControllerPacket {
        std::array<char, 4> header;  // header to identify the structure
        uint8_t version;             // version of the data structure
        uint8_t packet_number;       // number incremented with each packet sent
        uint8_t players_per_team;    // the number of players on a team
        uint8_t competition_type;    // type of the competition (small/middle/large)
        uint8_t stopped;             // 1 = play is currently stopped, 0 otherwise
        GamePhase game_phase;        // phase of the game
        State state;                 // state of the game
        SetPlay set_play;            // active set play
        bool first_half;             // 1 = game in first half, 0 otherwise
        uint8_t kicking_team;        // team number of the next team to kick off/free kick
        int16_t secs_remaining;      // estimate of seconds remaining in the half
        int16_t secondary_time;      // seconds shown as secondary time
        std::array<Team, 2> teams;
    };

    struct GameControllerReplyPacket {
        std::array<char, 4> header;  // "RGrt"
        uint8_t version;             // RETURN_VERSION
        uint8_t player;              // player number starts with 1
        uint8_t team;                // team number
        uint8_t fallen;              // 1 = fallen, 0 = upright
        std::array<float, 3> pose;   // x, y, theta in millimeters/radians
        float ball_age;              // seconds since ball last seen, -1 if never
        std::array<float, 2> ball;   // ball position relative to robot in millimeters
    };
#pragma pack(pop)

    inline std::ostream& operator<<(std::ostream& stream, const Robot& robot) {
        stream << "\t\tPenalty state......: " << static_cast<uint>(robot.penalty_state) << '\n'
               << "\t\tPenalised time left: " << static_cast<uint>(robot.penalised_time_left) << '\n'
               << "\t\tYellow Card Count..: " << static_cast<uint>(robot.cautions) << '\n';
        return stream;
    }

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
