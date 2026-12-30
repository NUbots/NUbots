/*
 * MIT License
 *
 * Copyright (c) 2024 NUbots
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
#ifndef MODULE_TOOLS_ROBOCUPCONFIGURATION_HPP
#define MODULE_TOOLS_ROBOCUPCONFIGURATION_HPP

#include <Eigen/Core>
#include <cstdint>
#include <map>
#include <nuclear>
#include <optional>
#include <string>
#include <vector>

namespace module::tools {

    /// @brief Terminal UI for setting up a robot for RoboCup games: robot name, team and player ID, field type and
    /// network
    class RoboCupConfiguration : public NUClear::Reactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief Map of ssid and passwords that are possible
            std::map<std::string, std::string> wifi_networks;
            /// @brief Common IPs to toggle
            std::vector<std::string> common_ips;
            /// @brief Available field preset names, read from FieldDescription.yaml
            std::vector<std::string> field_preset_names{};
            /// @brief Interface name of the WiFi card that the firewall rules apply to
            std::string wifi_card_name = "";
            /// @brief Ports to allow incoming traffic on through the firewall
            std::vector<uint16_t> whitelist_ports{};
            std::vector<std::string> field_preset_names;
        } cfg;

        /// @brief The hostname of the robot
        std::string hostname = "";
        /// @brief The name of the robot
        std::string robot_name = "";
        /// @brief The wifi interface that the robot is connected to
        std::string wifi_interface = "";
        /// @brief Whether to use DHCP (automatic IP assignment) instead of a static IP
        bool use_dhcp = false;
        /// @brief The IP address of the robot
        std::string ip_address = "";
        /// @brief The SSID of the wifi network that the robot is or will be connected to
        std::string ssid = "";
        /// @brief The password of the wifi network that the robot is or will be connected to
        std::string password = "";
        /// @brief The ID that the robot is player for
        int team_id = 0;
        /// @brief Max team team ID
        static constexpr int MAX_TEAM_ID = 99;
        /// @brief The player ID of the robot
        int player_id = 0;
        /// @brief Max player ID
        static constexpr int MAX_PLAYER_ID = 6;
        /// @brief Whether the robot is a goalie or not
        bool is_goalie = false;
        /// @brief The selected field type preset
        std::string field_type = "small";
        /// @brief Display values
        struct Display {
            /// @brief Enum for options in first column
            enum class Column1 : uint8_t { ROBOT_NAME, WIFI_INTERFACE, USE_DHCP, IP_ADDRESS, SSID, PASSWORD, END };
            /// @brief Enum for options in second column
            enum class Column2 : uint8_t { PLAYER_ID, TEAM_ID, GOALIE, FIELD_TYPE, END };
            /// @brief Column 1 padding
            static constexpr int C1_PAD = 2;
            /// @brief Column 1 selection position
            static constexpr int C1_SEL_POS = 20;
            /// @brief Column 2 padding
            static constexpr int C2_PAD = 40;
            /// @brief Column 2 selection position
            static constexpr int C2_SEL_POS = 52;
            /// @brief Selection highlight width
            static constexpr int SELECT_WIDTH = 18;
            /// @brief How much to pad the commands from the bottom of the window
            static constexpr int COMMAND_BOTTOM_PAD = 10;
            /// @brief How much to pad the log message from the bottom of the window
            static constexpr int LOG_BOTTOM_PAD = 2;
            /// @brief Gap between commands
            static constexpr int COMMAND_GAP = 17;
            /// @brief The index of the item the user is selecting
            size_t row_selection = 0;
            /// @brief Index of the column the user is selecting
            size_t column_selection = 0;
            /// @brief The log message to print to the user at the bottom of the window
            std::string log_message = "";
        } display;

        /// @brief Displays the screen with any updated values to the user
        void refresh_view();

        /// @brief Draws a centred popup box with a message (eg "Connecting...") over the current view.
        /// The popup remains on screen until the next refresh_view() call.
        /// @param message The message to display in the popup
        static void draw_popup(const std::string& message);

        /// @brief Draws a popup with the given message and blocks until the user presses y/n
        /// @param message The confirmation message to display
        /// @return True if the user confirmed with y, false if they declined with n
        static bool confirm_prompt(const std::string& message);

        /// @brief Functionality for the user to edit a field in the display
        void edit_selection();

        /// @brief Functionality for the user to toggle fields in the display
        void toggle_selection();

        /// @brief Used in edit_selection to read a line of user input, starting at the cursor
        /// @return The user input, or std::nullopt if the user cancelled with escape
        static std::optional<std::string> user_input();

        /// @brief Gets the current configurable values to display to the user
        void get_config_values();

        /// @brief Sets the values set by the user (ie what is shown in the display) to configuration files
        void set_config_values();

        /// @brief Using the current configuration, sets the network settings.
        /// This needs sudo to run, as it edits the network configuration files.
        /// set_config_values() is called first in this function.
        void configure_network();

        /// @brief Gets the platform we are currently running on, eg booster, docker, nusim, from the hostname
        /// @return The platform we are currently running on
        std::string get_platform();

        /// @brief Gets the configuration file according to the config system's rules.
        /// The order is: binary-specific, robot-name-specific, hostname-specific, platform-specific, and finally the
        /// default config.
        /// @param filename The config file to find
        /// @return The correct config file path according to config rules
        std::string get_config_file(const std::string& filename);

    public:
        /// @brief Called by the powerplant to build and setup the RoboCupConfiguration reactor.
        explicit RoboCupConfiguration(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::tools

#endif  // MODULE_TOOLS_ROBOCUPCONFIGURATION_HPP
