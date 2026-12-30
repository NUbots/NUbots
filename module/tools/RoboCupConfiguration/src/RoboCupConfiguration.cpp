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
#include "RoboCupConfiguration.hpp"

#include <algorithm>
#include <array>
#include <ranges>
#include <sstream>
#include <string_view>
#include <termios.h>
#include <utility>

#include "extension/Configuration.hpp"

extern "C" {
#include <ncurses.h>
#undef OK
}

#include "utility/platform/aliases.hpp"
#include "utility/support/network.hpp"
#include "utility/support/run_cmd.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::tools {

    using utility::support::run_cmd;

    using extension::Configuration;

    RoboCupConfiguration::RoboCupConfiguration(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        on<Configuration>("RoboCupConfiguration.yaml").then([this](const Configuration& config) {
            // Use configuration here from file RoboCupConfiguration.yaml
            this->log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.wifi_networks      = config["wifi_networks"].as<std::map<std::string, std::string>>();
            cfg.common_ips         = config["common_ips"].as<std::vector<std::string>>();
            cfg.field_preset_names = config["field_presets"].as<std::vector<std::string>>();
            cfg.wifi_card_name     = config["wifi_card_name"].as<std::string>();
            cfg.whitelist_ports    = config["whitelist_port"].as<std::vector<uint16_t>>();
        });

        on<Startup>().then([this] {
            // Start curses mode
            initscr();
            // Capture our characters immediately (but pass through signals)
            cbreak();
            // Capture arrows and function keys
            keypad(stdscr, true);
            // Don't echo the users log_messages
            noecho();
            // Hide the cursor
            curs_set(0);

            // Set the fields and show them
            try {
                get_config_values();
            }
            catch (const std::exception& e) {
                display.log_message = std::string("Startup error: ") + e.what();
            }
            refresh_view();
        });

        // When we shutdown end ncurses
        on<Shutdown>().then(endwin);

        // Trigger when stdin has something to read
        on<IO>(STDIN_FILENO, IO::READ).then([this] {
            display.log_message = "";

            // Number of rows in the currently selected column, for wrapping the selection
            const size_t rows = display.column_selection == 0 ? static_cast<size_t>(Display::Column1::END)
                                                              : static_cast<size_t>(Display::Column2::END);

            // Get the character the user has typed
            switch (getch()) {
                case KEY_UP:  // Change row_selection up
                    display.row_selection = (display.row_selection + rows - 1) % rows;
                    break;
                case KEY_DOWN:  // Change row_selection down
                    display.row_selection = (display.row_selection + 1) % rows;
                    break;
                case KEY_LEFT:  // Network config
                    display.column_selection = 0;
                    break;
                case KEY_RIGHT:  // Game config
                    display.column_selection = 1;
                    display.row_selection =
                        std::min(display.row_selection, static_cast<size_t>(Display::Column2::END) - 1);
                    break;
                case '\n':       // Edit selected field
                case KEY_ENTER:  // Edit selected field
                    try {
                        edit_selection();
                    }
                    catch (...) {
                        display.log_message = "Warning: Invalid input!";
                    }
                    break;
                case ' ':  // Toggles selection
                    toggle_selection();
                    break;
                case 'R':  // reset the values
                    get_config_values();
                    display.log_message = "Values have been reset.";
                    break;
                case 'C':  // configures files with the new values
                    set_config_values();
                    break;
                case 'N':  // Apply any changes to the network settings
                    configure_network();
                    break;
                case 'S':  // starts the robocup service
                    run_cmd("systemctl enable robocup.service");
                    run_cmd("systemctl start robocup.service");
                    display.log_message = "RoboCup service started!";
                    break;
                case 'D':  // stops the robocup service
                    run_cmd("systemctl stop robocup.service");
                    run_cmd("systemctl disable robocup.service");
                    display.log_message = "RoboCup service stopped!";
                    break;
                case 'E':  // enables wifi services
                    run_cmd("nmcli radio all on");
                    break;
                case 'W':  // disables wifi services
                    run_cmd("nmcli radio all off");
                    break;
                case 'X':  // shutdown powerplant
                    powerplant.shutdown();
                    break;
                case 'B':  // restarts the booster daemon
                    if (confirm_prompt("Warning: robot will briefly go limp! Restart booster-daemon? (y/n)")) {
                        draw_popup("Restarting...");
                        run_cmd("systemctl restart booster-daemon.service");
                        display.log_message = "booster-daemon.service has been restarted.";
                    }
                    break;
                case 'U':  // disables the firewall after a game
                    if (geteuid() != 0) {
                        display.log_message = "Firewall Error: Insufficient permissions! Run with sudo!";
                    }
                    else if (run_cmd("ufw disable > /dev/null 2>&1") == 0) {
                        display.log_message = "Firewall disabled, all ports open! Be safe!";
                    }
                    else {
                        display.log_message = "Firewall Error: could not disable ufw!";
                    }
                    break;
                default: break;
            }

            // Update whatever visual changes we made
            refresh_view();
        });
    }

    void RoboCupConfiguration::get_config_values() {
        // Information for loading the config file
        hostname            = utility::support::get_hostname();
        robot_name          = utility::platform::get_robot_alias(hostname);
        const auto platform = ::extension::Configuration::get_platform(hostname);
        const auto binary   = NUClear::dsl::operation::get_first_command_line_arg();

        // Team ID
        YAML::Node global_config = Configuration("GlobalConfig.yaml", hostname, binary, platform).config;
        team_id                  = global_config["team_id"].as<int>(1);
        player_id                = global_config["player_id"].as<int>(1);

        // Robot position
        YAML::Node soccer_config = Configuration("Soccer.yaml", hostname, binary, platform).config;
        is_goalie                = soccer_config["is_goalie"].as<bool>(false);

        // Field type
        YAML::Node fd_config = Configuration("FieldDescription.yaml", hostname, binary, platform).config;
        field_type           = fd_config["field_type"].as<std::string>("small");

        // Network info
        wifi_interface = utility::support::get_wireless_interface();
        ip_address     = utility::support::get_ip_address(wifi_interface);
        ssid           = utility::support::get_ssid(wifi_interface);
        password       = utility::support::get_wifi_password(ssid);

        // Check if we have permissions
        if (geteuid() != 0) {
            display.log_message = "Warning: To configure the network, run with sudo.";
        }
    }

    void RoboCupConfiguration::configure_network() {
        // In case values aren't set yet, set them
        set_config_values();

        // Check if we are on a robot
        if (get_platform() != "booster") {
            display.log_message = "Configure Error: Network configuration only available on Booster robots!";
            return;
        }

        // Check if we have permissions
        if (geteuid() != 0) {
            display.log_message = "Configure Error: Insufficient permissions! Run with sudo!";
            return;
        }

        // Copy the nmconnection file and restrict permissions (NetworkManager requires 600)
        const std::string nm_src =
            fmt::format("system/{}/etc/NetworkManager/system-connections/wifi-robocup.nmconnection", hostname);
        const std::string nm_dst = "/etc/NetworkManager/system-connections/wifi-robocup.nmconnection";
        std::filesystem::copy_file(nm_src, nm_dst, std::filesystem::copy_options::overwrite_existing);
        std::filesystem::permissions(nm_dst,
                                     std::filesystem::perms::owner_read | std::filesystem::perms::owner_write,
                                     std::filesystem::perm_options::replace);

        // Show a popup while nmcli connects, as it can take a few seconds. nmcli's own output is
        // redirected to /dev/null so it doesn't corrupt the curses display.
        draw_popup("Connecting...");

        // Reload connections and bring up the new profile
        run_cmd("nmcli connection reload > /dev/null 2>&1");
        run_cmd(("nmcli connection up wifi-robocup ifname " + wifi_interface + " > /dev/null 2>&1").c_str());

        // Configure some ufw rules
        // An open port allows our robots to be controlled through the Booster daemon
        // That's not good

        run_cmd("ufw default deny incoming");
        run_cmd("ufw default allow outgoing");
        for (const auto& port : cfg.whitelist_ports) {
            run_cmd(
                fmt::format("ufw allow in on {} to any port {} > /dev/null 2>&1", cfg.wifi_card_name, port).c_str());
        }

        // Team communication port, which per HSL rules is 10000 + team_ID
        run_cmd(fmt::format("ufw allow in on {} to any port {} proto udp > /dev/null 2>&1",
                            cfg.wifi_card_name,
                            10000 + team_id)
                    .c_str());

        if (run_cmd("ufw --force enable > /dev/null 2>&1") != 0) {
            display.log_message = "Firewall Error: could not enable ufw!";
            return;
        }

        display.log_message = "Network configured!";
    }

    void RoboCupConfiguration::set_config_values() {
        /* GAME CONFIG */
        {  // Write the robot's position to the soccer file
            const std::string soccer_file = get_config_file("Soccer.yaml");
            // Write to the yaml file
            YAML::Node config   = YAML::LoadFile(soccer_file);
            config["is_goalie"] = is_goalie;
            std::ofstream file(soccer_file);
            file << config;
        }

        {
            // Write team_id and player_id to the global config
            const std::string global_file = get_config_file("GlobalConfig.yaml");
            YAML::Node config             = YAML::LoadFile(global_file);
            config["team_id"]             = team_id;
            config["player_id"]           = player_id;
            std::ofstream file(global_file);
            file << config;
        }

        {
            // Write selected field type to FieldDescription.yaml
            const std::string fd_file = get_config_file("FieldDescription.yaml");
            YAML::Node config         = YAML::LoadFile(fd_file);
            config["field_type"]      = field_type;
            std::ofstream file(fd_file);
            file << config;
        }

        // Check if we are on a robot
        if (get_platform() != "booster") {
            display.log_message = "Configure Error: Network configuration only available on Booster robots!";
            return;
        }

        // Write robot name
        if (!robot_name.empty()) {
            utility::platform::set_robot_alias(hostname, robot_name);
        }

        // Check if any of the required fields are empty
        if ((!use_dhcp && ip_address.empty()) || ssid.empty() || password.empty()) {
            display.log_message = "Configure Error: IP Address, SSID and Password must be set!";
            return;
        }

        /* NETWORKMANAGER CONFIG */

        // Build the [ipv4] section: a static address, or DHCP if requested
        std::string ipv4_config;
        if (use_dhcp) {
            ipv4_config = "method=auto\n";
        }
        else {
            // Parse the IP address
            std::stringstream stream(ip_address);
            std::vector<std::string> ip_parts{};
            for (std::string part; std::getline(stream, part, '.');) {
                ip_parts.push_back(part);
            }

            // Check if team_id and player_id match with third and fourth parts of the IP address.
            // This shouldn't break things, but the user should know that there may be an issue.
            // In the lab, the IP addresses of the robots are set and may not match in this way,
            // but at RoboCup, it is important that this format is followed
            if (team_id != std::stoi(ip_parts[2]) || player_id != std::stoi(ip_parts[3])) {
                display.log_message +=
                    "Warning: At RoboCup, the third position of the IP address should be the "
                    "team ID and the fourth should be the player number. ";
            }

            ipv4_config = fmt::format("method=manual\naddress1={}/16,{}.{}.3.1\ndns=8.8.8.8;\n",
                                      ip_address,
                                      ip_parts[0],
                                      ip_parts[1]);
        }

        // Write the nmconnection file for the RoboCup WiFi network
        const std::string nm_dir = fmt::format("system/{}/etc/NetworkManager/system-connections", hostname);
        run_cmd(("mkdir -p " + nm_dir).c_str());

        std::ofstream(fmt::format("{}/wifi-robocup.nmconnection", nm_dir)) << fmt::format(
            "[connection]\n"
            "id=wifi-robocup\n"
            "uuid=07814fae-fa1d-479b-ac03-30e13717a27c\n"
            "type=wifi\n"
            "interface-name={}\n"
            "autoconnect=true\n\n"
            "[wifi]\n"
            "ssid={}\n"
            "mode=infrastructure\n\n"
            "[wifi-security]\n"
            "key-mgmt=wpa-psk\n"
            "psk={}\n\n"
            "[ipv4]\n"
            "{}\n"
            "[ipv6]\n"
            "method=ignore\n",
            wifi_interface,
            ssid,
            password,
            ipv4_config);

        display.log_message += "Files have been configured.";
    }

    void RoboCupConfiguration::toggle_selection() {
        // Networking configuration column
        if (display.column_selection == 0) {
            if (display.row_selection == static_cast<int>(Display::Column1::SSID) && !cfg.wifi_networks.empty()) {
                // See if the current SSID is in the cfg.wifi_networks map
                const auto current = cfg.wifi_networks.find(ssid);
                if (current != cfg.wifi_networks.end()) {
                    // If it is, set the SSID and password to the next value in the map
                    const auto next = std::next(current);
                    ssid            = next == cfg.wifi_networks.end() ? cfg.wifi_networks.begin()->first : next->first;
                    password = next == cfg.wifi_networks.end() ? cfg.wifi_networks.begin()->second : next->second;
                }
                else {
                    // If it isn't, set the SSID and password to the first value in the map
                    ssid     = cfg.wifi_networks.begin()->first;
                    password = cfg.wifi_networks.begin()->second;
                }
            }

            if (display.row_selection == static_cast<int>(Display::Column1::USE_DHCP)) {
                use_dhcp = !use_dhcp;
                return;
            }

            if (display.row_selection == static_cast<int>(Display::Column1::IP_ADDRESS) && !use_dhcp
                && !cfg.common_ips.empty()) {
                // Change the IPs to use the player_id in the "X" position
                std::vector<std::string> player_ips{};
                for (const auto& common_ip : cfg.common_ips) {
                    std::string player_ip = common_ip;
                    const auto x_pos      = player_ip.find('X');
                    if (x_pos != std::string::npos) {
                        player_ip.replace(x_pos, 1, std::to_string(player_id));
                    }
                    player_ips.push_back(player_ip);
                }

                // See if the current IP address is in the player_ips vector
                const auto current = std::ranges::find(player_ips, ip_address);
                if (current != player_ips.end()) {
                    // If it is, set the IP address to the next value in the vector
                    const auto next = std::next(current);
                    ip_address      = next == player_ips.end() ? player_ips.front() : *next;
                }
                else {
                    // If it isn't, set the IP address to the first value in the vector
                    ip_address = player_ips.front();
                }
            }
            return;
        }
        // Game configuration column
        const auto column = static_cast<Display::Column2>(display.row_selection);
        switch (column) {
            case Display::Column2::PLAYER_ID: player_id = player_id == MAX_PLAYER_ID ? 1 : player_id + 1; break;
            case Display::Column2::TEAM_ID: team_id = team_id == MAX_TEAM_ID ? 1 : team_id + 1; break;
            case Display::Column2::GOALIE: is_goalie = !is_goalie; break;
            case Display::Column2::FIELD_TYPE: {
                const auto& presets = cfg.field_preset_names;
                if (presets.empty()) {
                    break;
                }
                // Move to the next preset, wrapping round, or to the first if the current one isn't listed
                const auto current = std::ranges::find(presets, field_type);
                const bool at_end  = current == presets.end() || std::next(current) == presets.end();
                field_type         = at_end ? presets.front() : *std::next(current);
                break;
            }
            default: break;
        }
    }

    void RoboCupConfiguration::edit_selection() {
        // Networking configuration column
        if (display.column_selection == 0) {
            // Escape cancels the edit, keeping the current value
            const auto column = static_cast<Display::Column1>(display.row_selection);
            switch (column) {
                case Display::Column1::ROBOT_NAME: robot_name = user_input().value_or(robot_name); break;
                case Display::Column1::WIFI_INTERFACE: wifi_interface = user_input().value_or(wifi_interface); break;
                case Display::Column1::IP_ADDRESS:
                    if (!use_dhcp) {
                        ip_address = user_input().value_or(ip_address);
                    }
                    break;
                case Display::Column1::SSID: ssid = user_input().value_or(ssid); break;
                case Display::Column1::PASSWORD: password = user_input().value_or(password); break;
                default: break;
            }
            return;
        }
        // Game configuration column
        const auto column = static_cast<Display::Column2>(display.row_selection);
        switch (column) {
            case Display::Column2::PLAYER_ID: {
                const auto input = user_input();
                if (input) {
                    player_id = std::stoi(*input);
                }
                break;
            }
            case Display::Column2::TEAM_ID: {
                const auto input = user_input();
                if (input) {
                    team_id = std::stoi(*input);
                }
                break;
            }
            case Display::Column2::GOALIE: {
                const auto answer = user_input();
                if (answer) {
                    is_goalie = (*answer == "true" || *answer == "True" || *answer == "1" || *answer == "yes"
                                 || *answer == "Yes" || *answer == "y" || *answer == "Y");
                }
                break;
            }
            default: break;
        }
    }

    std::optional<std::string> RoboCupConfiguration::user_input() {
        // Read characters until we see either esc or enter, echoing them from where the cursor starts
        std::string input;
        const int start_col = getcurx(stdscr);

        // Keep reading until our termination case is reached
        while (true) {
            const int key = getch();
            switch (key) {
                case 27: return std::nullopt;  // Escape key
                case '\n':
                case KEY_ENTER: return input;
                case KEY_BACKSPACE:
                case 127:  // ASCII code for backspace
                    if (!input.empty()) {
                        input.pop_back();
                        // Redraw the input
                        move(getcury(stdscr), start_col);
                        clrtoeol();
                        addstr(input.c_str());
                        move(getcury(stdscr), start_col + static_cast<int>(input.size()));
                    }
                    break;
                default:
                    if (isprint(key) != 0) {  // Only add printable characters
                        input.push_back(static_cast<char>(key));
                        addch(key);
                    }
                    break;
            }
        }
    }

    std::string RoboCupConfiguration::get_platform() {
        // It is assumed that all hostnames are in the format <platform name><robot number>,
        // such that the regular expression
        // [a-z]+[0-9]+?
        // will match all hostnames
        const std::regex pattern("([a-z]+)([0-9]+)?");
        std::smatch match;

        if (std::regex_match(hostname, match, pattern)) {
            // match[0] will be the full string
            // match[1] the first match (platform name)
            // match[2] the second match (robot number)
            return match[1].str();
        }

        // If platform cannot be found, return empty
        return "";
    }

    std::string RoboCupConfiguration::get_config_file(const std::string& filename) {
        const auto binary = NUClear::dsl::operation::get_first_command_line_arg();

        // Check binary config
        if (!binary.empty() && std::filesystem::exists(fmt::format("config/{}/{}", binary, filename))) {
            return fmt::format("config/{}/{}", binary, filename);
        }
        // Then check name-specific config, using the saved alias rather than any unsaved edit to robot_name
        const std::string alias = utility::platform::get_robot_alias(hostname);
        if (!alias.empty() && std::filesystem::exists(fmt::format("config/{}/{}", alias, filename))) {
            return fmt::format("config/{}/{}", alias, filename);
        }
        // Next check hostname-specific
        if (std::filesystem::exists(fmt::format("config/{}/{}", hostname, filename))) {
            return fmt::format("config/{}/{}", hostname, filename);
        }
        // Then check platform-specific
        const std::string platform = get_platform();
        if (std::filesystem::exists(fmt::format("config/{}/{}", platform, filename))) {
            return fmt::format("config/{}/{}", platform, filename);
        }
        // Finally, check the default
        return "config/" + filename;
    }

    void RoboCupConfiguration::refresh_view() {
        // Clear our window
        erase();

        // Outer box
        box(stdscr, 0, 0);

        // Write our title
        constexpr std::string_view TITLE = " RoboCup Configuration ";
        attron(A_BOLD);
        mvprintw(0, (COLS - static_cast<int>(TITLE.size())) / 2, "%s", TITLE.data());
        attroff(A_BOLD);

        attron(A_ITALIC);
        mvprintw(2, Display::C1_PAD, "Networking");
        attroff(A_ITALIC);
        mvprintw(4, Display::C1_PAD, "%s", ("Hostname        : " + hostname).c_str());
        mvprintw(5, Display::C1_PAD, "%s", ("Robot Name      : " + robot_name).c_str());
        mvprintw(6, Display::C1_PAD, "%s", ("Wifi Interface  : " + wifi_interface).c_str());
        mvprintw(7, Display::C1_PAD, "%s", ("Use DHCP        : " + std::string(use_dhcp ? "True" : "False")).c_str());
        mvprintw(8,
                 Display::C1_PAD,
                 "%s",
                 ("IP Address      : " + (use_dhcp ? std::string("(automatic)") : ip_address)).c_str());
        mvprintw(9, Display::C1_PAD, "%s", ("SSID            : " + ssid).c_str());
        mvprintw(10, Display::C1_PAD, "%s", ("Password        : " + password).c_str());

        attron(A_ITALIC);
        mvprintw(2, Display::C2_PAD, "Game Configuration");
        attroff(A_ITALIC);
        mvprintw(5, Display::C2_PAD, "%s", ("Player ID : " + std::to_string(player_id)).c_str());
        mvprintw(6, Display::C2_PAD, "%s", ("Team ID   : " + std::to_string(team_id)).c_str());
        mvprintw(7, Display::C2_PAD, "%s", ("Goalie    : " + std::string(is_goalie ? "True" : "False")).c_str());
        mvprintw(8, Display::C2_PAD, "%s", ("Field Type: " + field_type).c_str());

        // Print commands
        // Heading Commands
        attron(A_BOLD);
        mvprintw(LINES - Display::COMMAND_BOTTOM_PAD, Display::C1_PAD, "Commands");
        attroff(A_BOLD);

        // Each Command
        const char* COMMANDS[] = {"ENTER", "SPACE", "F", "R", "C", "N", "S", "D", "E", "W", "X", "B", "U"};

        // Each Meaning
        const char* MEANINGS[] = {"Edit",
                                  "Toggle",
                                  "Refresh",
                                  "Reset",
                                  "Configure",
                                  "Network",
                                  "Start RoboCup",
                                  "Stop RoboCup",
                                  "Enable Wifi",
                                  "Disable Wifi",
                                  "Shutdown",
                                  "Restart Booster",
                                  "Disable Firewall"};

        // Prints commands and their meanings to the screen
        // Print the first row
        for (size_t i = 0; i < (sizeof(COMMANDS) / sizeof(COMMANDS[0])); i = i + 2) {
        // Each command key and its meaning, printed in two rows, alternating between the rows
        constexpr std::array<std::pair<const char*, const char*>, 12> COMMANDS = {
            {
                {"ENTER", "Edit"},
                {"SPACE", "Toggle"},
                {"F", "Refresh"},
                {"R", "Reset"},
                {"C", "Configure"},
                {"N", "Network"},
                {"S", "Start RoboCup"},
                {"D", "Stop RoboCup"},
                {"E", "Enable Wifi"},
                {"W", "Disable Wifi"},
                {"X", "Shutdown"},
                {"B", "Restart Booster"},
            },
        };

        for (size_t i = 0; i < COMMANDS.size(); ++i) {
            const auto& [key, meaning] = COMMANDS[i];
            const int row              = LINES - Display::COMMAND_BOTTOM_PAD + 1 + static_cast<int>(i % 2);
            const int offset           = Display::COMMAND_GAP * static_cast<int>(i / 2);
            attron(A_BOLD);
            attron(A_STANDOUT);
            mvprintw(row, Display::C1_PAD + offset, "%s", key);
            attroff(A_BOLD);
            attroff(A_STANDOUT);
            const int gap = i < 2 ? 8 : 4;  // ENTER and SPACE are longer than the single-letter commands
            mvprintw(row, gap + offset, "%s", meaning);
        }

        // Print any log_messages
        attron(A_BOLD);
        mvprintw(LINES - Display::LOG_BOTTOM_PAD, Display::C1_PAD, "%s", display.log_message.c_str());
        attroff(A_BOLD);

        // Highlight our selected point
        const int col_pos = display.column_selection == 0 ? Display::C1_SEL_POS : Display::C2_SEL_POS;
        mvchgat(static_cast<int>(display.row_selection) + 5, col_pos, Display::SELECT_WIDTH, A_STANDOUT, 0, nullptr);

        refresh();
    }

    void RoboCupConfiguration::draw_popup(const std::string& message) {
        const int width  = std::max(static_cast<int>(message.size()) + 4, 20);
        const int height = 5;
        const int top    = (LINES - height) / 2;
        const int left   = (COLS - width) / 2;

        WINDOW* popup = newwin(height, width, top, left);
        box(popup, 0, 0);
        wattron(popup, A_BOLD);
        mvwprintw(popup, height / 2, (width - static_cast<int>(message.size())) / 2, "%s", message.c_str());
        wattroff(popup, A_BOLD);
        wrefresh(popup);
        delwin(popup);
    }

    bool RoboCupConfiguration::confirm_prompt(const std::string& message) {
        draw_popup(message);
        while (true) {
            switch (getch()) {
                case 'y':
                case 'Y': return true;
                case 'n':
                case 'N': return false;
                default: break;
            }
        }
    }

}  // namespace module::tools
