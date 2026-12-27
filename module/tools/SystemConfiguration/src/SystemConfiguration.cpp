/*
 * MIT License
 *
 * Copyright (c) 2022 NUbots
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
#include "SystemConfiguration.hpp"

#include <algorithm>
#include <filesystem>
#include <fmt/format.h>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <unistd.h>

#include "glyphs.hpp"

#include "extension/Configuration.hpp"

#include "utility/platform/aliases.hpp"
#include "utility/support/run_cmd.hpp"

namespace module::tools {

    using utility::support::run_cmd;

    using extension::Configuration;
    namespace fs = std::filesystem;
    using NUClear::message::CommandLineArguments;


    [[nodiscard]] bool files_equal(const fs::path& a, const fs::path& b) {
        // If both files exist and are the same size
        if (fs::is_regular_file(a) && fs::is_regular_file(b) && fs::file_size(a) == fs::file_size(b)) {
            std::ifstream a_f(a);
            std::ifstream b_f(b);
            return std::equal(std::istreambuf_iterator<char>(a_f),
                              std::istreambuf_iterator<char>(),
                              std::istreambuf_iterator<char>(b_f));
        }
        return false;
    }

    [[nodiscard]] std::string permissions_to_string(const fs::perms& p) {
        return fmt::format("{}{}{}{}{}{}{}{}{}",
                           ((p & fs::perms::owner_read) != fs::perms::none ? "r" : "-"),
                           ((p & fs::perms::owner_write) != fs::perms::none ? "w" : "-"),
                           ((p & fs::perms::owner_exec) != fs::perms::none ? "x" : "-"),
                           ((p & fs::perms::group_read) != fs::perms::none ? "r" : "-"),
                           ((p & fs::perms::group_write) != fs::perms::none ? "w" : "-"),
                           ((p & fs::perms::group_exec) != fs::perms::none ? "x" : "-"),
                           ((p & fs::perms::others_read) != fs::perms::none ? "r" : "-"),
                           ((p & fs::perms::others_write) != fs::perms::none ? "w" : "-"),
                           ((p & fs::perms::others_exec) != fs::perms::none ? "x" : "-"));
    }

    [[nodiscard]] std::string big_text(const std::string& text) {
        std::stringstream output;
        for (int row = 0; row < 8; ++row) {
            for (const char& c : text) {
                output << glyphs[row][static_cast<int>(c)];
            }
            output << "\n";
        }
        return output.str();
    }

    void symlink(const fs::path& link, const fs::path& target) {
        NUClear::log<NUClear::LogLevel::TRACE>(fmt::format("Checking link {} -> {}", link.string(), target.string()));
        if (!fs::exists(target)) {
            NUClear::log<NUClear::LogLevel::WARN>(
                fmt::format("Link target '{}' doesn't exist. Skipping", target.string()));
        }
        else if (fs::exists(link)) {
            if (!fs::is_symlink(link)) {
                NUClear::log<NUClear::LogLevel::WARN>(
                    fmt::format("File '{}' already exists but is not a symlink. Deleting it", link.string()));

                // Backup the old file and the delete the conflict
                fs::path new_link = link;
                new_link += ".old";
                fs::copy_file(link, new_link);
                fs::remove(link);
            }
            else if (fs::read_symlink(link).compare(target) != 0) {
                NUClear::log<NUClear::LogLevel::WARN>(
                    fmt::format("Link '{}' already exists but has a different target. Deleting it", link.string()));
                fs::remove(link);
            }
        }

        if (fs::exists(link) && fs::is_symlink(link) && fs::read_symlink(link).compare(target) == 0) {
            NUClear::log<NUClear::LogLevel::INFO>(
                fmt::format("Link {} -> {} already exists. Skipping", target.string(), link.string()));
        }
        else {
            NUClear::log<NUClear::LogLevel::INFO>(
                fmt::format("Creating link {} -> {}", target.string(), link.string()));
            fs::create_symlink(target, link);
        }
    }

    SystemConfiguration::SystemConfiguration(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        // Check that we are running as the root user
        if (geteuid()) {
            log<FATAL>("This command must be run as a superuser");
            exit(1);
        }

        on<Configuration, Optional<With<CommandLineArguments>>>("SystemConfiguration.yaml")
            .then([this](const Configuration& config, const std::shared_ptr<const CommandLineArguments>& cli) {
                log_level = config["log_level"].as<NUClear::LogLevel>();

                // The current user
                std::string user = config["user"].as<std::string>();
                fs::path home    = "/home" / fs::path(user);

                // Get the hostname, optionally overridden via --hostname <name>
                std::string hostname = config.hostname;
                if (cli) {
                    auto it = std::find(cli->begin(), cli->end(), "--hostname");
                    if (it != cli->end() && std::next(it) != cli->end()) {
                        hostname = *std::next(it);
                        log<INFO>(fmt::format("Overwriting hostname to {}", hostname));
                        std::ofstream hostname_file("/etc/hostname", std::ios::trunc);
                        hostname_file << hostname << '\n';
                    }
                }

                // The base path that stores the files
                fs::path base_path = "system";

                // Our default, and platform specific paths
                fs::path default_path = base_path / "default";
                fs::path device_path  = base_path / hostname;

                /******************************
                 * SYSTEM CONFIGURATION FILES *
                 ******************************/
                log<INFO>(
                    fmt::format("Scanning for system files in {} and {}", default_path.string(), device_path.string()));
                for (const auto& p : fs::recursive_directory_iterator(default_path)) {
                    if (p.is_regular_file()) {
                        fs::path in_file  = p.path();
                        fs::path relative = fs::relative(in_file, default_path);

                        fs::path default_file = default_path / relative;
                        fs::path device_file  = device_path / relative;
                        fs::path out_file     = "/" / relative;

                        // If we have a device specific override use that
                        if (fs::is_regular_file(device_file)) {
                            in_file = device_file;
                            log<TRACE>(fmt::format("Using {} config for {}", hostname, out_file.string()));
                        }
                        else {
                            in_file = default_file;
                            log<TRACE>(fmt::format("Using default config for {}", out_file.string()));
                        }

                        // If they are not the same, overwrite the old file with the new one
                        if (!files_equal(in_file, out_file)) {
                            log<DEBUG>(fmt::format("Updating file {}", out_file.string()));
                            fs::create_directories(out_file.parent_path());
                            fs::copy_file(in_file, out_file, fs::copy_options::overwrite_existing);
                        }
                    }
                }

                /*********************
                 * NETWORK MANAGER   *
                 *********************/
                log<INFO>("Setting NetworkManager connection file permissions and reloading");
                const fs::path nm_connections = "/etc/NetworkManager/system-connections";
                if (fs::is_directory(nm_connections)) {
                    for (const auto& p : fs::directory_iterator(nm_connections)) {
                        if (p.is_regular_file()) {
                            fs::permissions(p.path(),
                                            fs::perms::owner_read | fs::perms::owner_write,
                                            fs::perm_options::replace);
                        }
                    }
                }
                run_cmd("nmcli connection reload");

                const std::string connection   = config["connection"].as<std::string>();
                const fs::path connection_file = nm_connections / (connection + ".nmconnection");
                if (fs::is_regular_file(connection_file)) {
                    log<INFO>(fmt::format("Activating connection {}", connection));
                    run_cmd(fmt::format("nmcli connection up {}", connection).c_str());
                }
                else {
                    log<WARN>(fmt::format("Connection profile {} not found, skipping activation", connection));
                }

                /***************
                 * PERMISSIONS *
                 ***************/
                log<INFO>("Applying permissions changes from configuration");
                for (const auto& c : config["permissions"].config) {

                    fs::path path = c.first.as<std::string>();
                    log<TRACE>(fmt::format("Checking file permissions for {}", path.string()));

                    if (fs::is_regular_file(path)) {
                        // Apply permissions
                        fs::perms old_perms = fs::status(path).permissions();
                        fs::perms new_perms = static_cast<fs::perms>(c.second.as<int>());

                        if (old_perms != new_perms) {
                            log<INFO>(fmt::format("Changing permissions on {} from {} to {}",
                                                  path.string(),
                                                  permissions_to_string(old_perms),
                                                  permissions_to_string(new_perms)));
                            fs::permissions(path, new_perms);
                        }
                    }
                    else {
                        log<ERROR>(fmt::format("{} is not a regular file", path.string()));
                    }
                }

                /************
                 * SYMLINKS *
                 ************/
                log<INFO>("Ensuring relevant symlinks exist");
                for (const auto& l : config["links"].config) {
                    std::string target = l.first.as<std::string>();
                    std::string link   = l.second.as<std::string>();
                    symlink(link, target);
                }

                /**********
                 * APT *
                 **********/
                log<INFO>("Ensuring relevant APT packages are installed");
                log<DEBUG>("Updating existing packages and upgrading");
                run_cmd("apt-get update && apt-get upgrade -y");
                for (const auto& c : config["apt"].config) {
                    std::string package = c.as<std::string>();
                    log<TRACE>(fmt::format("Checking package {}", package));
                    if (run_cmd(fmt::format("dpkg -s {} &>/dev/null", package).c_str()) != 0) {
                        log<DEBUG>(fmt::format("Installing APT package {}", package));
                        run_cmd(fmt::format("apt-get install --yes {}", package).c_str());
                    }
                }

                /***********
                 * SYSTEMD *
                 ***********/
                log<INFO>("Ensuring relevant systemd services are started");
                for (const auto& c : config["systemd"].config) {
                    std::string unit = c.as<std::string>();
                    log<TRACE>(fmt::format("Checking systemd unit {}", unit));
                    if (run_cmd(fmt::format("systemctl is-enabled --quiet {}", unit).c_str()) != 0) {
                        log<DEBUG>(fmt::format("Enabling systemd unit {}", unit));
                        run_cmd(fmt::format("systemctl enable {}", unit).c_str());
                    }
                }

                /**********
                 * LOCALE *
                 **********/
                if (config["generate_locale"].as<bool>()) {
                    log<INFO>("Ensuring locales are generated");
                    run_cmd("locale-gen");
                }

                /********
                 * MOTD *
                 ********/
                log<INFO>("Ensuring motd is generated");
                std::ofstream ofs_motd("/etc/motd");
                std::ifstream ifs_logo("system/default/etc/motd");
                ofs_motd << ifs_logo.rdbuf() << big_text(hostname);
                ofs_motd.close();
                ifs_logo.close();

                /*********************
                 * BOOSTER ROBOT INFO *
                 *********************/
                log<INFO>("Updating Booster robot nickname");
                {
                    const fs::path robot_info_path = config["robot_info_path"].as<std::string>();
                    std::string robot_name         = utility::platform::get_robot_alias(hostname);
                    if (!robot_name.empty()) {
                        robot_name[0] = std::toupper(static_cast<unsigned char>(robot_name[0]));
                    }
                    else {
                        robot_name    = hostname;
                        robot_name[0] = std::toupper(static_cast<unsigned char>(robot_name[0]));
                        log<WARN>(fmt::format("No alias found for {}, using hostname as nickname", hostname));
                    }
                    const std::string nickname_line = fmt::format("Nickname: {} [NUbots]", robot_name);

                    std::ifstream ifs_robot_info(robot_info_path);
                    std::ostringstream updated;
                    bool found        = false;
                    std::string rline = {};
                    while (std::getline(ifs_robot_info, rline)) {
                        if (rline.rfind("Nickname:", 0) == 0) {
                            updated << nickname_line << '\n';
                            found = true;
                        }
                        else {
                            updated << rline << '\n';
                        }
                    }
                    ifs_robot_info.close();
                    if (!found) {
                        updated << nickname_line << '\n';
                    }
                    std::ofstream ofs_robot_info(robot_info_path, std::ios::trunc);
                    ofs_robot_info << updated.str();
                    ofs_robot_info.close();
                }

                /*********
                 * HOSTS *
                 *********/
                log<INFO>("Ensuring hosts is generated");
                std::ofstream ofs_hosts("/etc/hosts");
                ofs_hosts << "127.0.0.1       localhost" << std::endl;
                ofs_hosts << "::1             localhost" << std::endl;
                ofs_hosts << "127.0.1.1       " << hostname << std::endl;
                ofs_hosts.close();

                /**********
                 * GROUPS *
                 **********/
                log<INFO>("Ensuring relevant groups exist");
                std::ifstream group_file("/etc/group");
                const std::string groups((std::istreambuf_iterator<char>(group_file)),
                                         std::istreambuf_iterator<char>());
                for (const auto& g : config["groups"].config) {
                    std::string group = g.as<std::string>();
                    log<TRACE>(fmt::format("Checking group {} for user {}", group, user));

                    auto pos = groups.find(group);
                    if (pos == std::string::npos) {
                        log<INFO>(fmt::format("Group {} doesn't exist. Creating it and adding user {}", group, user));
                        if (run_cmd(fmt::format("groupadd {}", group).c_str()) != 0) {
                            // command run failed!
                            log<ERROR>("Failed to create group!");
                        }

                        if (run_cmd(fmt::format("usermod -aG {} {}", group, user).c_str()) != 0) {
                            // command run failed!
                            log<ERROR>(fmt::format("Failed to add user {} to {} group", user, group));
                        }
                    }
                    else {
                        auto eol = groups.find("\n", pos);
                        if (groups.substr(pos, eol - pos).find(user) == std::string::npos) {
                            log<INFO>(fmt::format("Adding user {} to group {}", user, group));

                            if (run_cmd(fmt::format("usermod -aG {} {}", group, user).c_str()) != 0) {
                                // command run failed!
                                log<ERROR>(fmt::format("Failed to add user {} to {} group", user, group));
                            }
                        }
                    }
                }

                /*******
                 * ZSH *
                 *******/
                log<INFO>("Appending fuzzy find scripts to bashrc");
                std::ifstream ifs_bashrc(home / ".bashrc");
                std::string line;
                bool fuzzy_found = false;
                while (std::getline(ifs_bashrc, line)) {
                    if (line.compare("# Source the fuzzy find scripts") == 0) {
                        fuzzy_found = true;
                        break;
                    }
                }
                ifs_bashrc.close();

                if (!fuzzy_found) {
                    std::ofstream ofs_bashrc(home / ".bashrc",
                                             std::ios_base::out | std::ios_base::app | std::ios_base::ate);
                    ofs_bashrc << std::endl
                               << "# Source the fuzzy find scripts" << std::endl
                               << "source /usr/share/fzf/key-bindings.bash" << std::endl
                               << "source /usr/share/fzf/completion.bash" << std::endl;
                    ofs_bashrc.close();
                }

                /**********
                 * PYTHON *
                 **********/
                // Make sure python checks /usr/local for packages
                run_cmd(
                    R"X(echo $(python -c "import site; print(site.getsitepackages()[0].replace('/usr', '/usr/local'))") \
            > $(python -c "import site; print(site.getsitepackages()[0],'/local.pth',sep='')"))X");

                /***********
                 * CLEANUP *
                 ***********/
                log<INFO>("Ensuring correct ownership is maintained");
                log<INFO>(fmt::format("Forcing ownership to {0}:{0} in {1}", user, home.string()));
                run_cmd(fmt::format("chown -R {0}:{0} {1}", user, home.string()).c_str());
                log<INFO>(fmt::format("Forcing ownership to {0}:{0} in /usr/local", user));
                run_cmd(fmt::format("chown -R {0}:{0} /usr/local", user).c_str());

                if (cli && std::find(cli->begin(), cli->end(), "--hostname") != cli->end()) {
                    log<WARN>("Hostname change will be reflected next time you SSH into this robot.");
                }
            });

        // Exit here once all the reactions have run
        exit(0);
    }

}  // namespace module::tools
