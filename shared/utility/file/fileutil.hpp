/*
 * MIT License
 *
 * Copyright (c) 2013 NUbots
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

#ifndef UTILITY_FILEUTIL_HPP
#define UTILITY_FILEUTIL_HPP

#include <array>
#include <chrono>
#include <fstream>
#include <string>
#include <vector>

/**
 * @author Jake Woods
 * @author Trent Houliston
 */
namespace utility::file {
    /// @brief Reads a whole file into a string
    /// @param path The file to read
    /// @return The file's contents
    std::string load_from_file(const std::string& path);
    /// @brief Reads a whole file into bytes
    /// @param path The file to read
    /// @return The file's contents
    std::vector<uint8_t> read_file(const std::string& path);

    /// @brief Writes data to a file
    /// @param path The file to write
    /// @param data The data to write, which must support operator<<
    /// @param append Whether to add to the end of the file instead of replacing it
    template <typename TData>
    void write_to_file(const std::string& path, const TData& data, bool append = false) {
        std::ofstream file(path, append ? std::ios::out | std::ios::app : std::ios::out | std::ios::trunc);
        file << data;
    }

    /// @brief Checks if a path exists
    /// @param path The path to check
    /// @return True if it exists
    bool exists(const std::string& path);

    /// @brief Gets when a file was last modified
    /// @param path The file
    /// @return The modification time
    std::chrono::system_clock::time_point get_modification_time(const std::string& path);

    /// @brief Checks if a path is a directory
    /// @param path The path to check
    /// @return True if it is a directory
    bool is_dir(const std::string& path);
    /// @brief Creates a directory
    /// @param path The directory to create
    void make_dir(const std::string& path);

    /// @brief Lists the entries in a directory
    /// @param path The directory
    /// @return The names of its entries
    std::vector<std::string> list_dir(const std::string& path);

    /**
     * @brief Splits a path into it's basename and dirname components.
     *
     * @param input the input string
     *
     * @return the dirname and basename in the posix style
     */
    std::pair<std::string, std::string> path_split(const std::string& input);

    /**
     * @brief Lists the files in a directory, optionally including its sub-directories.
     *
     * @author Monica Olejniczak
     * @author Trent Houliston
     *
     * Finds and returns a list of file paths given a specified directory. This function is able to include any
     * sub-directories and their file paths if recursive is set to true.
     *
     * @param directory The directory to base the search off.
     * @param recursive Whether the directories within the specified directory is searched or not.
     * @return The list of file paths within a specified directory.
     */
    std::vector<std::string> list_files(const std::string& directory, bool recursive = false);

    /// @brief Creates a directory
    /// @param directory The directory to create
    /// @param parent Whether to create any missing parent directories too
    /// @return True if the directory was created or already exists
    bool make_directory(const std::string& directory, bool parent = false);

    /// @brief Creates a file if it doesn't exist, or updates its modification time
    /// @param file The file to touch
    void touch(const std::string& file);

}  // namespace utility::file
#endif
