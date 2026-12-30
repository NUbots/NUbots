/*
 * MIT License
 *
 * Copyright (c) 2015 NUbots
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


#ifndef EXTENSION_FILEWATCH_HPP
#define EXTENSION_FILEWATCH_HPP

#include <filesystem>
#include <nuclear>
#include <span>

namespace extension {

    /// @brief A change to a file being watched, given to on<FileWatch> reactions
    struct FileWatch {
        /// @brief Thread store used to pass the file event to the reaction
        using FileWatchStore = NUClear::dsl::store::ThreadStore<FileWatch>;

        /// @brief Kinds of file event
        enum Event {
            NO_OP   = 0,  // No event
            RENAMED = 1,  // File created or renamed
            CHANGED = 2,  // File modified
            DELETED = 3   // File was deleted
        };

        /// @brief Path of the file that changed
        std::filesystem::path path;
        /// @brief Which events happened, as a combination of Event values
        int events = 0;

        /// @brief Checks if this is a real file event, rather than an empty one
        /// @return True if the path is not empty
        inline operator bool() const {
            // Empty path is invalid
            return !path.empty();
        }
    };

    /// @brief Asks the FileWatcher to watch a path for a reaction
    struct FileWatchRequest {
        /// @brief The path to watch
        std::filesystem::path path;
        /// @brief Which events to watch for, as a combination of Event values
        int events = 0;
        /// @brief The reaction to run when the path changes
        std::shared_ptr<NUClear::threading::Reaction> reaction;
    };

    /// @brief Emitted once the FileWatcher has started up and is watching files
    struct FileWatcherReady {};

}  // namespace extension

// NUClear configuration extension
namespace NUClear::dsl {
    namespace operation {
        /// @brief Lets FileWatch be used in NUClear reactions as on<FileWatch>(path, events)
        template <>
        struct DSLProxy<::extension::FileWatch> {

            /// @brief Binds a reaction to file events on a path, by asking the FileWatcher to watch it
            /// @tparam DSL The reaction's DSL
            /// @param reaction The reaction to bind
            /// @param path The path to watch
            /// @param events Which events to watch for
            template <typename DSL>
            static inline void bind(const std::shared_ptr<threading::Reaction>& reaction,
                                    const std::filesystem::path& path,
                                    int events) {

                // Add our unbinder
                reaction->unbinders.emplace_back([](const threading::Reaction& r) {
                    r.reactor.emit<word::emit::Inline>(
                        std::make_unique<operation::Unbind<::extension::FileWatch>>(r.id));
                });

                // Make a request to watch our file
                auto fw      = std::make_unique<::extension::FileWatchRequest>();
                fw->path     = path;
                fw->events   = events;
                fw->reaction = reaction;

                // Send our file watcher to the extension
                reaction->reactor.powerplant.emit<word::emit::Inline>(fw);
            }

            /// @brief Gets the file event that triggered the reaction
            /// @tparam DSL The reaction's DSL
            /// @return The file event, or an empty one if there isn't one
            template <typename DSL>
            static inline ::extension::FileWatch get(threading::ReactionTask& /*unused*/) {

                // Get our File Watch store value
                auto* ptr = ::extension::FileWatch::FileWatchStore::value;

                // If there was something in the store
                if (ptr) {
                    return *ptr;
                }

                // Return an invalid file watch element
                return {"", 0};
            }
        };
    }  // namespace operation

    namespace trait {
        /// @brief Marks FileWatch as transient
        template <>
        struct is_transient<::extension::FileWatch> : public std::true_type {};
    }  // namespace trait

}  // namespace NUClear::dsl

#endif  // EXTENSION_FILEWATCH_HPP
