/*
 * MIT License
 *
 * Copyright (c) 2025 NUbots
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

#ifndef EXTENSION_BEHAVIOUR_GROUPINFO_HPP
#define EXTENSION_BEHAVIOUR_GROUPINFO_HPP

#include <memory>
#include <typeindex>

#include "Lock.hpp"

namespace extension::behaviour {

    /**
     * @brief Provides information about the current state of a provider group
     */
    struct GroupInfo {
        /// @brief Information about a task
        struct TaskInfo {
            /// @brief The unique ID of the task
            NUClear::id_t id = 0;
            /// @brief The type of the task
            std::type_index type = std::type_index(typeid(void));
            /// @brief The ID of the provider that requested the task
            NUClear::id_t requester_id = 0;
            /// @brief If the requester of this task is a root provider
            bool root = false;
        };

        /// @brief The ID of the active provider
        NUClear::id_t active_provider_id = 0;
        /// @brief The TaskInfo of the active task (zeroed if there is no active task)
        TaskInfo active_task = TaskInfo();

        /// @brief Queue of tasks that are waiting to be run on this provider group
        std::vector<TaskInfo> watchers;

        /// @brief Whether the provider group is done or not
        bool done = false;
    };

    namespace information {

        /// @brief Stores the GroupInfo for each provider type, so it can be read by the reactions that use it
        /// @tparam T The provider type
        template <typename T>
        struct GroupInfoStore {
        private:
            /// @brief Global store holding the latest GroupInfo for type T
            using GlobalStore = NUClear::util::TypeMap<T, T, const GroupInfo>;

        public:
            /**
             * @brief Set the group info for this thread and return a lock that when destroyed will upgrade the data to
             * the global store.
             *
             * @param info the group info to set
             *
             * @return a lock object that once destroyed will upgrade the data to the global store and clear the thread
             * store
             */
            static Lock set(const std::shared_ptr<const GroupInfo>& info) {
                auto lock  = Lock([info] {
                    GlobalStore::set(info);
                    local_data = nullptr;
                });
                local_data = info;
                return lock;
            }

            /// @brief Gets the GroupInfo for type T, preferring one set for this thread
            /// @return The GroupInfo
            static std::shared_ptr<const GroupInfo> get() {
                return local_data == nullptr ? GlobalStore::get() : local_data;
            }

        private:
            /// @brief The group info for the reaction running on this thread
            static thread_local std::shared_ptr<const GroupInfo> local_data;
        };

        template <typename T>
        thread_local std::shared_ptr<const GroupInfo> GroupInfoStore<T>::local_data = nullptr;

    }  // namespace information

}  // namespace extension::behaviour

#endif  // EXTENSION_BEHAVIOUR_GROUPINFO_HPP
