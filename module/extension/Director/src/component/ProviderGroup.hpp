/*
 * MIT License
 *
 * Copyright (c) 2021 NUbots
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

#ifndef MODULE_EXTENSION_DIRECTOR_PROVIDERGROUP_HPP
#define MODULE_EXTENSION_DIRECTOR_PROVIDERGROUP_HPP

#include <map>
#include <typeindex>
#include <vector>

#include "Provider.hpp"

#include "extension/behaviour/GroupInfo.hpp"
#include "extension/behaviour/commands.hpp"

namespace module::extension::component {

    /// @brief A group of Providers that all service the same task type, only one of which can be active at a time
    struct ProviderGroup {

        /// @brief Function that sets the data a Provider will see when it runs
        using DataSetter = ::extension::behaviour::commands::ProvideReaction::DataSetter;
        /// @brief Information about the group, given to Providers that use GroupInfo
        using GroupInfo = ::extension::behaviour::GroupInfo;
        /// @brief Why a Provider is being run
        using RunReason = ::extension::behaviour::RunReason;

        /// @brief A task list holds a list of tasks
        using TaskList = std::vector<std::shared_ptr<DirectorTask>>;

        /// @brief Creates a provider group
        /// @param type_ The type that this provider group manages
        /// @param data_setter The data setter for this group, or nullptr for root providers
        ProviderGroup(const std::type_index& type_, const DataSetter& data_setter)
            : type(type_), data_setter(data_setter) {
            // Call data_setter to initialise the GroupInfo cache unless this is a root provider
            if (data_setter != nullptr) {
                update_data();
            }
        }

        /// @brief Runs a function when destroyed, used to stop watching a provider group
        struct WatchHandle {
            /// @brief Creates a watch handle
            /// @param deleter_ The function to run when this handle is destroyed
            WatchHandle(const std::function<void()>& deleter_) : deleter(deleter_) {}

            /// @brief Takes ownership of another handle's deleter, so only this handle runs it
            /// @param other The handle to move from
            WatchHandle(WatchHandle&& other) {
                deleter = std::exchange(other.deleter, std::function<void()>());
            }

            /// @brief Takes ownership of another handle's deleter, so only this handle runs it
            /// @param other The handle to move from
            /// @return This handle
            WatchHandle& operator=(WatchHandle&& other) {
                if (this != &other) {
                    deleter = std::exchange(other.deleter, std::function<void()>());
                }
                return *this;
            }

            WatchHandle(const WatchHandle&)            = delete;
            WatchHandle& operator=(const WatchHandle&) = delete;
            /// @brief Runs the deleter, if this handle still owns it
            ~WatchHandle() {
                if (deleter) {
                    deleter();
                }
            }

            /// @brief The function to run when this handle is destroyed
            std::function<void()> deleter;
        };

        /// @brief Adds a task that wants to be notified when this group changes
        /// @param task The task that is watching this group
        /// @return A handle that stops the task watching when destroyed
        std::shared_ptr<WatchHandle> add_watcher(const std::shared_ptr<DirectorTask>& task) {
            watchers.push_back(task);
            update_data();

            return std::make_shared<WatchHandle>([this, task] {
                auto it = std::find(watchers.begin(), watchers.end(), task);
                if (it != watchers.end()) {
                    watchers.erase(it);
                }
            });
        }

        /// @brief Updates the data that the Providers in this group see
        /// @param reason Why the data is being updated
        /// @return A lock that holds the data until the Providers have run
        ::extension::behaviour::Lock update_data(const RunReason& reason = RunReason::OTHER_TRIGGER) {
            // Root providers don't have a data_setter
            if (data_setter == nullptr) {
                return ::extension::behaviour::Lock();
            }
            return data_setter(active_provider != nullptr ? active_provider->id : 0,
                               reason,
                               active_task != nullptr ? active_task->data : nullptr,
                               get_group_info());
        }

        /// @brief Gets information about the active task and the tasks watching this group
        /// @return The current group information
        [[nodiscard]] std::shared_ptr<const GroupInfo> get_group_info() const {
            auto group_info = std::make_shared<GroupInfo>();

            group_info->active_provider_id       = active_provider != nullptr ? active_provider->id : 0;
            group_info->active_task.id           = active_task != nullptr ? active_task->requester_task_id : 0;
            group_info->active_task.type         = active_task != nullptr ? active_task->type : typeid(void);
            group_info->active_task.requester_id = active_task != nullptr ? active_task->requester_id : 0;
            group_info->active_task.root         = active_task != nullptr && active_task->root;

            for (auto& watcher : watchers) {
                group_info->watchers.emplace_back(GroupInfo::TaskInfo{
                    .id           = watcher->requester_task_id,
                    .type         = watcher->type,
                    .requester_id = watcher->requester_id,
                    .root         = watcher->root,
                });
            }

            group_info->done = done;

            return group_info;
        }

        /// @brief The type that this provider group manages
        std::type_index type;

        /// @brief The data setter for this provider group
        DataSetter data_setter = nullptr;

        /// @brief List of individual Providers that can service tasks for this type
        std::vector<std::shared_ptr<Provider>> providers;

        /// @brief Stores if the last thing this group did was to emit a done task
        bool done = false;

        /// @brief Stores if this group is in the process of being deleted and should be considered dead for challenges
        bool zombie = false;

        /// @brief The current task that is running on this Provider
        std::shared_ptr<DirectorTask> active_task;
        /// @brief The currently active provider that is executing
        std::shared_ptr<Provider> active_provider;
        /// @brief The tasks who are interested in interacting with this provider. We use it to notify people in
        /// priority order when something changes they might want to know about.
        TaskList watchers;
        /// @brief A list of handles for things we are watching, will be deleted when the list is cleared
        std::vector<std::shared_ptr<WatchHandle>> watch_handles;

        /// @brief The task that is pushing this provider to run in a different way
        std::shared_ptr<DirectorTask> pushing_task;
        /// @brief The provider that the pushing task wants to run on this provider
        std::shared_ptr<Provider> pushed_provider;

        /// @brief List of current subtasks that have been emitted by this provider group
        TaskList subtasks;
    };

}  // namespace module::extension::component

#endif  // MODULE_EXTENSION_DIRECTOR_PROVIDERGROUP_HPP
