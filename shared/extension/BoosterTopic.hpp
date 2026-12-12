/*
 * MIT License
 *
 * Copyright (c) 2026 NUbots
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
#ifndef EXTENSION_BOOSTERTOPIC_HPP
#define EXTENSION_BOOSTERTOPIC_HPP

#include <booster/robot/channel/channel_factory.hpp>
#include <memory>
#include <nuclear>
#include <stdexcept>
#include <string>
#include <utility>

#include "utility/platform/Booster/channel_factory.hpp"

namespace extension {

    /**
     * Runs a reaction for each message received on a Booster SDK (DDS) topic.
     *
     * `on<BoosterTopic<booster_interface::msg::LowState>>("rt/low_state")`
     * The reaction gets read-only access to the message, e.g. `.then([](const LowState& msg) {...})`.
     * Optional extra arguments are passed through to the SDK's CreateRecvChannel:
     * `on<BoosterTopic<T>>(topic, reliable, executor_options)`
     *
     * Each reaction gets its own DDS reader, which is closed when the reaction is unbound (including when its
     * reactor is destroyed at shutdown). The message is moved out of the SDK's buffer, so large messages such as
     * images are not copied, and the reaction runs on the NUClear thread pool, so it can be combined with words like
     * With, Sync and Single as usual.
     *
     * @tparam T The SDK message type published on the topic
     */
    template <typename T>
    struct BoosterTopic {

        /// Holds the received message while the reaction task is created on the DDS thread
        using MessageStore = NUClear::dsl::store::ThreadStore<std::shared_ptr<const T>>;

        template <typename DSL>
        static void bind(const std::shared_ptr<NUClear::threading::Reaction>& reaction,
                         const std::string& topic,
                         const bool reliable                                        = false,
                         const ::booster::common::DdsReaderExecutorOptions& options = {}) {

            utility::platform::Booster::ensure_channel_factory();

            // The channel is owned by the reaction (through its unbinder), so hold the reaction weakly here
            std::weak_ptr<NUClear::threading::Reaction> weak_reaction = reaction;
            auto channel = ::booster::robot::ChannelFactory::Instance()->CreateRecvChannel<T>(
                topic,
                [weak_reaction](const void* msg) {
                    auto r = weak_reaction.lock();
                    if (r == nullptr) {
                        return;
                    }
                    // The SDK takes each sample into its own (non-const) message, hands it to this callback and then
                    // discards it, so we can take its contents rather than copying them. Only this reader's listener
                    // sees the message, so nothing else can be reading it.
                    auto data = std::make_shared<const T>(std::move(*const_cast<T*>(static_cast<const T*>(msg))));
                    MessageStore::value = &data;
                    auto task           = r->get_task();
                    MessageStore::value = nullptr;
                    if (task) {
                        r->reactor.powerplant.submit(std::move(task));
                    }
                },
                reliable,
                options);

            if (channel == nullptr || channel->GetReader() == nullptr) {
                throw std::runtime_error("Failed to create Booster DDS reader for topic " + topic);
            }

            // Delete this reaction's reader specifically: ChannelFactory::CloseReader(topic) closes whichever reader
            // on that topic it finds first, which may belong to another reaction. The channel (and the listener it
            // owns) is kept alive by this unbinder until the reaction itself is destroyed.
            reaction->unbinders.emplace_back([channel, closed = false](const NUClear::threading::Reaction&) mutable {
                // A reaction can be unbound by hand and then again when its reactor is destroyed
                if (std::exchange(closed, true)) {
                    return;
                }
                const auto& reader = channel->GetReader();
                // Fast DDS only hands out a const Subscriber from a reader, but deleting a reader is a mutation
                auto* subscriber = const_cast<::booster::common::DdsSubscriber*>(reader->get_subscriber());
                subscriber->delete_datareader(reader.get());
            });
        }

        template <typename DSL>
        static std::shared_ptr<const T> get(const NUClear::threading::ReactionTask& /*task*/) {
            return MessageStore::value == nullptr ? nullptr : *MessageStore::value;
        }
    };

}  // namespace extension

#endif  // EXTENSION_BOOSTERTOPIC_HPP
