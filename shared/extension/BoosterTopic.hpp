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
     * reactor is destroyed at shutdown). The reaction stays alive until then. The message is moved out of the SDK's
     * buffer, so large messages are not copied, and the reaction runs on the NUClear thread pool, so it can be
     * combined with words like With, Sync and Single as usual.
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

            // The reactor only holds its reactions weakly, so the callback holds this one to keep it alive. The
            // unbinder breaks the cycle (reaction -> unbinder -> channel -> callback -> reaction) by releasing the
            // channel.
            auto channel = ::booster::robot::ChannelFactory::Instance()->CreateRecvChannel<T>(
                topic,
                [reaction](const void* msg) {
                    // The SDK takes each sample into its own (non-const) message, hands it to this callback and then
                    // discards it, so we can take its contents rather than copying them. Only this reader's listener
                    // sees the message, so nothing else can be reading it.
                    auto data = std::make_shared<const T>(std::move(*const_cast<T*>(static_cast<const T*>(msg))));
                    MessageStore::value = &data;
                    auto task           = reaction->get_task();
                    MessageStore::value = nullptr;
                    if (task) {
                        reaction->reactor.powerplant.submit(std::move(task));
                    }
                },
                reliable,
                options);

            if (channel == nullptr || channel->GetReader() == nullptr) {
                throw std::runtime_error("Failed to create Booster DDS reader for topic " + topic);
            }

            // Delete this reaction's reader specifically: ChannelFactory::CloseReader(topic) closes whichever reader
            // on that topic it finds first, which may belong to another reaction. The channel owns the listener the
            // reader calls, so it is only released once the reader is gone.
            reaction->unbinders.emplace_back([channel](const NUClear::threading::Reaction&) mutable {
                // A reaction can be unbound by hand and then again when its reactor is destroyed
                if (channel == nullptr) {
                    return;
                }
                const auto& reader = channel->GetReader();
                // Fast DDS only hands out a const Subscriber from a reader, but deleting a reader is a mutation
                auto* subscriber = const_cast<::booster::common::DdsSubscriber*>(reader->get_subscriber());
                subscriber->delete_datareader(reader.get());
                // Releasing the channel drops the callback's hold on the reaction. This is safe here, as whoever is
                // unbinding the reaction holds it for the duration of the call.
                channel.reset();
            });
        }

        template <typename DSL>
        static std::shared_ptr<const T> get(const NUClear::threading::ReactionTask& /*task*/) {
            return MessageStore::value == nullptr ? nullptr : *MessageStore::value;
        }
    };

}  // namespace extension

#endif  // EXTENSION_BOOSTERTOPIC_HPP
