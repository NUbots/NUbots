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
#ifndef UTILITY_SKILL_POLICY_HPP
#define UTILITY_SKILL_POLICY_HPP

namespace utility::skill {

    /// @brief Writes a joint target as the raw action a policy would have given for it. A policy that takes over from
    /// another is given the other's last targets this way, as its own previous action.
    /// @param target The joint target (rad)
    /// @param default_pose The policy's default position for the joint (rad)
    /// @param scale The policy's action scale for the joint (rad)
    /// @return The raw action, zero for a joint the policy does not move
    [[nodiscard]] inline float to_action(const double& target, const double& default_pose, const double& scale) {
        return scale != 0.0 ? static_cast<float>((target - default_pose) / scale) : 0.0f;
    }

}  // namespace utility::skill

#endif  // UTILITY_SKILL_POLICY_HPP
