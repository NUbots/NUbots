/*
 * MIT License
 *
 * Copyright (c) 2014 NUbots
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

#ifndef UTILITY_SUPPORT_YAML_EXPRESSION_HPP
#define UTILITY_SUPPORT_YAML_EXPRESSION_HPP

#include <Eigen/Core>
#include <fmt/format.h>
#include <limits>
#include <system_error>
#include <yaml-cpp/yaml.h>

#include "math_string.hpp"

namespace utility::support {
    /**
     * @brief Represents a mathematical expression
     * This could either be represented as a double or as a vector/matrix.
     */
    struct Expression {

        Expression() = default;
        /// @brief Creates an expression from a YAML node
        /// @param node The node holding the expression
        Expression(const YAML::Node& node) : node(node) {}

        /// @brief Evaluates the node as a mathematical expression, such as "pi / 2"
        /// @throws std::invalid_argument if the expression cannot be evaluated
        operator double() {
            double value = 0.0;

            try {
                value = parse_math_string<double>(node.as<std::string>());
            }

            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return value;
        }

        /// @brief Evaluates the node as a fixed-size matrix, evaluating each element as an expression
        /// @tparam T The Eigen type
        /// @throws std::invalid_argument if the node has the wrong shape or an element cannot be evaluated
        template <typename T, std::enable_if_t<((T::RowsAtCompileTime > 1) && (T::ColsAtCompileTime > 1))>* = nullptr>
        operator T() const {

            // value : [[a, b], [c, d]]
            const size_t rows = node.size();
            const size_t cols = node[0].size();

            // Count the columns on every row.
            for (const auto& row : node) {
                if (row.size() != cols) {
                    throw std::out_of_range(
                        fmt::format("Inconsistent number of cols in matrix (cols: {} vs {}).", row.size(), cols));
                }
            }

            // Validate row and column sizes.
            if ((rows != T::RowsAtCompileTime) || (cols != T::ColsAtCompileTime)) {
                throw std::out_of_range(
                    fmt::format("Rows and columns in YAML matrix do not align with output matrix. "
                                "(rows: {} vs {}, cols: {} vs {}).",
                                rows,
                                T::RowsAtCompileTime,
                                cols,
                                T::ColsAtCompileTime));
            }

            T matrix;

            try {
                for (size_t row = 0; row < rows; row++) {
                    for (size_t col = 0; col < cols; col++) {
                        matrix(row, col) = parse_math_string<typename T::Scalar>(node[row][col].as<std::string>());
                    }
                }
            }
            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return matrix;
        }

        /// @brief Evaluates the node as a fixed-size column vector, evaluating each element as an expression
        /// @tparam T The Eigen type
        /// @throws std::invalid_argument if the node has the wrong shape or an element cannot be evaluated
        template <
            typename T,
            std::enable_if_t<((T::RowsAtCompileTime != Eigen::Dynamic) && (T::ColsAtCompileTime == 1))>* = nullptr>
        operator T() const {

            // Validate row size.
            if (node.size() != T::RowsAtCompileTime) {
                throw std::out_of_range(
                    fmt::format("Rows in YAML column vector do not align with output vector. "
                                "(rows: {} vs {}).",
                                node.size(),
                                T::RowsAtCompileTime));
            }

            T matrix;

            try {
                for (size_t i = 0; i < node.size(); i++) {
                    matrix(i) = parse_math_string<typename T::Scalar>(node[i].as<std::string>());
                }
            }
            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return matrix;
        }

        /// @brief Evaluates the node as a fixed-size row vector, evaluating each element as an expression
        /// @tparam T The Eigen type
        /// @throws std::invalid_argument if the node has the wrong shape or an element cannot be evaluated
        template <
            typename T,
            std::enable_if_t<((T::RowsAtCompileTime == 1) && (T::ColsAtCompileTime != Eigen::Dynamic))>* = nullptr>
        operator T() const {

            // value : [a, b, c, d]
            const size_t rows = node.size();
            const size_t cols = node[0].size();

            // Validate row size.
            if (rows != T::ColsAtCompileTime) {
                throw std::out_of_range(
                    fmt::format("Columns in YAML row vector do not align with output vector. "
                                "(cols: {} vs {}).",
                                node.size(),
                                T::ColsAtCompileTime));
            }

            // Count the columns on every row.
            for (const auto& col : node) {
                if (col.size() != cols) {
                    throw std::out_of_range(
                        fmt::format("Inconsistent number of cols in matrix (cols: {} vs {}).", col.size(), cols));
                }
            }


            T matrix;

            try {
                for (size_t row = 0; row < rows; row++) {
                    for (size_t col = 0; col < cols; col++) {
                        matrix(col, row) = parse_math_string<typename T::Scalar>(node[row][col].as<std::string>());
                    }
                }
            }
            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return matrix;
        }

        /// @brief Evaluates the node as a dynamic-size matrix, evaluating each element as an expression
        /// @tparam T The Eigen type
        /// @throws std::invalid_argument if the node has the wrong shape or an element cannot be evaluated
        template <typename T,
                  std::enable_if_t<((T::RowsAtCompileTime == Eigen::Dynamic)
                                    && (T::ColsAtCompileTime == Eigen::Dynamic))>* = nullptr>
        operator T() const {

            // value : [[a, b], [c, d]]
            const size_t rows = node.size();
            const size_t cols = node[0].size();

            // Check to see if the input is formatted as a matrix.
            // Count the columns on every row.
            for (const auto& row : node) {
                if (row.size() != cols) {
                    throw std::out_of_range(
                        fmt::format("Inconsistent number of cols in matrix (cols: {} vs {}).", row.size(), cols));
                }
            }

            T matrix(rows, cols);

            try {
                for (size_t row = 0; row < rows; row++) {
                    for (size_t col = 0; col < cols; col++) {
                        matrix(row, col) = parse_math_string<typename T::Scalar>(node[row][col].as<std::string>());
                    }
                }
            }
            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return matrix;
        }

        /// @brief Evaluates the node as a dynamic-size column vector, evaluating each element as an expression
        /// @tparam T The Eigen type
        /// @throws std::invalid_argument if the node has the wrong shape or an element cannot be evaluated
        template <
            typename T,
            std::enable_if_t<((T::RowsAtCompileTime == Eigen::Dynamic) && (T::ColsAtCompileTime == 1))>* = nullptr>
        operator T() const {

            // value : [[a, b], [c, d]]
            const size_t rows = node.size();
            const size_t cols = node[0].size();

            // Check to see if the input is formatted as a matrix.
            // Count the columns on every row.
            for (const auto& row : node) {
                if (row.size() != cols) {
                    throw std::out_of_range(
                        fmt::format("Inconsistent number of cols in matrix (cols: {} vs {}).", row.size(), cols));
                }
            }

            T matrix(rows, std::max(cols, static_cast<size_t>(1)));

            try {
                for (size_t i = 0; i < rows; i++) {
                    matrix(i) = parse_math_string<typename T::Scalar>(node[i].as<std::string>());
                }
            }
            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return matrix;
        }

        /// @brief Evaluates the node as a dynamic-size row vector, evaluating each element as an expression
        /// @tparam T The Eigen type
        /// @throws std::invalid_argument if the node has the wrong shape or an element cannot be evaluated
        template <
            typename T,
            std::enable_if_t<((T::RowsAtCompileTime == 1) && (T::ColsAtCompileTime == Eigen::Dynamic))>* = nullptr>
        operator T() const {

            // value : [[a, b], [c, d]]
            const size_t rows = node.size();
            const size_t cols = node[0].size();

            // Check to see if the input is formatted as a matrix.
            // Count the columns on every row.
            for (const auto& row : node) {
                if (row.size() != cols) {
                    throw std::out_of_range(
                        fmt::format("Inconsistent number of cols in matrix (cols: {} vs {}).", row.size(), cols));
                }
            }

            T matrix(cols, rows);

            try {
                for (size_t i = 0; i < rows; i++) {
                    matrix(i) = parse_math_string<typename T::Scalar>(node[i][0].as<std::string>());
                }
            }
            catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(fmt::format("Unable to convert node to arithmetic type.\n{}", ex.what()));
            }

            return matrix;
        }


    private:
        /// @brief The node holding the expression
        YAML::Node node;
    };

    /// @brief Evaluates each element of a YAML sequence as an expression
    /// @tparam T The element type of the result
    /// @tparam N The number of elements expected
    /// @tparam U The type each expression is evaluated as before converting to T
    /// @param config The YAML sequence
    /// @return The evaluated elements
    template <typename T, std::size_t N, typename U = T>
    inline std::array<T, N> resolve_expression(const YAML::Node& config) {
        std::array<T, N> result;
        size_t i = 0;
        for (auto& data : config.as<std::vector<Expression>>()) {
            result[i++] = static_cast<U>(data);
        }

        assert((fmt::format("We expected {} elements in the YAML file but {} were found", N, i), i == N));

        return result;
    }

    /// @brief Evaluates each element of a YAML sequence as an expression
    /// @tparam T The element type of the result
    /// @tparam U The type each expression is evaluated as before converting to T
    /// @param config The YAML sequence
    /// @return The evaluated elements
    template <typename T, typename U = T>
    inline std::vector<T> resolve_expression(const YAML::Node& config) {
        std::vector<T> result;
        for (auto& data : config.as<std::vector<Expression>>()) {
            result.emplace_back(static_cast<U>(data));
        }
        return result;
    }
}  // namespace utility::support

namespace YAML {

    /// @brief Lets yaml-cpp read nodes as expressions with node.as<Expression>()
    template <>
    struct convert<utility::support::Expression> {
        /// @brief Converts an expression to a YAML node
        /// @param rhs The expression
        /// @return The node
        static Node encode(const utility::support::Expression& rhs) {
            Node node;

            // Treat as a double
            node = rhs;

            return node;
        }

        /// @brief Wraps a YAML node as an expression
        /// @param node The node
        /// @param rhs The expression to fill in
        /// @return Always true; the node is only evaluated when the expression is converted
        static bool decode(const Node& node, utility::support::Expression& rhs) {
            rhs = utility::support::Expression(node);
            return true;
        }
    };

    /// @brief Lets yaml-cpp read and write fixed-size Eigen matrices of doubles
    /// @tparam Rows The number of rows
    /// @tparam Cols The number of columns
    template <int Rows, int Cols>
    struct convert<Eigen::Matrix<double, Rows, Cols>> {
        /// @brief Converts a matrix to a YAML sequence, or a sequence of rows if it has more than one column
        /// @param rhs The matrix
        /// @return The node
        static Node encode(const Eigen::Matrix<double, Rows, Cols>& rhs) {
            Node node;
            if (Cols == 1) {
                for (int i = 0; i < Rows; ++i) {
                    node.push_back(rhs(i, 0));
                }
            }
            else {
                for (int i = 0; i < Rows; ++i) {
                    Node row;
                    for (int j = 0; j < Cols; ++j) {
                        row.push_back(rhs(i, j));
                    }
                    node.push_back(row);
                }
            }
            return node;
        }

        /// @brief Reads a matrix from a YAML sequence, or a sequence of rows if it has more than one column
        /// @param node The node
        /// @param rhs The matrix to fill in
        /// @return False if the node has the wrong shape
        static bool decode(const Node& node, Eigen::Matrix<double, Rows, Cols>& rhs) {
            if (!node.IsSequence() || node.size() != Rows) {
                return false;
            }

            if (Cols == 1) {
                for (int i = 0; i < Rows; ++i) {
                    rhs(i, 0) = node[i].as<double>();
                }
            }
            else {
                for (int i = 0; i < Rows; ++i) {
                    if (!node[i].IsSequence() || node[i].size() != Cols) {
                        return false;
                    }
                    for (int j = 0; j < Cols; ++j) {
                        rhs(i, j) = node[i][j].as<double>();
                    }
                }
            }
            return true;
        }
    };

}  // namespace YAML

#endif
