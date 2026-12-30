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

/**
 * @file FieldMap.hpp
 * @brief Defines a static map of known landmark positions on a RoboCup humanoid soccer field
 *
 * @section field_frame Field coordinate frame {f}
 * The field frame {f} is a right-handed frame with:
 *  - Origin at the centre of the field
 *  - +x axis directed along the long axis of the field
 *  - +y axis directed along the short axis of the field
 *  - +z axis normal to the field surface, pointing up out of the ground (right-handed frame);
 *    all landmarks in this file lie on the ground plane, so z = 0 for every landmark.
 *
 */

#ifndef MODULE_LOCALISATION_SRIF_FIELDMAP_HPP
#define MODULE_LOCALISATION_SRIF_FIELDMAP_HPP

#include <Eigen/Core>
#include <vector>

#include "message/support/FieldDescription.hpp"

namespace module::localisation::srif {

    /**
     * @brief Physical measurements of a RoboCup humanoid soccer field, in metres
     *
     * Names and defaults mirror FieldDescription.FieldDimensions (FieldDescription.proto).
     */
    struct FieldDimensions {
        // Values come from FieldDescription.yaml
        /// @brief Width of field lines
        double line_width = 0.0;
        /// @brief Touchline (sideline) length
        double field_length = 0.0;
        /// @brief Goal line (baseline) length
        double field_width = 0.0;
        /// @brief Distance behind the goal line to the back of the net
        double goal_depth = 0.0;
        /// @brief Distance between the inner edges of the goal posts
        double goal_width = 0.0;
        /// @brief Goal area (6-yard box) length, from the goal line
        double goal_area_length = 0.0;
        /// @brief Goal area (6-yard box) width
        double goal_area_width = 0.0;
        /// @brief Distance from the goal line to the penalty mark
        double penalty_mark_distance = 0.0;
        /// @brief Diameter of the centre circle
        double centre_circle_diameter = 0.0;
        /// @brief Penalty area (18-yard box) length, from the goal line
        double penalty_area_length = 0.0;
        /// @brief Penalty area (18-yard box) width
        double penalty_area_width = 0.0;
        /// @brief Diameter of a (circular) goal post
        double goalpost_width = 0.0;
        /// @brief Minimum width of the border strip around the field
        double border_strip_min_width = 0.0;
    };

    /**
     * @brief FieldDimensions from a NUbots FieldDescription message.
     *
     * Fields the map does not use (goalpost cross-section, crossbar, net, etc.) are ignored.
     */
    FieldDimensions field_dimensions(const message::support::FieldDescription& fd);

    /**
     * @brief Classification of a field landmark
     */
    enum class LandmarkType { L_INTERSECTION, T_INTERSECTION, X_INTERSECTION, GOAL_POST };

    /**
     * @brief A static map of known field landmark positions in the field frame {f}
     *
     * See @ref field_frame "the file-level documentation" for the field frame convention.
     */
    class FieldMap {
    public:
        /**
         * @brief Construct the field map from a set of field dimensions
         * @param dims Field dimensions to build the landmark map from (see srif::field_dimensions)
         */
        explicit FieldMap(const FieldDimensions& dims);

        /**
         * @brief A painted line segment on the field (centreline coordinates, ground plane)
         */
        struct LineSegment {
            /// @brief Segment start (x, y) in {f}
            Eigen::Vector2d a = Eigen::Vector2d::Zero();
            /// @brief Segment end (x, y) in {f}
            Eigen::Vector2d b = Eigen::Vector2d::Zero();
        };

        /**
         * @brief A painted circle on the field (centreline coordinates, ground plane)
         */
        struct Circle {
            /// @brief Circle centre (x, y) in {f}
            Eigen::Vector2d centre = Eigen::Vector2d::Zero();
            /// @brief Circle radius
            double radius = 0.0;
        };

        /**
         * @brief Get all known landmark positions of a given type
         * @param type Landmark type to retrieve
         * @return Landmark positions rLFf (landmark relative to field origin, expressed in the
         *         field frame {f}), each with z = 0 (ground plane)
         */
        [[nodiscard]] const std::vector<Eigen::Vector3d>& landmarks(LandmarkType type) const;

        /**
         * @brief Squared distance from a ground-plane point to the nearest painted line.
         *
         * Analytic minimum over all segments and circles; squared so it is smooth through zero.
         *
         * @param p Point (x, y) in the field frame {f}
         * @return Squared distance to the nearest line centreline [m^2]
         */
        template <typename Scalar>
        Scalar distance_squared_to_nearest_line(const Eigen::Vector2<Scalar>& p) const {
            using std::sqrt;
            Scalar best = Scalar(1e12);
            for (const LineSegment& seg : line_segments_) {
                const Eigen::Vector2<Scalar> a  = seg.a.cast<Scalar>();
                const Eigen::Vector2<Scalar> ab = (seg.b - seg.a).cast<Scalar>();
                const double len2               = (seg.b - seg.a).squaredNorm();
                Scalar t                        = (p - a).dot(ab) / Scalar(len2);
                if (t < Scalar(0))
                    t = Scalar(0);
                if (t > Scalar(1))
                    t = Scalar(1);
                Scalar d2 = (p - (a + t * ab)).squaredNorm();
                if (d2 < best)
                    best = d2;
            }
            for (const Circle& c : line_circles_) {
                const Eigen::Vector2<Scalar> pc = p - c.centre.cast<Scalar>();
                Scalar n2                       = pc.squaredNorm();
                if (n2 < Scalar(1e-12))
                    n2 = Scalar(1e-12);  // Guard sqrt at the circle centre
                Scalar n  = sqrt(n2);
                Scalar d  = n - Scalar(c.radius);
                Scalar d2 = d * d;
                if (d2 < best)
                    best = d2;
            }
            return best;
        }

        /// @brief Field dimensions used to build this map
        FieldDimensions dims;

    private:
        /// @brief Populate the landmarks and line primitives from #dims
        void build();

        /// @brief L-intersection landmarks rLFf
        std::vector<Eigen::Vector3d> landmarks_l_;
        /// @brief T-intersection landmarks rLFf
        std::vector<Eigen::Vector3d> landmarks_t_;
        /// @brief X-intersection landmarks rLFf
        std::vector<Eigen::Vector3d> landmarks_x_;
        /// @brief Goal post landmarks rLFf
        std::vector<Eigen::Vector3d> landmarks_goal_post_;
        /// @brief Painted line segments
        std::vector<LineSegment> line_segments_;
        /// @brief Painted circles
        std::vector<Circle> line_circles_;
    };
}  // namespace module::localisation::srif

#endif  // MODULE_LOCALISATION_SRIF_FIELDMAP_HPP
