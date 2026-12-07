#include <rj_geometry/composite_shape.hpp>

namespace rj_geometry {

std::unique_ptr<CompositeShape> CompositeShape::clone() const {
    return std::unique_ptr<CompositeShape>(clone_impl());
}

CompositeShape* CompositeShape::clone_impl() const { return new CompositeShape(*this); }

CompositeShape::CompositeShape(const CompositeShape& other) : Shape(other) {
    for (const auto& subshape : other.subshapes_) {
        subshapes_.push_back(std::shared_ptr<Shape>(subshape->clone()));
    }
}

CompositeShape& CompositeShape::operator=(const CompositeShape& other) {
    if (this != &other) {
        CompositeShape copy(other);
        subshapes_.swap(copy.subshapes_);
    }
    return *this;
}

bool CompositeShape::contains_point(const Point& pt) const {
    for (const auto& subshape : subshapes_) {
        if (subshape->contains_point(pt)) {
            return true;
        }
    }
    return false;
}

bool CompositeShape::near_point(const Point& pt, float threshold) const {
    for (const auto& subshape : subshapes_) {
        if (subshape->near_point(pt, threshold)) {
            return true;
        }
    }
    return false;
}

bool CompositeShape::intersects_segment(const Segment& seg) const {
    for (const auto& subshape : subshapes_) {
        if (subshape->intersects_segment(seg)) {
            return true;
        }
    }
    return false;
}

bool CompositeShape::near_segment(const Segment& seg, float clearance) const {
    for (const auto& subshape : subshapes_) {
        if (subshape->near_segment(seg, clearance)) {
            return true;
        }
    }
    return false;
}

std::vector<Point> CompositeShape::get_segment_intersections(const Segment& seg) const {
    // A helper to aid in rejecting internal seams.
    // Most CompositeShape's will have overlap, which inflates intersection counts.
    constexpr double kMargin = 1e-6;
    const auto strictly_inside = [&](const Shape& shape, const Point& p) {
        return shape.contains_point(p + Point(kMargin, 0)) &&
               shape.contains_point(p - Point(kMargin, 0)) &&
               shape.contains_point(p + Point(0, kMargin)) &&
               shape.contains_point(p - Point(0, kMargin));
    };

    std::vector<Point> points;
    for (size_t i = 0; i < subshapes_.size(); ++i) {
        for (const Point& hit : subshapes_[i]->get_segment_intersections(seg)) {
            bool on_union_boundary = true;
            for (size_t j = 0; j < subshapes_.size() && on_union_boundary; ++j) {
                if (j != i && strictly_inside(*subshapes_[j], hit)) {
                    on_union_boundary = false;
                }
            }
            // Touching subshapes both report the point where they meet. Keep one copy.
            for (const Point& existing : points) {
                if (Point::nearly_equals(existing, hit)) {
                    on_union_boundary = false;
                    break;
                }
            }
            if (on_union_boundary) {
                points.push_back(hit);
            }
        }
    }
    return points;
}

void CompositeShape::add(const std::shared_ptr<Shape>& shape) {
    if (shape != nullptr) {
        subshapes_.push_back(shape);
    }
}

void CompositeShape::add(const CompositeShape& comp_shape) {
    for (const auto& shape : comp_shape.subshapes()) {
        add(shape);
    }
}

void CompositeShape::clear() { subshapes_.clear(); }

}  // namespace rj_geometry
