#ifndef OURPAINTDCM_INTERNAL_GEOMETRYSOLVESTATE_H
#define OURPAINTDCM_INTERNAL_GEOMETRYSOLVESTATE_H

#include <cmath>
#include <vector>
#include "GeometryStorage.h"

namespace OurPaintDCM::Internal {

class GeometrySolveState {
    struct Value {
        double* variable;
        double  original;
        bool    radius;
    };
    std::vector<Value> _values;
    bool               _accepted = false;

   public:
    void saveParameters(const auto& parameters) {
        for (const auto& [id, parameter] : parameters)
            if (parameter) _values.push_back({parameter.get(), *parameter, false});
    }
    void savePoint(OurPaintDCM::Figures::Point2D& point) {
        _values.push_back({point.ptrX(), point.x(), false});
        _values.push_back({point.ptrY(), point.y(), false});
    }
    void saveCircle(OurPaintDCM::Figures::Circle2D& circle) {
        _values.push_back({circle.ptrRadius(), circle.radius, true});
    }
    void saveEllipse(Figures::Ellipse2D& ellipse) {
        _values.push_back({&ellipse.radiusX, ellipse.radiusX, true});
        _values.push_back({&ellipse.radiusY, ellipse.radiusY, true});
        _values.push_back({&ellipse.angle, ellipse.angle, false});
    }
    bool valid() const noexcept {
        for (const auto& value : _values) {
            if (!std::isfinite(*value.variable) || (value.radius && *value.variable <= 0.0)) {
                return false;
            }
        }
        return true;
    }
    void accept() noexcept { _accepted = true; }

    void restore() const noexcept {
        for (const auto& value : _values) {
            *value.variable = value.original;
        }
    }

    ~GeometrySolveState() {
        if (!_accepted) {
            restore();
        }
    }
};

inline void saveGeometry(GeometrySolveState& state, OurPaintDCM::Figures::GeometryStorage& storage) {
    for (const auto& ref : storage.pointsWithIds())
        state.savePoint(*storage.get<OurPaintDCM::Figures::Point2D>(ref.id));
    for (const auto& ref : storage.ellipsesWithIds())
        state.saveEllipse(*storage.get<Figures::Ellipse2D>(ref.id));
    for (const auto& ref : storage.circlesWithIds())
        state.saveCircle(*storage.get<OurPaintDCM::Figures::Circle2D>(ref.id));
}

}  // namespace OurPaintDCM::Internal

#endif
