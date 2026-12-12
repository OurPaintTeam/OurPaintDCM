#ifndef OURPAINTDCM_HEADERS_FIGURES_ELLIPSE2D_H
#define OURPAINTDCM_HEADERS_FIGURES_ELLIPSE2D_H

#include "Point2D.h"
#include "NumericValidation.h"

namespace OurPaintDCM::Figures {

// Local semiaxes keep their identities when their lengths cross.
struct Ellipse2D {
    Point2D* center;
    double radiusX, radiusY, angle;

    Ellipse2D(Point2D* center, double rx, double ry, double radians = 0)
        : center(center), radiusX(rx), radiusY(ry), angle(radians) {
        if (!center) throw std::invalid_argument("Ellipse center must not be null");
        center->validate();
        Utils::requirePositiveRadius(rx);
        Utils::requirePositiveRadius(ry);
        Utils::requireFinite(radians);
    }
};

} // namespace OurPaintDCM::Figures
#endif
