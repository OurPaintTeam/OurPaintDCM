#ifndef OURPAINTDCM_HEADERS_FIGURES_CURVE2D_H
#define OURPAINTDCM_HEADERS_FIGURES_CURVE2D_H

#include "ID.h"
#include "core/BSpline.h"

namespace OurPaintDCM::Figures {

// Periodic curves store N controls without a duplicated tail and N+2*degree+1 knots.
struct Curve2D {
    unsigned degree = 0;
    std::vector<Utils::ID> pointIds;
    std::vector<double> weights;
    std::vector<double> knots;
    bool periodic = false;

    static void validateData(unsigned degree, std::size_t count,
        const std::vector<double>& weights, const std::vector<double>& knots, bool periodic);
    void validate() const { validateData(degree, pointIds.size(), weights, knots, periodic); }
    double firstParameter() const { return knots.at(degree); }
    double lastParameter() const { return knots.at(pointIds.size() + (periodic ? degree : 0)); }
    std::vector<double> numericalWeights() const;
    std::vector<RationalBSplineTerm> basis(double parameter) const;
};

}
#endif
