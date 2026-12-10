#include "Curve2D.h"
#include "NumericValidation.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace OurPaintDCM::Figures {
namespace {
std::vector<double> expandedWeights(const std::vector<double>& weights, unsigned degree, bool periodic) {
    auto result = weights;
    if (periodic) result.insert(result.end(), weights.begin(), weights.begin() + degree);
    return result;
}
}

void Curve2D::validateData(unsigned degree, std::size_t count,
    const std::vector<double>& weights, const std::vector<double>& knots, bool periodic) {
    if (degree == 0 || count <= degree || weights.size() != count ||
        knots.size() != count + std::size_t(degree) * (periodic ? 2 : 1) + 1)
        throw std::invalid_argument("Invalid curve degree, control count, weights or knot count");
    validateRationalBSpline(degree, knots, expandedWeights(weights, degree, periodic));
    const double period = knots[count + (periodic ? degree : 0)] - knots[degree];
    std::size_t multiplicity = 0;
    for (std::size_t i = 0; i < knots.size(); ++i) {
        multiplicity = i && knots[i] == knots[i - 1] ? multiplicity + 1 : 1;
        const bool end = !periodic && (knots[i] == knots.front() || knots[i] == knots.back());
        if (multiplicity > std::size_t(degree) + end)
            throw std::invalid_argument("Curve knot multiplicity exceeds its degree");
    }
    if (periodic) {
        for (std::size_t i = 0; i + count < knots.size(); ++i) {
            const double tolerance = 64 * std::numeric_limits<double>::epsilon() *
                std::max({1.0, std::abs(knots[i]), std::abs(knots[i + count]), period});
            if (std::abs((knots[i + count] - knots[i]) - period) > tolerance)
                throw std::invalid_argument("Periodic curve knots must repeat by the period");
        }
    }
}

std::vector<double> Curve2D::numericalWeights() const { return expandedWeights(weights, degree, periodic); }

std::vector<RationalBSplineTerm> Curve2D::basis(double parameter) const {
    Utils::requireFinite(parameter);
    const double first = firstParameter(), last = lastParameter();
    if (periodic) {
        const double period = last - first;
        double origin = std::fmod(first, period);
        parameter = std::fmod(parameter, period);
        if (origin < 0) origin += period;
        if (parameter < 0) parameter += period;
        parameter -= origin;
        if (parameter < 0) parameter += period;
        parameter += first;
        if (parameter >= last) parameter = first;
    }
    auto result = rationalBSplineBasis(degree, knots, numericalWeights(), parameter);
    for (auto& term : result) term.index %= pointIds.size();
    return result;
}

}
