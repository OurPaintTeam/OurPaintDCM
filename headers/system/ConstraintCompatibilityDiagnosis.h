#ifndef OURPAINTDCM_HEADERS_SYSTEM_CONSTRAINTCOMPATIBILITYDIAGNOSIS_H
#define OURPAINTDCM_HEADERS_SYSTEM_CONSTRAINTCOMPATIBILITYDIAGNOSIS_H

#include "ConstraintRankDiagnosis.h"
#include <limits>

namespace OurPaintDCM::System {

struct ConstraintDiagnosticOptions {
    double relativeRankTolerance = 1e-8;
    double relativeCoefficientTolerance = 1e-10;
    double absoluteResidualTolerance = 1e-6; // Per equation, before applying its binding weight.
    double relativeResidualTolerance = 1e-8;
    void validate() const;
};

enum class LinearizedCompatibility { COMPATIBLE, POTENTIAL_CONFLICT, NUMERICALLY_UNDEFINED };

struct ConstraintDependencyTerm {
    std::size_t equation;
    double coefficient;
};

struct ConstraintDependency {
    // All equation indices refer to the original snapshot; coefficients use its weighted units.
    std::size_t dependentEquation;
    std::vector<ConstraintDependencyTerm> independentTerms;
    std::vector<Utils::ID> requirementIds;
    LinearizedCompatibility status = LinearizedCompatibility::NUMERICALLY_UNDEFINED;
    double compatibilityError = std::numeric_limits<double>::quiet_NaN();
    double compatibilityTolerance = std::numeric_limits<double>::quiet_NaN();
    double normalizedCompatibilityError = std::numeric_limits<double>::quiet_NaN();
    double relativeDependencyError = std::numeric_limits<double>::quiet_NaN();
};

struct ConstraintCompatibilityDiagnosis {
    ConstraintRankDiagnosis basis;
    LinearizedCompatibility status = LinearizedCompatibility::NUMERICALLY_UNDEFINED;
    double reciprocalConditionBound = 0;
    std::vector<ConstraintDependency> groups;
};

/** Analyze J*dx=-F with one sparse QR of J^T and sequential triangular solves.
 * Each dependent equation gets its own basis-dependent group. Disabled rows are excluded.
 * Errors/tolerances use equilibrated units; coefficients use the input snapshot units.
 * A potential conflict concerns only this linearization, never global nonlinear feasibility.
 */
[[nodiscard]] ConstraintCompatibilityDiagnosis diagnoseConstraintCompatibility(
    const ConstraintLinearization& input, const ConstraintDiagnosticOptions& options = {});

} // namespace OurPaintDCM::System

#endif
