#ifndef OURPAINTDCM_SRC_SYSTEM_CONSTRAINTDEPENDENCYANALYSIS_H
#define OURPAINTDCM_SRC_SYSTEM_CONSTRAINTDEPENDENCYANALYSIS_H

#include "ConstraintCompatibilityDiagnosis.h"
#include "ConstraintRankAnalysis.h"
#include <cmath>

namespace OurPaintDCM::System::Detail {

class ConstraintDependencyAnalysis {
    struct Metrics {
        long double error = 0;
        long double tolerance = 0;
        double gradientError = 0;
        bool compatible() const { return std::abs(error) <= tolerance; }
    };

    const ConstraintLinearization& input;
    const ConstraintRankAnalysis& analysis;
    const ConstraintDiagnosticOptions& options;
    std::vector<long double> residuals, gradient;
    std::vector<double> columnNorms;
    double numericalRelative, gradientTolerance;

    static bool representable(long double value);
    Metrics measure(std::size_t row, const std::vector<double>& coefficients);
    bool reliable(const Metrics& metrics) const;
    void prune(std::size_t row, std::vector<double>& coefficients, Metrics& metrics);
    bool setTerms(ConstraintDependency& group, const std::vector<double>& coefficients) const;
    void setRequirementIds(ConstraintDependency& group) const;

public:
    ConstraintDependencyAnalysis(const ConstraintLinearization& input, const ConstraintRankAnalysis& analysis,
        const ConstraintDiagnosticOptions& options, double reciprocalCondition);
    ConstraintDependency group(std::size_t row, std::size_t factorColumn);
    ConstraintDependency group(std::size_t row, std::vector<double> coefficients);
};

} // namespace OurPaintDCM::System::Detail

#endif
