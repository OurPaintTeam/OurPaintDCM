#include "ConstraintCompatibilityDiagnosis.h"
#include "ConstraintRankAnalysis.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace OurPaintDCM::System {

void ConstraintDiagnosticOptions::validate() const {
    for (double value : {relativeCoefficientTolerance, absoluteResidualTolerance, relativeResidualTolerance})
        if (!std::isfinite(value) || value < 0) throw std::invalid_argument("Diagnostic tolerances must be finite and non-negative");
    if (relativeCoefficientTolerance >= 1 || relativeResidualTolerance >= 1)
        throw std::invalid_argument("Relative diagnostic tolerances must be less than one");
    if (!std::isfinite(relativeRankTolerance) || relativeRankTolerance <= 0 || relativeRankTolerance >= 1)
        throw std::invalid_argument("Rank tolerance must be finite and between zero and one");
}

namespace {

bool representable(long double value) {
    const double converted = static_cast<double>(value);
    return std::isfinite(converted) && (value == 0 || converted != 0);
}

struct DependencyMetrics {
    long double error = 0;
    long double tolerance = 0;
    double gradientError = 0;
    bool compatible() const { return std::abs(error) <= tolerance; }
};

class DependencyAnalyzer {
    const ConstraintLinearization& input;
    const Detail::ConstraintRankAnalysis& analysis;
    const ConstraintDiagnosticOptions& options;
    std::vector<long double> residuals, gradient;
    std::vector<double> columnNorms;
    double numericalRelative, gradientTolerance;

    DependencyMetrics measure(std::size_t row, const std::vector<double>& coefficients) {
        std::fill(gradient.begin(), gradient.end(), 0);
        for (SparseMatrix<>::InnerIterator it(analysis.transpose, row); it; ++it) gradient[it.row()] = it.value();
        DependencyMetrics result;
        result.error = residuals[row];
        long double residualMagnitude = std::abs(residuals[row]);
        long double absoluteBudget = std::abs(input.equations[row].weight) / analysis.equationScales[row];
        long double gradientMagnitude = columnNorms[row];
        for (std::size_t index = 0; index < coefficients.size(); ++index) {
            if (coefficients[index] == 0) continue;
            const auto basis = analysis.diagnosis.independentEquations[index];
            const long double coefficient = coefficients[index];
            result.error -= coefficient * residuals[basis];
            residualMagnitude += std::abs(coefficient * residuals[basis]);
            absoluteBudget += std::abs(coefficient * input.equations[basis].weight) / analysis.equationScales[basis];
            gradientMagnitude += std::abs(coefficient) * columnNorms[basis];
            for (SparseMatrix<>::InnerIterator it(analysis.transpose, basis); it; ++it)
                gradient[it.row()] -= coefficient * it.value();
        }
        long double errorNorm = 0;
        for (long double value : gradient) errorNorm = std::max(errorNorm, std::abs(value));
        result.gradientError = gradientMagnitude == 0 ? 0 : static_cast<double>(errorNorm / gradientMagnitude);
        result.tolerance = options.absoluteResidualTolerance * absoluteBudget
            + (options.relativeResidualTolerance + numericalRelative + result.gradientError) * residualMagnitude;
        return result;
    }

    bool reliable(const DependencyMetrics& metrics) const {
        return std::isfinite(numericalRelative) && numericalRelative < 1
            && std::isfinite(metrics.gradientError) && metrics.gradientError <= gradientTolerance
            && representable(metrics.error) && representable(metrics.tolerance);
    }

    void prune(std::size_t row, std::vector<double>& coefficients, DependencyMetrics& metrics) {
        double largest = 1;
        for (double coefficient : coefficients) largest = std::max(largest, std::abs(coefficient));
        auto candidate = coefficients;
        for (double& coefficient : candidate)
            if (std::abs(coefficient) <= options.relativeCoefficientTolerance * largest) coefficient = 0;
        if (candidate == coefficients) return;
        const auto filtered = measure(row, candidate);
        if (!reliable(filtered) || std::abs(filtered.error - metrics.error) > metrics.tolerance
            || filtered.compatible() != metrics.compatible()) return;
        coefficients = std::move(candidate);
        metrics = filtered;
    }

    bool setTerms(ConstraintDependency& group, const std::vector<double>& coefficients) const {
        for (std::size_t index = 0; index < coefficients.size(); ++index) {
            if (coefficients[index] == 0) continue;
            const auto basis = analysis.diagnosis.independentEquations[index];
            const long double coefficient = coefficients[index] * analysis.equationScales[group.dependentEquation]
                / analysis.equationScales[basis];
            if (!representable(coefficient)) return false;
            group.independentTerms.push_back({basis, static_cast<double>(coefficient)});
        }
        return true;
    }

    void setRequirementIds(ConstraintDependency& group) const {
        const auto append = [&](std::size_t row) {
            if (const auto id = input.equations[row].requirementId) group.requirementIds.push_back(*id);
        };
        append(group.dependentEquation);
        for (const auto& term : group.independentTerms) append(term.equation);
        std::ranges::sort(group.requirementIds);
        group.requirementIds.erase(std::unique(group.requirementIds.begin(), group.requirementIds.end()), group.requirementIds.end());
    }

public:
    DependencyAnalyzer(const ConstraintLinearization& input, const Detail::ConstraintRankAnalysis& analysis,
                       const ConstraintDiagnosticOptions& options, double reciprocalCondition)
        : input(input), analysis(analysis), options(options), residuals(input.equations.size()),
          gradient(input.variables.size()), columnNorms(input.equations.size(), 0) {
        const double rounding = std::numeric_limits<double>::epsilon() * (input.variables.size() + *analysis.diagnosis.rank + 1);
        gradientTolerance = options.relativeRankTolerance * analysis.columnNorm + rounding;
        numericalRelative = reciprocalCondition > 0 ? gradientTolerance / reciprocalCondition
            : std::numeric_limits<double>::infinity();
        for (std::size_t row = 0; row < input.equations.size(); ++row) {
            residuals[row] = input.residuals(row, 0) / analysis.equationScales[row];
            for (SparseMatrix<>::InnerIterator it(analysis.transpose, row); it; ++it)
                columnNorms[row] = std::max(columnNorms[row], std::abs(it.value()));
        }
    }

    ConstraintDependency group(std::size_t row, std::size_t factorColumn) {
        ConstraintDependency result;
        result.dependentEquation = row;
        try {
            auto coefficients = analysis.qr ? analysis.qr->columnDependency(factorColumn) : std::vector<double>{};
            auto metrics = measure(row, coefficients);
            result.relativeDependencyError = metrics.gradientError;
            if (reliable(metrics)) {
                prune(row, coefficients, metrics);
                if (setTerms(result, coefficients)) {
                    result.compatibilityError = static_cast<double>(metrics.error);
                    result.compatibilityTolerance = static_cast<double>(metrics.tolerance);
                    result.normalizedCompatibilityError = metrics.tolerance == 0 ? 0
                        : static_cast<double>(std::abs(metrics.error) / metrics.tolerance);
                    result.relativeDependencyError = metrics.gradientError;
                    result.status = metrics.compatible() ? LinearizedCompatibility::COMPATIBLE
                        : LinearizedCompatibility::POTENTIAL_CONFLICT;
                } else result.independentTerms.clear();
            }
        } catch (const std::runtime_error&) {
            // Invalid triangular numerics leave this group explicitly undetermined.
        }
        setRequirementIds(result);
        return result;
    }
};

} // namespace

ConstraintCompatibilityDiagnosis diagnoseConstraintCompatibility(
    const ConstraintLinearization& input, const ConstraintDiagnosticOptions& options) {
    options.validate();
    auto analysis = Detail::analyzeConstraintRank(input, options.relativeRankTolerance);
    ConstraintCompatibilityDiagnosis result;
    result.basis = analysis.diagnosis;
    if (!result.basis.rank) return result;
    result.reciprocalConditionBound = analysis.qr ? analysis.qr->leadingBlockReciprocalConditionBound() : 1;
    DependencyAnalyzer analyzer(input, analysis, options, result.reciprocalConditionBound);
    if (analysis.qr) {
        const auto& permutation = analysis.qr->colsPermutation();
        for (std::size_t column = *result.basis.rank; column < permutation.size(); ++column)
            if (input.equations[permutation[column]].weight != 0)
                result.groups.push_back(analyzer.group(permutation[column], column));
    } else {
        for (auto row : result.basis.dependentEquations) result.groups.push_back(analyzer.group(row, 0));
    }
    result.status = LinearizedCompatibility::COMPATIBLE;
    for (const auto& group : result.groups) {
        if (group.status == LinearizedCompatibility::NUMERICALLY_UNDEFINED) {
            result.status = group.status;
            break;
        }
        if (group.status == LinearizedCompatibility::POTENTIAL_CONFLICT) result.status = group.status;
    }
    return result;
}

} // namespace OurPaintDCM::System
