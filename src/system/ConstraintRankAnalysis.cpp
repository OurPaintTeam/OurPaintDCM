#include "ConstraintRankAnalysis.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace OurPaintDCM::System::Detail {
namespace {

void validateRankTolerance(double tolerance) {
    if (!std::isfinite(tolerance) || tolerance <= 0 || tolerance >= 1)
        throw std::invalid_argument("Rank tolerance must be finite and between zero and one");
}

bool validLinearization(const ConstraintLinearization& input) {
    if (!input.defined || input.jacobian.rowMutableMode()
        || input.jacobian.rows_size() != input.equations.size()
        || input.jacobian.cols_size() != input.variables.size()
        || input.residuals.rows_size() != input.equations.size() || input.residuals.cols_size() != 1) return false;
    for (std::size_t row = 0; row < input.equations.size(); ++row)
        if (!std::isfinite(input.residuals(row, 0)) || !std::isfinite(input.equations[row].weight)) return false;
    for (double value : input.jacobian.valueData())
        if (!std::isfinite(value)) return false;
    return true;
}

bool normalizeColumn(SparseMatrix<>& matrix, std::size_t column, long double& equationScale) {
    const auto& outer = matrix.outerIndexData();
    auto& values = matrix.mutableValueData();
    double scale = 0;
    for (auto index = outer[column]; index < outer[column + 1]; ++index)
        scale = std::max(scale, std::abs(values[index]));
    if (scale == 0) return true;
    equationScale *= scale;
    for (auto index = outer[column]; index < outer[column + 1]; ++index) {
        const double value = values[index] / scale;
        if (values[index] != 0 && value == 0) return false;
        values[index] = value;
    }
    return true;
}

bool equilibrate(const ConstraintLinearization& input, ConstraintRankAnalysis& analysis) {
    analysis.transpose = input.jacobian.transpose();
    analysis.equationScales.assign(input.equations.size(), 1);
    auto& result = analysis.transpose;
    std::vector<double> coordinateScales(result.rows_size(), 0);
    const auto& outer = result.outerIndexData();
    const auto& inner = result.innerIndexData();
    auto& values = result.mutableValueData();
    for (std::size_t column = 0; column < result.cols_size(); ++column) {
        if (input.equations[column].weight == 0) {
            std::fill(values.begin() + outer[column], values.begin() + outer[column + 1], 0);
            continue;
        }
        if (!normalizeColumn(result, column, analysis.equationScales[column])) return false;
        for (auto index = outer[column]; index < outer[column + 1]; ++index)
            coordinateScales[inner[index]] = std::max(coordinateScales[inner[index]], std::abs(values[index]));
    }
    for (std::size_t column = 0; column < result.cols_size(); ++column) {
        for (auto index = outer[column]; index < outer[column + 1]; ++index)
            if (coordinateScales[inner[index]] != 0) values[index] /= coordinateScales[inner[index]];
        if (!normalizeColumn(result, column, analysis.equationScales[column])) return false;
    }
    result.prune();
    return true;
}

double largestColumnNorm(const SparseMatrix<>& matrix) {
    double largest = 0;
    for (std::size_t column = 0; column < matrix.cols_size(); ++column) {
        double norm = 0;
        for (SparseMatrix<>::InnerIterator it(matrix, column); it; ++it) norm = std::hypot(norm, it.value());
        largest = std::max(largest, norm);
    }
    return largest;
}

} // namespace

std::optional<ConstraintRankAnalysis> prepareConstraintRankAnalysis(const ConstraintLinearization& input) {
    ConstraintRankAnalysis result;
    if (!validLinearization(input) || !equilibrate(input, result)) return std::nullopt;
    result.columnNorm = largestColumnNorm(result.transpose);
    return result;
}

ConstraintRankAnalysis factorizeConstraintRankAnalysis(const ConstraintLinearization& input,
    std::optional<ConstraintRankAnalysis> prepared, double relativeTolerance,
    std::optional<std::size_t> maxFactorStorageBytes) {
    validateRankTolerance(relativeTolerance);
    if (!prepared) return {};
    auto result = std::move(*prepared);

    result.diagnosis.status = ConstraintRankDiagnosis::Status::DEFINED;
    result.diagnosis.rank = 0;
    if (result.columnNorm == 0) {
        for (std::size_t row = 0; row < input.equations.size(); ++row)
            if (input.equations[row].weight != 0) result.diagnosis.dependentEquations.push_back(row);
        return result;
    }

    result.qr = std::make_unique<SparseQR>(result.transpose);
    result.qr->setPivotThreshold(relativeTolerance * result.columnNorm);
    if (maxFactorStorageBytes) result.qr->qrRankRevealingWithStorageLimit(*maxFactorStorageBytes);
    else result.qr->qrRankRevealing();
    result.diagnosis.rank = result.qr->rank();
    for (std::size_t column = 0; column < result.qr->colsPermutation().size(); ++column) {
        const auto row = result.qr->colsPermutation()[column];
        if (input.equations[row].weight == 0) continue;
        auto& equations = column < *result.diagnosis.rank
            ? result.diagnosis.independentEquations : result.diagnosis.dependentEquations;
        equations.push_back(row);
    }
    return result;
}

ConstraintRankAnalysis analyzeConstraintRank(const ConstraintLinearization& input, double relativeTolerance) {
    validateRankTolerance(relativeTolerance);
    return factorizeConstraintRankAnalysis(input, prepareConstraintRankAnalysis(input), relativeTolerance);
}

} // namespace OurPaintDCM::System::Detail
