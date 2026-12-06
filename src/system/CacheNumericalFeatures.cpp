#include "CacheNumericalFeatures.h"
#include "decomposition/SparseQR.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>

namespace OurPaintDCM::System::MLFeatures {
namespace {
constexpr double missing = std::numeric_limits<double>::quiet_NaN();

void add(std::vector<float>& result, std::initializer_list<double> values) {
    for (double value : values)
        result.push_back(std::isfinite(value) ? std::copysign(std::log1p(std::abs(value)), value) : missing);
}

double maximum(const std::vector<double>& values) {
    return values.empty() ? 0 : *std::max_element(values.begin(), values.end());
}

double sum(const std::vector<double>& values) {
    return std::accumulate(values.begin(), values.end(), 0.0);
}

double norm(const std::vector<double>& values) {
    double squared = 0;
    for (double value : values) squared += value * value;
    return std::sqrt(squared);
}

void summary(std::vector<float>& result, const std::vector<double>& values, bool zeroFraction = false) {
    if (values.empty()) {
        add(result, {missing, missing, missing, missing});
        if (zeroFraction) add(result, {0});
        return;
    }
    const double mean = sum(values) / values.size();
    double variance = 0;
    for (double value : values) variance += (value - mean) * (value - mean);
    add(result, {*std::min_element(values.begin(), values.end()), maximum(values), mean,
        std::sqrt(variance / values.size())});
    if (zeroFraction) add(result, {double(std::count(values.begin(), values.end(), 0.0)) / values.size()});
}

void gram(std::vector<float>& result, const Rows& rows, std::size_t columns) {
    std::map<std::pair<std::size_t, std::size_t>, double> entries;
    std::size_t maxArity = 0;
    for (const auto& row : rows) {
        maxArity = std::max(maxArity, row.size());
        for (std::size_t i = 0; i < row.size(); ++i)
            for (std::size_t j = i; j < row.size(); ++j)
                entries[std::minmax(row[i].first, row[j].first)] += row[i].second * row[j].second;
    }
    std::vector<double> diagonal(columns), offsum(columns), correlations, relative(columns), lower(columns), total(columns);
    for (std::size_t i = 0; i < columns; ++i) diagonal[i] = entries[{i, i}];
    std::size_t offCount = 0;
    double offSquared = 0;
    for (const auto& [pair, value] : entries) {
        const auto [a, b] = pair;
        if (a == b || value == 0) continue;
        offsum[a] += std::abs(value); offsum[b] += std::abs(value);
        offSquared += 2 * value * value;
        offCount += 2;
        const double denominator = std::sqrt(diagonal[a] * diagonal[b]);
        if (denominator) correlations.push_back(std::min(1.0, std::abs(value) / denominator));
    }
    const double scale = maximum(diagonal);
    std::size_t dominant = 0;
    for (std::size_t i = 0; i < columns; ++i) {
        relative[i] = diagonal[i] > 0 ? offsum[i] / diagonal[i] : 0;
        lower[i] = scale ? (diagonal[i] - offsum[i]) / scale : 0;
        total[i] = diagonal[i] + offsum[i];
        dominant += diagonal[i] >= offsum[i];
    }
    const auto count = offCount + std::count_if(diagonal.begin(), diagonal.end(), [](double x) { return x != 0; });
    const auto fraction = [&](double threshold) {
        return correlations.empty() ? 0.0 : double(std::count_if(correlations.begin(), correlations.end(),
            [&](double x) { return x > threshold; })) / correlations.size();
    };
    const double diagonalNorm = norm(diagonal);
    add(result, {double(count), double(count) / std::max<std::size_t>(columns * columns, 1), double(offCount),
        std::sqrt(diagonalNorm * diagonalNorm + offSquared), maximum(total),
        columns ? double(dominant) / columns : 0, fraction(0.99), fraction(0.999), double(maxArity)});
    summary(result, relative); summary(result, lower); summary(result, correlations);
}

void appendLinearNumerical(std::vector<float>& result, const Rows& rows, std::size_t columns, const std::vector<double>& residual) {
    std::vector<double> rowDegree(rows.size()), columnDegree(columns), rowSquared(rows.size()), columnSquared(columns),
        rowL1(rows.size()), columnL1(columns), gradient(columns), residualAbs(residual.size());
    std::size_t nonzeros = 0;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        for (const auto& [column, value] : rows[i]) {
            if (value == 0) continue;
            ++nonzeros; ++rowDegree[i]; ++columnDegree[column];
            rowSquared[i] += value * value; columnSquared[column] += value * value;
            rowL1[i] += std::abs(value); columnL1[column] += std::abs(value);
            gradient[column] += value * residual[i];
        }
    }
    std::transform(residual.begin(), residual.end(), residualAbs.begin(), [](double x) { return std::abs(x); });
    std::vector<double> rowNorm(rows.size()), columnNorm(columns), gradientAbs(columns), alignment(columns);
    std::transform(rowSquared.begin(), rowSquared.end(), rowNorm.begin(), [](double x) { return std::sqrt(x); });
    const double residualNorm = norm(residual);
    for (std::size_t j = 0; j < columns; ++j) {
        columnNorm[j] = std::sqrt(columnSquared[j]); gradientAbs[j] = std::abs(gradient[j]);
        const double denominator = columnNorm[j] * residualNorm;
        alignment[j] = denominator > 0 ? gradientAbs[j] / denominator : 0;
    }
    add(result, {double(rows.size()), double(columns), double(nonzeros), double(nonzeros),
        double(nonzeros) / std::max<std::size_t>(rows.size() * columns, 1), double(rows.size()) / std::max<std::size_t>(columns, 1),
        double(rows.empty() || !columns), sum(residualAbs), residualNorm, maximum(residualAbs),
        std::sqrt(sum(columnSquared)), maximum(columnL1), maximum(rowL1), sum(gradientAbs), norm(gradient), maximum(gradientAbs)});
    summary(result, rowDegree, true);
    summary(result, columnDegree, true);
    summary(result, rowNorm, true);
    for (const auto* values : {&columnNorm, &columnSquared, &gradientAbs, &alignment, &residualAbs})
        summary(result, *values);
    double minPositive = std::numeric_limits<double>::infinity();
    for (double value : columnNorm) if (value > 0) minPositive = std::min(minPositive, value);
    const double maxNorm = maximum(columnNorm);
    add(result, {std::isfinite(minPositive) ? maxNorm / minPositive : missing,
        columns ? double(std::count_if(columnNorm.begin(), columnNorm.end(), [&](double x) { return x <= maxNorm * 1e-12; })) / columns : 0});
    gram(result, rows, columns);
}

std::vector<float> qrNumerical(const Rows& rows, std::size_t columns) {
    std::vector<Triplet<double>> entries;
    for (std::size_t row = 0; row < rows.size(); ++row)
        for (const auto& [column, value] : rows[row])
            if (value != 0) entries.emplace_back(row, column, value);
    std::size_t rank = 0, factorNonzeros = 0;
    double reciprocalCondition = 1;
    if (columns && !rows.empty()) {
        SparseMatrix<> matrix(rows.size(), columns);
        matrix.setFromTriplets(entries.begin(), entries.end());
        SparseQR factor(matrix);
        factor.qrRankRevealingWithStorageLimit(16 * 1024 * 1024);
        rank = factor.rank();
        factorNonzeros = factor.factorNonZeros();
        reciprocalCondition = factor.leadingBlockReciprocalConditionBound();
    }
    std::vector<float> result;
    add(result, {double(rank), double(columns - rank), double(rows.size() - rank),
        double(rank) / std::max<std::size_t>(columns, 1), double(rank) / std::max<std::size_t>(rows.size(), 1),
        double(rank) / std::max<std::size_t>(std::min(rows.size(), columns), 1),
        -std::log(std::max(reciprocalCondition, 1e-300)),
        double(factorNonzeros) / std::max<std::size_t>(entries.size(), 1)});
    return result;
}
}

void appendNumerical(std::vector<float>& result, const Rows& rows, std::size_t columns,
    const std::vector<double>& residual) {
    appendLinearNumerical(result, rows, columns, residual);
    const auto qr = qrNumerical(rows, columns);
    result.insert(result.end(), qr.begin(), qr.end());
}
}
