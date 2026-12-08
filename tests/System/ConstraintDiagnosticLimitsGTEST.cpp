#include "ConstraintDiagnosticLimits.h"
#include <gtest/gtest.h>
#include <concepts>

using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Utils;

namespace {

using CompatibilityQuery = ConstraintCompatibilityDiagnosis (*)(const ConstraintLinearization&, const ConstraintDiagnosticOptions&);
static_assert(std::same_as<decltype(&diagnoseConstraintCompatibility), CompatibilityQuery>);
static_assert(static_cast<int>(LinearizedCompatibility::COMPATIBLE) == 0);
static_assert(static_cast<int>(LinearizedCompatibility::POTENTIAL_CONFLICT) == 1);
static_assert(static_cast<int>(LinearizedCompatibility::NUMERICALLY_UNDEFINED) == 2);

ConstraintLinearization input(const Matrix<>& jacobian, const std::vector<double>& residuals) {
    ConstraintLinearization result;
    result.defined = true;
    result.jacobian = SparseMatrix<>(jacobian);
    result.variables.resize(jacobian.cols_size());
    result.residuals = Matrix<>(jacobian.rows_size(), 1);
    for (std::size_t row = 0; row < jacobian.rows_size(); ++row) {
        result.equations.push_back({row, ID{row + 1}, 1});
        result.residuals(row, 0) = residuals[row];
    }
    return result;
}

TEST(ConstraintDiagnosticLimits, ResourceExhaustionHasItsOwnExceptionAndLeavesUnlimitedQueriesAvailable) {
    const auto snapshot = input(Matrix<>{{1, 0}, {2, 0}, {0, 1}}, {0, 1, 0});
    EXPECT_THROW((void)diagnoseConstraintCompatibilityWithLimits(snapshot, {0}), ConstraintDiagnosticLimitExceeded);
    const auto result = diagnoseConstraintCompatibility(snapshot);
    EXPECT_EQ(result.basis.rank, 2U);
    EXPECT_EQ(result.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    EXPECT_EQ(snapshot.residuals(1, 0), 1);
}

TEST(ConstraintDiagnosticLimits, SufficientStoragePreservesTheBasisCoefficientsAndAllNumericalMetrics) {
    const auto snapshot = input(Matrix<>{{1, 0}, {2, 0}, {0, 1}}, {0, 1, 0});
    const auto plain = diagnoseConstraintCompatibility(snapshot);
    const auto bounded = diagnoseConstraintCompatibilityWithLimits(snapshot, {4096});
    EXPECT_EQ(bounded.basis.rank, plain.basis.rank);
    EXPECT_EQ(bounded.basis.independentEquations, plain.basis.independentEquations);
    EXPECT_EQ(bounded.basis.dependentEquations, plain.basis.dependentEquations);
    EXPECT_EQ(bounded.status, plain.status);
    EXPECT_DOUBLE_EQ(bounded.reciprocalConditionBound, plain.reciprocalConditionBound);
    ASSERT_EQ(bounded.groups.size(), plain.groups.size());
    for (std::size_t index = 0; index < plain.groups.size(); ++index) {
        const auto& first = bounded.groups[index];
        const auto& second = plain.groups[index];
        EXPECT_EQ(first.dependentEquation, second.dependentEquation);
        EXPECT_EQ(first.requirementIds, second.requirementIds);
        EXPECT_EQ(first.status, second.status);
        EXPECT_DOUBLE_EQ(first.compatibilityError, second.compatibilityError);
        EXPECT_DOUBLE_EQ(first.compatibilityTolerance, second.compatibilityTolerance);
        EXPECT_DOUBLE_EQ(first.normalizedCompatibilityError, second.normalizedCompatibilityError);
        EXPECT_DOUBLE_EQ(first.relativeDependencyError, second.relativeDependencyError);
        ASSERT_EQ(first.independentTerms.size(), second.independentTerms.size());
        for (std::size_t term = 0; term < first.independentTerms.size(); ++term) {
            EXPECT_EQ(first.independentTerms[term].equation, second.independentTerms[term].equation);
            EXPECT_DOUBLE_EQ(first.independentTerms[term].coefficient, second.independentTerms[term].coefficient);
        }
    }
}

TEST(ConstraintDiagnosticLimits, ZeroRankAndDisabledRowsDoNotRequireFactorEntryStorage) {
    const auto constants = input(Matrix<>(3, 0), {0, 1, 0});
    const auto result = diagnoseConstraintCompatibilityWithLimits(constants, {0});
    EXPECT_EQ(result.basis.rank, 0U);
    EXPECT_EQ(result.groups.size(), 3U);
    EXPECT_EQ(result.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    auto disabled = input(Matrix<>{{1, 0}, {0, 1}}, {1, 2});
    for (auto& equation : disabled.equations) equation.weight = 0;
    const auto ignored = diagnoseConstraintCompatibilityWithLimits(disabled, {0});
    EXPECT_EQ(ignored.basis.rank, 0U);
    EXPECT_TRUE(ignored.groups.empty());
    EXPECT_EQ(ignored.status, LinearizedCompatibility::COMPATIBLE);
}

TEST(ConstraintDiagnosticLimits, InvalidInputAndOptionsKeepTheirExistingMeanings) {
    auto snapshot = input(Matrix<>{{1, 0}, {0, 1}}, {0, 0});
    snapshot.defined = false;
    const auto result = diagnoseConstraintCompatibilityWithLimits(snapshot, {0});
    EXPECT_FALSE(result.basis.rank);
    EXPECT_EQ(result.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
    ConstraintDiagnosticOptions options;
    options.relativeRankTolerance = 0;
    EXPECT_THROW((void)diagnoseConstraintCompatibilityWithLimits(snapshot, {0}, options), std::invalid_argument);
}

TEST(ConstraintDiagnosticLimits, ExistingOptionsRemainAFourFieldAggregate) {
    const auto [rank, coefficient, absolute, relative] = ConstraintDiagnosticOptions{1e-7, 1e-9, 1e-5, 1e-6};
    EXPECT_DOUBLE_EQ(rank, 1e-7);
    EXPECT_DOUBLE_EQ(coefficient, 1e-9);
    EXPECT_DOUBLE_EQ(absolute, 1e-5);
    EXPECT_DOUBLE_EQ(relative, 1e-6);
}

} // namespace
