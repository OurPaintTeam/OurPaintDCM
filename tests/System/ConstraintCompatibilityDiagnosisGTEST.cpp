#include "ConstraintCompatibilityDiagnosis.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>

using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Utils;

namespace {

ConstraintLinearization snapshot(const Matrix<>& jacobian, const std::vector<double>& residuals = {}) {
    ConstraintLinearization result;
    result.jacobian = SparseMatrix<>(jacobian);
    result.residuals = Matrix<>(jacobian.rows_size(), 1);
    result.variables.resize(jacobian.cols_size());
    for (std::size_t row = 0; row < jacobian.rows_size(); ++row) {
        result.equations.push_back({100 + row, ID{10 + row}, 1});
        if (!residuals.empty()) result.residuals(row, 0) = residuals[row];
    }
    result.defined = true;
    return result;
}

ConstraintLinearization snapshot(std::initializer_list<std::initializer_list<double>> jacobian,
                                 const std::vector<double>& residuals = {}) {
    return snapshot(Matrix<>(jacobian), residuals);
}

void expectReconstruction(const ConstraintLinearization& input, const ConstraintCompatibilityDiagnosis& result) {
    ASSERT_TRUE(result.basis.rank);
    ASSERT_EQ(result.groups.size(), result.basis.dependentEquations.size());
    for (const auto& group : result.groups) {
        ASSERT_NE(group.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
        EXPECT_LE(group.relativeDependencyError, 1e-7);
        for (std::size_t coordinate = 0; coordinate < input.variables.size(); ++coordinate) {
            const long double expected = input.jacobian(group.dependentEquation, coordinate);
            long double reconstructed = 0, magnitude = std::abs(expected);
            for (const auto& term : group.independentTerms) {
                ASSERT_LT(term.equation, input.equations.size());
                const long double contribution = static_cast<long double>(term.coefficient) * input.jacobian(term.equation, coordinate);
                reconstructed += contribution;
                magnitude += std::abs(contribution);
            }
            if (magnitude != 0) EXPECT_NEAR(static_cast<double>((reconstructed - expected) / magnitude), 0, 1e-7);
            else EXPECT_EQ(reconstructed, expected);
        }
    }
}

TEST(ConstraintCompatibility, IndependentAndEmptySystemsHaveCompatibleLinearizations) {
    for (const auto& input : {snapshot({{1, 0, 1}, {0, 1, 1}}, {4, -7}), snapshot(Matrix<>(0, 3))}) {
        const auto result = diagnoseConstraintCompatibility(input);
        EXPECT_EQ(result.status, LinearizedCompatibility::COMPATIBLE);
        EXPECT_TRUE(result.groups.empty());
    }
}

TEST(ConstraintCompatibility, ProportionalAndTransitiveRowsReconstructInOriginalUnits) {
    const auto input = snapshot({{1, 0}, {2, 0}, {0, 1}, {3, -2}, {0, 0}}, {2, 4, -3, 12, 0});
    const auto result = diagnoseConstraintCompatibility(input);
    EXPECT_EQ(result.status, LinearizedCompatibility::COMPATIBLE);
    EXPECT_EQ(result.basis.rank, 2U);
    expectReconstruction(input, result);
}

TEST(ConstraintCompatibility, ZeroRankAndNoCoordinatesClassifyEachConstantEquationSeparately) {
    for (std::size_t coordinates : {0U, 3U}) {
        const auto input = snapshot(Matrix<>(3, coordinates), {0, 1, -2});
        const auto result = diagnoseConstraintCompatibility(input);
        ASSERT_EQ(result.groups.size(), 3U);
        EXPECT_EQ(result.basis.rank, 0U);
        EXPECT_EQ(result.groups[0].status, LinearizedCompatibility::COMPATIBLE);
        EXPECT_EQ(result.groups[1].status, LinearizedCompatibility::POTENTIAL_CONFLICT);
        EXPECT_EQ(result.groups[2].status, LinearizedCompatibility::POTENTIAL_CONFLICT);
        for (const auto& group : result.groups) EXPECT_TRUE(group.independentTerms.empty());
    }
}

TEST(ConstraintCompatibility, DisjointAndOverlappingConflictsAreNeverMerged) {
    for (const auto& input : {snapshot({{1, 0}, {1, 0}, {0, 1}, {0, 1}}, {0, 1, 0, 2}),
                             snapshot({{1}, {1}, {1}}, {0, 1, 2})}) {
        const auto result = diagnoseConstraintCompatibility(input);
        ASSERT_EQ(result.groups.size(), 2U);
        for (const auto& group : result.groups) {
            EXPECT_EQ(group.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
            EXPECT_EQ(group.requirementIds.size(), 2U);
            EXPECT_GT(group.normalizedCompatibilityError, 1);
        }
        expectReconstruction(input, result);
    }
}

TEST(ConstraintCompatibility, AllEquationOrdersPreserveDependenciesAndLinearConflict) {
    const Matrix<> jacobian{{1, 0}, {2, 0}, {0, 1}, {1, 1}, {0, 0}};
    const std::vector<double> residuals{1, 2, 3, 5, 0};
    std::vector<std::size_t> order{0, 1, 2, 3, 4};
    do {
        Matrix<> permuted(5, 2);
        std::vector<double> values(5);
        for (std::size_t row = 0; row < 5; ++row) {
            for (std::size_t column = 0; column < 2; ++column) permuted(row, column) = jacobian(order[row], column);
            values[row] = residuals[order[row]];
        }
        const auto input = snapshot(permuted, values);
        const auto result = diagnoseConstraintCompatibility(input);
        EXPECT_EQ(result.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
        expectReconstruction(input, result);
    } while (std::next_permutation(order.begin(), order.end()));
}

TEST(ConstraintCompatibility, EquationWeightsAndCoordinateScalesPreserveConclusions) {
    for (double rowScale : {1e-100, 1.0, 1e100}) {
        for (double coordinateScale : {1e-100, 1.0, 1e100}) {
            auto input = snapshot({{1, 1}, {1, 2}, {2, 3}}, {1, 2, 4});
            const std::vector<double> weights{rowScale, 1, 3 * rowScale};
            Matrix<> jacobian(3, 2);
            for (std::size_t row = 0; row < 3; ++row) {
                input.equations[row].weight = weights[row];
                input.residuals(row, 0) *= weights[row];
                jacobian(row, 0) = input.jacobian(row, 0) * weights[row];
                jacobian(row, 1) = input.jacobian(row, 1) * weights[row] * coordinateScale;
            }
            input.jacobian = SparseMatrix<>(jacobian);
            const auto result = diagnoseConstraintCompatibility(input);
            EXPECT_EQ(result.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
            expectReconstruction(input, result);
        }
    }
}

TEST(ConstraintCompatibility, ToleranceAccountsForResidualMagnitudeAndRequestedAccuracy) {
    EXPECT_EQ(diagnoseConstraintCompatibility(snapshot({{1}, {1}}, {1e12, 1e12 + 1})).status,
              LinearizedCompatibility::COMPATIBLE);
    const auto input = snapshot({{1}, {1}}, {0, 1e-4});
    EXPECT_EQ(diagnoseConstraintCompatibility(input).status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    ConstraintDiagnosticOptions options;
    options.absoluteResidualTolerance = 1e-3;
    EXPECT_EQ(diagnoseConstraintCompatibility(input, options).status, LinearizedCompatibility::COMPATIBLE);
}

TEST(ConstraintCompatibility, DisabledRowsAreExcludedAndImplicitRowsKeepTheirScalarIdentity) {
    auto input = snapshot({{1}, {1}, {0}}, {0, 1, 10});
    input.equations[2].weight = 0;
    for (auto& equation : input.equations) equation.requirementId.reset();
    const auto result = diagnoseConstraintCompatibility(input);
    ASSERT_EQ(result.groups.size(), 1U);
    EXPECT_LT(result.groups.front().dependentEquation, 2U);
    EXPECT_TRUE(result.groups.front().requirementIds.empty());
    EXPECT_EQ(result.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
}

TEST(ConstraintCompatibility, ConflictingLinearizationDoesNotClaimGlobalNonlinearInfeasibility) {
    // x=0, x+y^2-1=0 has solutions (0,+/-1), but a conflicting linearization at (0,0).
    EXPECT_EQ(diagnoseConstraintCompatibility(snapshot({{1, 0}, {1, 0}}, {0, -1})).status,
              LinearizedCompatibility::POTENTIAL_CONFLICT);
    EXPECT_EQ(diagnoseConstraintCompatibility(snapshot({{1, 0}, {1, 2}})).status,
              LinearizedCompatibility::COMPATIBLE);
}

TEST(ConstraintCompatibility, PoorlyConditionedBasisLeavesGroupsNumericallyUndefined) {
    const auto result = diagnoseConstraintCompatibility(snapshot({{1, 1, 1}, {1, 1 + 1e-7, 1},
                                                                 {1, 1, 1 + 1e-7}, {2, 2 + 1e-7, 2}}));
    ASSERT_EQ(result.basis.rank, 3U);
    EXPECT_EQ(result.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
    ASSERT_EQ(result.groups.size(), 1U);
    EXPECT_EQ(result.groups.front().status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
}

TEST(ConstraintCompatibility, SmallCoefficientIsRetainedWhenItCarriesResidualInformation) {
    for (double dependentResidual : {0.0, 1.0}) {
        const auto input = snapshot({{1, 0}, {0, 1}, {1, 1e-12}}, {0, 1e12, dependentResidual});
        const auto result = diagnoseConstraintCompatibility(input);
        ASSERT_EQ(result.groups.size(), 1U);
        EXPECT_EQ(result.groups.front().independentTerms.size(), 2U);
        EXPECT_EQ(result.status, dependentResidual == 1 ? LinearizedCompatibility::COMPATIBLE
                                                       : LinearizedCompatibility::POTENTIAL_CONFLICT);
        expectReconstruction(input, result);
    }
}

TEST(ConstraintCompatibility, NonFiniteInputAndUnrepresentableDependenciesRemainUndefined) {
    auto input = snapshot({{1}, {1}});
    input.residuals(0, 0) = std::numeric_limits<double>::infinity();
    const auto invalid = diagnoseConstraintCompatibility(input);
    EXPECT_FALSE(invalid.basis.rank);
    EXPECT_EQ(invalid.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
    EXPECT_EQ(diagnoseConstraintCompatibility(snapshot({{1e300, 1e-300}})).status,
              LinearizedCompatibility::NUMERICALLY_UNDEFINED);
    EXPECT_EQ(diagnoseConstraintCompatibility(snapshot({{1e-300}, {1e300}})).status,
              LinearizedCompatibility::NUMERICALLY_UNDEFINED);
}

TEST(ConstraintCompatibility, RejectsInvalidTolerancePolicies) {
    const auto input = snapshot({{1}});
    ConstraintDiagnosticOptions options;
    options.relativeRankTolerance = 0;
    EXPECT_THROW(diagnoseConstraintCompatibility(input, options), std::invalid_argument);
    options = {};
    options.absoluteResidualTolerance = -1;
    EXPECT_THROW(diagnoseConstraintCompatibility(input, options), std::invalid_argument);
    options = {};
    options.relativeCoefficientTolerance = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(diagnoseConstraintCompatibility(input, options), std::invalid_argument);
}

} // namespace
