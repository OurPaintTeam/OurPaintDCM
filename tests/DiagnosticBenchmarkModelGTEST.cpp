#include "support/DiagnosticBenchmarkModel.h"
#include <gtest/gtest.h>

using namespace DiagnosticBenchmark;
using namespace OurPaintDCM::System;

namespace {

TEST(DiagnosticBenchmarkModel, EveryShapeHasTheRequestedEquationsAndOneConnectedComponent) {
    for (auto shape : shapes) {
        SCOPED_TRACE(name(shape));
        Model model({shape, 32});
        EXPECT_EQ(model.manager.requirementCount(), 32U);
        EXPECT_EQ(model.manager.getComponentCount(), 1U);
        const auto input = model.manager.getRequirementSystem().linearizeConstraints();
        ASSERT_TRUE(input.defined);
        EXPECT_EQ(input.equations.size(), 32U);
        for (const auto& equation : input.equations) EXPECT_EQ(equation.figureIds.size(), 2U);
    }
}

TEST(DiagnosticBenchmarkModel, KnownRanksAndIndependentConflictsMatchTheGeneratedGeometry) {
    for (auto shape : shapes) {
        SCOPED_TRACE(name(shape));
        Model model({shape, 32});
        const auto report = model.manager.diagnoseConstraints().front();
        ASSERT_EQ(report.compatibility.basis.rank, model.expectedRank());
        EXPECT_EQ(report.compatibility.groups.size(), 32 - model.expectedRank());
        EXPECT_EQ(report.conflictOrder.size(), model.expectedConflicts());
        for (const auto& location : report.locations) EXPECT_TRUE(location.complete);
    }
}

TEST(DiagnosticBenchmarkModel, OnlyIntendedConflictingRowsHaveNonZeroResiduals) {
    for (auto shape : shapes) {
        SCOPED_TRACE(name(shape));
        Model model({shape, 32});
        const auto input = model.manager.getRequirementSystem().linearizeConstraints();
        std::size_t nonZero = 0;
        for (std::size_t row = 0; row < input.equations.size(); ++row)
            nonZero += std::abs(input.residuals(row, 0)) > 1e-10;
        EXPECT_EQ(nonZero, model.expectedConflicts());
    }
}

} // namespace
