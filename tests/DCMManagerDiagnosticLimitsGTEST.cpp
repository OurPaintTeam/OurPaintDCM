#include "DCMManager.h"
#include "support/DiagnosticBenchmarkModel.h"
#include <gtest/gtest.h>
#include <concepts>

using namespace OurPaintDCM;
using namespace OurPaintDCM::Utils;
using namespace OurPaintDCM::System;

namespace {

using Solve = bool (DCMManager::*)(std::optional<ComponentID>, double);
using Query = std::vector<ComponentConstraintDiagnosis> (DCMManager::*)(std::optional<ComponentID>, const ConstraintDiagnosticOptions&) const;
static_assert(std::same_as<decltype(&DCMManager::solve), Solve>);
static_assert(std::same_as<decltype(&DCMManager::diagnoseConstraints), Query>);

TEST(DCMManagerDiagnosticLimits, GrowingStarFactorsStopWithoutChangingGeometryAndCanBeRetried) {
    DiagnosticBenchmark::Model model({DiagnosticBenchmark::Shape::STAR, 32});
    const auto geometry = model.manager.getAllFigures();
    EXPECT_THROW((void)model.manager.diagnoseConstraintsWithLimits({4096}), ConstraintDiagnosticLimitExceeded);
    for (const auto& figure : geometry) EXPECT_EQ(model.manager.getFigure(figure.id.value())->coords, figure.coords);
    const auto bounded = model.manager.diagnoseConstraintsWithLimits({1024 * 1024});
    const auto plain = model.manager.diagnoseConstraints();
    ASSERT_EQ(bounded.size(), 1U);
    EXPECT_EQ(bounded.front().compatibility.basis.rank, model.expectedRank());
    EXPECT_EQ(bounded.front().compatibility.basis.independentEquations, plain.front().compatibility.basis.independentEquations);
    EXPECT_EQ(bounded.front().compatibility.status, plain.front().compatibility.status);
}

TEST(DCMManagerDiagnosticLimits, CompletedGroupsKeepTheirOriginalLocationsAndConflictOrdering) {
    DiagnosticBenchmark::Model model({DiagnosticBenchmark::Shape::MULTIPLE_CONFLICTS, 32});
    const auto plain = model.manager.diagnoseConstraints().front();
    const auto bounded = model.manager.diagnoseConstraintsWithLimits({1024 * 1024}).front();
    EXPECT_EQ(bounded.componentId, plain.componentId);
    EXPECT_EQ(bounded.compatibility.basis.rank, plain.compatibility.basis.rank);
    EXPECT_EQ(bounded.compatibility.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    EXPECT_EQ(bounded.conflictOrder, plain.conflictOrder);
    ASSERT_EQ(bounded.compatibility.groups.size(), plain.compatibility.groups.size());
    for (std::size_t index = 0; index < bounded.compatibility.groups.size(); ++index) {
        EXPECT_EQ(bounded.compatibility.groups[index].requirementIds, plain.compatibility.groups[index].requirementIds);
        EXPECT_EQ(bounded.locations[index].figures, plain.locations[index].figures);
        EXPECT_EQ(bounded.locations[index].blockIndices, plain.locations[index].blockIndices);
        EXPECT_EQ(bounded.locations[index].complete, plain.locations[index].complete);
    }
}

TEST(DCMManagerDiagnosticLimits, ScopedQueriesAndBatchFailuresDoNotReturnPartialSuccess) {
    DCMManager manager;
    const auto free = manager.addFigure(FigureDescriptor::point(20, 20));
    const auto first = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto second = manager.addFigure(FigureDescriptor::point(3, 4));
    manager.addRequirement(RequirementDescriptor::pointPointDist(first, second, 5));
    auto previous = manager.diagnoseConstraints();
    EXPECT_THROW(previous = manager.diagnoseConstraintsWithLimits({0}), ConstraintDiagnosticLimitExceeded);
    EXPECT_EQ(previous.size(), 2U);
    for (auto mode : {SolveMode::GLOBAL, SolveMode::LOCAL, SolveMode::DRAG}) {
        manager.setSolveMode(mode);
        const auto scoped = manager.diagnoseConstraintsWithLimits({0}, manager.getComponentForFigure(free));
        ASSERT_EQ(scoped.size(), 1U);
        EXPECT_EQ(scoped.front().compatibility.basis.rank, 0U);
    }
}

TEST(DCMManagerDiagnosticLimits, ExhaustionDoesNotApplyFixesAndDoesNotDisableOrdinarySolves) {
    DCMManager manager;
    const auto first = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto second = manager.addFigure(FigureDescriptor::point(3, 4));
    manager.addRequirement(RequirementDescriptor::fixPoint(first));
    manager.addRequirement(RequirementDescriptor::pointPointDist(first, second, 5));
    manager.storage().get<Figures::Point2D>(first)->x() = 2;
    EXPECT_THROW((void)manager.diagnoseConstraintsWithLimits({0}), ConstraintDiagnosticLimitExceeded);
    EXPECT_EQ(manager.getFigure(first)->coords, (std::vector<double>{2, 0}));
    manager.setSolveMode(SolveMode::LOCAL);
    EXPECT_TRUE(manager.solve(manager.getComponentForFigure(first)));
    EXPECT_EQ(manager.getFigure(first)->coords, (std::vector<double>{0, 0}));
}

TEST(DCMManagerDiagnosticLimits, EmptyQueriesInvalidScopesAndInvalidOptionsKeepTheirOrdinaryContracts) {
    DCMManager manager;
    EXPECT_TRUE(manager.diagnoseConstraintsWithLimits({0}).empty());
    EXPECT_THROW((void)manager.diagnoseConstraintsWithLimits({0}, ComponentID{5000}), std::out_of_range);
    ConstraintDiagnosticOptions options;
    options.relativeRankTolerance = 0;
    EXPECT_THROW((void)manager.diagnoseConstraintsWithLimits({0}, std::nullopt, options), std::invalid_argument);
}

} // namespace
