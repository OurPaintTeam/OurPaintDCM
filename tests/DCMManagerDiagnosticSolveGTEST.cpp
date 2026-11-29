#include "DCMManager.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>

using namespace OurPaintDCM;
using namespace OurPaintDCM::Utils;
using namespace OurPaintDCM::System;

namespace {

constexpr SolverType solvers[]{SolverType::LEVENBERG_MARQUARDT, SolverType::DOGLEG,
    SolverType::GAUSS_NEWTON, SolverType::NEWTON};

struct DistancePair {
    ID first, second;
};

DistancePair addPair(DCMManager& manager, double firstLength, double secondLength, double offset = 0) {
    const auto first = manager.addFigure(FigureDescriptor::point(offset, 0));
    const auto second = manager.addFigure(FigureDescriptor::point(offset + 3, 4));
    manager.addRequirement(RequirementDescriptor::fixPoint(first));
    manager.addRequirement(RequirementDescriptor::pointPointDist(first, second, firstLength));
    manager.addRequirement(RequirementDescriptor::pointPointDist(first, second, secondLength));
    return {first, second};
}

void expectSameGeometry(const DCMManager& first, const DCMManager& second) {
    for (const auto& figure : first.getAllFigures()) {
        const auto other = second.getFigure(figure.id.value());
        ASSERT_TRUE(other);
        ASSERT_EQ(figure.coords.size(), other->coords.size());
        for (std::size_t coordinate = 0; coordinate < figure.coords.size(); ++coordinate)
            EXPECT_NEAR(figure.coords[coordinate], other->coords[coordinate], 1e-8);
        EXPECT_EQ(figure.radius, other->radius);
    }
}

TEST(DCMManagerDiagnosticSolve, AcceptedSolutionsRetainRedundancyAndMatchOrdinarySolves) {
    for (auto solver : solvers) {
        for (auto mode : {SolveMode::GLOBAL, SolveMode::LOCAL, SolveMode::DRAG}) {
            SCOPED_TRACE(static_cast<int>(solver));
            SCOPED_TRACE(static_cast<int>(mode));
            DCMManager manager, ordinary;
            const auto pair = addPair(manager, 7, 7);
            manager.setSolveMode(mode);
            ordinary.restoreSnapshot(manager.snapshot());
            manager.setSolver(solver);
            ordinary.setSolver(solver);
            ASSERT_TRUE(ordinary.solve(ordinary.getComponentForFigure(pair.first)));
            const auto result = manager.solveWithDiagnosis(manager.getComponentForFigure(pair.first));
            EXPECT_TRUE(result.constraintsSatisfied);
            ASSERT_EQ(result.components.size(), 1U);
            const auto& report = result.components.front();
            EXPECT_EQ(report.compatibility.status, LinearizedCompatibility::COMPATIBLE);
            ASSERT_EQ(report.compatibility.groups.size(), 1U);
            EXPECT_TRUE(report.locations.front().complete);
            EXPECT_TRUE(report.conflictOrder.empty());
            const auto a = manager.getFigure(pair.first).value();
            const auto b = manager.getFigure(pair.second).value();
            EXPECT_NEAR(std::hypot(*a.x - *b.x, *a.y - *b.y), 7, 1e-6);
            expectSameGeometry(manager, ordinary);
        }
    }
}

TEST(DCMManagerDiagnosticSolve, UnsatisfiedSolutionsKeepNumericalConflictsAndOrdinaryGeometry) {
    for (auto solver : solvers) {
        SCOPED_TRACE(static_cast<int>(solver));
        DCMManager manager, ordinary;
        const auto pair = addPair(manager, 5, 7);
        manager.setSolveMode(SolveMode::LOCAL);
        ordinary.restoreSnapshot(manager.snapshot());
        manager.setSolver(solver);
        ordinary.setSolver(solver);
        EXPECT_FALSE(ordinary.solve(ordinary.getComponentForFigure(pair.first)));
        const auto result = manager.solveWithDiagnosis(manager.getComponentForFigure(pair.first));
        EXPECT_FALSE(result.constraintsSatisfied);
        ASSERT_EQ(result.components.size(), 1U);
        const auto& report = result.components.front();
        EXPECT_EQ(report.compatibility.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
        ASSERT_EQ(report.conflictOrder.size(), 1U);
        EXPECT_TRUE(report.locations[report.conflictOrder.front()].complete);
        expectSameGeometry(manager, ordinary);
    }
}

TEST(DCMManagerDiagnosticSolve, UndefinedFailuresDoNotBecomeClaimsOfConflictingConstraints) {
    for (auto solver : solvers) {
        SCOPED_TRACE(static_cast<int>(solver));
        DCMManager manager;
        const auto line = manager.addFigure(FigureDescriptor::line(0, 0, 2, 0));
        manager.addRequirement(RequirementDescriptor::horizontal(line));
        const auto endpoint = manager.getFigure(line)->pointIds[1];
        manager.storage().get<Figures::Point2D>(endpoint)->x() = 0;
        manager.setSolver(solver);
        const auto result = manager.solveWithDiagnosis();
        EXPECT_FALSE(result.constraintsSatisfied);
        ASSERT_EQ(result.components.size(), 1U);
        EXPECT_EQ(result.components.front().compatibility.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
        EXPECT_TRUE(result.components.front().conflictOrder.empty());
        EXPECT_EQ(manager.getFigure(line)->coords, (std::vector<double>{0, 0, 0, 0}));
    }
}

TEST(DCMManagerDiagnosticSolve, GlobalScopeFollowsSolveModeAndKeepsCompatibleComponentsSeparate) {
    DCMManager manager;
    const auto good = addPair(manager, 5, 5);
    const auto bad = addPair(manager, 5, 7, 20);
    const auto result = manager.solveWithDiagnosis(manager.getComponentForFigure(good.first));
    EXPECT_FALSE(result.constraintsSatisfied);
    ASSERT_EQ(result.components.size(), 2U);
    for (const auto& report : result.components) {
        const auto expected = report.componentId == *manager.getComponentForFigure(bad.first)
            ? LinearizedCompatibility::POTENTIAL_CONFLICT : LinearizedCompatibility::COMPATIBLE;
        EXPECT_EQ(report.compatibility.status, expected);
    }
}

TEST(DCMManagerDiagnosticSolve, LocalScopeLeavesOtherComponentsUntouched) {
    DCMManager manager;
    const auto pair = addPair(manager, 7, 7);
    const auto line = manager.addFigure(FigureDescriptor::line(100, 0, 102, 0));
    manager.addRequirement(RequirementDescriptor::horizontal(line));
    manager.storage().get<Figures::Point2D>(manager.getFigure(line)->pointIds[1])->x() = 100;
    manager.setSolveMode(SolveMode::LOCAL);
    const auto component = manager.getComponentForFigure(pair.first);
    const auto result = manager.solveWithDiagnosis(component);
    EXPECT_TRUE(result.constraintsSatisfied);
    ASSERT_EQ(result.components.size(), 1U);
    EXPECT_EQ(result.components.front().componentId, component);
    EXPECT_EQ(result.components.front().compatibility.status, LinearizedCompatibility::COMPATIBLE);
    EXPECT_EQ(manager.getFigure(line)->coords, (std::vector<double>{100, 0, 100, 0}));
}

TEST(DCMManagerDiagnosticSolve, InvalidOptionsScopeAndToleranceAreRejectedBeforeSolving) {
    DCMManager manager;
    const auto pair = addPair(manager, 7, 7);
    const auto component = manager.getComponentForFigure(pair.first);
    ConstraintDiagnosticOptions options;
    options.relativeRankTolerance = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW((void)manager.solveWithDiagnosis(component, 1e-6, options), std::invalid_argument);
    EXPECT_THROW((void)manager.solveWithDiagnosis(component, -1), std::invalid_argument);
    for (auto mode : {SolveMode::LOCAL, SolveMode::DRAG}) {
        manager.setSolveMode(mode);
        EXPECT_THROW((void)manager.solveWithDiagnosis(ComponentID{5000}), std::out_of_range);
    }
    manager.setSolveMode(SolveMode::LOCAL);
    EXPECT_THROW((void)manager.solveWithDiagnosis(), std::runtime_error);
    EXPECT_EQ(manager.getFigure(pair.second)->coords, (std::vector<double>{3, 4}));
}

TEST(DCMManagerDiagnosticSolve, EmptySystemsAndUnconstrainedLocalCallsKeepTheirNormalSolveBehavior) {
    DCMManager manager;
    auto result = manager.solveWithDiagnosis();
    EXPECT_TRUE(result.constraintsSatisfied);
    EXPECT_TRUE(result.components.empty());
    const auto point = manager.addFigure(FigureDescriptor::point(3, 4));
    manager.setSolveMode(SolveMode::LOCAL);
    result = manager.solveWithDiagnosis();
    EXPECT_TRUE(result.constraintsSatisfied);
    ASSERT_EQ(result.components.size(), 1U);
    EXPECT_EQ(result.components.front().compatibility.basis.rank, 0U);
    EXPECT_EQ(manager.getFigure(point)->coords, (std::vector<double>{3, 4}));
}

TEST(DCMManagerDiagnosticSolve, GlobalCallsIgnoreComponentArgumentsAsOrdinarySolveDoes) {
    DCMManager manager;
    addPair(manager, 7, 7);
    const auto result = manager.solveWithDiagnosis(ComponentID{5000});
    EXPECT_TRUE(result.constraintsSatisfied);
    EXPECT_EQ(result.components.size(), 1U);
}

} // namespace
