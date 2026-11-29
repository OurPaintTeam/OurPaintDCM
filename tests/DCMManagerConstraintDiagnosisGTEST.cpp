#include "DCMManager.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>

using namespace OurPaintDCM;
using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Utils;

namespace {

struct DistancePair {
    ID first;
    ID second;
    ID requirement;
    ID duplicate;
};

DistancePair addDistancePair(DCMManager& manager, double offset) {
    const auto a = manager.addFigure(FigureDescriptor::point(offset, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(offset + 3, 4));
    return {a, b, manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5)),
                  manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 7))};
}

void expectConflict(const ComponentConstraintDiagnosis& report, const DistancePair& pair) {
    ASSERT_EQ(report.compatibility.groups.size(), 1U);
    EXPECT_EQ(report.compatibility.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    EXPECT_EQ(report.compatibility.groups.front().requirementIds, (std::vector<ID>{pair.requirement, pair.duplicate}));
    ASSERT_EQ(report.locations.size(), 1U);
    EXPECT_TRUE(report.locations.front().complete);
    EXPECT_EQ(report.locations.front().figures, (std::vector<ID>{pair.first, pair.second}));
}

TEST(DCMManagerConstraintDiagnosis, ComponentsKeepIndependentConflictsAndOriginalIds) {
    DCMManager manager;
    const auto first = addDistancePair(manager, 0);
    const auto second = addDistancePair(manager, 100);
    manager.addFigure(FigureDescriptor::point(200, 10));
    const DCMManager& view = manager;
    const auto reports = view.diagnoseConstraints();
    ASSERT_EQ(reports.size(), 3U);
    for (const auto& pair : {first, second}) {
        const auto component = manager.getComponentForFigure(pair.first);
        ASSERT_TRUE(component);
        const auto report = std::ranges::find(reports, *component, &ComponentConstraintDiagnosis::componentId);
        ASSERT_NE(report, reports.end());
        expectConflict(*report, pair);
        const auto local = view.diagnoseConstraints(*component);
        ASSERT_EQ(local.size(), 1U);
        expectConflict(local.front(), pair);
    }
}

TEST(DCMManagerConstraintDiagnosis, SeveralConflictsSharingAnArticulationRemainSeparate) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(3, 0));
    const auto c = manager.addFigure(FigureDescriptor::point(8, 0));
    for (const auto endpoints : {std::pair{a, b}, std::pair{b, c}})
        for (double length : {5.0, 7.0}) manager.addRequirement(RequirementDescriptor::pointPointDist(endpoints.first, endpoints.second, length));
    const auto reports = manager.diagnoseConstraints();
    ASSERT_EQ(reports.size(), 1U);
    const auto& report = reports.front();
    ASSERT_EQ(report.compatibility.groups.size(), 2U);
    ASSERT_EQ(report.blocks.size(), 2U);
    for (std::size_t group = 0; group < 2; ++group) {
        EXPECT_EQ(report.compatibility.groups[group].status, LinearizedCompatibility::POTENTIAL_CONFLICT);
        EXPECT_EQ(report.compatibility.groups[group].requirementIds.size(), 2U);
        EXPECT_TRUE(report.locations[group].complete);
        EXPECT_EQ(report.locations[group].blockIndices.size(), 1U);
    }
    EXPECT_NE(report.locations[0].blockIndices, report.locations[1].blockIndices);
}

TEST(DCMManagerConstraintDiagnosis, SharedCoordinatesAreKeptInTheOriginalJointLinearization) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto shared = manager.addFigure(FigureDescriptor::point(3, 1));
    const auto b = manager.addFigure(FigureDescriptor::point(10, 0));
    manager.addRequirement(RequirementDescriptor::fixPoint(a));
    manager.addRequirement(RequirementDescriptor::fixPoint(b));
    manager.addRequirement(RequirementDescriptor::pointPointDist(a, shared, 5));
    manager.addRequirement(RequirementDescriptor::pointPointDist(shared, b, 7));
    const auto regular = manager.diagnoseConstraints().front();
    ASSERT_EQ(regular.blocks.size(), 2U);
    EXPECT_EQ(regular.compatibility.basis.rank, 6U);
    EXPECT_TRUE(regular.compatibility.groups.empty());
    auto* point = manager.storage().get<Figures::Point2D>(shared);
    EXPECT_DOUBLE_EQ(point->x(), 3);
    EXPECT_DOUBLE_EQ(point->y(), 1);
    point->y() = 0;
    const auto singular = manager.diagnoseConstraints().front();
    ASSERT_EQ(singular.compatibility.groups.size(), 1U);
    EXPECT_EQ(singular.compatibility.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    ASSERT_EQ(singular.locations.size(), 1U);
    EXPECT_TRUE(singular.locations.front().complete);
    EXPECT_EQ(singular.locations.front().blockIndices, (std::vector<std::size_t>{0, 1}));
    EXPECT_TRUE(regular.compatibility.groups.empty());
    EXPECT_DOUBLE_EQ(point->y(), 0);
}

TEST(DCMManagerConstraintDiagnosis, ImplicitArcGroupsRetainTheirExactGeometricOrigins) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(-2, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(2, 0));
    const auto center = manager.addFigure(FigureDescriptor::point(0, 1));
    const auto first = manager.addFigure(FigureDescriptor::arc(a, b, center));
    const auto second = manager.addFigure(FigureDescriptor::arc(a, b, center));
    const auto report = manager.diagnoseConstraints().front();
    ASSERT_EQ(report.compatibility.groups.size(), 1U);
    EXPECT_EQ(report.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    EXPECT_TRUE(report.compatibility.groups.front().requirementIds.empty());
    ASSERT_EQ(report.locations.size(), 1U);
    EXPECT_TRUE(report.locations.front().complete);
    EXPECT_EQ(report.locations.front().figures, (std::vector<ID>{first, second}));
}

TEST(DCMManagerConstraintDiagnosis, ColdAndRebuiltBindingsNeverApplyFixedTargets) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(3, 4));
    manager.addRequirement(RequirementDescriptor::fixPoint(a));
    const auto distance = manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5));
    auto* point = manager.storage().get<Figures::Point2D>(a);
    point->x() = 2;
    EXPECT_FALSE(manager.diagnoseConstraints().empty());
    EXPECT_DOUBLE_EQ(point->x(), 2);
    manager.updateRequirementParam(distance, 7);
    point->x() = 3;
    EXPECT_FALSE(manager.diagnoseConstraints().empty());
    EXPECT_DOUBLE_EQ(point->x(), 3);
    manager.setSolveMode(SolveMode::LOCAL);
    ASSERT_TRUE(manager.solve(manager.getComponentForFigure(a)));
    EXPECT_DOUBLE_EQ(point->x(), 0);
}

TEST(DCMManagerConstraintDiagnosis, ComponentMergesAndSplitsRebuildLocations) {
    DCMManager manager;
    const auto first = addDistancePair(manager, 0);
    const auto second = addDistancePair(manager, 100);
    const auto before = manager.diagnoseConstraints();
    ASSERT_EQ(before.size(), 2U);
    const auto bridge = manager.addRequirement(RequirementDescriptor::pointPointDist(first.second, second.first, 80));
    const auto merged = manager.diagnoseConstraints();
    ASSERT_EQ(merged.size(), 1U);
    EXPECT_EQ(merged.front().compatibility.groups.size(), 2U);
    for (const auto& location : merged.front().locations) EXPECT_TRUE(location.complete);
    manager.removeRequirement(bridge);
    const auto split = manager.diagnoseConstraints();
    ASSERT_EQ(split.size(), 2U);
    EXPECT_EQ(before.size(), 2U);
    for (const auto& report : split)
        expectConflict(report, report.componentId == *manager.getComponentForFigure(first.first) ? first : second);
}

TEST(DCMManagerConstraintDiagnosis, UndefinedGeometryDoesNotContaminateOtherComponents) {
    DCMManager manager;
    const auto line = manager.addFigure(FigureDescriptor::line(0, 0, 1, 0));
    manager.addRequirement(RequirementDescriptor::horizontal(line));
    const auto pair = addDistancePair(manager, 100);
    const auto descriptor = manager.getFigure(line);
    ASSERT_TRUE(descriptor);
    manager.storage().get<Figures::Point2D>(descriptor->pointIds[1])->x() = 0;
    const auto reports = manager.diagnoseConstraints();
    ASSERT_EQ(reports.size(), 2U);
    for (const auto& report : reports) {
        if (report.componentId == *manager.getComponentForFigure(line))
            EXPECT_EQ(report.compatibility.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
        else expectConflict(report, pair);
    }
}

TEST(DCMManagerConstraintDiagnosis, QueriesCanPrecedeEverySolverAndSolveMode) {
    for (auto solver : {SolverType::LEVENBERG_MARQUARDT, SolverType::DOGLEG, SolverType::GAUSS_NEWTON, SolverType::NEWTON}) {
        for (auto mode : {SolveMode::GLOBAL, SolveMode::LOCAL, SolveMode::DRAG}) {
            SCOPED_TRACE(static_cast<int>(solver));
            SCOPED_TRACE(static_cast<int>(mode));
            DCMManager manager;
            const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
            const auto b = manager.addFigure(FigureDescriptor::point(3, 0));
            const auto c = manager.addFigure(FigureDescriptor::point(8, 0));
            manager.addRequirement(RequirementDescriptor::fixPoint(a));
            manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5));
            manager.addRequirement(RequirementDescriptor::pointPointDist(b, c, 5));
            manager.setSolver(solver);
            manager.setSolveMode(mode);
            const auto component = manager.getComponentForFigure(a);
            for (int attempt = 0; attempt < 2; ++attempt) {
                const auto report = manager.diagnoseConstraints(component);
                ASSERT_EQ(report.size(), 1U);
                EXPECT_EQ(report.front().compatibility.status, LinearizedCompatibility::COMPATIBLE);
                ASSERT_TRUE(manager.solve(component));
            }
        }
    }
}

TEST(DCMManagerConstraintDiagnosis, EmptyAndRemovedComponentsValidateScopeAndOptions) {
    DCMManager manager;
    EXPECT_TRUE(manager.diagnoseConstraints().empty());
    EXPECT_THROW(manager.diagnoseConstraints(0), std::out_of_range);
    ConstraintDiagnosticOptions options;
    options.relativeRankTolerance = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(manager.diagnoseConstraints(std::nullopt, options), std::invalid_argument);
    const auto point = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto component = manager.getComponentForFigure(point);
    ASSERT_TRUE(component);
    manager.removeFigure(point);
    EXPECT_TRUE(manager.diagnoseConstraints().empty());
    EXPECT_THROW(manager.diagnoseConstraints(component), std::out_of_range);
}

TEST(DCMManagerConstraintDiagnosis, ConflictPriorityIndexesTheOriginalGroupsAndLocations) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(4, 0));
    const auto c = manager.addFigure(FigureDescriptor::point(8, 0));
    manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 4));
    manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5));
    manager.addRequirement(RequirementDescriptor::pointPointDist(b, c, 4));
    const auto larger = manager.addRequirement(RequirementDescriptor::pointPointDist(b, c, 7));
    const auto report = manager.diagnoseConstraints().front();
    ASSERT_EQ(report.conflictOrder.size(), 2U);
    const auto first = report.conflictOrder.front();
    ASSERT_LT(first, report.compatibility.groups.size());
    const auto& group = report.compatibility.groups[first];
    EXPECT_NE(std::ranges::find(group.requirementIds, larger), group.requirementIds.end());
    EXPECT_EQ(report.locations[first].figures, (std::vector<ID>{b, c}));
}

} // namespace
