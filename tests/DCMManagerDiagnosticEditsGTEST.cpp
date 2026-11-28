#include "DCMManager.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>

using namespace OurPaintDCM;
using namespace OurPaintDCM::Utils;
using namespace OurPaintDCM::System;

namespace {

struct DistancePair {
    ID first, second, requirement;
};

DistancePair addPair(DCMManager& manager, double offset = 0) {
    const auto first = manager.addFigure(FigureDescriptor::point(offset, 0));
    const auto second = manager.addFigure(FigureDescriptor::point(offset + 3, 4));
    return {first, second, manager.addRequirement(RequirementDescriptor::pointPointDist(first, second, 5))};
}

void expectConflict(const RequirementChangeDiagnosis& change, ID previous) {
    ASSERT_EQ(change.component.compatibility.groups.size(), 1U);
    const auto& group = change.component.compatibility.groups.front();
    EXPECT_EQ(group.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    EXPECT_NE(std::ranges::find(group.requirementIds, previous), group.requirementIds.end());
    EXPECT_NE(std::ranges::find(group.requirementIds, change.requirementId), group.requirementIds.end());
    EXPECT_TRUE(change.component.locations.front().complete);
}

TEST(DCMManagerDiagnosticEdits, AdditionLocalizesTheNewRequirementWithoutSolvingInEveryMode) {
    for (auto mode : {SolveMode::GLOBAL, SolveMode::LOCAL, SolveMode::DRAG}) {
        SCOPED_TRACE(static_cast<int>(mode));
        DCMManager manager;
        const auto pair = addPair(manager);
        manager.setSolveMode(mode);
        const auto change = manager.addRequirementWithDiagnosis(
            RequirementDescriptor::pointPointDist(pair.first, pair.second, 7));
        expectConflict(change, pair.requirement);
        EXPECT_EQ(change.component.componentId, manager.getComponentForFigure(pair.first));
        EXPECT_EQ(manager.getRequirement(change.requirementId)->param, 7);
        EXPECT_EQ(manager.getFigure(pair.second)->coords, (std::vector<double>{3, 4}));
        EXPECT_EQ(manager.requirementCount(), 2U);
    }
}

TEST(DCMManagerDiagnosticEdits, CompatibleDuplicatesAndParameterConflictsRetainOwnedReports) {
    DCMManager manager;
    const auto pair = addPair(manager);
    const auto added = manager.addRequirementWithDiagnosis(
        RequirementDescriptor::pointPointDist(pair.first, pair.second, 5));
    ASSERT_EQ(added.component.compatibility.groups.size(), 1U);
    EXPECT_EQ(added.component.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    const auto changed = manager.updateRequirementParamWithDiagnosis(added.requirementId, 7);
    EXPECT_EQ(changed.requirementId, added.requirementId);
    expectConflict(changed, pair.requirement);
    EXPECT_EQ(added.component.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    EXPECT_EQ(manager.getFigure(pair.second)->coords, (std::vector<double>{3, 4}));
    const auto restored = manager.updateRequirementParamWithDiagnosis(added.requirementId, 5);
    EXPECT_EQ(restored.component.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    manager.removeRequirement(added.requirementId);
    EXPECT_TRUE(manager.diagnoseConstraints().front().compatibility.groups.empty());
    expectConflict(changed, pair.requirement);
}

TEST(DCMManagerDiagnosticEdits, ChangesAnalyzeOnlyTheirComponent) {
    DCMManager manager;
    const auto pair = addPair(manager);
    const auto line = manager.addFigure(FigureDescriptor::line(100, 0, 101, 0));
    manager.addRequirement(RequirementDescriptor::horizontal(line));
    const auto points = manager.getFigure(line)->pointIds;
    manager.storage().get<Figures::Point2D>(points[1])->x() = 100;
    const auto added = manager.addRequirementWithDiagnosis(
        RequirementDescriptor::pointPointDist(pair.first, pair.second, 5));
    EXPECT_EQ(added.component.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    expectConflict(manager.updateRequirementParamWithDiagnosis(added.requirementId, 7), pair.requirement);
    EXPECT_EQ(manager.getFigure(line)->coords, (std::vector<double>{100, 0, 100, 0}));
}

TEST(DCMManagerDiagnosticEdits, AdditionDiagnosesTheMergedComponent) {
    DCMManager manager;
    const auto first = addPair(manager);
    const auto second = addPair(manager, 20);
    ASSERT_EQ(manager.getComponentCount(), 2U);
    const auto added = manager.addRequirementWithDiagnosis(
        RequirementDescriptor::pointPointDist(first.second, second.first, 18));
    EXPECT_EQ(manager.getComponentCount(), 1U);
    EXPECT_EQ(added.component.componentId, manager.getComponentForFigure(second.first));
    ASSERT_EQ(added.component.equations.size(), 3U);
    for (auto requirement : {first.requirement, second.requirement, added.requirementId})
        EXPECT_EQ(std::ranges::count(added.component.equations, std::optional{requirement}, &ConstraintEquation::requirementId), 1);
    EXPECT_EQ(manager.getFigure(second.first)->coords, (std::vector<double>{20, 0}));
}

TEST(DCMManagerDiagnosticEdits, MultiEquationAdditionsKeepOneRequirementIdAndEveryScalarOrigin) {
    DCMManager manager;
    const auto pair = addPair(manager);
    manager.addRequirement(RequirementDescriptor::fixPoint(pair.first));
    const auto added = manager.addRequirementWithDiagnosis(RequirementDescriptor::fixPoint(pair.second));
    EXPECT_EQ(std::ranges::count(added.component.equations, std::optional{added.requirementId}, &ConstraintEquation::requirementId), 2);
    EXPECT_EQ(added.component.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    ASSERT_EQ(added.component.compatibility.groups.size(), 1U);
    const auto& group = added.component.compatibility.groups.front();
    EXPECT_NE(std::ranges::find(group.requirementIds, added.requirementId), group.requirementIds.end());
    EXPECT_TRUE(added.component.locations.front().complete);
}

TEST(DCMManagerDiagnosticEdits, PrimaryAdditionReportPrecedesExistingFixedAssignments) {
    DCMManager manager;
    const auto outer = manager.addFigure(FigureDescriptor::circle(0, 0, 5));
    const auto inner = manager.addFigure(FigureDescriptor::circle(2, 0, 3));
    manager.addRequirement(RequirementDescriptor::fixCircle(outer));
    manager.addRequirement(RequirementDescriptor::circleCircleTangent(outer, inner, CircleTangencyKind::FIRST_CONTAINS_SECOND));
    manager.storage().get<Figures::Circle2D>(outer)->radius = 2;
    const auto added = manager.addRequirementWithDiagnosis(RequirementDescriptor::circleRadius(inner, 3));
    EXPECT_FALSE(added.component.compatibility.basis.rank);
    EXPECT_EQ(added.component.compatibility.status, LinearizedCompatibility::NUMERICALLY_UNDEFINED);
    EXPECT_EQ(manager.getFigure(outer)->radius, 5);
    EXPECT_EQ(manager.diagnoseConstraints().front().compatibility.status, LinearizedCompatibility::COMPATIBLE);
    EXPECT_EQ(manager.getFigure(outer)->radius, 5);
}

TEST(DCMManagerDiagnosticEdits, ParameterAnalysisKeepsThePreAssignmentConfiguration) {
    DCMManager manager;
    const auto outer = manager.addFigure(FigureDescriptor::circle(0, 0, 5));
    const auto inner = manager.addFigure(FigureDescriptor::circle(2, 0, 3));
    manager.addRequirement(RequirementDescriptor::circleCircleTangent(outer, inner, CircleTangencyKind::FIRST_CONTAINS_SECOND));
    const auto radius = manager.addRequirement(RequirementDescriptor::circleRadius(outer, 5));
    const auto changed = manager.updateRequirementParamWithDiagnosis(radius, 2);
    EXPECT_EQ(changed.requirementId, radius);
    ASSERT_TRUE(changed.component.compatibility.basis.rank);
    EXPECT_EQ(changed.component.compatibility.status, LinearizedCompatibility::COMPATIBLE);
    EXPECT_EQ(manager.getFigure(outer)->radius, 5);
    EXPECT_EQ(manager.getRequirement(radius)->param, 2);
}

TEST(DCMManagerDiagnosticEdits, ExplicitIdsAndLaterIdGenerationFollowOrdinaryAdditions) {
    DCMManager manager;
    const auto pair = addPair(manager);
    auto descriptor = RequirementDescriptor::pointPointDist(pair.first, pair.second, 7);
    descriptor.id = ID{5000};
    const auto added = manager.addRequirementWithDiagnosis(descriptor);
    EXPECT_EQ(added.requirementId, ID{5000});
    expectConflict(added, pair.requirement);
    const auto next = manager.addRequirement(RequirementDescriptor::pointPointDist(pair.first, pair.second, 5));
    EXPECT_GT(next, added.requirementId);
}

TEST(DCMManagerDiagnosticEdits, InvalidDiagnosticOptionsAreRejectedBeforeEitherEdit) {
    DCMManager manager;
    const auto pair = addPair(manager);
    ConstraintDiagnosticOptions options;
    options.relativeRankTolerance = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW((void)manager.addRequirementWithDiagnosis(
        RequirementDescriptor::pointPointDist(pair.first, pair.second, 7), options), std::invalid_argument);
    EXPECT_THROW((void)manager.updateRequirementParamWithDiagnosis(pair.requirement, 7, options), std::invalid_argument);
    EXPECT_EQ(manager.requirementCount(), 1U);
    EXPECT_EQ(manager.getRequirement(pair.requirement)->param, 5);
    EXPECT_EQ(manager.getFigure(pair.second)->coords, (std::vector<double>{3, 4}));
}

TEST(DCMManagerDiagnosticEdits, InvalidEditsRetainTheOrdinaryValidationAndGeometry) {
    DCMManager manager;
    const auto pair = addPair(manager);
    EXPECT_THROW((void)manager.addRequirementWithDiagnosis(
        RequirementDescriptor::pointPointDist(pair.first, pair.second, -1)), std::invalid_argument);
    EXPECT_THROW((void)manager.updateRequirementParamWithDiagnosis(pair.requirement, -1), std::invalid_argument);
    EXPECT_THROW((void)manager.updateRequirementParamWithDiagnosis(ID{5000}, 7), std::runtime_error);
    const auto fixed = manager.addRequirement(RequirementDescriptor::fixPoint(pair.first));
    EXPECT_THROW((void)manager.updateRequirementParamWithDiagnosis(fixed, 7), std::runtime_error);
    EXPECT_EQ(manager.requirementCount(), 2U);
    EXPECT_EQ(manager.getRequirement(pair.requirement)->param, 5);
    EXPECT_EQ(manager.getFigure(pair.second)->coords, (std::vector<double>{3, 4}));
}

} // namespace
