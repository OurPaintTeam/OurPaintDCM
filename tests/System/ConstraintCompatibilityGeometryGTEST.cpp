#include "DCMManager.h"
#include "RequirementFunctionFactory.h"
#include <gtest/gtest.h>
#include <algorithm>

using namespace OurPaintDCM;
using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Function;
using namespace OurPaintDCM::Utils;

namespace {

TEST(ConstraintCompatibilityGeometry, DistanceGroupsRefreshAfterParameterWeightAndTopologyChanges) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(3, 4));
    const auto first = manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5));
    const auto second = manager.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5));
    const auto diagnose = [&] { return manager.getRequirementSystem().diagnoseCompatibility(); };
    EXPECT_EQ(diagnose().status, LinearizedCompatibility::COMPATIBLE);
    manager.updateRequirementParam(second, 7);
    manager.updateRequirementWeight(second, 1e-100);
    const auto conflict = diagnose();
    ASSERT_EQ(conflict.groups.size(), 1U);
    EXPECT_EQ(conflict.status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    auto ids = std::vector<ID>{first, second};
    std::sort(ids.begin(), ids.end());
    EXPECT_EQ(conflict.groups.front().requirementIds, ids);
    manager.updateRequirementWeight(second, 0);
    EXPECT_TRUE(diagnose().groups.empty());
    manager.updateRequirementWeight(second, 1);
    manager.updateRequirementParam(second, 5);
    EXPECT_EQ(diagnose().status, LinearizedCompatibility::COMPATIBLE);
    manager.removeRequirement(second);
    EXPECT_TRUE(diagnose().groups.empty());
    const auto point = manager.getFigure(b);
    ASSERT_TRUE(point);
    EXPECT_DOUBLE_EQ(*point->x, 3);
    EXPECT_DOUBLE_EQ(*point->y, 4);
}

TEST(ConstraintCompatibilityGeometry, MultiEquationRequirementsKeepDistinctGroupsAndDeduplicatedIds) {
    DCMManager manager;
    const auto point = manager.addFigure(FigureDescriptor::point(2, 3));
    const auto first = manager.addRequirement(RequirementDescriptor::fixPoint(point));
    const auto second = manager.addRequirement(RequirementDescriptor::fixPoint(point));
    const auto result = manager.getRequirementSystem().diagnoseCompatibility();
    EXPECT_EQ(result.basis.rank, 2U);
    ASSERT_EQ(result.groups.size(), 2U);
    EXPECT_NE(result.groups[0].dependentEquation, result.groups[1].dependentEquation);
    for (const auto& group : result.groups) {
        EXPECT_EQ(group.status, LinearizedCompatibility::COMPATIBLE);
        EXPECT_EQ(group.requirementIds, (std::vector<ID>{first, second}));
    }
}

class CountedAssignment : public FixCoordinateError {
    std::size_t& copies;
public:
    CountedAssignment(VAR coordinate, double target, std::size_t& copies)
        : FixCoordinateError(std::vector<VAR>{coordinate}, target), copies(copies) {}
    ::Function* weightedFunction() const override {
        ++copies;
        return FixCoordinateError::weightedFunction();
    }
};

TEST(ConstraintCompatibilityGeometry, ExplicitDiagnosisReusesTheTaskAndNeverAssignsCoordinates) {
    double coordinate = 2;
    std::size_t copies = 0;
    RequirementFunctionSystem system;
    for (double target : {0.0, 4.0})
        system.addFunction(std::make_shared<RequirementFunction>(RequirementType::ET_FIXPOINT,
            std::make_shared<CountedAssignment>(&coordinate, target, copies)));
    EXPECT_EQ(system.diagnoseCompatibility().status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    coordinate = 3;
    EXPECT_EQ(system.diagnoseCompatibility().status, LinearizedCompatibility::POTENTIAL_CONFLICT);
    EXPECT_EQ(copies, 2U);
    EXPECT_DOUBLE_EQ(coordinate, 3);
}

TEST(ConstraintCompatibilityGeometry, DegenerateSegmentIsUndefinedWithoutMovingGeometry) {
    DCMManager manager;
    const auto line = manager.addFigure(FigureDescriptor::line(0, 0, 1, 0));
    manager.addRequirement(RequirementDescriptor::horizontal(line));
    const auto description = manager.getFigure(line);
    ASSERT_TRUE(description);
    const auto endpoint = description->pointIds[1];
    auto* point = manager.storage().get<Figures::Point2D>(endpoint);
    ASSERT_NE(point, nullptr);
    point->x() = 0;
    EXPECT_EQ(manager.getRequirementSystem().diagnoseCompatibility().status,
              LinearizedCompatibility::NUMERICALLY_UNDEFINED);
    EXPECT_DOUBLE_EQ(point->x(), 0);
    EXPECT_DOUBLE_EQ(point->y(), 0);
}

} // namespace
