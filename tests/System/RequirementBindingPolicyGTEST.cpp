#include "RequirementSystem.h"
#include <gtest/gtest.h>

using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Figures;
using namespace OurPaintDCM::Utils;

namespace {

TEST(RequirementBindingPolicy, PreservingBindingsKeepDeviationsFromFixedTargets) {
    GeometryStorage storage;
    const auto a = storage.createPoint(0, 0);
    const auto b = storage.createPoint(3, 4);
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    const auto fixed = system.addRequirement(RequirementDescriptor::fixPoint(a));
    storage.get<Point2D>(a)->x() = 2;
    system.addRequirement(RequirementDescriptor::pointPointDist(a, b, 5));
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->x(), 2);
    const auto input = system.linearizeConstraints();
    ASSERT_TRUE(input.defined);
    ASSERT_EQ(input.equations.front().requirementId, fixed);
    EXPECT_DOUBLE_EQ(input.residuals(0, 0), 2);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->x(), 2);
}

TEST(RequirementBindingPolicy, PreservingAliasesDoNotSynchronizePhysicalPoints) {
    GeometryStorage storage;
    const auto a = storage.createPoint(0, 1);
    const auto b = storage.createPoint(3, 4);
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    system.addRequirement(RequirementDescriptor::pointOnPoint(a, b));
    system.addRequirement(RequirementDescriptor::fixPoint(a));
    const auto snapshot = system.linearizeConstraints();
    ASSERT_TRUE(snapshot.defined);
    EXPECT_EQ(snapshot.variables.size(), 2U);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->x(), 0);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->y(), 1);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(b)->x(), 3);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(b)->y(), 4);
}

TEST(RequirementBindingPolicy, DefaultBindingsContinueApplyingFixedTargetsAndAliases) {
    GeometryStorage storage;
    const auto a = storage.createPoint(0, 1);
    const auto b = storage.createPoint(3, 4);
    RequirementSystem system(&storage);
    system.addRequirement(RequirementDescriptor::fixPoint(a));
    storage.get<Point2D>(a)->x() = 10;
    system.addRequirement(RequirementDescriptor::pointOnPoint(a, b));
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->x(), 0);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(b)->x(), 0);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->y(), 1);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(b)->y(), 1);
}

} // namespace

TEST(RequirementBindingPolicy, OrdinaryAdditionReappliesExistingFixesAndCoincidentCoordinates) {
    GeometryStorage storage;
    const auto a = storage.createPoint(0, 1);
    const auto b = storage.createPoint(3, 4);
    const auto c = storage.createPoint(10, 1);
    RequirementSystem system(&storage);
    system.addRequirement(RequirementDescriptor::fixPoint(a));
    system.addRequirement(RequirementDescriptor::pointOnPoint(a, b));
    storage.get<Point2D>(a)->x() = 20;
    storage.get<Point2D>(b)->x() = 30;
    system.addRequirement(RequirementDescriptor::pointPointDist(a, c, 10));
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->x(), 0);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(b)->x(), 0);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(a)->y(), 1);
    EXPECT_DOUBLE_EQ(storage.get<Point2D>(b)->y(), 1);
}
