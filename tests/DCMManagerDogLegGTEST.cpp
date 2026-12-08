#include "DCMManager.h"
#include <gtest/gtest.h>

using namespace OurPaintDCM;
using namespace OurPaintDCM::Utils;

TEST(DCMManagerDogLeg, SolvesLargeHorizontalDistance) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(1, 0));
    manager.addRequirement(RequirementDescriptor::fixPoint(a));
    manager.addRequirement(RequirementDescriptor::pointPointHorizontalDist(a, b, 20000));
    manager.setSolver(SolverType::DOGLEG);
    ASSERT_TRUE(manager.solve());
    EXPECT_NEAR(*manager.getFigure(b)->x, 20000, 1e-6);
    EXPECT_DOUBLE_EQ(*manager.getFigure(a)->x, 0);
}

TEST(DCMManagerDogLeg, FinishesFlatZeroAngleResidual) {
    DCMManager manager;
    const auto a = manager.addFigure(FigureDescriptor::point(0, 0));
    const auto b = manager.addFigure(FigureDescriptor::point(1, 0));
    const auto p = manager.addFigure(FigureDescriptor::point(0, 1));
    const auto q = manager.addFigure(FigureDescriptor::point(1, 1.01));
    const auto first = manager.addFigure(FigureDescriptor::line(a, b));
    const auto second = manager.addFigure(FigureDescriptor::line(p, q));
    for (auto point : {a, b, p}) manager.addRequirement(RequirementDescriptor::fixPoint(point));
    manager.addRequirement(RequirementDescriptor::pointPointHorizontalDist(p, q, 1));
    manager.addRequirement(RequirementDescriptor::lineLineAngle(first, second, 0));
    manager.setSolver(SolverType::DOGLEG);
    ASSERT_TRUE(manager.solve());
    for (const auto& binding : manager.getRequirementSystem().getFunctions())
        EXPECT_TRUE(binding->mathematical()->satisfied(1e-6));
}
