#include <gtest/gtest.h>
#include <utility>
#include "DCMManager.h"

using namespace OurPaintDCM;
using namespace OurPaintDCM::Utils;

TEST(DCMManagerFacade, MoveConstructionKeepsGeometryAndPreparedSolverUsable) {
    DCMManager source;
    const auto anchor = source.addFigure(FigureDescriptor::point(0, 0));
    const auto handle = source.addFigure(FigureDescriptor::point(4, 0));
    source.addRequirement(RequirementDescriptor::fixPoint(anchor));
    source.addRequirement(RequirementDescriptor::pointPointDist(anchor, handle, 4));
    source.setSolveMode(SolveMode::LOCAL);
    const auto component = source.getComponentForFigure(anchor);
    ASSERT_TRUE(source.solve(component));
    const auto  snapshot = source.snapshot();
    const auto* point    = source.getStorage().get<Figures::Point2D>(handle);

    DCMManager moved(std::move(source));
    EXPECT_EQ(moved.getStorage().get<Figures::Point2D>(handle), point);
    EXPECT_EQ(moved.requirementCount(), 2u);
    EXPECT_EQ(moved.getSolveMode(), SolveMode::LOCAL);
    ASSERT_TRUE(moved.solve(component));
    moved.setSolveMode(SolveMode::DRAG);
    ASSERT_TRUE(moved.updatePoint({handle, 0, 4}));
    EXPECT_NEAR(*moved.getFigure(handle)->x, 0, 1e-6);
    EXPECT_NEAR(*moved.getFigure(handle)->y, 4, 1e-6);

    moved.restoreSnapshot(snapshot);
    EXPECT_DOUBLE_EQ(*moved.getFigure(handle)->x, 4);
    EXPECT_DOUBLE_EQ(*moved.getFigure(handle)->y, 0);
    EXPECT_EQ(moved.getSolveMode(), SolveMode::LOCAL);
    ASSERT_TRUE(moved.solve(component));
}

TEST(DCMManagerFacade, MoveAssignmentReplacesPreparedDocumentAndSupportsFurtherEdits) {
    DCMManager source;
    const auto a = source.addFigure(FigureDescriptor::point(0, 0));
    const auto b = source.addFigure(FigureDescriptor::point(3, 0));
    source.addRequirement(RequirementDescriptor::fixPoint(a));
    const auto length = source.addRequirement(RequirementDescriptor::pointPointDist(a, b, 3));
    ASSERT_TRUE(source.solve());

    DCMManager target;
    const auto oldPoint = target.addFigure(FigureDescriptor::point(10, 10));
    target.addRequirement(RequirementDescriptor::fixPoint(oldPoint));
    ASSERT_TRUE(target.solve());
    target = std::move(source);
    ASSERT_EQ(target.figureCount(), 2u);
    ASSERT_EQ(target.requirementCount(), 2u);
    target.updateRequirementParam(length, 5);
    ASSERT_TRUE(target.solve());
    EXPECT_NEAR(*target.getFigure(b)->x, 5, 1e-6);
    EXPECT_NEAR(*target.getFigure(b)->y, 0, 1e-6);
    target.removeRequirement(length);
    target.clear();
    EXPECT_EQ(target.figureCount(), 0u);
    EXPECT_EQ(target.requirementCount(), 0u);
    EXPECT_TRUE(target.solve());

    source           = DCMManager();
    const auto fresh = source.addFigure(FigureDescriptor::point(7, 8));
    EXPECT_DOUBLE_EQ(*source.getFigure(fresh)->x, 7);
    EXPECT_DOUBLE_EQ(*source.getFigure(fresh)->y, 8);
}
