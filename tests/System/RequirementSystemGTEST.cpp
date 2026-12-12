#include <gtest/gtest.h>
#include "RequirementSystem.h"
#include "GeometryStorage.h"
#include <algorithm>

using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Figures;
using namespace OurPaintDCM::Utils;

class RequirementSystemTest : public ::testing::Test {
protected:
    GeometryStorage storage;
    ID p1Id, p2Id, p3Id, centerId;
    ID line1Id, line2Id;
    ID circleId;
    ID arcId;

    void SetUp() override {
        p1Id = storage.createPoint(0.0, 0.0);
        p2Id = storage.createPoint(3.0, 4.0);
        p3Id = storage.createPoint(6.0, 0.0);
        centerId = storage.createPoint(5.0, 5.0);

        auto line1Opt = storage.createLine(p1Id, p2Id);
        auto line2Opt = storage.createLine(p2Id, p3Id);
        ASSERT_TRUE(line1Opt.has_value());
        ASSERT_TRUE(line2Opt.has_value());
        line1Id = *line1Opt;
        line2Id = *line2Opt;

        auto circOpt = storage.createCircle(centerId, 10.0);
        ASSERT_TRUE(circOpt.has_value());
        circleId = *circOpt;

    }
};

TEST_F(RequirementSystemTest, ConstructWithStorage) {
    RequirementSystem system(&storage);
    EXPECT_TRUE(system.getAllVars().empty());
}

TEST_F(RequirementSystemTest, DiagnosisIncludesOnlyScopedGeometryAndItsDependencies) {
    RequirementSystem whole(&storage);
    EXPECT_EQ(whole.diagnoseDetailed().degreesOfFreedom, 9u);
    RequirementSystem lineScope(&storage, std::vector<ID>{line1Id});
    EXPECT_EQ(lineScope.diagnose(), SystemStatus::UNDER_CONSTRAINED);
    EXPECT_EQ(lineScope.diagnoseDetailed().degreesOfFreedom, 4u);
    RequirementSystem circleScope(&storage, std::vector<ID>{circleId, centerId});
    EXPECT_EQ(circleScope.diagnoseDetailed().degreesOfFreedom, 3u);
    RequirementSystem emptyScope(&storage, std::vector<ID>{});
    EXPECT_EQ(emptyScope.diagnose(), SystemStatus::EMPTY);
    EXPECT_EQ(emptyScope.diagnoseDetailed().degreesOfFreedom, 0u);
}

TEST_F(RequirementSystemTest, AddPointPointDist) {
    RequirementSystem system(&storage);
    system.addPointPointDist(p1Id, p2Id, 5.0);
    
    EXPECT_EQ(system.getAllVars().size(), 4);
    
    auto residuals = system.residuals();
    EXPECT_EQ(residuals.size(), 1);
    EXPECT_NEAR(residuals[0], 0.0, 1e-9);
}

TEST_F(RequirementSystemTest, AddPointOnPointCreatesAliasWithoutResidual) {
    RequirementSystem system(&storage);
    system.addPointOnPoint(p1Id, p2Id);

    EXPECT_TRUE(system.getFunctions().empty());
    EXPECT_EQ(system.residuals().size(), 0);
    EXPECT_TRUE(system.getAllVars().empty());

    const auto* p1 = storage.get<Point2D>(p1Id);
    const auto* p2 = storage.get<Point2D>(p2Id);
    ASSERT_NE(p1, nullptr);
    ASSERT_NE(p2, nullptr);
    EXPECT_DOUBLE_EQ(p1->x(), p2->x());
    EXPECT_DOUBLE_EQ(p1->y(), p2->y());
}

TEST_F(RequirementSystemTest, PointOnPointReusesRepresentativeVarsInOtherConstraints) {
    RequirementSystem system(&storage);
    system.addPointPointDist(p1Id, p3Id, 6.0);

    EXPECT_EQ(system.getFunctions().size(), 1u);
    EXPECT_EQ(system.getAllVars().size(), 4u);

    system.addPointOnPoint(p1Id, p2Id);

    EXPECT_EQ(system.getFunctions().size(), 1u);
    EXPECT_EQ(system.residuals().size(), 1);
    EXPECT_EQ(system.getAllVars().size(), 4u);

    system.updateJ();
    auto J = system.J();
    EXPECT_EQ(J.rows(), 1);
    EXPECT_EQ(J.cols(), 4);
}

TEST_F(RequirementSystemTest, AddPointLineDist) {
    RequirementSystem system(&storage);
    system.addPointLineDist(p3Id, line1Id, 2.4);
    
    EXPECT_EQ(system.getAllVars().size(), 6);
}

TEST_F(RequirementSystemTest, AddPointOnLine) {
    RequirementSystem system(&storage);
    system.addPointOnLine(p1Id, line1Id);
    
    auto residuals = system.residuals();
    EXPECT_NEAR(residuals[0], 0.0, 1e-9);
}

TEST_F(RequirementSystemTest, AddNormalToCircleUsesCenterOnLineInternally) {
    RequirementSystem system(&storage);
    system.addNormalToCircle(line1Id, circleId);

    ASSERT_EQ(system.getRequirements().size(), 1u);
    EXPECT_EQ(system.getRequirements().front().type, RequirementType::ET_NORMALTOCIRCLE);
    ASSERT_EQ(system.getFunctions().size(), 1u);
    EXPECT_EQ(system.getFunctions().front()->getType(), RequirementType::ET_POINTONLINE);
}

TEST_F(RequirementSystemTest, AddLineCircleDist) {
    RequirementSystem system(&storage);
    system.addLineCircleDist(line1Id, circleId, 1.0);
    
    EXPECT_EQ(system.getAllVars().size(), 7);
}

TEST_F(RequirementSystemTest, AddLineOnCircle) {
    RequirementSystem system(&storage);
    system.addLineOnCircle(line1Id, circleId);
    
    EXPECT_EQ(system.getAllVars().size(), 7);
}

TEST_F(RequirementSystemTest, LineOnCircleHasTwoIndependentWeightedRows) {
    auto* first = storage.get<Point2D>(p1Id);
    auto* second = storage.get<Point2D>(p2Id);
    auto* center = storage.get<Point2D>(centerId);
    auto* circle = storage.get<Circle2D>(circleId);
    first->x() = 6; first->y() = 7;
    second->x() = 10; second->y() = 7;
    center->x() = 3; center->y() = 7;
    circle->radius = 5;
    RequirementSystem system(&storage);
    auto descriptor = RequirementDescriptor::lineOnCircle(line1Id, circleId);
    descriptor.weight = 2.0;
    system.addRequirement(descriptor);
    const auto residuals = system.residuals();
    ASSERT_EQ(residuals.size(), 2);
    EXPECT_DOUBLE_EQ(residuals[0], -4.0);
    EXPECT_DOUBLE_EQ(residuals[1], 4.0);
    const auto jacobian = system.J();
    const auto vars = system.getAllVars();
    const auto column = [&](VAR var) {
        return std::distance(vars.begin(), std::find(vars.begin(), vars.end(), var));
    };
    EXPECT_DOUBLE_EQ(jacobian.coeff(0, column(first->ptrX())), 2.0);
    EXPECT_DOUBLE_EQ(jacobian.coeff(0, column(second->ptrX())), 0.0);
    EXPECT_DOUBLE_EQ(jacobian.coeff(1, column(first->ptrX())), 0.0);
    EXPECT_DOUBLE_EQ(jacobian.coeff(1, column(second->ptrX())), 2.0);
    EXPECT_DOUBLE_EQ(jacobian.coeff(0, column(circle->ptrRadius())), -2.0);
    EXPECT_DOUBLE_EQ(jacobian.coeff(1, column(circle->ptrRadius())), -2.0);
    // At the solution both independent rows must retain their rank.
    first->x() = -2; second->x() = 8;
    EXPECT_NEAR(system.residuals().norm(), 0.0, 1e-12);
    EXPECT_EQ(system.diagnose(), SystemStatus::UNDER_CONSTRAINED);
}

TEST_F(RequirementSystemTest, AddLineLineParallel) {
    RequirementSystem system(&storage);
    system.addLineLineParallel(line1Id, line2Id);
    
    EXPECT_EQ(system.getAllVars().size(), 6);
}

TEST_F(RequirementSystemTest, AddLineLinePerpendicular) {
    RequirementSystem system(&storage);
    system.addLineLinePerpendicular(line1Id, line2Id);
    
    EXPECT_EQ(system.getAllVars().size(), 6);
}

TEST_F(RequirementSystemTest, AddLineLineAngle) {
    RequirementSystem system(&storage);
    system.addLineLineAngle(line1Id, line2Id, 1.57);
    
    EXPECT_EQ(system.getAllVars().size(), 6);
}

TEST_F(RequirementSystemTest, AddVertical) {
    RequirementSystem system(&storage);
    system.addVertical(line1Id);
    
    EXPECT_EQ(system.getAllVars().size(), 4);
}

TEST_F(RequirementSystemTest, AddHorizontal) {
    RequirementSystem system(&storage);
    system.addHorizontal(line1Id);
    
    EXPECT_EQ(system.getAllVars().size(), 4);
}

TEST_F(RequirementSystemTest, AddArcCenterOnPerpendicular) {
    arcId = storage.createArc(p1Id,p3Id,centerId).value();
    RequirementSystem system(&storage);
    system.addArcCenterOnPerpendicular(arcId);
    
    EXPECT_EQ(system.getAllVars().size(), 6);
}

TEST_F(RequirementSystemTest, UpdateJacobianAndGet) {
    RequirementSystem system(&storage);
    system.addPointPointDist(p1Id, p2Id, 5.0);
    system.updateJ();
    
    auto J = system.J();
    EXPECT_EQ(J.rows(), 1);
    EXPECT_EQ(J.cols(), 4);
}

TEST_F(RequirementSystemTest, JacobianResidualsAndDiagnosisFollowPointCoordinates) {
    RequirementSystem system(&storage);
    system.addPointPointDist(p1Id, p2Id, 5.0);

    const Eigen::MatrixXd initialJ = Eigen::MatrixXd(system.J());
    EXPECT_NEAR(initialJ(0, 0), -0.6, 1e-12);
    EXPECT_NEAR(initialJ(0, 1), -0.8, 1e-12);
    EXPECT_DOUBLE_EQ(system.residuals()[0], 0.0);
    EXPECT_EQ(system.diagnose(), SystemStatus::UNDER_CONSTRAINED);

    auto* p2 = storage.get<Point2D>(p2Id);
    ASSERT_NE(p2, nullptr);
    p2->x() = 0.0;
    p2->y() = 0.0;

    const Eigen::MatrixXd coincidentJ = Eigen::MatrixXd(system.J());
    EXPECT_FALSE(initialJ.isApprox(coincidentJ));
    EXPECT_TRUE(coincidentJ.isZero());
    EXPECT_DOUBLE_EQ(system.residuals()[0], -5.0);
    EXPECT_EQ(system.diagnose(), SystemStatus::SINGULAR_SYSTEM);
    EXPECT_TRUE(Eigen::MatrixXd(system.JTJ()).isZero());

    p2->x() = 5.0;
    const Eigen::MatrixXd movedJ = Eigen::MatrixXd(system.J());
    EXPECT_NEAR(movedJ(0, 0), -1.0, 1e-12);
    EXPECT_NEAR(movedJ(0, 1), 0.0, 1e-12);
    EXPECT_NEAR(movedJ(0, 2), 1.0, 1e-12);
    EXPECT_NEAR(movedJ(0, 3), 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(system.residuals()[0], 0.0);
    EXPECT_EQ(system.diagnose(), SystemStatus::UNDER_CONSTRAINED);
}

TEST_F(RequirementSystemTest, JTJComputation) {
    RequirementSystem system(&storage);
    system.addPointPointDist(p1Id, p2Id, 5.0);
    system.updateJ();
    
    auto JTJ = system.JTJ();
    EXPECT_EQ(JTJ.rows(), 4);
    EXPECT_EQ(JTJ.cols(), 4);
}

TEST_F(RequirementSystemTest, DiagnoseUnderConstrained) {
    RequirementSystem system(&storage);
    system.addHorizontal(line1Id);
    system.updateJ();
    
    auto status = system.diagnose();
    EXPECT_EQ(status, SystemStatus::UNDER_CONSTRAINED);
}

TEST_F(RequirementSystemTest, Clear) {
    RequirementSystem system(&storage);
    system.addPointPointDist(p1Id, p2Id, 5.0);
    system.updateJ();
    
    system.clear();
    
    EXPECT_TRUE(system.getAllVars().empty());
    EXPECT_EQ(system.J().rows(), 0);
}

TEST_F(RequirementSystemTest, MultipleConstraints) {
    RequirementSystem system(&storage);
    
    system.addPointPointDist(p1Id, p2Id, 5.0);
    system.addHorizontal(line1Id);
    system.addVertical(line2Id);
    
    EXPECT_EQ(system.residuals().size(), 3);
    
    system.updateJ();
    auto J = system.J();
    EXPECT_EQ(J.rows(), 3);
}

TEST_F(RequirementSystemTest, SharedVariablesBetweenConstraints) {
    RequirementSystem system(&storage);
    
    system.addPointPointDist(p1Id, p2Id, 5.0);
    system.addPointOnLine(p1Id, line1Id);
    
    auto vars = system.getAllVars();
    EXPECT_LT(vars.size(), 10);
}

TEST_F(RequirementSystemTest, InvalidIdThrows) {
    RequirementSystem system(&storage);
    
    EXPECT_THROW(system.addPointPointDist(ID(999), p2Id, 5.0), std::runtime_error);
    EXPECT_THROW(system.addHorizontal(ID(999)), std::runtime_error);
}

TEST_F(RequirementSystemTest, BuildDependencyGraphEmpty) {
    arcId = storage.createArc(p1Id,p3Id,centerId).value();
    RequirementSystem system(&storage);
    
    auto graph = system.buildDependencyGraph();
    
    EXPECT_TRUE(graph.hasVertex(p1Id));
    EXPECT_TRUE(graph.hasVertex(p2Id));
    EXPECT_TRUE(graph.hasVertex(p3Id));
    EXPECT_TRUE(graph.hasVertex(line1Id));
    EXPECT_TRUE(graph.hasVertex(line2Id));
    EXPECT_TRUE(graph.hasVertex(circleId));
    EXPECT_TRUE(graph.hasVertex(arcId));
}

TEST_F(RequirementSystemTest, BuildDependencyGraphWithConstraints) {
    RequirementSystem system(&storage);
    
    system.addPointPointDist(p1Id, p2Id, 5.0);
    system.addHorizontal(line1Id);
    system.addLineLineParallel(line1Id, line2Id);
    
    auto graph = system.buildDependencyGraph();
    
    EXPECT_TRUE(graph.hasEdge(p1Id, p2Id));
    EXPECT_TRUE(graph.hasEdge(line1Id, line2Id));

    EXPECT_GE(graph.edgeCount(), 2u);
}

TEST_F(RequirementSystemTest, BuildDependencyGraphEdgeWeightIsConstraintId) {
    RequirementSystem system(&storage);
    
    system.addPointPointDist(p1Id, p2Id, 5.0);
    
    auto graph = system.buildDependencyGraph();
    
    EXPECT_TRUE(graph.hasEdge(p1Id, p2Id));

    auto weight = graph.getEdgeWeight(p1Id, p2Id);
    EXPECT_EQ(weight.id, 1u);
}

TEST_F(RequirementSystemTest, BuildDependencyGraphMultiObjectConstraint) {
    RequirementSystem system(&storage);
    
    system.addPointOnLine(p3Id, line1Id);
    
    auto graph = system.buildDependencyGraph();
    
    EXPECT_TRUE(graph.hasEdge(p3Id, line1Id));
}

TEST_F(RequirementSystemTest, AddedRequirementsKeepImplicitArcEquationsLastAndCoordinateOrderStable) {
    arcId = storage.createArc(p1Id, p2Id, centerId).value();
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    const auto distance = system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5));
    system.linearizeConstraints();
    const auto fixed = system.addRequirement(RequirementDescriptor::fixPoint(p3Id));
    const auto input = system.linearizeConstraints();
    ASSERT_TRUE(input.defined);
    ASSERT_EQ(input.equations.size(), 4u);
    EXPECT_EQ(input.equations[0].requirementId, distance);
    EXPECT_EQ(input.equations[1].requirementId, fixed);
    EXPECT_EQ(input.equations[2].requirementId, fixed);
    EXPECT_FALSE(input.equations[3].requirementId);
    const std::vector<VAR> expected{
        storage.get<Point2D>(p1Id)->ptrX(), storage.get<Point2D>(p1Id)->ptrY(),
        storage.get<Point2D>(p2Id)->ptrX(), storage.get<Point2D>(p2Id)->ptrY(),
        storage.get<Point2D>(p3Id)->ptrX(), storage.get<Point2D>(p3Id)->ptrY(),
        storage.get<Point2D>(centerId)->ptrX(), storage.get<Point2D>(centerId)->ptrY()};
    EXPECT_EQ(input.variables, expected);

    const auto explicitArc = system.addRequirement(RequirementDescriptor::arcCenterOnPerpendicular(arcId));
    const auto radius = system.addRequirement(RequirementDescriptor::arcRadius(arcId, 5));
    const auto replaced = system.linearizeConstraints();
    ASSERT_EQ(replaced.equations.size(), 5u);
    EXPECT_EQ(replaced.equations[3].requirementId, explicitArc);
    EXPECT_EQ(replaced.equations[4].requirementId, radius);
}

TEST_F(RequirementSystemTest, FailedAdditionPreservesLinearizationAndNextRequirementId) {
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    const auto first = system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5));
    const auto before = system.linearizeConstraints();
    EXPECT_THROW(system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, ID(999), 1)), std::runtime_error);
    const auto after = system.linearizeConstraints();
    EXPECT_EQ(system.getRequirementCount(), 1u);
    EXPECT_EQ(after.variables, before.variables);
    ASSERT_EQ(after.equations.size(), 1u);
    EXPECT_EQ(after.equations[0].requirementId, first);
    EXPECT_DOUBLE_EQ(after.residuals(0, 0), before.residuals(0, 0));
    EXPECT_EQ(system.addRequirement(RequirementDescriptor::fixPoint(p3Id)), ID(first.id + 1));
}

TEST_F(RequirementSystemTest, ReplacingArcWithSameCountRefreshesImplicitEquation) {
    for (const bool reuseId : {false, true}) {
        SCOPED_TRACE(reuseId);
        const auto oldArc = storage.createArc(p1Id, p2Id, centerId).value();
        RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
        ASSERT_EQ(storage.remove(oldArc), RemoveResult::Ok);
        const auto replacement = storage.createArc(p3Id, p2Id, centerId,
            reuseId ? std::optional<ID>{oldArc} : std::nullopt).value();
        system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5));
        ASSERT_EQ(system.getFunctions().size(), 2u);
        const auto& implicit = system.getFunctions().back();
        EXPECT_EQ(implicit->figureIds(), std::vector<ID>{replacement});
        EXPECT_EQ(implicit->getVars()[0], storage.get<Point2D>(p3Id)->ptrX());
        EXPECT_EQ(implicit->getVars()[1], storage.get<Point2D>(p3Id)->ptrY());
        ArcCenterOnPerpendicularError expected(std::vector<VAR>{
            storage.get<Point2D>(p3Id)->ptrX(), storage.get<Point2D>(p3Id)->ptrY(),
            storage.get<Point2D>(p2Id)->ptrX(), storage.get<Point2D>(p2Id)->ptrY(),
            storage.get<Point2D>(centerId)->ptrX(), storage.get<Point2D>(centerId)->ptrY()});
        EXPECT_DOUBLE_EQ(implicit->mathematical()->evaluate(), expected.evaluate());
        ASSERT_EQ(storage.remove(replacement), RemoveResult::Ok);
    }
}

TEST_F(RequirementSystemTest, BaseClearRestoresRecordedRequirementsOnNextAddition) {
    arcId = storage.createArc(p1Id, p2Id, centerId).value();
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    const auto distance = system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5));
    const auto original = system.linearizeConstraints();
    auto& base = static_cast<RequirementFunctionSystem&>(system);
    base.clear();
    base.clear();
    const auto fixed = system.addRequirement(RequirementDescriptor::fixPoint(p3Id));
    const auto restored = system.linearizeConstraints();
    EXPECT_TRUE(restored.defined);
    EXPECT_EQ(system.getRequirementCount(), 2u);
    ASSERT_EQ(restored.equations.size(), 4u);
    EXPECT_EQ(restored.equations[0].requirementId, distance);
    EXPECT_EQ(restored.equations[1].requirementId, fixed);
    EXPECT_EQ(restored.equations[2].requirementId, fixed);
    EXPECT_FALSE(restored.equations[3].requirementId);
    EXPECT_DOUBLE_EQ(restored.residuals(0, 0), original.residuals(0, 0));
    EXPECT_DOUBLE_EQ(restored.residuals(3, 0), original.residuals(1, 0));

    system.clear();
    EXPECT_EQ(system.getRequirementCount(), 0u);
    const auto next = system.addRequirement(RequirementDescriptor::fixPoint(p1Id));
    const auto cleared = system.linearizeConstraints();
    ASSERT_EQ(cleared.equations.size(), 3u);
    EXPECT_EQ(cleared.equations[0].requirementId, next);
    EXPECT_EQ(cleared.equations[1].requirementId, next);
    EXPECT_FALSE(cleared.equations[2].requirementId);
}

TEST_F(RequirementSystemTest, ReplacingLineWithSameIdRebindsItsRequirements) {
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    const auto horizontal = system.addRequirement(RequirementDescriptor::horizontal(line1Id));
    ASSERT_EQ(storage.remove(line1Id), RemoveResult::Ok);
    ASSERT_EQ(storage.createLine(p3Id, centerId, line1Id), line1Id);
    system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5));
    const auto input = system.linearizeConstraints();
    ASSERT_TRUE(input.defined);
    ASSERT_EQ(input.equations.size(), 2u);
    EXPECT_EQ(input.equations[0].requirementId, horizontal);
    EXPECT_EQ(system.getFunctions().front()->getVars()[0], storage.get<Point2D>(p3Id)->ptrX());
    HorizontalError expected(std::vector<VAR>{
        storage.get<Point2D>(p3Id)->ptrX(), storage.get<Point2D>(p3Id)->ptrY(),
        storage.get<Point2D>(centerId)->ptrX(), storage.get<Point2D>(centerId)->ptrY()});
    EXPECT_DOUBLE_EQ(input.residuals(0, 0), expected.evaluate());
    EXPECT_NE(input.residuals(0, 0), 0);
}

TEST_F(RequirementSystemTest, AdditionRejectsRequirementsWhoseLineWasDeleted) {
    RequirementSystem system(&storage);
    system.addRequirement(RequirementDescriptor::horizontal(line1Id));
    ASSERT_EQ(storage.remove(line1Id), RemoveResult::Ok);
    EXPECT_THROW(system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5)), std::runtime_error);
    EXPECT_EQ(system.getRequirementCount(), 1u);
    ASSERT_EQ(storage.createLine(p3Id, centerId, line1Id), line1Id);
    EXPECT_NO_THROW(system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5)));
    EXPECT_EQ(system.getRequirementCount(), 2u);
    EXPECT_EQ(system.getFunctions().front()->getVars()[0], storage.get<Point2D>(p3Id)->ptrX());
}

TEST_F(RequirementSystemTest, ReplacingCircleRebindsItsRadiusRequirement) {
    RequirementSystem system(&storage, std::nullopt, GeometryPolicy::PRESERVE);
    system.addRequirement(RequirementDescriptor::circleRadius(circleId, 10));
    ASSERT_EQ(storage.remove(circleId), RemoveResult::Ok);
    ASSERT_EQ(storage.createCircle(centerId, 12, circleId), circleId);
    system.addRequirement(RequirementDescriptor::pointPointDist(p1Id, p2Id, 5));
    ASSERT_EQ(system.getFunctions().size(), 2u);
    EXPECT_EQ(system.getFunctions().front()->getVars()[0], storage.get<Circle2D>(circleId)->ptrRadius());
    EXPECT_DOUBLE_EQ(system.getFunctions().front()->mathematical()->evaluate(), 2);
}
