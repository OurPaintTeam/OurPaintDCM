#ifndef OURPAINTDCM_FUNCTION_REQUIREMENTFUNCTIONFACTORY_H
#define OURPAINTDCM_FUNCTION_REQUIREMENTFUNCTIONFACTORY_H

#include "RequirementFunction.h"
#include "Point2D.h"
#include "Line.h"
#include "Circle.h"
#include "Ellipse2D.h"
#include "Curve2D.h"
#include "Arc.h"
#include <memory>
#include <vector>

namespace OurPaintDCM::Function {

/**
 * @brief Factory for creating RequirementFunction objects from geometric figures.
 *
 * Extracts double* pointers from figures and constructs the appropriate
 * constraint functions. All created functions reference the original
 * data in GeometryStorage, so changes are reflected automatically.
 */
class RequirementFunctionFactory {
public:
    // A coincident center may be represented by another live point.
    struct EllipseVariables {
        Figures::Point2D* center;
        double *radiusX, *radiusY, *angle;

        EllipseVariables(Figures::Ellipse2D* ellipse, Figures::Point2D* representative = nullptr)
            : center(representative ? representative : ellipse->center),
              radiusX(&ellipse->radiusX), radiusY(&ellipse->radiusY), angle(&ellipse->angle) {}
        std::vector<VAR> variables() const { return {center->ptrX(), center->ptrY(), radiusX, radiusY, angle}; }
    };
    static std::vector<std::shared_ptr<RequirementFunction>> createFixEllipse(
        EllipseVariables ellipse, std::span<const double> targets = {});
    static std::shared_ptr<RequirementFunction> createEllipseRadiusX(EllipseVariables ellipse, double radius);
    static std::shared_ptr<RequirementFunction> createEllipseRadiusY(EllipseVariables ellipse, double radius);
    static std::shared_ptr<RequirementFunction> createEllipseDiameterX(EllipseVariables ellipse, double diameter);
    static std::shared_ptr<RequirementFunction> createEllipseDiameterY(EllipseVariables ellipse, double diameter);
    static std::shared_ptr<RequirementFunction> createEqualEllipseRadiusX(EllipseVariables a, EllipseVariables b);
    static std::shared_ptr<RequirementFunction> createEqualEllipseRadiusY(EllipseVariables a, EllipseVariables b);
    static std::vector<std::shared_ptr<RequirementFunction>> createEqualEllipseRadii(EllipseVariables a, EllipseVariables b);
    static std::shared_ptr<RequirementFunction> createEllipseAngle(EllipseVariables ellipse, double radians);
    static std::shared_ptr<RequirementFunction> createPointOnEllipse(Figures::Point2D* point, EllipseVariables ellipse);
    static std::shared_ptr<RequirementFunction> createPointEllipseDist(
        Figures::Point2D* point, EllipseVariables ellipse, double distance);
    static std::vector<std::shared_ptr<RequirementFunction>> createLineOnEllipse(
        Figures::Line<Figures::Point2D>* line, EllipseVariables ellipse);
    static std::vector<std::shared_ptr<RequirementFunction>> createLineInEllipse(
        Figures::Line<Figures::Point2D>* line, EllipseVariables ellipse);
    static std::shared_ptr<RequirementFunction> createLineEllipseDist(
        Figures::Line<Figures::Point2D>* line, EllipseVariables ellipse, double distance);
    static std::shared_ptr<RequirementFunction> createNormalToEllipse(
        Figures::Line<Figures::Point2D>* line, EllipseVariables ellipse);
    static std::shared_ptr<RequirementFunction> createLineEllipseTangent(
        Figures::Line<Figures::Point2D>* line, EllipseVariables ellipse, Utils::TangencySide side);
    static std::shared_ptr<RequirementFunction> createEllipseEllipseTangent(
        EllipseVariables first, EllipseVariables second, Utils::CircleTangencyKind kind);
    static std::shared_ptr<RequirementFunction> createEllipseCircleTangent(
        EllipseVariables first, Figures::Point2D* center, double* radius, Utils::CircleTangencyKind kind);
    static std::shared_ptr<RequirementFunction> createEllipseArcTangent(
        EllipseVariables first, Figures::Arc<Figures::Point2D>* arc, Utils::CircleTangencyKind kind);

    struct CurveEndpoint {
        const Figures::Curve2D& curve;
        std::vector<Figures::Point2D*> controls;
        Utils::CurveEnd end;
    };
    static std::vector<std::shared_ptr<RequirementFunction>> createCurveContinuity(
        Utils::RequirementType type, const CurveEndpoint& first, const CurveEndpoint& second);

    static std::shared_ptr<RequirementFunction> createPointPointHorizontal(
        Figures::Point2D* first, Figures::Point2D* second);
    static std::shared_ptr<RequirementFunction> createPointPointVertical(
        Figures::Point2D* first, Figures::Point2D* second);
    static std::vector<std::shared_ptr<RequirementFunction>> createLineArcMidpoint(
        Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc);
    static std::vector<std::shared_ptr<RequirementFunction>> createArcArcMidpoint(
        Figures::Arc<Figures::Point2D>* first, Figures::Arc<Figures::Point2D>* second);
    static std::vector<std::shared_ptr<RequirementFunction>> createLineLineMidpoint(
        Figures::Line<Figures::Point2D>* first, Figures::Line<Figures::Point2D>* second);
    static std::vector<std::shared_ptr<RequirementFunction>> createPointAtArcMidpoint(
        Figures::Point2D* point, Figures::Arc<Figures::Point2D>* arc);
    static std::shared_ptr<RequirementFunction> createPointOnArc(
        Figures::Point2D* point, Figures::Arc<Figures::Point2D>* arc);
    static std::shared_ptr<RequirementFunction> createPointArcDist(
        Figures::Point2D* point, Figures::Arc<Figures::Point2D>* arc, double distance);
    static std::shared_ptr<RequirementFunction> createLineArcDist(
        Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc, double distance);
    static std::shared_ptr<RequirementFunction> createPointPointVerticalDist(
        Figures::Point2D* first, Figures::Point2D* second, double distance);
    static std::shared_ptr<RequirementFunction> createPointPointHorizontalDist(
        Figures::Point2D* first, Figures::Point2D* second, double distance);
    static std::vector<std::shared_ptr<RequirementFunction>> createFixArc(Figures::Arc<Figures::Point2D>* arc);
    template<class MathFunction>
    static std::shared_ptr<RequirementFunction> bind(
        Utils::RequirementType type,
        const std::vector<VAR>& variables, double target = 0.0) {
        return std::make_shared<RequirementFunction>(type,
            std::make_shared<MathFunction>(variables,target));
    }
    /// @brief Create point-line distance function.
    static std::shared_ptr<RequirementFunction> createPointLineDist(
        Figures::Point2D* point,
        Figures::Line<Figures::Point2D>* line,
        double distance
    );

    /// @brief Create point-on-line function.
    static std::shared_ptr<RequirementFunction> createPointOnLine(
        Figures::Point2D* point,
        Figures::Line<Figures::Point2D>* line
    );

    /// @brief Create point-point distance function.
    static std::shared_ptr<RequirementFunction> createPointPointDist(
        Figures::Point2D* p1,
        Figures::Point2D* p2,
        double distance
    );

    /// @brief Create point-on-point function.
    static std::shared_ptr<RequirementFunction> createPointOnPoint(
        Figures::Point2D* p1,
        Figures::Point2D* p2
    );

    /// @brief Create line-circle distance function.
    static std::shared_ptr<RequirementFunction> createLineCircleDist(
        Figures::Line<Figures::Point2D>* line,
        Figures::Circle<Figures::Point2D>* circle,
        double distance
    );

    /// @brief Create line-on-circle function.
    static std::vector<std::shared_ptr<RequirementFunction>> createLineOnCircle(
        Figures::Line<Figures::Point2D>* line,
        Figures::Circle<Figures::Point2D>* circle
    );

    static std::shared_ptr<RequirementFunction> createPointCircleDist(
        Figures::Point2D* point, Figures::Circle<Figures::Point2D>* circle, double distance);
    static std::shared_ptr<RequirementFunction> createPointOnCircle(
        Figures::Point2D* point, Figures::Circle<Figures::Point2D>* circle);
    static std::shared_ptr<RequirementFunction> createLineCircleTangent(
        Figures::Line<Figures::Point2D>* line, Figures::Circle<Figures::Point2D>* circle, Utils::TangencySide side);
    static std::shared_ptr<RequirementFunction> createCircleCircleTangent(
        Figures::Circle<Figures::Point2D>* first, Figures::Circle<Figures::Point2D>* second, Utils::CircleTangencyKind kind);
    /// Supporting-circle tangency; endpoints remain independent.
    static std::shared_ptr<RequirementFunction> createArcLineTangent(
        Figures::Arc<Figures::Point2D>* arc, Figures::Line<Figures::Point2D>* line, Utils::TangencySide side);
    static std::shared_ptr<RequirementFunction> createArcArcTangent(
        Figures::Arc<Figures::Point2D>* first, Figures::Arc<Figures::Point2D>* second, Utils::CircleTangencyKind kind);
    static std::shared_ptr<RequirementFunction> createCircleRadius(
        Figures::Circle<Figures::Point2D>* circle, double radius);
    static std::shared_ptr<RequirementFunction> createArcRadius(
        Figures::Arc<Figures::Point2D>* arc, double radius);
    static std::shared_ptr<RequirementFunction> createArcDiameter(
        Figures::Arc<Figures::Point2D>* arc, double diameter);
    static std::shared_ptr<RequirementFunction> createEqualArcRadius(
        Figures::Arc<Figures::Point2D>* first, Figures::Arc<Figures::Point2D>* second);
    static std::shared_ptr<RequirementFunction> createEqualCircleArcRadius(
        Figures::Circle<Figures::Point2D>* circle, Figures::Arc<Figures::Point2D>* arc);
    static std::shared_ptr<RequirementFunction> createNormalToArc(
        Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc);
    static std::vector<std::shared_ptr<RequirementFunction>> createLineOnArc(
        Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc);
    static std::shared_ptr<RequirementFunction> createArcAngle(
        Figures::Arc<Figures::Point2D>* arc, double angle);
    static std::shared_ptr<RequirementFunction> createCircleDiameter(
        Figures::Circle<Figures::Point2D>* circle, double diameter);
    static std::shared_ptr<RequirementFunction> createEqualLength(
        Figures::Line<Figures::Point2D>* first, Figures::Line<Figures::Point2D>* second);
    static std::shared_ptr<RequirementFunction> createEqualRadius(
        Figures::Circle<Figures::Point2D>* first, Figures::Circle<Figures::Point2D>* second);

    static std::vector<std::shared_ptr<RequirementFunction>> createPointAtMidpoint(
        Figures::Point2D* point, Figures::Line<Figures::Point2D>* line);
    static std::vector<std::shared_ptr<RequirementFunction>> createSymmetricAboutLine(
        Figures::Point2D* p, Figures::Point2D* q, Figures::Line<Figures::Point2D>* axis);
    static std::vector<std::shared_ptr<RequirementFunction>> createSymmetricAboutHorizontal(
        Figures::Point2D* p, Figures::Point2D* q, double y = 0);
    static std::vector<std::shared_ptr<RequirementFunction>> createSymmetricAboutVertical(
        Figures::Point2D* p, Figures::Point2D* q, double x = 0);
    static std::vector<std::shared_ptr<RequirementFunction>> createSymmetricAboutPoint(
        Figures::Point2D* p, Figures::Point2D* q, Figures::Point2D* center);

    /// @brief Create parallel-lines function.
    static std::shared_ptr<RequirementFunction> createLineLineParallel(
        Figures::Line<Figures::Point2D>* l1,
        Figures::Line<Figures::Point2D>* l2
    );

    /// @brief Create perpendicular-lines function.
    static std::shared_ptr<RequirementFunction> createLineLinePerpendicular(
        Figures::Line<Figures::Point2D>* l1,
        Figures::Line<Figures::Point2D>* l2
    );

    /// @brief Create angle-between-lines function.
    static std::shared_ptr<RequirementFunction> createLineLineAngle(
        Figures::Line<Figures::Point2D>* l1,
        Figures::Line<Figures::Point2D>* l2,
        double angle
    );

    /// @brief Create vertical-line function.
    static std::shared_ptr<RequirementFunction> createVertical(
        Figures::Line<Figures::Point2D>* line
    );

    /// @brief Create horizontal-line function.
    static std::shared_ptr<RequirementFunction> createHorizontal(
        Figures::Line<Figures::Point2D>* line
    );

    /// @brief Create arc center perpendicular-bisector function.
    static std::shared_ptr<RequirementFunction> createArcCenterOnPerpendicular(
        Figures::Arc<Figures::Point2D>* arc
    );

    /// @brief Create fix-point functions (one per coordinate).
    static std::vector<std::shared_ptr<RequirementFunction>> createFixPoint(
        Figures::Point2D* point
    );

    /// @brief Create fix-line functions (one per endpoint coordinate).
    static std::vector<std::shared_ptr<RequirementFunction>> createFixLine(
        Figures::Line<Figures::Point2D>* line
    );

    /// @brief Create fix-circle functions (one per center coordinate + radius).
    static std::vector<std::shared_ptr<RequirementFunction>> createFixCircle(
        Figures::Circle<Figures::Point2D>* circle
    );
};

}

#endif
