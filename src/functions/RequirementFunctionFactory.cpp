#include "core/CurveContinuity.h"
#include "core/EllipseErrors.h"
#include "RequirementFunctionFactory.h"
#include "NumericValidation.h"

namespace OurPaintDCM::Function {

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointPointHorizontal(
    Figures::Point2D* first, Figures::Point2D* second) {
    return bind<CoordinateDifferenceError>(Utils::RequirementType::ET_POINTPOINTHORIZONTAL,
        {first->ptrY(), second->ptrY()});
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointPointVertical(
    Figures::Point2D* first, Figures::Point2D* second) {
    return bind<CoordinateDifferenceError>(Utils::RequirementType::ET_POINTPOINTVERTICAL,
        {first->ptrX(), second->ptrX()});
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createLineArcMidpoint(
    Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc) {
    const std::vector<VAR> vars{line->p1->ptrX(), line->p1->ptrY(), line->p2->ptrX(), line->p2->ptrY(),
        arc->p1->ptrX(), arc->p1->ptrY(), arc->p2->ptrX(), arc->p2->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY()};
    return {bind<LineArcMidpointXError>(Utils::RequirementType::ET_LINEARCMIDPOINT, vars),
            bind<LineArcMidpointYError>(Utils::RequirementType::ET_LINEARCMIDPOINT, vars)};
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createArcArcMidpoint(
    Figures::Arc<Figures::Point2D>* first, Figures::Arc<Figures::Point2D>* second) {
    const std::vector<VAR> vars{first->p1->ptrX(), first->p1->ptrY(), first->p2->ptrX(), first->p2->ptrY(),
        first->p_center->ptrX(), first->p_center->ptrY(), second->p1->ptrX(), second->p1->ptrY(),
        second->p2->ptrX(), second->p2->ptrY(), second->p_center->ptrX(), second->p_center->ptrY()};
    return {bind<ArcArcMidpointXError>(Utils::RequirementType::ET_ARCARCMIDPOINT, vars),
            bind<ArcArcMidpointYError>(Utils::RequirementType::ET_ARCARCMIDPOINT, vars)};
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createLineLineMidpoint(
    Figures::Line<Figures::Point2D>* first, Figures::Line<Figures::Point2D>* second) {
    return {bind<MidpointDifferenceError>(Utils::RequirementType::ET_LINELINEMIDPOINT,
                {first->p1->ptrX(), first->p2->ptrX(), second->p1->ptrX(), second->p2->ptrX()}),
            bind<MidpointDifferenceError>(Utils::RequirementType::ET_LINELINEMIDPOINT,
                {first->p1->ptrY(), first->p2->ptrY(), second->p1->ptrY(), second->p2->ptrY()})};
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createPointAtArcMidpoint(
    Figures::Point2D* point, Figures::Arc<Figures::Point2D>* arc) {
    const std::vector<VAR> vars{point->ptrX(), point->ptrY(), arc->p1->ptrX(), arc->p1->ptrY(),
        arc->p2->ptrX(), arc->p2->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY()};
    return {bind<ArcMidpointXError>(Utils::RequirementType::ET_POINTATARCMIDPOINT, vars),
            bind<ArcMidpointYError>(Utils::RequirementType::ET_POINTATARCMIDPOINT, vars)};
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointOnArc(
    Figures::Point2D* point, Figures::Arc<Figures::Point2D>* arc) {
    return bind<PointOnArcError>(Utils::RequirementType::ET_POINTONARC,
        {point->ptrX(), point->ptrY(), arc->p1->ptrX(), arc->p1->ptrY(),
         arc->p_center->ptrX(), arc->p_center->ptrY()});
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointArcDist(
    Figures::Point2D* point, Figures::Arc<Figures::Point2D>* arc, double distance) {
    return bind<PointArcDistanceError>(Utils::RequirementType::ET_POINTARCDIST,
        {point->ptrX(), point->ptrY(), arc->p1->ptrX(), arc->p1->ptrY(),
         arc->p_center->ptrX(), arc->p_center->ptrY()}, distance);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createLineArcDist(
    Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc, double distance) {
    return bind<SectionArcDistanceError>(Utils::RequirementType::ET_LINEARCDIST,
        {line->p1->ptrX(), line->p1->ptrY(), line->p2->ptrX(), line->p2->ptrY(),
         arc->p1->ptrX(), arc->p1->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY()}, distance);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointPointVerticalDist(
    Figures::Point2D* first, Figures::Point2D* second, double distance) {
    return bind<PointPointVerticalDistanceError>(Utils::RequirementType::ET_POINTPOINTVERTICALDIST,
        {first->ptrX(), first->ptrY(), second->ptrX(), second->ptrY()}, distance);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointPointHorizontalDist(
    Figures::Point2D* first, Figures::Point2D* second, double distance) {
    return bind<PointPointHorizontalDistanceError>(Utils::RequirementType::ET_POINTPOINTHORIZONTALDIST,
        {first->ptrX(), first->ptrY(), second->ptrX(), second->ptrY()}, distance);
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createFixArc(Figures::Arc<Figures::Point2D>* arc) {
    std::vector<std::shared_ptr<RequirementFunction>> rows;
    for (auto* point : {arc->p1, arc->p2, arc->p_center}) {
        rows.push_back(bind<FixCoordinateError>(Utils::RequirementType::ET_FIXARC, {point->ptrX()}, point->x()));
        rows.push_back(bind<FixCoordinateError>(Utils::RequirementType::ET_FIXARC, {point->ptrY()}, point->y()));
    }
    return rows;
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointLineDist(
    Figures::Point2D* point,
    Figures::Line<Figures::Point2D>* line,
    double distance
) {
    std::vector<VAR> vars = {
        point->ptrX(), point->ptrY(),
        line->p1->ptrX(), line->p1->ptrY(),
        line->p2->ptrX(), line->p2->ptrY()
    };
    return bind<PointSectionDistanceError>(Utils::RequirementType::ET_POINTLINEDIST, vars, distance);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointOnLine(
    Figures::Point2D* point,
    Figures::Line<Figures::Point2D>* line
) {
    std::vector<VAR> vars = {
        point->ptrX(), point->ptrY(),
        line->p1->ptrX(), line->p1->ptrY(),
        line->p2->ptrX(), line->p2->ptrY()
    };
    return bind<PointOnSectionError>(Utils::RequirementType::ET_POINTONLINE, vars);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointPointDist(
    Figures::Point2D* p1,
    Figures::Point2D* p2,
    double distance
) {
    std::vector<VAR> vars = {
        p1->ptrX(), p1->ptrY(),
        p2->ptrX(), p2->ptrY()
    };
    return bind<PointPointDistanceError>(Utils::RequirementType::ET_POINTPOINTDIST, vars, distance);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointOnPoint(
    Figures::Point2D* p1,
    Figures::Point2D* p2
) {
    std::vector<VAR> vars = {
        p1->ptrX(), p1->ptrY(),
        p2->ptrX(), p2->ptrY()
    };
    return bind<PointOnPointError>(Utils::RequirementType::ET_POINTONPOINT, vars);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createLineCircleDist(
    Figures::Line<Figures::Point2D>* line,
    Figures::Circle<Figures::Point2D>* circle,
    double distance
) {
    std::vector<VAR> vars = {
        line->p1->ptrX(), line->p1->ptrY(),
        line->p2->ptrX(), line->p2->ptrY(),
        circle->center->ptrX(), circle->center->ptrY(),
        circle->ptrRadius()
    };
    return bind<SectionCircleDistanceError>(Utils::RequirementType::ET_LINECIRCLEDIST, vars, distance);
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createLineOnCircle(
    Figures::Line<Figures::Point2D>* line,
    Figures::Circle<Figures::Point2D>* circle
) {
    std::vector<std::shared_ptr<RequirementFunction>> rows;
    for (auto* endpoint : {line->p1,line->p2}) {
        rows.push_back(bind<PointOnCircleError>(Utils::RequirementType::ET_LINEONCIRCLE,
            {endpoint->ptrX(),endpoint->ptrY(),circle->center->ptrX(),circle->center->ptrY(),circle->ptrRadius()}));
    }
    return rows;
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createLineLineParallel(
    Figures::Line<Figures::Point2D>* l1,
    Figures::Line<Figures::Point2D>* l2
) {
    std::vector<VAR> vars = {
        l1->p1->ptrX(), l1->p1->ptrY(),
        l1->p2->ptrX(), l1->p2->ptrY(),
        l2->p1->ptrX(), l2->p1->ptrY(),
        l2->p2->ptrX(), l2->p2->ptrY()
    };
    return bind<SectionSectionParallelError>(Utils::RequirementType::ET_LINELINEPARALLEL, vars);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createLineLinePerpendicular(
    Figures::Line<Figures::Point2D>* l1,
    Figures::Line<Figures::Point2D>* l2
) {
    std::vector<VAR> vars = {
        l1->p1->ptrX(), l1->p1->ptrY(),
        l1->p2->ptrX(), l1->p2->ptrY(),
        l2->p1->ptrX(), l2->p1->ptrY(),
        l2->p2->ptrX(), l2->p2->ptrY()
    };
    return bind<SectionSectionPerpendicularError>(Utils::RequirementType::ET_LINELINEPERPENDICULAR, vars);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createLineCircleTangent(
    Figures::Line<Figures::Point2D>* line, Figures::Circle<Figures::Point2D>* circle, Utils::TangencySide side) {
    return bind<LineCircleTangentError>(Utils::RequirementType::ET_LINECIRCLETANGENT,
        {line->p1->ptrX(),line->p1->ptrY(),line->p2->ptrX(),line->p2->ptrY(),
         circle->center->ptrX(),circle->center->ptrY(),circle->ptrRadius()},static_cast<double>(side));
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createCircleCircleTangent(
    Figures::Circle<Figures::Point2D>* first, Figures::Circle<Figures::Point2D>* second, Utils::CircleTangencyKind kind) {
    return bind<CircleCircleTangentError>(Utils::RequirementType::ET_CIRCLECIRCLETANGENT,
        {first->center->ptrX(),first->center->ptrY(),first->ptrRadius(),
         second->center->ptrX(),second->center->ptrY(),second->ptrRadius()},static_cast<double>(kind));
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createArcLineTangent(
    Figures::Arc<Figures::Point2D>* arc, Figures::Line<Figures::Point2D>* line, Utils::TangencySide side) {
    auto* t=arc->p1;
    auto* c=arc->p_center;
    return bind<ArcLineTangentError>(Utils::RequirementType::ET_ARCLINETANGENT,
        {t->ptrX(),t->ptrY(),c->ptrX(),c->ptrY(),
         line->p1->ptrX(),line->p1->ptrY(),line->p2->ptrX(),line->p2->ptrY()},static_cast<double>(side));
}
std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createArcArcTangent(
    Figures::Arc<Figures::Point2D>* first, Figures::Arc<Figures::Point2D>* second, Utils::CircleTangencyKind kind) {
    auto* p=first->p1; auto* q=second->p1;
    auto* c1=first->p_center; auto* c2=second->p_center;
    return bind<ArcArcTangentError>(Utils::RequirementType::ET_ARCARCTANGENT,
        {p->ptrX(),p->ptrY(),c1->ptrX(),c1->ptrY(),
         q->ptrX(),q->ptrY(),c2->ptrX(),c2->ptrY()},static_cast<double>(kind));
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointCircleDist(
    Figures::Point2D* point, Figures::Circle<Figures::Point2D>* circle, double distance) {
    return bind<PointCircleDistanceError>(Utils::RequirementType::ET_POINTCIRCLEDIST,
        {point->ptrX(), point->ptrY(), circle->center->ptrX(), circle->center->ptrY(), circle->ptrRadius()}, distance);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createPointOnCircle(
    Figures::Point2D* point, Figures::Circle<Figures::Point2D>* circle) {
    return bind<PointOnCircleError>(Utils::RequirementType::ET_POINTONCIRCLE,
        {point->ptrX(), point->ptrY(), circle->center->ptrX(), circle->center->ptrY(), circle->ptrRadius()});
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createCircleRadius(
    Figures::Circle<Figures::Point2D>* circle, double radius) {
    return bind<CircleRadiusError>(Utils::RequirementType::ET_CIRCLERADIUS, {circle->ptrRadius()}, radius);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createArcRadius(
    Figures::Arc<Figures::Point2D>* arc, double radius) {
    Utils::requirePositiveRadius(radius);
    return bind<PointPointDistanceError>(Utils::RequirementType::ET_ARCRADIUS,
        {arc->p1->ptrX(), arc->p1->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY()}, radius);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createArcDiameter(
    Figures::Arc<Figures::Point2D>* arc, double diameter) {
    Utils::requirePositiveRadius(diameter / 2);
    return bind<PointPointDistanceError>(Utils::RequirementType::ET_ARCDIAMETER,
        {arc->p1->ptrX(), arc->p1->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY()}, diameter / 2);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createEqualArcRadius(
    Figures::Arc<Figures::Point2D>* first, Figures::Arc<Figures::Point2D>* second) {
    return bind<EqualLengthError>(Utils::RequirementType::ET_EQUALARCRADIUS,
        {first->p1->ptrX(), first->p1->ptrY(), first->p_center->ptrX(), first->p_center->ptrY(),
         second->p1->ptrX(), second->p1->ptrY(), second->p_center->ptrX(), second->p_center->ptrY()});
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createEqualCircleArcRadius(
    Figures::Circle<Figures::Point2D>* circle, Figures::Arc<Figures::Point2D>* arc) {
    return bind<PointOnCircleError>(Utils::RequirementType::ET_EQUALCIRCLEARCRADIUS,
        {arc->p1->ptrX(), arc->p1->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY(), circle->ptrRadius()});
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createNormalToArc(
    Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc) {
    return bind<PointOnSectionError>(Utils::RequirementType::ET_NORMALTOARC,
        {arc->p_center->ptrX(), arc->p_center->ptrY(), line->p1->ptrX(), line->p1->ptrY(),
         line->p2->ptrX(), line->p2->ptrY()});
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createLineOnArc(
    Figures::Line<Figures::Point2D>* line, Figures::Arc<Figures::Point2D>* arc) {
    std::vector<std::shared_ptr<RequirementFunction>> result;
    for (auto* p : {line->p1, line->p2})
        result.push_back(bind<PointOnArcError>(Utils::RequirementType::ET_LINEONARC,
            {p->ptrX(), p->ptrY(), arc->p1->ptrX(), arc->p1->ptrY(), arc->p_center->ptrX(), arc->p_center->ptrY()}));
    return result;
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createArcAngle(
    Figures::Arc<Figures::Point2D>* arc, double angle) {
    return bind<ArcAngleError>(Utils::RequirementType::ET_ARCANGLE,
        {arc->p1->ptrX(), arc->p1->ptrY(), arc->p2->ptrX(), arc->p2->ptrY(),
         arc->p_center->ptrX(), arc->p_center->ptrY()}, angle);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createCircleDiameter(
    Figures::Circle<Figures::Point2D>* circle, double diameter) {
    Utils::requirePositiveRadius(diameter);
    return bind<CircleRadiusError>(Utils::RequirementType::ET_CIRCLEDIAMETER, {circle->ptrRadius()}, diameter / 2.0);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createEqualLength(
    Figures::Line<Figures::Point2D>* first, Figures::Line<Figures::Point2D>* second) {
    return bind<EqualLengthError>(Utils::RequirementType::ET_EQUALLENGTH,
        {first->p1->ptrX(), first->p1->ptrY(), first->p2->ptrX(), first->p2->ptrY(),
         second->p1->ptrX(), second->p1->ptrY(), second->p2->ptrX(), second->p2->ptrY()});
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createEqualRadius(
    Figures::Circle<Figures::Point2D>* first, Figures::Circle<Figures::Point2D>* second) {
    return bind<EqualRadiusError>(Utils::RequirementType::ET_EQUALRADIUS, {first->ptrRadius(), second->ptrRadius()});
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createPointAtMidpoint(
    Figures::Point2D* point, Figures::Line<Figures::Point2D>* line) {
    return {
        bind<MidpointCoordinateError>(Utils::RequirementType::ET_POINTATMIDPOINT,
            {point->ptrX(), line->p1->ptrX(), line->p2->ptrX()}),
        bind<MidpointCoordinateError>(Utils::RequirementType::ET_POINTATMIDPOINT,
            {point->ptrY(), line->p1->ptrY(), line->p2->ptrY()})
    };
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createSymmetricAboutLine(
    Figures::Point2D* p, Figures::Point2D* q, Figures::Line<Figures::Point2D>* axis) {
    const std::vector<VAR> vars{p->ptrX(),p->ptrY(),q->ptrX(),q->ptrY(),
        axis->p1->ptrX(),axis->p1->ptrY(),axis->p2->ptrX(),axis->p2->ptrY()};
    return {bind<SymmetryAlongError>(Utils::RequirementType::ET_SYMMETRICABOUTLINE,vars),
            bind<SymmetryAcrossError>(Utils::RequirementType::ET_SYMMETRICABOUTLINE,vars)};
}
std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createSymmetricAboutHorizontal(
    Figures::Point2D* p, Figures::Point2D* q, double y) {
    const auto type=Utils::RequirementType::ET_SYMMETRICABOUTHORIZONTAL;
    return {bind<CoordinateDifferenceError>(type,{p->ptrX(),q->ptrX()}),
            bind<CoordinateAverageError>(type,{p->ptrY(),q->ptrY()},y)};
}
std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createSymmetricAboutVertical(
    Figures::Point2D* p, Figures::Point2D* q, double x) {
    const auto type=Utils::RequirementType::ET_SYMMETRICABOUTVERTICAL;
    return {bind<CoordinateDifferenceError>(type,{p->ptrY(),q->ptrY()}),
            bind<CoordinateAverageError>(type,{p->ptrX(),q->ptrX()},x)};
}
std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createSymmetricAboutPoint(
    Figures::Point2D* p, Figures::Point2D* q, Figures::Point2D* c) {
    const auto type=Utils::RequirementType::ET_SYMMETRICABOUTPOINT;
    return {bind<MidpointCoordinateError>(type,{c->ptrX(),p->ptrX(),q->ptrX()}),
            bind<MidpointCoordinateError>(type,{c->ptrY(),p->ptrY(),q->ptrY()})};
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createLineLineAngle(
    Figures::Line<Figures::Point2D>* l1,
    Figures::Line<Figures::Point2D>* l2,
    double angle
) {
    std::vector<VAR> vars = {
        l1->p1->ptrX(), l1->p1->ptrY(),
        l1->p2->ptrX(), l1->p2->ptrY(),
        l2->p1->ptrX(), l2->p1->ptrY(),
        l2->p2->ptrX(), l2->p2->ptrY()
    };
    return bind<SectionSectionAngleError>(Utils::RequirementType::ET_LINELINEANGLE, vars, angle);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createVertical(
    Figures::Line<Figures::Point2D>* line
) {
    std::vector<VAR> vars = {
        line->p1->ptrX(), line->p1->ptrY(),
        line->p2->ptrX(), line->p2->ptrY()
    };
    return bind<VerticalError>(Utils::RequirementType::ET_VERTICAL, vars);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createHorizontal(
    Figures::Line<Figures::Point2D>* line
) {
    std::vector<VAR> vars = {
        line->p1->ptrX(), line->p1->ptrY(),
        line->p2->ptrX(), line->p2->ptrY()
    };
    return bind<HorizontalError>(Utils::RequirementType::ET_HORIZONTAL, vars);
}

std::shared_ptr<RequirementFunction> RequirementFunctionFactory::createArcCenterOnPerpendicular(
    Figures::Arc<Figures::Point2D>* arc
) {
    std::vector<VAR> vars = {
        arc->p1->ptrX(), arc->p1->ptrY(),
        arc->p2->ptrX(), arc->p2->ptrY(),
        arc->p_center->ptrX(), arc->p_center->ptrY()
    };
    return bind<ArcCenterOnPerpendicularError>(Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR, vars);
}
std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createFixPoint(
    Figures::Point2D* point
) {
    return {
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXPOINT, std::vector<VAR>{point->ptrX()}, point->x()),
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXPOINT, std::vector<VAR>{point->ptrY()}, point->y())
    };
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createFixLine(
    Figures::Line<Figures::Point2D>* line
) {
    return {
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE, std::vector<VAR>{line->p1->ptrX()}, line->p1->x()),
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE, std::vector<VAR>{line->p1->ptrY()}, line->p1->y()),
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE, std::vector<VAR>{line->p2->ptrX()}, line->p2->x()),
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE, std::vector<VAR>{line->p2->ptrY()}, line->p2->y())
    };
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createFixCircle(
    Figures::Circle<Figures::Point2D>* circle
) {
    return {
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXCIRCLE, std::vector<VAR>{circle->center->ptrX()}, circle->center->x()),
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXCIRCLE, std::vector<VAR>{circle->center->ptrY()}, circle->center->y()),
        bind<FixCoordinateError>(Utils::RequirementType::ET_FIXCIRCLE, std::vector<VAR>{circle->ptrRadius()}, circle->radius)
    };
}

std::vector<std::shared_ptr<RequirementFunction>> RequirementFunctionFactory::createCurveContinuity(
    Utils::RequirementType type, const CurveEndpoint& first, const CurveEndpoint& second) {
    using enum Utils::RequirementType;
    if (type != ET_CURVEG1 && type != ET_CURVEG2 && type != ET_CURVEG3)
        throw std::invalid_argument("Expected curve continuity G1, G2 or G3");
    const auto endpoint = [](const CurveEndpoint& input, bool incoming) {
        const auto& curve = input.curve;
        if (curve.periodic) throw std::invalid_argument("Joining endpoints requires open curves");
        if (input.controls.size() != curve.pointIds.size())
            throw std::invalid_argument("Curve control count mismatch");
        const bool atEnd = input.end == Utils::CurveEnd::END;
        Math::CurveEndpoint result{{}, curve.basis(atEnd ? curve.lastParameter() : curve.firstParameter()),
                                   atEnd != incoming};
        for (auto* p : input.controls) {
            if (!p) throw std::invalid_argument("Null curve control");
            result.controls.push_back({p->ptrX(), p->ptrY()});
        }
        return result;
    };
    const unsigned order = type == ET_CURVEG1 ? 1 : type == ET_CURVEG2 ? 2 : 3;
    std::vector<std::shared_ptr<RequirementFunction>> rows;
    for (auto& error : Math::curveContinuityErrors(order, endpoint(first, true), endpoint(second, false)))
        rows.push_back(std::make_shared<RequirementFunction>(type, std::move(error)));
    return rows;
}

namespace {
using Binding = std::shared_ptr<RequirementFunction>;
using Point = Figures::Point2D;
using Line = Figures::Line<Point>;

Math::PointCoordinates coordinates(Point* p) { return {p->ptrX(), p->ptrY()}; }

Math::EllipseCoordinates coordinates(RequirementFunctionFactory::EllipseVariables e) {
    return {coordinates(e.center), e.radiusX, e.radiusY, e.angle};
}

Binding pointEllipseBinding(Utils::RequirementType type, Point* p, RequirementFunctionFactory::EllipseVariables e,
                            double distance = 0) {
    return std::make_shared<RequirementFunction>(type,
        Math::pointEllipseError(coordinates(p), coordinates(e), distance, type == Utils::RequirementType::ET_LINEINELLIPSE));
}
} // namespace

using enum Utils::RequirementType;

std::vector<Binding> RequirementFunctionFactory::createFixEllipse(EllipseVariables e, std::span<const double> targets) {
    const auto vars = e.variables();
    if (!targets.empty() && targets.size() != vars.size()) throw std::invalid_argument("Invalid ellipse targets");
    std::vector<Binding> rows;
    for (auto v : vars)
        rows.push_back(bind<FixCoordinateError>(ET_FIXELLIPSE, {v}, targets.empty() ? *v : targets[rows.size()]));
    return rows;
}

Binding RequirementFunctionFactory::createEllipseRadiusX(EllipseVariables e, double radius) {
    return bind<CircleRadiusError>(ET_ELLIPSERADIUSX, {e.radiusX}, radius);
}
Binding RequirementFunctionFactory::createEllipseRadiusY(EllipseVariables e, double radius) {
    return bind<CircleRadiusError>(ET_ELLIPSERADIUSY, {e.radiusY}, radius);
}
Binding RequirementFunctionFactory::createEllipseDiameterX(EllipseVariables e, double diameter) {
    return bind<CircleRadiusError>(ET_ELLIPSEDIAMETERX, {e.radiusX}, diameter / 2);
}
Binding RequirementFunctionFactory::createEllipseDiameterY(EllipseVariables e, double diameter) {
    return bind<CircleRadiusError>(ET_ELLIPSEDIAMETERY, {e.radiusY}, diameter / 2);
}
Binding RequirementFunctionFactory::createEqualEllipseRadiusX(EllipseVariables a, EllipseVariables b) {
    return bind<EqualRadiusError>(ET_EQUALELLIPSERADIUSX, {a.radiusX, b.radiusX});
}
Binding RequirementFunctionFactory::createEqualEllipseRadiusY(EllipseVariables a, EllipseVariables b) {
    return bind<EqualRadiusError>(ET_EQUALELLIPSERADIUSY, {a.radiusY, b.radiusY});
}
std::vector<Binding> RequirementFunctionFactory::createEqualEllipseRadii(EllipseVariables a, EllipseVariables b) {
    return {bind<EqualRadiusError>(ET_EQUALELLIPSERADII, {a.radiusX, b.radiusX}),
            bind<EqualRadiusError>(ET_EQUALELLIPSERADII, {a.radiusY, b.radiusY})};
}

Binding RequirementFunctionFactory::createEllipseAngle(EllipseVariables e, double radians) {
    return std::make_shared<RequirementFunction>(ET_ELLIPSEANGLE, Math::ellipseAngleError(e.angle, radians));
}

Binding RequirementFunctionFactory::createPointOnEllipse(Point* p, EllipseVariables e) {
    return pointEllipseBinding(ET_POINTONELLIPSE, p, e);
}

Binding RequirementFunctionFactory::createPointEllipseDist(Point* p, EllipseVariables e, double distance) {
    return pointEllipseBinding(ET_POINTELLIPSEDIST, p, e, distance);
}

std::vector<Binding> RequirementFunctionFactory::createLineOnEllipse(Line* line, EllipseVariables e) {
    return {pointEllipseBinding(ET_LINEONELLIPSE, line->p1, e), pointEllipseBinding(ET_LINEONELLIPSE, line->p2, e)};
}

std::vector<Binding> RequirementFunctionFactory::createLineInEllipse(Line* line, EllipseVariables e) {
    return {pointEllipseBinding(ET_LINEINELLIPSE, line->p1, e), pointEllipseBinding(ET_LINEINELLIPSE, line->p2, e)};
}

Binding RequirementFunctionFactory::createLineEllipseDist(Line* line, EllipseVariables e, double distance) {
    return std::make_shared<RequirementFunction>(ET_LINEELLIPSEDIST, Math::lineEllipseError(
        coordinates(line->p1), coordinates(line->p2), coordinates(e), Math::LineEllipseRelation::Distance, distance));
}

Binding RequirementFunctionFactory::createNormalToEllipse(Line* line, EllipseVariables e) {
    return std::make_shared<RequirementFunction>(ET_NORMALTOELLIPSE, Math::lineEllipseError(
        coordinates(line->p1), coordinates(line->p2), coordinates(e), Math::LineEllipseRelation::Normal));
}

Binding RequirementFunctionFactory::createLineEllipseTangent(Line* line, EllipseVariables e, Utils::TangencySide side) {
    return std::make_shared<RequirementFunction>(ET_LINEELLIPSETANGENT, Math::lineEllipseError(
        coordinates(line->p1), coordinates(line->p2), coordinates(e), Math::LineEllipseRelation::Tangent,
        static_cast<double>(side)));
}

Binding RequirementFunctionFactory::createEllipseEllipseTangent(
    EllipseVariables a, EllipseVariables b, Utils::CircleTangencyKind kind) {
    return std::make_shared<RequirementFunction>(ET_ELLIPSEELLIPSETANGENT,
        Math::ellipseEllipseTangentError(coordinates(a), coordinates(b), static_cast<double>(kind)));
}

Binding RequirementFunctionFactory::createEllipseCircleTangent(
    EllipseVariables e, Point* center, double* radius, Utils::CircleTangencyKind kind) {
    return std::make_shared<RequirementFunction>(ET_ELLIPSECIRCLETANGENT,
        Math::ellipseCircleTangentError(coordinates(e), coordinates(center), radius, static_cast<double>(kind)));
}

Binding RequirementFunctionFactory::createEllipseArcTangent(
    EllipseVariables e, Figures::Arc<Point>* arc, Utils::CircleTangencyKind kind) {
    return std::make_shared<RequirementFunction>(ET_ELLIPSEARCTANGENT, Math::ellipseArcTangentError(
        coordinates(e), coordinates(arc->p_center), coordinates(arc->p1), static_cast<double>(kind)));
}

} // namespace OurPaintDCM::Function
