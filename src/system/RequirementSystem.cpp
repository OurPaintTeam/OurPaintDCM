#include "RequirementSystem.h"
#include "GeometryGraphBuilder.h"
#include "core/RationalBSplineError.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace {

template <typename T>
T* requireGeometry(T* ptr) {
    if (ptr == nullptr) {
        throw std::runtime_error("Invalid geometry ID or type mismatch");
    }
    return ptr;
}

std::vector<VAR> makePointVars(OurPaintDCM::Figures::Point2D* point) {
    return {point->ptrX(), point->ptrY()};
}

std::vector<VAR> makeTwoPointVars(OurPaintDCM::Figures::Point2D* p1,
                                  OurPaintDCM::Figures::Point2D* p2) {
    return {p1->ptrX(), p1->ptrY(), p2->ptrX(), p2->ptrY()};
}

std::vector<VAR> makePointLineVars(OurPaintDCM::Figures::Point2D* point,
                                   OurPaintDCM::Figures::Point2D* l1,
                                   OurPaintDCM::Figures::Point2D* l2) {
    return {point->ptrX(), point->ptrY(), l1->ptrX(), l1->ptrY(), l2->ptrX(), l2->ptrY()};
}

std::vector<VAR> makeLineLineVars(OurPaintDCM::Figures::Point2D* l1p1,
                                  OurPaintDCM::Figures::Point2D* l1p2,
                                  OurPaintDCM::Figures::Point2D* l2p1,
                                  OurPaintDCM::Figures::Point2D* l2p2) {
    return {
        l1p1->ptrX(), l1p1->ptrY(), l1p2->ptrX(), l1p2->ptrY(),
        l2p1->ptrX(), l2p1->ptrY(), l2p2->ptrX(), l2p2->ptrY()};
}

std::vector<VAR> makeLineCircleVars(OurPaintDCM::Figures::Point2D* l1,
                                    OurPaintDCM::Figures::Point2D* l2,
                                    OurPaintDCM::Figures::Point2D* center,
                                    double* radius) {
    return {
        l1->ptrX(), l1->ptrY(), l2->ptrX(), l2->ptrY(),
        center->ptrX(), center->ptrY(), radius};
}

double initialCurveContactParameter(const OurPaintDCM::Figures::Curve2D& curve,
                                   const std::vector<VAR>& x, const std::vector<VAR>& y) {
    double best = curve.firstParameter();
    long double bestDistance = std::numeric_limits<long double>::infinity();
    const std::size_t end = curve.pointIds.size() + (curve.periodic ? curve.degree : 0);
    for (std::size_t span = curve.degree; span < end; ++span) {
        if (curve.knots[span] == curve.knots[span + 1]) continue;
        for (unsigned sample = 0; sample <= 8; ++sample) {
            const double u = std::lerp(curve.knots[span], curve.knots[span + 1], sample / 8.0);
            long double cx = 0, cy = 0;
            for (const auto& term : curve.basis(u)) {
                cx += term.coefficient * *x[term.index + 1];
                cy += term.coefficient * *y[term.index + 1];
            }
            const auto distance = std::hypot(cx - *x[0], cy - *y[0]);
            if (distance < bestDistance) { bestDistance = distance; best = u; }
        }
    }
    return static_cast<double>((static_cast<long double>(best) - curve.firstParameter()) /
        (static_cast<long double>(curve.lastParameter()) - curve.firstParameter()));
}

} // namespace

namespace OurPaintDCM::System {

RequirementSystem::RequirementSystem(Figures::GeometryStorage* storage,
    std::optional<std::vector<Utils::ID>> figureScope, GeometryPolicy geometryPolicy)
    : _storage(storage), _figureScope(std::move(figureScope)), _geometryPolicy(geometryPolicy) {
    rebuildFunctionsAndAliases();
}

RequirementFunctionSystem::Diagnosis RequirementSystem::diagnoseDetailed() const {
    std::vector<VAR> coordinates;
    std::unordered_set<VAR> seen;
    const auto addCoordinate = [&](VAR coordinate) {
        if (seen.insert(coordinate).second) coordinates.push_back(coordinate);
    };
    const auto addPoint = [&](Utils::ID id) {
        auto* point = resolvePoint(id);
        addCoordinate(point->ptrX());
        addCoordinate(point->ptrY());
    };
    const auto addEllipse = [&](Utils::ID id) {
        auto* ellipse = _storage->get<Figures::Ellipse2D>(id);
        addCoordinate(&ellipse->radiusX);
        addCoordinate(&ellipse->radiusY);
        addCoordinate(&ellipse->angle);
    };
    if (_storage) {
        if (_figureScope) {
            for (auto id : *_figureScope) {
                const auto type = _storage->getType(id);
                if (!type) continue;
                if (*type == Utils::FigureType::ET_POINT2D) addPoint(id);
                else for (auto pointId : _storage->getDependencies(id)) addPoint(pointId);
                if (*type == Utils::FigureType::ET_ELLIPSE) addEllipse(id);
                if (*type == Utils::FigureType::ET_CIRCLE)
                    addCoordinate(_storage->get<Figures::Circle2D>(id)->ptrRadius());
            }
        } else {
            for (const auto& point : _storage->pointsWithIds()) addPoint(point.id);
            for (const auto& ellipse : _storage->ellipsesWithIds()) addEllipse(ellipse.id);
            for (const auto& circle : _storage->circlesWithIds())
                addCoordinate(_storage->get<Figures::Circle2D>(circle.id)->ptrRadius());
        }
    }
    for (const auto& entry : _requirements)
        if (entry.type == Utils::RequirementType::ET_POINTONCURVE && entry.weight != 0)
            addCoordinate(_curveContactParameters->at(entry.id).get());
    return diagnoseWithVariables(coordinates);
}

void RequirementSystem::replaceRequirements(
    const std::vector<Utils::RequirementDescriptor>& descriptors,
    Utils::ID nextRequirementId,
    const std::unordered_map<Utils::ID,std::vector<double>>& fixedTargets) {
    for (const auto& descriptor : descriptors) {
        descriptor.validate();
        if (!descriptor.id.has_value() || descriptor.id->id == 0ULL) {
            throw std::invalid_argument("Restored requirement must have a non-zero ID");
        }
    }
    _requirements.clear();
    _requirements.reserve(descriptors.size());
    for (const auto& descriptor : descriptors) {
        _requirements.push_back({*descriptor.id, descriptor.type, descriptor.objectIds,
                                 descriptor.param, {}, descriptor.weight, descriptor.firstEnd, descriptor.secondEnd});
    }

    for (auto& entry : _requirements) {
        const auto it = fixedTargets.find(entry.id);
        if (it != fixedTargets.end()) entry.fixedTargets = it->second;
    }
    _reqIdGen.set(nextRequirementId);
    rebuildFunctionsAndAliases();
}

Utils::ID RequirementSystem::addRequirement(const Utils::RequirementDescriptor& descriptor) {
    descriptor.validate();

    const Utils::ID previousGeneratorState = _reqIdGen.current();

    Utils::ID reqId;
    if (descriptor.id.has_value()) {
        reqId = *descriptor.id;
        const unsigned long long nextMin = reqId.id + 1ULL;
        if (nextMin > _reqIdGen.current().id) {
            _reqIdGen.set(Utils::ID(nextMin));
        }
    } else {
        reqId = _reqIdGen.nextID();
    }

    _requirements.push_back({reqId, descriptor.type, descriptor.objectIds,
                             descriptor.param, {}, descriptor.weight, descriptor.firstEnd, descriptor.secondEnd});

    try {
        if (!_storage || _boundClearGeneration != clearGeneration() || _boundTopologyRevision != _storage->topologyRevision() ||
            descriptor.type == Utils::RequirementType::ET_POINTONPOINT ||
            descriptor.type == Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR) {
            rebuildFunctionsAndAliases();
        } else {
            auto functions = createRequirementFunctions(_requirements.back());
            const auto count = functions.size();
            insertFunctions(_requirementFunctionCount, std::move(functions));
            _requirementFunctionCount += count;
            if (_geometryPolicy == GeometryPolicy::APPLY_ASSIGNMENTS) {
                applyDirectAssignments();
                synchronizeCoincidentPoints();
            }
        }
    } catch (...) {
        _requirements.pop_back();
        _curveContactParameters->erase(reqId);
        _reqIdGen.set(previousGeneratorState);
        rebuildFunctionsAndAliases();
        throw;
    }

    return reqId;
}

bool RequirementSystem::coincidencesSatisfied(double tolerance) const {
    for (const auto& [representative,group] : _coincidentPointGroups) {
        auto* first=requireGeometry(_storage->get<Figures::Point2D>(representative));
        for (auto id : group) {
            auto* second=requireGeometry(_storage->get<Figures::Point2D>(id));
            PointOnPointError coincidence(makeTwoPointVars(first,second));
            if (!coincidence.satisfied(tolerance)) return false;
        }
    }
    return true;
}

std::vector<std::shared_ptr<Function::RequirementFunction>>
RequirementSystem::createRequirementFunctions(RequirementEntry& entry) {
    const auto resolveLinePoints = [&](Utils::ID lineId) {
        requireGeometry(_storage->get<Figures::Line2D>(lineId));
        const auto dependencies = _storage->getDependencies(lineId);
        if (dependencies.size() != 2) {
            throw std::runtime_error("Line dependencies are inconsistent");
        }
        return std::pair{resolvePoint(dependencies[0]), resolvePoint(dependencies[1])};
    };

    const auto resolveCircleData = [&](Utils::ID circleId) {
        auto* circle = requireGeometry(_storage->get<Figures::Circle2D>(circleId));
        const auto dependencies = _storage->getDependencies(circleId);
        if (dependencies.size() != 1) {
            throw std::runtime_error("Circle dependencies are inconsistent");
        }
        return std::pair{resolvePoint(dependencies[0]), circle->ptrRadius()};
    };

    const auto resolveArcPoints = [&](Utils::ID arcId) {
        requireGeometry(_storage->get<Figures::Arc2D>(arcId));
        const auto dependencies = _storage->getDependencies(arcId);
        if (dependencies.size() != 3) {
            throw std::runtime_error("Arc dependencies are inconsistent");
        }
        return std::tuple{
            resolvePoint(dependencies[0]),
            resolvePoint(dependencies[1]),
            resolvePoint(dependencies[2])};
    };

    using Factory = Function::RequirementFunctionFactory;
    const auto resolveEllipse = [&](Utils::ID id) {
        auto* ellipse = requireGeometry(_storage->get<Figures::Ellipse2D>(id));
        return Factory::EllipseVariables(ellipse, resolvePoint(_storage->getDependencies(id).at(0)));
    };

    const auto resolvedArc = [&](Utils::ID id) {
        const auto [a, b, center] = resolveArcPoints(id);
        return Figures::Arc2D(a, b, center);
    };

    const auto& ids = entry.objectIds;
    std::vector<std::shared_ptr<Function::RequirementFunction>> functions;

    switch (entry.type) {
        case Utils::RequirementType::ET_FIXELLIPSE: {
            auto e = resolveEllipse(ids[0]);
            if (entry.fixedTargets.empty()) {
                auto* center = _storage->get<Figures::Ellipse2D>(ids[0])->center;
                entry.fixedTargets = {center->x(), center->y(), *e.radiusX, *e.radiusY, *e.angle};
            }
            functions = Factory::createFixEllipse(e, entry.fixedTargets);
            break;
        }
        case Utils::RequirementType::ET_ELLIPSERADIUSX:
            functions.push_back(Factory::createEllipseRadiusX(resolveEllipse(ids[0]), *entry.param));
            break;
        case Utils::RequirementType::ET_ELLIPSERADIUSY:
            functions.push_back(Factory::createEllipseRadiusY(resolveEllipse(ids[0]), *entry.param));
            break;
        case Utils::RequirementType::ET_ELLIPSEDIAMETERX:
            functions.push_back(Factory::createEllipseDiameterX(resolveEllipse(ids[0]), *entry.param));
            break;
        case Utils::RequirementType::ET_ELLIPSEDIAMETERY:
            functions.push_back(Factory::createEllipseDiameterY(resolveEllipse(ids[0]), *entry.param));
            break;
        case Utils::RequirementType::ET_EQUALELLIPSERADIUSX:
            functions.push_back(Factory::createEqualEllipseRadiusX(resolveEllipse(ids[0]), resolveEllipse(ids[1])));
            break;
        case Utils::RequirementType::ET_EQUALELLIPSERADIUSY:
            functions.push_back(Factory::createEqualEllipseRadiusY(resolveEllipse(ids[0]), resolveEllipse(ids[1])));
            break;
        case Utils::RequirementType::ET_EQUALELLIPSERADII:
            functions = Factory::createEqualEllipseRadii(resolveEllipse(ids[0]), resolveEllipse(ids[1]));
            break;
        case Utils::RequirementType::ET_ELLIPSEANGLE:
            functions.push_back(Factory::createEllipseAngle(resolveEllipse(ids[0]), *entry.param));
            break;
        case Utils::RequirementType::ET_POINTONELLIPSE:
            functions.push_back(Factory::createPointOnEllipse(resolvePoint(ids[0]), resolveEllipse(ids[1])));
            break;
        case Utils::RequirementType::ET_POINTELLIPSEDIST:
            functions.push_back(Factory::createPointEllipseDist(resolvePoint(ids[0]), resolveEllipse(ids[1]), *entry.param));
            break;
        case Utils::RequirementType::ET_LINEONELLIPSE:
        case Utils::RequirementType::ET_LINEINELLIPSE:
        case Utils::RequirementType::ET_LINEELLIPSEDIST:
        case Utils::RequirementType::ET_NORMALTOELLIPSE:
        case Utils::RequirementType::ET_LINEELLIPSETANGENT: {
            const auto [a, b] = resolveLinePoints(ids[0]);
            Figures::Line2D line(a, b);
            const auto e = resolveEllipse(ids[1]);
            if (entry.type == Utils::RequirementType::ET_LINEONELLIPSE)
                functions = Factory::createLineOnEllipse(&line, e);
            else if (entry.type == Utils::RequirementType::ET_LINEINELLIPSE)
                functions = Factory::createLineInEllipse(&line, e);
            else if (entry.type == Utils::RequirementType::ET_NORMALTOELLIPSE)
                functions.push_back(Factory::createNormalToEllipse(&line, e));
            else if (entry.type == Utils::RequirementType::ET_LINEELLIPSEDIST)
                functions.push_back(Factory::createLineEllipseDist(&line, e, *entry.param));
            else
                functions.push_back(Factory::createLineEllipseTangent(&line, e, static_cast<Utils::TangencySide>(*entry.param)));
            break;
        }
        case Utils::RequirementType::ET_ELLIPSECIRCLETANGENT:
        case Utils::RequirementType::ET_ELLIPSEARCTANGENT:
        case Utils::RequirementType::ET_ELLIPSEELLIPSETANGENT: {
            const auto e = resolveEllipse(ids[0]);
            const auto kind = static_cast<Utils::CircleTangencyKind>(*entry.param);
            if (entry.type == Utils::RequirementType::ET_ELLIPSECIRCLETANGENT) {
                const auto [center, radius] = resolveCircleData(ids[1]);
                functions.push_back(Factory::createEllipseCircleTangent(e, center, radius, kind));
            } else if (entry.type == Utils::RequirementType::ET_ELLIPSEARCTANGENT) {
                auto arc = resolvedArc(ids[1]);
                functions.push_back(Factory::createEllipseArcTangent(e, &arc, kind));
            } else {
                functions.push_back(Factory::createEllipseEllipseTangent(e, resolveEllipse(ids[1]), kind));
            }
            break;
        }
        case Utils::RequirementType::ET_CURVEG1:
        case Utils::RequirementType::ET_CURVEG2:
        case Utils::RequirementType::ET_CURVEG3: {
            const auto endpoint = [&](Utils::ID id, Utils::CurveEnd end) {
                const auto* curve = requireGeometry(_storage->get<Figures::Curve2D>(id));
                Function::RequirementFunctionFactory::CurveEndpoint result{*curve, {}, end};
                for (auto control : curve->pointIds) result.controls.push_back(resolvePoint(control));
                return result;
            };
            functions = Function::RequirementFunctionFactory::createCurveContinuity(
                entry.type, endpoint(ids[0], entry.firstEnd), endpoint(ids[1], entry.secondEnd));
            break;
        }
        case Utils::RequirementType::ET_POINTONCURVE: {
            auto* point = resolvePoint(ids[0]);
            const auto* curve = requireGeometry(_storage->get<Figures::Curve2D>(ids[1]));
            std::vector<VAR> x{point->ptrX()}, y{point->ptrY()};
            for (auto id : curve->pointIds) {
                auto* control = resolvePoint(id);
                x.push_back(control->ptrX());
                y.push_back(control->ptrY());
            }
            auto& parameter = (*_curveContactParameters)[entry.id];
            if (!parameter) parameter = std::make_shared<double>(initialCurveContactParameter(*curve, x, y));
            if (curve->periodic) {
                for (unsigned i = 0; i < curve->degree; ++i) {
                    x.push_back(x[i + 1]);
                    y.push_back(y[i + 1]);
                }
            }
            x.push_back(parameter.get());
            y.push_back(parameter.get());
            for (const auto& coordinates : {x, y})
                functions.push_back(std::make_shared<Function::RequirementFunction>(entry.type,
                    std::make_shared<RationalBSplineError>(coordinates, curve->degree,
                        curve->knots, curve->numericalWeights(), curve->periodic ? 1.0 : 0.0)));
            break;
        }
        case Utils::RequirementType::ET_NORMALTOCIRCLE: {
            const auto [lineP1, lineP2] = resolveLinePoints(ids[0]);
            const auto [center, _] = resolveCircleData(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointOnSectionError>(Utils::RequirementType::ET_POINTONLINE,
                makePointLineVars(center, lineP1, lineP2)));
            break;
        }
        case Utils::RequirementType::ET_POINTLINEDIST: {
            auto* point = resolvePoint(ids[0]);
            const auto [lineP1, lineP2] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointSectionDistanceError>(Utils::RequirementType::ET_POINTLINEDIST,
                makePointLineVars(point, lineP1, lineP2),
                entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_POINTONLINE: {
            auto* point = resolvePoint(ids[0]);
            const auto [lineP1, lineP2] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointOnSectionError>(Utils::RequirementType::ET_POINTONLINE,
                makePointLineVars(point, lineP1, lineP2)));
            break;
        }
        case Utils::RequirementType::ET_POINTPOINTHORIZONTAL:
            functions.push_back(Function::RequirementFunctionFactory::createPointPointHorizontal(
                resolvePoint(ids[0]), resolvePoint(ids[1])));
            break;
        case Utils::RequirementType::ET_POINTPOINTVERTICAL:
            functions.push_back(Function::RequirementFunctionFactory::createPointPointVertical(
                resolvePoint(ids[0]), resolvePoint(ids[1])));
            break;
        case Utils::RequirementType::ET_POINTPOINTVERTICALDIST: {
            auto* first = resolvePoint(ids[0]);
            auto* second = resolvePoint(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::createPointPointVerticalDist(first, second, *entry.param));
            break;
        }
        case Utils::RequirementType::ET_POINTPOINTHORIZONTALDIST: {
            auto* first = resolvePoint(ids[0]);
            auto* second = resolvePoint(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::createPointPointHorizontalDist(first, second, *entry.param));
            break;
        }
        case Utils::RequirementType::ET_POINTPOINTDIST: {
            auto* p1 = resolvePoint(ids[0]);
            auto* p2 = resolvePoint(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointPointDistanceError>(Utils::RequirementType::ET_POINTPOINTDIST,
                makeTwoPointVars(p1, p2),
                entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_POINTONPOINT:
            break;
        case Utils::RequirementType::ET_POINTATARCMIDPOINT: {
            auto* point = resolvePoint(ids[0]);
            const auto [a, b, center] = resolveArcPoints(ids[1]);
            const std::vector<VAR> vars{point->ptrX(), point->ptrY(), a->ptrX(), a->ptrY(),
                b->ptrX(), b->ptrY(), center->ptrX(), center->ptrY()};
            functions.push_back(Function::RequirementFunctionFactory::bind<ArcMidpointXError>(entry.type, vars));
            functions.push_back(Function::RequirementFunctionFactory::bind<ArcMidpointYError>(entry.type, vars));
            break;
        }
        case Utils::RequirementType::ET_LINEARCMIDPOINT: {
            const auto [a, b] = resolveLinePoints(ids[0]);
            const auto [c, d, center] = resolveArcPoints(ids[1]);
            const std::vector<VAR> vars{a->ptrX(), a->ptrY(), b->ptrX(), b->ptrY(), c->ptrX(), c->ptrY(),
                d->ptrX(), d->ptrY(), center->ptrX(), center->ptrY()};
            functions.push_back(Function::RequirementFunctionFactory::bind<LineArcMidpointXError>(entry.type, vars));
            functions.push_back(Function::RequirementFunctionFactory::bind<LineArcMidpointYError>(entry.type, vars));
            break;
        }
        case Utils::RequirementType::ET_ARCARCMIDPOINT: {
            const auto [a, b, c] = resolveArcPoints(ids[0]);
            const auto [d, e, f] = resolveArcPoints(ids[1]);
            const std::vector<VAR> vars{a->ptrX(), a->ptrY(), b->ptrX(), b->ptrY(), c->ptrX(), c->ptrY(),
                d->ptrX(), d->ptrY(), e->ptrX(), e->ptrY(), f->ptrX(), f->ptrY()};
            functions.push_back(Function::RequirementFunctionFactory::bind<ArcArcMidpointXError>(entry.type, vars));
            functions.push_back(Function::RequirementFunctionFactory::bind<ArcArcMidpointYError>(entry.type, vars));
            break;
        }
        case Utils::RequirementType::ET_LINELINEMIDPOINT: {
            const auto [a, b] = resolveLinePoints(ids[0]);
            const auto [c, d] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<MidpointDifferenceError>(entry.type,
                {a->ptrX(), b->ptrX(), c->ptrX(), d->ptrX()}));
            functions.push_back(Function::RequirementFunctionFactory::bind<MidpointDifferenceError>(entry.type,
                {a->ptrY(), b->ptrY(), c->ptrY(), d->ptrY()}));
            break;
        }
        case Utils::RequirementType::ET_POINTATMIDPOINT: {
            auto* point = resolvePoint(ids[0]);
            const auto [a, b] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<MidpointCoordinateError>(entry.type,
                {point->ptrX(), a->ptrX(), b->ptrX()}));
            functions.push_back(Function::RequirementFunctionFactory::bind<MidpointCoordinateError>(entry.type,
                {point->ptrY(), a->ptrY(), b->ptrY()}));
            break;
        }
        case Utils::RequirementType::ET_SYMMETRICABOUTLINE: {
            auto* p=resolvePoint(ids[0]);
            auto* q=resolvePoint(ids[1]);
            const auto [a,b]=resolveLinePoints(ids[2]);
            Figures::Line2D axis(a,b);
            for (auto& row : Function::RequirementFunctionFactory::createSymmetricAboutLine(p,q,&axis))
                functions.push_back(row);
            break;
        }
        case Utils::RequirementType::ET_SYMMETRICABOUTHORIZONTAL:
        case Utils::RequirementType::ET_SYMMETRICABOUTVERTICAL: {
            auto* p=resolvePoint(ids[0]);
            auto* q=resolvePoint(ids[1]);
            const auto rows=entry.type == Utils::RequirementType::ET_SYMMETRICABOUTHORIZONTAL
                ? Function::RequirementFunctionFactory::createSymmetricAboutHorizontal(p,q,entry.param.value())
                : Function::RequirementFunctionFactory::createSymmetricAboutVertical(p,q,entry.param.value());
            for (const auto& row : rows) functions.push_back(row);
            break;
        }
        case Utils::RequirementType::ET_SYMMETRICABOUTPOINT: {
            for (auto& row : Function::RequirementFunctionFactory::createSymmetricAboutPoint(
                resolvePoint(ids[0]),resolvePoint(ids[1]),resolvePoint(ids[2]))) functions.push_back(row);
            break;
        }
        case Utils::RequirementType::ET_POINTARCDIST: {
            auto* point = resolvePoint(ids[0]);
            const auto [a, b, center] = resolveArcPoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointArcDistanceError>(entry.type,
                makePointLineVars(point, a, center), entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_POINTONARC: {
            auto* point = resolvePoint(ids[0]);
            const auto [a, b, center] = resolveArcPoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointOnArcError>(entry.type,
                makePointLineVars(point, a, center)));
            break;
        }
        case Utils::RequirementType::ET_POINTCIRCLEDIST: {
            auto* point = resolvePoint(ids[0]);
            const auto [center, radius] = resolveCircleData(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointCircleDistanceError>(entry.type,
                {point->ptrX(), point->ptrY(), center->ptrX(), center->ptrY(), radius}, entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_POINTONCIRCLE: {
            auto* point = resolvePoint(ids[0]);
            const auto [center, radius] = resolveCircleData(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<PointOnCircleError>(entry.type,
                {point->ptrX(), point->ptrY(), center->ptrX(), center->ptrY(), radius}));
            break;
        }
        case Utils::RequirementType::ET_ARCANGLE: {
            const auto [a, b, center] = resolveArcPoints(ids[0]);
            functions.push_back(Function::RequirementFunctionFactory::bind<ArcAngleError>(entry.type,
                {a->ptrX(), a->ptrY(), b->ptrX(), b->ptrY(), center->ptrX(), center->ptrY()}, entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_ARCDIAMETER:
        case Utils::RequirementType::ET_ARCRADIUS: {
            auto arc = resolvedArc(ids[0]);
            functions.push_back(entry.type == Utils::RequirementType::ET_ARCDIAMETER
                ? Function::RequirementFunctionFactory::createArcDiameter(&arc, *entry.param)
                : Function::RequirementFunctionFactory::createArcRadius(&arc, *entry.param));
            break;
        }
        case Utils::RequirementType::ET_CIRCLERADIUS:
        case Utils::RequirementType::ET_CIRCLEDIAMETER: {
            auto* circle = requireGeometry(_storage->get<Figures::Circle2D>(ids[0]));
            const double target = entry.type == Utils::RequirementType::ET_CIRCLEDIAMETER
                ? entry.param.value() / 2.0 : entry.param.value();
            functions.push_back(Function::RequirementFunctionFactory::bind<CircleRadiusError>(entry.type,
                {circle->ptrRadius()}, target));
            break;
        }
        case Utils::RequirementType::ET_EQUALLENGTH: {
            const auto [a, b] = resolveLinePoints(ids[0]);
            const auto [c, d] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<EqualLengthError>(entry.type,
                makeLineLineVars(a, b, c, d)));
            break;
        }
        case Utils::RequirementType::ET_EQUALARCRADIUS: {
            auto first = resolvedArc(ids[0]);
            auto second = resolvedArc(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::createEqualArcRadius(&first, &second));
            break;
        }
        case Utils::RequirementType::ET_EQUALCIRCLEARCRADIUS: {
            auto* circle = requireGeometry(_storage->get<Figures::Circle2D>(ids[0]));
            auto arc = resolvedArc(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::createEqualCircleArcRadius(circle, &arc));
            break;
        }
        case Utils::RequirementType::ET_NORMALTOARC:
        case Utils::RequirementType::ET_LINEONARC: {
            const auto [p, q] = resolveLinePoints(ids[0]);
            Figures::Line2D line(p, q);
            auto arc = resolvedArc(ids[1]);
            if (entry.type == Utils::RequirementType::ET_NORMALTOARC)
                functions.push_back(Function::RequirementFunctionFactory::createNormalToArc(&line, &arc));
            else
                functions = Function::RequirementFunctionFactory::createLineOnArc(&line, &arc);
            break;
        }
        case Utils::RequirementType::ET_EQUALRADIUS: {
            auto* first = requireGeometry(_storage->get<Figures::Circle2D>(ids[0]));
            auto* second = requireGeometry(_storage->get<Figures::Circle2D>(ids[1]));
            functions.push_back(Function::RequirementFunctionFactory::bind<EqualRadiusError>(entry.type,
                {first->ptrRadius(), second->ptrRadius()}));
            break;
        }
        case Utils::RequirementType::ET_LINECIRCLEDIST: {
            const auto [lineP1, lineP2] = resolveLinePoints(ids[0]);
            const auto [center, radius] = resolveCircleData(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<SectionCircleDistanceError>(Utils::RequirementType::ET_LINECIRCLEDIST,
                makeLineCircleVars(lineP1, lineP2, center, radius),
                entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_LINEARCDIST: {
            const auto [a, b] = resolveLinePoints(ids[0]);
            const auto [p, q, center] = resolveArcPoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<SectionArcDistanceError>(entry.type,
                {a->ptrX(), a->ptrY(), b->ptrX(), b->ptrY(), p->ptrX(), p->ptrY(),
                 center->ptrX(), center->ptrY()}, entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_LINECIRCLETANGENT:
        case Utils::RequirementType::ET_ARCLINETANGENT: {
            const bool arcFirst=entry.type == Utils::RequirementType::ET_ARCLINETANGENT;
            const auto [a,b]=resolveLinePoints(ids[arcFirst ? 1 : 0]);
            const auto circularId=ids[arcFirst ? 0 : 1];
            if (!arcFirst && _storage->getType(circularId) == Utils::FigureType::ET_CIRCLE) {
                const auto [center,radius]=resolveCircleData(circularId);
                functions.push_back(Function::RequirementFunctionFactory::bind<LineCircleTangentError>(entry.type,
                    makeLineCircleVars(a,b,center,radius),entry.param.value()));
            } else {
                const auto [p,q,c]=resolveArcPoints(circularId);
                functions.push_back(Function::RequirementFunctionFactory::bind<ArcLineTangentError>(entry.type,
                    {p->ptrX(),p->ptrY(),c->ptrX(),c->ptrY(),
                     a->ptrX(),a->ptrY(),b->ptrX(),b->ptrY()},entry.param.value()));
            }
            break;
        }
        case Utils::RequirementType::ET_CIRCLECIRCLETANGENT:
        case Utils::RequirementType::ET_ARCARCTANGENT: {
            const bool firstCircle=_storage->getType(ids[0]) == Utils::FigureType::ET_CIRCLE;
            const bool secondCircle=_storage->getType(ids[1]) == Utils::FigureType::ET_CIRCLE;
            if (entry.type == Utils::RequirementType::ET_ARCARCTANGENT) {
                requireGeometry(_storage->get<Figures::Arc2D>(ids[0]));
                requireGeometry(_storage->get<Figures::Arc2D>(ids[1]));
            }
            if (firstCircle && secondCircle) {
                const auto [c1,r1]=resolveCircleData(ids[0]);
                const auto [c2,r2]=resolveCircleData(ids[1]);
                functions.push_back(Function::RequirementFunctionFactory::bind<CircleCircleTangentError>(entry.type,
                    {c1->ptrX(),c1->ptrY(),r1,c2->ptrX(),c2->ptrY(),r2},entry.param.value()));
            } else if (!firstCircle && !secondCircle) {
                const auto [a,b,c1]=resolveArcPoints(ids[0]);
                const auto [c,d,c2]=resolveArcPoints(ids[1]);
                functions.push_back(Function::RequirementFunctionFactory::bind<ArcArcTangentError>(entry.type,
                    {a->ptrX(),a->ptrY(),c1->ptrX(),c1->ptrY(),
                     c->ptrX(),c->ptrY(),c2->ptrX(),c2->ptrY()},entry.param.value()));
            } else {
                const auto [center,radius]=resolveCircleData(ids[firstCircle ? 0 : 1]);
                const auto [p,q,c]=resolveArcPoints(ids[firstCircle ? 1 : 0]);
                double kind=entry.param.value();
                // Canonical math order is circle, arc; containment follows descriptor order.
                if (!firstCircle && kind != 0) kind=3-kind;
                functions.push_back(Function::RequirementFunctionFactory::bind<CircleArcTangentError>(entry.type,
                    {center->ptrX(),center->ptrY(),radius,p->ptrX(),p->ptrY(),c->ptrX(),c->ptrY()},kind));
            }
            break;
        }
        case Utils::RequirementType::ET_LINEONCIRCLE: {
            const auto [lineP1, lineP2] = resolveLinePoints(ids[0]);
            const auto [center, radius] = resolveCircleData(ids[1]);
            for (auto* endpoint : {lineP1, lineP2}) {
                functions.push_back(Function::RequirementFunctionFactory::bind<PointOnCircleError>(Utils::RequirementType::ET_LINEONCIRCLE,
                    std::vector<VAR>{endpoint->ptrX(), endpoint->ptrY(),
                                     center->ptrX(), center->ptrY(), radius}));
            }
            break;
        }
        case Utils::RequirementType::ET_LINEINCIRCLE:
            throw std::runtime_error("LineInCircle requirement is not yet supported via unified interface");
        case Utils::RequirementType::ET_LINELINEPARALLEL: {
            const auto [l1p1, l1p2] = resolveLinePoints(ids[0]);
            const auto [l2p1, l2p2] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<SectionSectionParallelError>(Utils::RequirementType::ET_LINELINEPARALLEL,
                makeLineLineVars(l1p1, l1p2, l2p1, l2p2)));
            break;
        }
        case Utils::RequirementType::ET_LINELINEPERPENDICULAR: {
            const auto [l1p1, l1p2] = resolveLinePoints(ids[0]);
            const auto [l2p1, l2p2] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<SectionSectionPerpendicularError>(Utils::RequirementType::ET_LINELINEPERPENDICULAR,
                makeLineLineVars(l1p1, l1p2, l2p1, l2p2)));
            break;
        }
        case Utils::RequirementType::ET_LINELINEANGLE: {
            const auto [l1p1, l1p2] = resolveLinePoints(ids[0]);
            const auto [l2p1, l2p2] = resolveLinePoints(ids[1]);
            functions.push_back(Function::RequirementFunctionFactory::bind<SectionSectionAngleError>(Utils::RequirementType::ET_LINELINEANGLE,
                makeLineLineVars(l1p1, l1p2, l2p1, l2p2),
                entry.param.value()));
            break;
        }
        case Utils::RequirementType::ET_VERTICAL: {
            const auto [lineP1, lineP2] = resolveLinePoints(ids[0]);
            functions.push_back(Function::RequirementFunctionFactory::bind<VerticalError>(Utils::RequirementType::ET_VERTICAL,
                makeTwoPointVars(lineP1, lineP2)));
            break;
        }
        case Utils::RequirementType::ET_HORIZONTAL: {
            const auto [lineP1, lineP2] = resolveLinePoints(ids[0]);
            functions.push_back(Function::RequirementFunctionFactory::bind<HorizontalError>(Utils::RequirementType::ET_HORIZONTAL,
                makeTwoPointVars(lineP1, lineP2)));
            break;
        }
        case Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR: {
            const auto [arcP1, arcP2, center] = resolveArcPoints(ids[0]);
            functions.push_back(Function::RequirementFunctionFactory::bind<ArcCenterOnPerpendicularError>(Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR,
                std::vector<VAR>{
                    arcP1->ptrX(), arcP1->ptrY(),
                    arcP2->ptrX(), arcP2->ptrY(),
                    center->ptrX(), center->ptrY()}));
            break;
        }
        case Utils::RequirementType::ET_FIXPOINT: {
            auto* originalPoint = requireGeometry(_storage->get<Figures::Point2D>(ids[0]));
            auto* point = resolvePoint(ids[0]);
            if (entry.fixedTargets.empty()) entry.fixedTargets = {originalPoint->x(),originalPoint->y()};
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXPOINT,
                std::vector<VAR>{point->ptrX()},
                entry.fixedTargets.at(0)));
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXPOINT,
                std::vector<VAR>{point->ptrY()},
                entry.fixedTargets.at(1)));
            break;
        }
        case Utils::RequirementType::ET_FIXLINE: {
            requireGeometry(_storage->get<Figures::Line2D>(ids[0]));
            const auto dependencies = _storage->getDependencies(ids[0]);
            if (dependencies.size() != 2) {
                throw std::runtime_error("Line dependencies are inconsistent");
            }
            auto* originalP1 = requireGeometry(_storage->get<Figures::Point2D>(dependencies[0]));
            auto* originalP2 = requireGeometry(_storage->get<Figures::Point2D>(dependencies[1]));
            const auto [lineP1, lineP2] = resolveLinePoints(ids[0]);
            if (entry.fixedTargets.empty()) entry.fixedTargets = {originalP1->x(),originalP1->y(),originalP2->x(),originalP2->y()};
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE,
                std::vector<VAR>{lineP1->ptrX()},
                entry.fixedTargets.at(0)));
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE,
                std::vector<VAR>{lineP1->ptrY()},
                entry.fixedTargets.at(1)));
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE,
                std::vector<VAR>{lineP2->ptrX()},
                entry.fixedTargets.at(2)));
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXLINE,
                std::vector<VAR>{lineP2->ptrY()},
                entry.fixedTargets.at(3)));
            break;
        }
        case Utils::RequirementType::ET_FIXARC: {
            const auto [a, b, center] = resolveArcPoints(ids[0]);
            if (entry.fixedTargets.empty()) {
                for (const auto id : _storage->getDependencies(ids[0])) {
                    auto* point = requireGeometry(_storage->get<Figures::Point2D>(id));
                    entry.fixedTargets.push_back(point->x());
                    entry.fixedTargets.push_back(point->y());
                }
            }
            std::size_t i = 0;
            for (auto* point : {a, b, center}) {
                for (auto* coordinate : {point->ptrX(), point->ptrY()}) {
                    functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(entry.type,
                        {coordinate}, entry.fixedTargets.at(i++)));
                }
            }
            break;
        }
        case Utils::RequirementType::ET_FIXCIRCLE: {
            const auto [center, radius] = resolveCircleData(ids[0]);
            auto* circle = requireGeometry(_storage->get<Figures::Circle2D>(ids[0]));
            const auto dependencies = _storage->getDependencies(ids[0]);
            if (dependencies.size() != 1) {
                throw std::runtime_error("Circle dependencies are inconsistent");
            }
            auto* originalCenter = requireGeometry(_storage->get<Figures::Point2D>(dependencies[0]));
            if (entry.fixedTargets.empty()) entry.fixedTargets = {originalCenter->x(),originalCenter->y(),circle->radius};
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXCIRCLE,
                std::vector<VAR>{center->ptrX()},
                entry.fixedTargets.at(0)));
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXCIRCLE,
                std::vector<VAR>{center->ptrY()},
                entry.fixedTargets.at(1)));
            functions.push_back(Function::RequirementFunctionFactory::bind<FixCoordinateError>(Utils::RequirementType::ET_FIXCIRCLE,
                std::vector<VAR>{radius},
                entry.fixedTargets.at(2)));
            break;
        }
    }
    for (const auto& function : functions) {
        function->setWeight(entry.type == Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR && entry.weight > 0
            ? std::max(1.0,entry.weight) : entry.weight);
        function->setRequirementId(entry.id);
        function->setFigureIds(entry.objectIds);
    }
    return functions;
}

void RequirementSystem::rebuildFunctionsAndAliases() {
    RequirementFunctionSystem::clear();
    _boundClearGeneration = clearGeneration();
    _pointRepresentative.clear();
    _coincidentPointGroups.clear();

    if (_storage == nullptr) {
        return;
    }

    std::unordered_map<Utils::ID, Utils::ID> parent;

    const std::function<Utils::ID(Utils::ID)> findRoot = [&](Utils::ID pointId) -> Utils::ID {
        auto it = parent.find(pointId);
        if (it == parent.end() || it->second == pointId) {
            return pointId;
        }
        const Utils::ID root = findRoot(it->second);
        it->second = root;
        return root;
    };

    const auto unite = [&](Utils::ID first, Utils::ID second) {
        parent.try_emplace(first, first);
        parent.try_emplace(second, second);

        const Utils::ID firstRoot = findRoot(first);
        const Utils::ID secondRoot = findRoot(second);
        if (firstRoot == secondRoot) {
            return;
        }

        if (firstRoot < secondRoot) {
            parent[firstRoot] = secondRoot;
        } else {
            parent[secondRoot] = firstRoot;
        }
    };

    for (const auto& entry : _requirements) {
        if (entry.weight == 0) continue;
        if (entry.type != Utils::RequirementType::ET_POINTONPOINT) continue;

        requireGeometry(_storage->get<Figures::Point2D>(entry.objectIds[0]));
        requireGeometry(_storage->get<Figures::Point2D>(entry.objectIds[1]));
        unite(entry.objectIds[0], entry.objectIds[1]);
    }

    for (const auto& [pointId, _] : parent) {
        const Utils::ID representative = findRoot(pointId);
        _pointRepresentative[pointId] = representative;
        _coincidentPointGroups[representative].push_back(pointId);
    }

    for (auto& [_, group] : _coincidentPointGroups) {
        std::sort(group.begin(), group.end(), [](Utils::ID lhs, Utils::ID rhs) {
            return lhs.id < rhs.id;
        });
    }

    for (auto& entry : _requirements)
        for (auto& function : createRequirementFunctions(entry)) addFunction(std::move(function));
    _requirementFunctionCount = getFunctions().size();

    // Every arc requires a valid chord and equal endpoint radii, including arcs
    // with no user requirement. Local systems attach only arcs in their scope.
    for (const auto& ref : _storage->arcsWithIds()) {
        if (_figureScope && std::find(_figureScope->begin(),_figureScope->end(),ref.id) == _figureScope->end()) continue;
        const bool explicitlyActive = std::any_of(_requirements.begin(),_requirements.end(),[&](const auto& e) {
            return e.type == Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR && e.weight > 0 && e.objectIds[0] == ref.id;
        });
        if (explicitlyActive) continue;
        const auto dependencies = _storage->getDependencies(ref.id);
        auto* a = resolvePoint(dependencies.at(0));
        auto* b = resolvePoint(dependencies.at(1));
        auto* c = resolvePoint(dependencies.at(2));
        addFunction(Function::RequirementFunctionFactory::bind<ArcCenterOnPerpendicularError>(Utils::RequirementType::ET_ARCCENTERONPERPENDICULAR,
            {a->ptrX(),a->ptrY(),b->ptrX(),b->ptrY(),c->ptrX(),c->ptrY()}));
        getFunctions().back()->setFigureIds({ref.id});
    }
    if (_geometryPolicy == GeometryPolicy::APPLY_ASSIGNMENTS) {
        applyDirectAssignments();
        synchronizeCoincidentPoints();
    }
    _boundTopologyRevision = _storage->topologyRevision();
}

const RequirementSystem::RequirementEntry* RequirementSystem::getRequirement(Utils::ID reqId) const noexcept {
    for (const auto& entry : _requirements) {
        if (entry.id == reqId) {
            return &entry;
        }
    }
    return nullptr;
}

bool RequirementSystem::hasRequirement(Utils::ID reqId) const noexcept {
    return getRequirement(reqId) != nullptr;
}

std::optional<Utils::RequirementType> RequirementSystem::getRequirementType(Utils::ID reqId) const noexcept {
    const auto* entry = getRequirement(reqId);
    if (entry == nullptr) {
        return std::nullopt;
    }
    return entry->type;
}

std::optional<std::vector<Utils::ID>> RequirementSystem::getRequirementObjectIds(Utils::ID reqId) const noexcept {
    const auto* entry = getRequirement(reqId);
    if (entry == nullptr) {
        return std::nullopt;
    }
    return entry->objectIds;
}

std::optional<double> RequirementSystem::getRequirementParam(Utils::ID reqId) const noexcept {
    const auto* entry = getRequirement(reqId);
    if (entry == nullptr) {
        return std::nullopt;
    }
    return entry->param;
}

void RequirementSystem::addPointLineDist(Utils::ID pointId, Utils::ID lineId, double dist) {
    addRequirement(Utils::RequirementDescriptor::pointLineDist(pointId, lineId, dist));
}

void RequirementSystem::addPointOnLine(Utils::ID pointId, Utils::ID lineId) {
    addRequirement(Utils::RequirementDescriptor::pointOnLine(pointId, lineId));
}

void RequirementSystem::addNormalToCircle(Utils::ID lineId, Utils::ID circleId) {
    addRequirement(Utils::RequirementDescriptor::normalToCircle(lineId, circleId));
}

void RequirementSystem::addPointPointDist(Utils::ID p1Id, Utils::ID p2Id, double dist) {
    addRequirement(Utils::RequirementDescriptor::pointPointDist(p1Id, p2Id, dist));
}

void RequirementSystem::addPointOnPoint(Utils::ID p1Id, Utils::ID p2Id) {
    addRequirement(Utils::RequirementDescriptor::pointOnPoint(p1Id, p2Id));
}

void RequirementSystem::addLineCircleDist(Utils::ID lineId, Utils::ID circleId, double dist) {
    addRequirement(Utils::RequirementDescriptor::lineCircleDist(lineId, circleId, dist));
}

void RequirementSystem::addLineOnCircle(Utils::ID lineId, Utils::ID circleId) {
    addRequirement(Utils::RequirementDescriptor::lineOnCircle(lineId, circleId));
}

void RequirementSystem::addPointOnCircle(Utils::ID pointId, Utils::ID circleId) {
    addRequirement(Utils::RequirementDescriptor::pointOnCircle(pointId, circleId));
}

void RequirementSystem::addPointCircleDist(Utils::ID pointId, Utils::ID circleId, double distance) {
    addRequirement(Utils::RequirementDescriptor::pointCircleDist(pointId, circleId, distance));
}

void RequirementSystem::addCircleRadius(Utils::ID circleId, double radius) {
    addRequirement(Utils::RequirementDescriptor::circleRadius(circleId, radius));
}

void RequirementSystem::addArcRadius(Utils::ID arcId, double radius) {
    addRequirement(Utils::RequirementDescriptor::arcRadius(arcId, radius));
}

void RequirementSystem::addArcDiameter(Utils::ID arc, double diameter) {
    addRequirement(Utils::RequirementDescriptor::arcDiameter(arc, diameter));
}

void RequirementSystem::addEqualArcRadius(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::equalArcRadius(first, second));
}

void RequirementSystem::addEqualCircleArcRadius(Utils::ID circle, Utils::ID arc) {
    addRequirement(Utils::RequirementDescriptor::equalCircleArcRadius(circle, arc));
}

void RequirementSystem::addNormalToArc(Utils::ID line, Utils::ID arc) {
    addRequirement(Utils::RequirementDescriptor::normalToArc(line, arc));
}

void RequirementSystem::addLineOnArc(Utils::ID line, Utils::ID arc) {
    addRequirement(Utils::RequirementDescriptor::lineOnArc(line, arc));
}

void RequirementSystem::addPointOnCurve(Utils::ID point, Utils::ID curve) {
    addRequirement(Utils::RequirementDescriptor::pointOnCurve(point, curve));
}

void RequirementSystem::addCurveG1(Utils::ID first, Utils::ID second, Utils::CurveEnd from, Utils::CurveEnd to) {
    addRequirement(Utils::RequirementDescriptor::curveG1(first, second, from, to));
}

void RequirementSystem::addCurveG2(Utils::ID first, Utils::ID second, Utils::CurveEnd from, Utils::CurveEnd to) {
    addRequirement(Utils::RequirementDescriptor::curveG2(first, second, from, to));
}

void RequirementSystem::addCurveG3(Utils::ID first, Utils::ID second, Utils::CurveEnd from, Utils::CurveEnd to) {
    addRequirement(Utils::RequirementDescriptor::curveG3(first, second, from, to));
}

void RequirementSystem::addFixEllipse(Utils::ID ellipse) {
    addRequirement(Utils::RequirementDescriptor::fixEllipse(ellipse));
}

void RequirementSystem::addEllipseRadiusX(Utils::ID ellipse, double radius) {
    addRequirement(Utils::RequirementDescriptor::ellipseRadiusX(ellipse, radius));
}

void RequirementSystem::addEllipseRadiusY(Utils::ID ellipse, double radius) {
    addRequirement(Utils::RequirementDescriptor::ellipseRadiusY(ellipse, radius));
}

void RequirementSystem::addEllipseDiameterX(Utils::ID ellipse, double diameter) {
    addRequirement(Utils::RequirementDescriptor::ellipseDiameterX(ellipse, diameter));
}

void RequirementSystem::addEllipseDiameterY(Utils::ID ellipse, double diameter) {
    addRequirement(Utils::RequirementDescriptor::ellipseDiameterY(ellipse, diameter));
}

void RequirementSystem::addEllipseAngle(Utils::ID ellipse, double radians) {
    addRequirement(Utils::RequirementDescriptor::ellipseAngle(ellipse, radians));
}

void RequirementSystem::addEqualEllipseRadiusX(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::equalEllipseRadiusX(first, second));
}

void RequirementSystem::addEqualEllipseRadiusY(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::equalEllipseRadiusY(first, second));
}

void RequirementSystem::addEqualEllipseRadii(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::equalEllipseRadii(first, second));
}

void RequirementSystem::addPointOnEllipse(Utils::ID point, Utils::ID ellipse) {
    addRequirement(Utils::RequirementDescriptor::pointOnEllipse(point, ellipse));
}

void RequirementSystem::addPointEllipseDist(Utils::ID point, Utils::ID ellipse, double distance) {
    addRequirement(Utils::RequirementDescriptor::pointEllipseDist(point, ellipse, distance));
}

void RequirementSystem::addLineOnEllipse(Utils::ID line, Utils::ID ellipse) {
    addRequirement(Utils::RequirementDescriptor::lineOnEllipse(line, ellipse));
}

void RequirementSystem::addLineInEllipse(Utils::ID line, Utils::ID ellipse) {
    addRequirement(Utils::RequirementDescriptor::lineInEllipse(line, ellipse));
}

void RequirementSystem::addLineEllipseDist(Utils::ID line, Utils::ID ellipse, double distance) {
    addRequirement(Utils::RequirementDescriptor::lineEllipseDist(line, ellipse, distance));
}

void RequirementSystem::addNormalToEllipse(Utils::ID line, Utils::ID ellipse) {
    addRequirement(Utils::RequirementDescriptor::normalToEllipse(line, ellipse));
}

void RequirementSystem::addLineEllipseTangent(Utils::ID line, Utils::ID ellipse, Utils::TangencySide side) {
    addRequirement(Utils::RequirementDescriptor::lineEllipseTangent(line, ellipse, side));
}

void RequirementSystem::addEllipseCircleTangent(Utils::ID ellipse, Utils::ID circle, Utils::CircleTangencyKind kind) {
    addRequirement(Utils::RequirementDescriptor::ellipseCircleTangent(ellipse, circle, kind));
}

void RequirementSystem::addEllipseArcTangent(Utils::ID ellipse, Utils::ID arc, Utils::CircleTangencyKind kind) {
    addRequirement(Utils::RequirementDescriptor::ellipseArcTangent(ellipse, arc, kind));
}

void RequirementSystem::addEllipseEllipseTangent(Utils::ID first, Utils::ID second, Utils::CircleTangencyKind kind) {
    addRequirement(Utils::RequirementDescriptor::ellipseEllipseTangent(first, second, kind));
}

void RequirementSystem::addArcAngle(Utils::ID arcId, double angle) {
    addRequirement(Utils::RequirementDescriptor::arcAngle(arcId, angle));
}

void RequirementSystem::addCircleDiameter(Utils::ID circleId, double diameter) {
    addRequirement(Utils::RequirementDescriptor::circleDiameter(circleId, diameter));
}

void RequirementSystem::addEqualLength(Utils::ID line1Id, Utils::ID line2Id) {
    addRequirement(Utils::RequirementDescriptor::equalLength(line1Id, line2Id));
}

void RequirementSystem::addEqualRadius(Utils::ID circle1Id, Utils::ID circle2Id) {
    addRequirement(Utils::RequirementDescriptor::equalRadius(circle1Id, circle2Id));
}

void RequirementSystem::addPointAtMidpoint(Utils::ID pointId, Utils::ID lineId) {
    addRequirement(Utils::RequirementDescriptor::pointAtMidpoint(pointId, lineId));
}
void RequirementSystem::addLineCircleTangent(Utils::ID line, Utils::ID circle, Utils::TangencySide side) {
    addRequirement(Utils::RequirementDescriptor::lineCircleTangent(line,circle,side));
}
void RequirementSystem::addCircleCircleTangent(Utils::ID first, Utils::ID second, Utils::CircleTangencyKind kind) {
    addRequirement(Utils::RequirementDescriptor::circleCircleTangent(first,second,kind));
}
void RequirementSystem::addArcLineTangent(Utils::ID arc, Utils::ID line, Utils::TangencySide side) {
    addRequirement(Utils::RequirementDescriptor::arcLineTangent(arc,line,side));
}
void RequirementSystem::addArcArcTangent(Utils::ID first, Utils::ID second, Utils::CircleTangencyKind kind) {
    addRequirement(Utils::RequirementDescriptor::arcArcTangent(first,second,kind));
}
void RequirementSystem::addSymmetricAboutLine(Utils::ID p, Utils::ID q, Utils::ID axis) {
    addRequirement(Utils::RequirementDescriptor::symmetricAboutLine(p,q,axis));
}
void RequirementSystem::addSymmetricAboutHorizontal(Utils::ID p, Utils::ID q, double y) {
    addRequirement(Utils::RequirementDescriptor::symmetricAboutHorizontal(p,q,y));
}
void RequirementSystem::addSymmetricAboutVertical(Utils::ID p, Utils::ID q, double x) {
    addRequirement(Utils::RequirementDescriptor::symmetricAboutVertical(p,q,x));
}
void RequirementSystem::addSymmetricAboutPoint(Utils::ID p, Utils::ID q, Utils::ID center) {
    addRequirement(Utils::RequirementDescriptor::symmetricAboutPoint(p,q,center));
}

void RequirementSystem::addLineLineParallel(Utils::ID l1Id, Utils::ID l2Id) {
    addRequirement(Utils::RequirementDescriptor::lineLineParallel(l1Id, l2Id));
}

void RequirementSystem::addLineLinePerpendicular(Utils::ID l1Id, Utils::ID l2Id) {
    addRequirement(Utils::RequirementDescriptor::lineLinePerpendicular(l1Id, l2Id));
}

void RequirementSystem::addLineLineAngle(Utils::ID l1Id, Utils::ID l2Id, double angle) {
    addRequirement(Utils::RequirementDescriptor::lineLineAngle(l1Id, l2Id, angle));
}

void RequirementSystem::addVertical(Utils::ID lineId) {
    addRequirement(Utils::RequirementDescriptor::vertical(lineId));
}

void RequirementSystem::addHorizontal(Utils::ID lineId) {
    addRequirement(Utils::RequirementDescriptor::horizontal(lineId));
}

void RequirementSystem::addArcCenterOnPerpendicular(Utils::ID arcId) {
    addRequirement(Utils::RequirementDescriptor::arcCenterOnPerpendicular(arcId));
}

void RequirementSystem::addFixPoint(Utils::ID pointId) {
    addRequirement(Utils::RequirementDescriptor::fixPoint(pointId));
}

void RequirementSystem::addFixLine(Utils::ID lineId) {
    addRequirement(Utils::RequirementDescriptor::fixLine(lineId));
}

void RequirementSystem::addFixCircle(Utils::ID circleId) {
    addRequirement(Utils::RequirementDescriptor::fixCircle(circleId));
}

void RequirementSystem::addPointPointHorizontal(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::pointPointHorizontal(first, second));
}

void RequirementSystem::addPointPointVertical(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::pointPointVertical(first, second));
}

void RequirementSystem::addPointPointVerticalDist(Utils::ID first, Utils::ID second, double distance) {
    addRequirement(Utils::RequirementDescriptor::pointPointVerticalDist(first, second, distance));
}

void RequirementSystem::addPointPointHorizontalDist(Utils::ID first, Utils::ID second, double distance) {
    addRequirement(Utils::RequirementDescriptor::pointPointHorizontalDist(first, second, distance));
}

void RequirementSystem::addPointOnArc(Utils::ID pointId, Utils::ID arcId) {
    addRequirement(Utils::RequirementDescriptor::pointOnArc(pointId, arcId));
}

void RequirementSystem::addPointArcDist(Utils::ID pointId, Utils::ID arcId, double distance) {
    addRequirement(Utils::RequirementDescriptor::pointArcDist(pointId, arcId, distance));
}

void RequirementSystem::addLineArcDist(Utils::ID lineId, Utils::ID arcId, double distance) {
    addRequirement(Utils::RequirementDescriptor::lineArcDist(lineId, arcId, distance));
}

void RequirementSystem::addPointAtArcMidpoint(Utils::ID pointId, Utils::ID arcId) {
    addRequirement(Utils::RequirementDescriptor::pointAtArcMidpoint(pointId, arcId));
}

void RequirementSystem::addLineArcMidpoint(Utils::ID lineId, Utils::ID arcId) {
    addRequirement(Utils::RequirementDescriptor::lineArcMidpoint(lineId, arcId));
}

void RequirementSystem::addArcArcMidpoint(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::arcArcMidpoint(first, second));
}

void RequirementSystem::addLineLineMidpoint(Utils::ID first, Utils::ID second) {
    addRequirement(Utils::RequirementDescriptor::lineLineMidpoint(first, second));
}

void RequirementSystem::addFixArc(Utils::ID arcId) {
    addRequirement(Utils::RequirementDescriptor::fixArc(arcId));
}

void RequirementSystem::clear() {
    RequirementFunctionSystem::clear();
    _curveContactParameters = std::make_shared<CurveContactParameters>();
    _boundClearGeneration = clearGeneration();
    _requirements.clear();
    _requirementFunctionCount = 0;
    _boundTopologyRevision.reset();
    _pointRepresentative.clear();
    _coincidentPointGroups.clear();
}

Utils::ID RequirementSystem::resolvePointRepresentative(Utils::ID pointId) const noexcept {
    const auto it = _pointRepresentative.find(pointId);
    if (it == _pointRepresentative.end()) {
        return pointId;
    }
    return it->second;
}

Figures::Point2D* RequirementSystem::resolvePoint(Utils::ID pointId) const {
    return requireGeometry(_storage->get<Figures::Point2D>(resolvePointRepresentative(pointId)));
}

std::vector<Utils::ID> RequirementSystem::getCoincidentPoints(Utils::ID pointId) const {
    const Utils::ID representative = resolvePointRepresentative(pointId);
    const auto groupIt = _coincidentPointGroups.find(representative);
    if (groupIt == _coincidentPointGroups.end()) {
        return {pointId};
    }
    return groupIt->second;
}

void RequirementSystem::applyDirectAssignments() const {
    for (const auto& function : assignmentFunctions()) {
        VAR var = nullptr;
        double value = 0.0;
        if (function->tryGetAssignment(var, value)) {
            *var = value;
        }
    }
}

void RequirementSystem::synchronizeCoincidentPoints() const noexcept {
    if (_storage == nullptr) {
        return;
    }

    for (const auto& [representativeId, group] : _coincidentPointGroups) {
        auto* representative = _storage->get<Figures::Point2D>(representativeId);
        if (representative == nullptr) {
            continue;
        }

        for (const Utils::ID pointId : group) {
            if (pointId == representativeId) {
                continue;
            }

            auto* point = _storage->get<Figures::Point2D>(pointId);
            if (point == nullptr) {
                continue;
            }

            point->x() = representative->x();
            point->y() = representative->y();
        }
    }
}

Figures::ObjectGraph RequirementSystem::buildDependencyGraph() const {
    if (!_storage) return {};
    auto graph = _figureScope
        ? Figures::GeometryGraphBuilder::buildObjectGraph(*_storage, *_figureScope)
        : _storage->buildObjectGraph();
    for (const auto& req : _requirements) {
        for (std::size_t i = 0; i < req.objectIds.size(); ++i) {
            for (std::size_t j = i + 1; j < req.objectIds.size(); ++j) {
                graph.addEdge(req.objectIds[i], req.objectIds[j], req.id);
            }
        }
    }

    return graph;
}

std::vector<VAR> RequirementSystem::getFigureVariables(Utils::ID figureId) const {
    if (!_storage) return {};
    const auto type = _storage->getType(figureId);
    if (!type) return {};
    if (*type == Utils::FigureType::ET_POINT2D) return makePointVars(resolvePoint(figureId));

    std::vector<VAR> variables;
    std::unordered_set<Utils::ID> seenPoints;
    const auto addPoint = [&](Utils::ID id) {
        const auto representative = resolvePointRepresentative(id);
        if (!seenPoints.insert(representative).second) return;
        auto* point = resolvePoint(representative);
        variables.push_back(point->ptrX());
        variables.push_back(point->ptrY());
    };
    for (const auto id : _storage->getDependencies(figureId)) addPoint(id);
    if (auto* ellipse = _storage->get<Figures::Ellipse2D>(figureId))
        variables.insert(variables.end(), {&ellipse->radiusX, &ellipse->radiusY, &ellipse->angle});
    if (*type == Utils::FigureType::ET_CIRCLE)
        variables.push_back(_storage->get<Figures::Circle2D>(figureId)->ptrRadius());
    return variables;
}

} // namespace OurPaintDCM::System
