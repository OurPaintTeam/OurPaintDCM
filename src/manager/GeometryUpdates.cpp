#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

DCMManager::Impl::Geometry::FixedGeometry DCMManager::Impl::Geometry::collectFixedGeometry() const {
    FixedGeometry fixed;

    for (const auto& reqId : doc.requirements._requirementOrder) {
        const auto it = doc.requirements._requirementRecords.find(reqId);
        if (it == doc.requirements._requirementRecords.end() || it->second.objectIds.empty()) {
            continue;
        }

        const auto& req = it->second;
        if (req.weight == 0)
            continue;
        switch (req.type) {
            case Utils::RequirementType::ET_FIXPOINT:
                fixed.pointIds.insert(req.objectIds[0]);
                break;
            case Utils::RequirementType::ET_FIXLINE:
            case Utils::RequirementType::ET_FIXARC: {
                const auto dependencies = _storage.getDependencies(req.objectIds[0]);
                fixed.pointIds.insert(dependencies.begin(), dependencies.end());
                break;
            }
            case Utils::RequirementType::ET_FIXELLIPSE:
            case Utils::RequirementType::ET_FIXCIRCLE: {
                fixed.fixedShapes.insert(req.objectIds[0]);
                const auto dependencies = _storage.getDependencies(req.objectIds[0]);
                if (!dependencies.empty()) {
                    fixed.pointIds.insert(dependencies[0]);
                }
                break;
            }
            default:
                break;
        }
    }

    return fixed;
}

bool DCMManager::Impl::Geometry::pointGroupHasFixConstraint(Utils::ID                            pointId,
                                                            const std::unordered_set<Utils::ID>& fixedPointIds) const {
    const auto coincidentPoints = doc.requirements._reqSystem.getCoincidentPoints(pointId);
    for (const auto& coincidentPointId : coincidentPoints) {
        if (fixedPointIds.contains(coincidentPointId)) {
            return true;
        }
    }
    return false;
}

void DCMManager::Impl::Geometry::addDragLocks(Utils::ID                      figureId,
                                              std::initializer_list<double*> vars,
                                              BatchUpdateContext&            context,
                                              bool                           edited) {
    if (doc.solver._solveMode != Utils::SolveMode::DRAG) {
        if (edited)
            doc.solver._pendingEditedFigures.insert(figureId);
        return;
    }

    auto comp = doc.components.getComponentForFigure(figureId);
    if (!comp.has_value()) {
        return;
    }

    auto [it, inserted] = context.lockedVarsByComponent.try_emplace(comp.value());
    if (inserted) {
        for (const auto id : doc.components.getFiguresInComponent(comp.value())) {
            if (auto* point = _storage.get<Figures::Point2D>(id))
                context.geometryState.savePoint(*point);
            if (auto* ellipse = _storage.get<Figures::Ellipse2D>(id))
                context.geometryState.saveEllipse(*ellipse);
            if (auto* circle = _storage.get<Figures::Circle2D>(id))
                context.geometryState.saveCircle(*circle);
        }
    }
    auto& lockedVars = it->second;
    if (edited)
        context.editedFiguresByComponent[*comp].insert(figureId);
    for (double* var : vars) {
        if (var != nullptr) {
            lockedVars.insert(var);
        }
    }
}

bool DCMManager::Impl::Geometry::solveDragUpdates(BatchUpdateContext& context) {
    for (const auto& [componentId, lockedVars] : context.lockedVarsByComponent) {
        std::vector<Utils::ID> edited;
        if (const auto found = context.editedFiguresByComponent.find(componentId);
            found != context.editedFiguresByComponent.end())
            edited.assign(found->second.begin(), found->second.end());
        if (!doc.solver.solveWithLockedVars(componentId, lockedVars, 1e-6, edited) &&
            (lockedVars.empty() || !doc.solver.solveWithLockedVars(componentId, {}, 1e-6, edited))) {
            return false;
        }
    }
    for (const auto& [componentId, lockedVars] : context.lockedVarsByComponent)
        doc.solver.forgetEditedFigures(componentId);
    context.geometryState.accept();
    return true;
}

void DCMManager::Impl::Geometry::validatePointUpdate(const Utils::PointUpdateDescriptor& descriptor) const {
    Utils::requireFinite(descriptor.newX);
    Utils::requireFinite(descriptor.newY);
    if (_storage.get<Figures::Point2D>(descriptor.pointId) == nullptr) {
        throw std::runtime_error("Point not found");
    }
}

void DCMManager::Impl::Geometry::validateLineUpdate(const Utils::LineUpdateDescriptor& descriptor) const {
    for (const auto& value : {descriptor.newX1, descriptor.newY1, descriptor.newX2, descriptor.newY2}) {
        Utils::requireFinite(value);
    }
    if (_storage.get<Figures::Line2D>(descriptor.lineId) == nullptr) {
        throw std::runtime_error("Line not found");
    }
    if (_storage.getDependencies(descriptor.lineId).size() != 2) {
        throw std::runtime_error("Line dependencies are inconsistent");
    }
}

void DCMManager::Impl::Geometry::validateCircleUpdate(const Utils::CircleUpdateDescriptor& descriptor) const {
    Utils::requireFinite(descriptor.newCenterX);
    Utils::requireFinite(descriptor.newCenterY);
    Utils::requireNonNegative(descriptor.newRadius);
    if (descriptor.hasRadiusUpdate())
        Utils::requirePositiveRadius(descriptor.newRadius);
    if (_storage.get<Figures::Circle2D>(descriptor.circleId) == nullptr) {
        throw std::runtime_error("Circle not found");
    }
    if (descriptor.hasCenterUpdate() && _storage.getDependencies(descriptor.circleId).size() != 1) {
        throw std::runtime_error("Circle dependencies are inconsistent");
    }
}

void DCMManager::Impl::Geometry::validateArcUpdate(const Utils::ArcUpdateDescriptor& descriptor) const {
    for (const auto& value : {descriptor.newX1,
                              descriptor.newY1,
                              descriptor.newX2,
                              descriptor.newY2,
                              descriptor.newCenterX,
                              descriptor.newCenterY}) {
        Utils::requireFinite(value);
    }
    if (_storage.get<Figures::Arc2D>(descriptor.arcId) == nullptr) {
        throw std::runtime_error("Arc not found");
    }
    if (_storage.getDependencies(descriptor.arcId).size() != 3) {
        throw std::runtime_error("Arc dependencies are inconsistent");
    }
}

void DCMManager::Impl::Geometry::validateFigureUpdate(const Utils::FigureUpdateDescriptor& descriptor) const {
    Utils::requireFiniteValues(descriptor.coords);
    Utils::requireFinite(descriptor.x);
    Utils::requireFinite(descriptor.y);
    if (descriptor.radius)
        Utils::requirePositiveRadius(*descriptor.radius);
    const auto storedType = _storage.getType(descriptor.figureId);
    if (!storedType.has_value()) {
        throw std::runtime_error("Figure not found");
    }
    if (storedType.value() != descriptor.type) {
        throw std::runtime_error("Figure type mismatch");
    }

    switch (descriptor.type) {
        case Utils::FigureType::ET_POINT2D:
            if (!descriptor.coords.empty() && descriptor.coords.size() != 2) {
                throw std::invalid_argument("Point update requires 2 coordinates");
            }
            validatePointUpdate({descriptor.figureId});
            break;
        case Utils::FigureType::ET_LINE:
            if (!descriptor.coords.empty() && descriptor.coords.size() != 4) {
                throw std::invalid_argument("Line update requires 4 coordinates");
            }
            validateLineUpdate({descriptor.figureId});
            break;
        case Utils::FigureType::ET_ELLIPSE:
            if (!descriptor.coords.empty() && descriptor.coords.size() != 2)
                throw std::invalid_argument("Ellipse update requires two center coordinates");
            if (descriptor.radiusX) Utils::requirePositiveRadius(*descriptor.radiusX);
            if (descriptor.radiusY) Utils::requirePositiveRadius(*descriptor.radiusY);
            Utils::requireFinite(descriptor.angle);
            break;
        case Utils::FigureType::ET_CIRCLE:
            if (!descriptor.coords.empty() && descriptor.coords.size() != 2) {
                throw std::invalid_argument("Circle update requires 2 center coordinates");
            }
            validateCircleUpdate(
                {descriptor.figureId,
                 descriptor.coords.size() == 2 ? std::optional<double>{descriptor.coords[0]} : std::nullopt,
                 descriptor.coords.size() == 2 ? std::optional<double>{descriptor.coords[1]} : std::nullopt,
                 descriptor.radius});
            break;
        case Utils::FigureType::ET_ARC:
            if (!descriptor.coords.empty() && descriptor.coords.size() != 6) {
                throw std::invalid_argument("Arc update requires 6 coordinates");
            }
            validateArcUpdate({descriptor.figureId});
            break;
        case Utils::FigureType::ET_CURVE2D:
            if (!descriptor.coords.empty() &&
                descriptor.coords.size() != 2 * _storage.get<Figures::Curve2D>(descriptor.figureId)->pointIds.size()) {
                throw std::invalid_argument("Curve update requires coordinates for every control point");
            }
            break;
        default:
            throw std::invalid_argument("Unsupported figure type for updateFigure");
    }
}

void DCMManager::Impl::Geometry::applyPointUpdateNoSolve(const Utils::PointUpdateDescriptor& descriptor,
                                                         const FixedGeometry&                fixedGeometry,
                                                         BatchUpdateContext&                 context) {
    validatePointUpdate(descriptor);

    const Utils::ID solvePointId = doc.requirements._reqSystem.resolvePointRepresentative(descriptor.pointId);
    auto*           solvePoint   = _storage.get<Figures::Point2D>(solvePointId);
    if (solvePoint == nullptr) {
        throw std::runtime_error("Point not found");
    }

    if (pointGroupHasFixConstraint(descriptor.pointId, fixedGeometry.pointIds)) {
        addDragLocks(descriptor.pointId, {}, context);
        context.needsCoincidentSync = true;
        return;
    }

    addDragLocks(descriptor.pointId,
                 {solvePoint->ptrX(), solvePoint->ptrY()},
                 context,
                 descriptor.newX.has_value() || descriptor.newY.has_value());
    if (descriptor.newX.has_value()) {
        solvePoint->x() = descriptor.newX.value();
    }
    if (descriptor.newY.has_value()) {
        solvePoint->y() = descriptor.newY.value();
    }

    context.needsCoincidentSync = true;
}

void DCMManager::Impl::Geometry::applyLineUpdateNoSolve(const Utils::LineUpdateDescriptor& descriptor,
                                                        const FixedGeometry&               fixedGeometry,
                                                        BatchUpdateContext&                context) {
    validateLineUpdate(descriptor);

    const auto dependencies = _storage.getDependencies(descriptor.lineId);
    applyPointUpdateNoSolve({dependencies[0], descriptor.newX1, descriptor.newY1}, fixedGeometry, context);
    applyPointUpdateNoSolve({dependencies[1], descriptor.newX2, descriptor.newY2}, fixedGeometry, context);
}

void DCMManager::Impl::Geometry::applyCircleUpdateNoSolve(const Utils::CircleUpdateDescriptor& descriptor,
                                                          const FixedGeometry&                 fixedGeometry,
                                                          BatchUpdateContext&                  context) {
    validateCircleUpdate(descriptor);

    auto* circle = _storage.get<Figures::Circle2D>(descriptor.circleId);
    if (circle == nullptr) {
        throw std::runtime_error("Circle not found");
    }

    if (descriptor.hasCenterUpdate()) {
        const auto dependencies = _storage.getDependencies(descriptor.circleId);
        applyPointUpdateNoSolve(
            {dependencies[0], descriptor.newCenterX, descriptor.newCenterY}, fixedGeometry, context);
    }

    if (!descriptor.hasRadiusUpdate()) {
        return;
    }
    if (fixedGeometry.fixedShapes.contains(descriptor.circleId)) {
        addDragLocks(descriptor.circleId, {}, context);
        return;
    }

    addDragLocks(descriptor.circleId, {circle->ptrRadius()}, context, true);
    circle->radius = descriptor.newRadius;
}

void DCMManager::Impl::Geometry::applyArcUpdateNoSolve(const Utils::ArcUpdateDescriptor& descriptor,
                                                       const FixedGeometry&              fixedGeometry,
                                                       BatchUpdateContext&               context) {
    validateArcUpdate(descriptor);

    const auto dependencies = _storage.getDependencies(descriptor.arcId);
    applyPointUpdateNoSolve({dependencies[0], descriptor.newX1, descriptor.newY1}, fixedGeometry, context);
    applyPointUpdateNoSolve({dependencies[1], descriptor.newX2, descriptor.newY2}, fixedGeometry, context);
    applyPointUpdateNoSolve({dependencies[2], descriptor.newCenterX, descriptor.newCenterY}, fixedGeometry, context);
}

void DCMManager::Impl::Geometry::applyFigureUpdateNoSolve(const Utils::FigureUpdateDescriptor& descriptor,
                                                          const FixedGeometry&                 fixedGeometry,
                                                          BatchUpdateContext&                  context) {
    validateFigureUpdate(descriptor);

    switch (descriptor.type) {
        case Utils::FigureType::ET_POINT2D:
            if (descriptor.coords.size() == 2) {
                applyPointUpdateNoSolve(
                    {descriptor.figureId, descriptor.coords[0], descriptor.coords[1]}, fixedGeometry, context);
            } else {
                applyPointUpdateNoSolve({descriptor.figureId, descriptor.x, descriptor.y}, fixedGeometry, context);
            }
            break;
        case Utils::FigureType::ET_LINE:
            if (descriptor.coords.size() == 4) {
                applyLineUpdateNoSolve({descriptor.figureId,
                                        descriptor.coords[0],
                                        descriptor.coords[1],
                                        descriptor.coords[2],
                                        descriptor.coords[3]},
                                       fixedGeometry,
                                       context);
            } else {
                applyLineUpdateNoSolve({descriptor.figureId}, fixedGeometry, context);
            }
            break;
        case Utils::FigureType::ET_ELLIPSE: {
            const auto id = descriptor.figureId;
            if (!descriptor.coords.empty() || descriptor.x || descriptor.y) {
                const auto center = _storage.getDependencies(id).front();
                applyPointUpdateNoSolve({center,
                    descriptor.coords.empty() ? descriptor.x : descriptor.coords[0],
                    descriptor.coords.empty() ? descriptor.y : descriptor.coords[1]}, fixedGeometry, context);
            }
            if (fixedGeometry.fixedShapes.contains(id)) {
                addDragLocks(id, {}, context);
                break;
            }
            auto* ellipse = _storage.get<Figures::Ellipse2D>(id);
            const auto update = [&](double& variable, std::optional<double> value) {
                if (!value) return;
                addDragLocks(id, {&variable}, context, true);
                variable = *value;
            };
            update(ellipse->radiusX, descriptor.radiusX);
            update(ellipse->radiusY, descriptor.radiusY);
            update(ellipse->angle, descriptor.angle);
            break;
        }
        case Utils::FigureType::ET_CIRCLE:
            applyCircleUpdateNoSolve(
                {descriptor.figureId,
                 descriptor.coords.size() == 2 ? std::optional<double>{descriptor.coords[0]} : std::nullopt,
                 descriptor.coords.size() == 2 ? std::optional<double>{descriptor.coords[1]} : std::nullopt,
                 descriptor.radius},
                fixedGeometry,
                context);
            break;
        case Utils::FigureType::ET_ARC:
            if (descriptor.coords.size() == 6) {
                applyArcUpdateNoSolve({descriptor.figureId,
                                       descriptor.coords[0],
                                       descriptor.coords[1],
                                       descriptor.coords[2],
                                       descriptor.coords[3],
                                       descriptor.coords[4],
                                       descriptor.coords[5]},
                                      fixedGeometry,
                                      context);
            } else {
                applyArcUpdateNoSolve({descriptor.figureId}, fixedGeometry, context);
            }
            break;
        case Utils::FigureType::ET_CURVE2D: {
            const auto& points = _storage.get<Figures::Curve2D>(descriptor.figureId)->pointIds;
            for (std::size_t i = 0; i < points.size(); ++i) {
                applyPointUpdateNoSolve(
                    {points[i],
                     descriptor.coords.empty() ? std::nullopt : std::optional<double>{descriptor.coords[2 * i]},
                     descriptor.coords.empty() ? std::nullopt : std::optional<double>{descriptor.coords[2 * i + 1]}},
                    fixedGeometry,
                    context);
            }
            break;
        }
    }
}

bool DCMManager::Impl::Geometry::updatePoint(const Utils::PointUpdateDescriptor& descriptor) {
    return updatePoints({descriptor});
}

bool DCMManager::Impl::Geometry::updatePoints(const std::vector<Utils::PointUpdateDescriptor>& descriptors) {
    for (const auto& descriptor : descriptors) {
        validatePointUpdate(descriptor);
    }

    doc.requirements.syncRequirementSystemIfNeeded();
    const auto         fixedGeometry = collectFixedGeometry();
    BatchUpdateContext context;
    for (const auto& descriptor : descriptors) {
        applyPointUpdateNoSolve(descriptor, fixedGeometry, context);
    }

    if (context.needsCoincidentSync) {
        doc.requirements._reqSystem.synchronizeCoincidentPoints();
    }
    return solveDragUpdates(context);
}

bool DCMManager::Impl::Geometry::updateLine(const Utils::LineUpdateDescriptor& descriptor) {
    return updateLines({descriptor});
}

bool DCMManager::Impl::Geometry::updateLines(const std::vector<Utils::LineUpdateDescriptor>& descriptors) {
    for (const auto& descriptor : descriptors) {
        validateLineUpdate(descriptor);
    }

    doc.requirements.syncRequirementSystemIfNeeded();
    const auto         fixedGeometry = collectFixedGeometry();
    BatchUpdateContext context;
    for (const auto& descriptor : descriptors) {
        applyLineUpdateNoSolve(descriptor, fixedGeometry, context);
    }

    if (context.needsCoincidentSync) {
        doc.requirements._reqSystem.synchronizeCoincidentPoints();
    }
    return solveDragUpdates(context);
}

bool DCMManager::Impl::Geometry::updateCircle(const Utils::CircleUpdateDescriptor& descriptor) {
    return updateCircles({descriptor});
}

bool DCMManager::Impl::Geometry::updateCircles(const std::vector<Utils::CircleUpdateDescriptor>& descriptors) {
    bool needsPointResolution = false;
    for (const auto& descriptor : descriptors) {
        validateCircleUpdate(descriptor);
        needsPointResolution = needsPointResolution || descriptor.hasCenterUpdate();
    }

    if (needsPointResolution || doc.solver._solveMode == Utils::SolveMode::DRAG) {
        doc.requirements.syncRequirementSystemIfNeeded();
    }

    const auto         fixedGeometry = collectFixedGeometry();
    BatchUpdateContext context;
    for (const auto& descriptor : descriptors) {
        applyCircleUpdateNoSolve(descriptor, fixedGeometry, context);
    }

    if (context.needsCoincidentSync) {
        doc.requirements._reqSystem.synchronizeCoincidentPoints();
    }
    return solveDragUpdates(context);
}

bool DCMManager::Impl::Geometry::updateArc(const Utils::ArcUpdateDescriptor& descriptor) {
    return updateArcs({descriptor});
}

bool DCMManager::Impl::Geometry::updateArcs(const std::vector<Utils::ArcUpdateDescriptor>& descriptors) {
    for (const auto& descriptor : descriptors) {
        validateArcUpdate(descriptor);
    }

    doc.requirements.syncRequirementSystemIfNeeded();
    const auto         fixedGeometry = collectFixedGeometry();
    BatchUpdateContext context;
    for (const auto& descriptor : descriptors) {
        applyArcUpdateNoSolve(descriptor, fixedGeometry, context);
    }

    if (context.needsCoincidentSync) {
        doc.requirements._reqSystem.synchronizeCoincidentPoints();
    }
    return solveDragUpdates(context);
}

bool DCMManager::Impl::Geometry::updateFigure(const Utils::FigureUpdateDescriptor& descriptor) {
    return updateFigures({descriptor});
}

bool DCMManager::Impl::Geometry::updateFigures(const std::vector<Utils::FigureUpdateDescriptor>& descriptors) {
    bool needsPointResolution = false;
    for (const auto& descriptor : descriptors) {
        validateFigureUpdate(descriptor);
        needsPointResolution = needsPointResolution || descriptor.type == Utils::FigureType::ET_POINT2D ||
                               descriptor.type == Utils::FigureType::ET_LINE ||
                               descriptor.type == Utils::FigureType::ET_ELLIPSE ||
                               descriptor.type == Utils::FigureType::ET_ARC ||
                               descriptor.type == Utils::FigureType::ET_CURVE2D ||
                               (descriptor.type == Utils::FigureType::ET_CIRCLE && !descriptor.coords.empty());
    }

    if (needsPointResolution || doc.solver._solveMode == Utils::SolveMode::DRAG) {
        doc.requirements.syncRequirementSystemIfNeeded();
    }

    const auto         fixedGeometry = collectFixedGeometry();
    BatchUpdateContext context;
    for (const auto& descriptor : descriptors) {
        applyFigureUpdateNoSolve(descriptor, fixedGeometry, context);
    }

    if (context.needsCoincidentSync) {
        doc.requirements._reqSystem.synchronizeCoincidentPoints();
    }
    return solveDragUpdates(context);
}

}  // namespace OurPaintDCM
