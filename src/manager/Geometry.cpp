#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

Utils::ID DCMManager::Impl::Geometry::addFigure(const Utils::FigureDescriptor& descriptor) {
    descriptor.validate();

    if (descriptor.id.has_value()) {
        if (descriptor.id->id == 0ULL) {
            throw std::invalid_argument("Figure ID must not be 0");
        }
        if (_storage.contains(*descriptor.id)) {
            throw std::invalid_argument("Figure ID already exists");
        }
        if (descriptor.type != Utils::FigureType::ET_POINT2D && !descriptor.coords.empty()) {
            throw std::invalid_argument("Figure with an explicit ID must reference existing points");
        }
    }

    Utils::ID               figureId;
    std::vector<Utils::ID>  relatedFigures;
    Utils::FigureDescriptor storedDesc = descriptor;

    auto registerPoint = [&](Utils::ID pid, double px, double py) {
        Utils::FigureDescriptor pd;
        pd.type             = Utils::FigureType::ET_POINT2D;
        pd.id               = pid;
        pd.coords           = {px, py};
        pd.x                = px;
        pd.y                = py;
        _figureRecords[pid] = pd;
        ComponentID c       = doc.components.createNewComponent();
        doc.components.addFigureToComponent(pid, c);
    };

    switch (descriptor.type) {
        case Utils::FigureType::ET_POINT2D: {
            const double px = descriptor.coords.size() == 2 ? descriptor.coords[0] : descriptor.x.value();
            const double py = descriptor.coords.size() == 2 ? descriptor.coords[1] : descriptor.y.value();
            figureId        = _storage.createPoint(px, py, descriptor.id);
            break;
        }
        case Utils::FigureType::ET_LINE: {
            if (descriptor.coords.size() == 4) {
                const Utils::ID p1Id = _storage.createPoint(descriptor.coords[0], descriptor.coords[1]);
                const Utils::ID p2Id = _storage.createPoint(descriptor.coords[2], descriptor.coords[3]);
                registerPoint(p1Id, descriptor.coords[0], descriptor.coords[1]);
                registerPoint(p2Id, descriptor.coords[2], descriptor.coords[3]);
                auto lineOpt = _storage.createLine(p1Id, p2Id, descriptor.id);
                if (!lineOpt) {
                    throw std::runtime_error("Line creation failed");
                }
                figureId            = *lineOpt;
                relatedFigures      = {p1Id, p2Id};
                storedDesc.pointIds = relatedFigures;
            } else {
                auto lineOpt = _storage.createLine(descriptor.pointIds[0], descriptor.pointIds[1], descriptor.id);
                if (!lineOpt) {
                    throw std::runtime_error("Line creation failed");
                }
                figureId       = *lineOpt;
                relatedFigures = descriptor.pointIds;
            }
            break;
        }
        case Utils::FigureType::ET_ELLIPSE: {
            if (!descriptor.coords.empty()) {
                const auto center = _storage.createPoint(descriptor.coords[0], descriptor.coords[1]);
                registerPoint(center, descriptor.coords[0], descriptor.coords[1]);
                storedDesc.pointIds = {center};
            }
            relatedFigures = storedDesc.pointIds;
            const auto ellipse = _storage.createEllipse(relatedFigures.front(), *descriptor.radiusX,
                *descriptor.radiusY, descriptor.angle.value_or(0), descriptor.id);
            if (!ellipse) throw std::runtime_error("Invalid ellipse center");
            figureId = *ellipse;
            break;
        }
        case Utils::FigureType::ET_CIRCLE: {
            if (descriptor.coords.size() == 2) {
                const Utils::ID centerId = _storage.createPoint(descriptor.coords[0], descriptor.coords[1]);
                registerPoint(centerId, descriptor.coords[0], descriptor.coords[1]);
                auto circOpt = _storage.createCircle(centerId, descriptor.radius.value(), descriptor.id);
                if (!circOpt) {
                    throw std::runtime_error("Circle creation failed");
                }
                figureId            = *circOpt;
                relatedFigures      = {centerId};
                storedDesc.pointIds = relatedFigures;
            } else {
                auto circOpt = _storage.createCircle(descriptor.pointIds[0], descriptor.radius.value(), descriptor.id);
                if (!circOpt) {
                    throw std::runtime_error("Circle creation failed");
                }
                figureId       = *circOpt;
                relatedFigures = descriptor.pointIds;
            }
            break;
        }
        case Utils::FigureType::ET_ARC: {
            if (descriptor.coords.size() == 6) {
                const Utils::ID p1Id     = _storage.createPoint(descriptor.coords[0], descriptor.coords[1]);
                const Utils::ID p2Id     = _storage.createPoint(descriptor.coords[2], descriptor.coords[3]);
                const Utils::ID centerId = _storage.createPoint(descriptor.coords[4], descriptor.coords[5]);
                registerPoint(p1Id, descriptor.coords[0], descriptor.coords[1]);
                registerPoint(p2Id, descriptor.coords[2], descriptor.coords[3]);
                registerPoint(centerId, descriptor.coords[4], descriptor.coords[5]);
                auto arcOpt = _storage.createArc(p1Id, p2Id, centerId, descriptor.id);
                if (!arcOpt) {
                    throw std::runtime_error("Arc creation failed");
                }
                figureId            = *arcOpt;
                relatedFigures      = {p1Id, p2Id, centerId};
                storedDesc.pointIds = relatedFigures;
            } else {
                auto arcOpt = _storage.createArc(
                    descriptor.pointIds[0], descriptor.pointIds[1], descriptor.pointIds[2], descriptor.id);
                if (!arcOpt) {
                    throw std::runtime_error("Arc creation failed");
                }
                figureId       = *arcOpt;
                relatedFigures = descriptor.pointIds;
            }
            break;
        }
        case Utils::FigureType::ET_CURVE2D: {
            relatedFigures = descriptor.pointIds;
            if (!descriptor.coords.empty()) {
                relatedFigures.clear();
                for (std::size_t i = 0; i < descriptor.coords.size(); i += 2) {
                    const auto pointId = _storage.createPoint(descriptor.coords[i], descriptor.coords[i + 1]);
                    registerPoint(pointId, descriptor.coords[i], descriptor.coords[i + 1]);
                    relatedFigures.push_back(pointId);
                }
            }
            const auto curveId = _storage.createCurve(descriptor.degree,
                                                      relatedFigures,
                                                      descriptor.weights,
                                                      descriptor.knots,
                                                      descriptor.periodic,
                                                      descriptor.id);
            if (!curveId)
                throw std::runtime_error("Curve creation failed: invalid control point ID");
            figureId            = *curveId;
            storedDesc.pointIds = relatedFigures;
            break;
        }
        default:
            throw std::invalid_argument("Unsupported figure type for addFigure");
    }

    storedDesc.id            = figureId;
    _figureRecords[figureId] = storedDesc;

    ComponentID compId = doc.components.createNewComponent();
    doc.components.addFigureToComponent(figureId, compId);

    if (!relatedFigures.empty()) {
        relatedFigures.push_back(figureId);
        doc.components.mergeComponents(relatedFigures);
    }

    doc.requirements._reqSystemSyncedWithRecords = false;
    doc.solver.invalidateSolveCache();
    return figureId;
}

void DCMManager::Impl::Geometry::removeFigure(Utils::ID figureId, bool forceCascade) {
    removeFigures({figureId}, forceCascade);
}

void DCMManager::Impl::Geometry::removeFigures(const std::vector<Utils::ID>& figureIds, bool forceCascade) {
    if (figureIds.empty()) {
        return;
    }
    const auto idsToRemove = collectFiguresForRemoval(figureIds, forceCascade);

    doc.solver.invalidateSolveCache();
    static_cast<System::RequirementFunctionSystem&>(doc.requirements._reqSystem).clear();
    doc.requirements._reqSystemSyncedWithRecords = false;
    for (const auto id : idsToRemove) {
        (void)_storage.remove(id);
        _figureRecords.erase(id);
        doc.solver._pendingEditedFigures.erase(id);
        doc.components.removeFigureFromComponent(id);
    }

    doc.requirements.pruneRequirementsWithMissingObjects();
    doc.components.splitComponentsAfterRemoval();
}

std::vector<Utils::ID> DCMManager::Impl::Geometry::collectFiguresForRemoval(const std::vector<Utils::ID>& figureIds,
                                                                            bool forceCascade) const {
    std::unordered_set<Utils::ID> idsToRemove(figureIds.begin(), figureIds.end());
    for (const auto id : figureIds) {
        if (!_storage.contains(id)) {
            throw std::runtime_error("Figure not found");
        }
        if (forceCascade) {
            const auto points = _storage.getDependencies(id);
            idsToRemove.insert(points.begin(), points.end());
        }
    }

    std::vector<Utils::ID> result(idsToRemove.begin(), idsToRemove.end());
    for (std::size_t i = 0; i < result.size(); ++i) {
        for (const auto dependent : _storage.getDependents(result[i])) {
            if (idsToRemove.contains(dependent)) {
                continue;
            }
            if (!forceCascade) {
                throw std::runtime_error("Dependencies exist");
            }
            idsToRemove.insert(dependent);
            result.push_back(dependent);
        }
    }

    std::partition(result.begin(), result.end(), [this](Utils::ID id) {
        return _storage.getType(id) != Utils::FigureType::ET_POINT2D;
    });
    return result;
}

}  // namespace OurPaintDCM
