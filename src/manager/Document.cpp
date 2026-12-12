#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

DCMManager::Snapshot DCMManager::Impl::snapshot() const {
    Snapshot state;
    state._figures = geometry.getAllFigures();
    std::sort(state._figures.begin(), state._figures.end(), [](const auto& lhs, const auto& rhs) {
        const bool lhsIsPoint = lhs.type == Utils::FigureType::ET_POINT2D;
        const bool rhsIsPoint = rhs.type == Utils::FigureType::ET_POINT2D;
        if (lhsIsPoint != rhsIsPoint) {
            return lhsIsPoint;
        }
        return lhs.id.value().id < rhs.id.value().id;
    });

    for (auto& figure : state._figures) {
        if (figure.type != Utils::FigureType::ET_POINT2D) {
            figure.coords.clear();
        }
    }

    state._requirements            = requirements.getAllRequirements();
    state._fixedRequirementTargets = requirements._fixedRequirementTargets;
    for (const auto& [id, parameter] : *requirements._reqSystem._curveContactParameters)
        if (parameter && requirements._requirementRecords.contains(id)) state._curveContactParameters[id] = *parameter;
    state._nextFigureId            = geometry._storage.currentID();
    state._nextRequirementId       = requirements._reqSystem._reqIdGen.current();
    state._solveMode               = solver._solveMode;
    return state;
}

void DCMManager::Impl::restoreSnapshot(const Snapshot& state) {
    for (const auto& figure : state._figures) figure.validate();
    for (const auto& requirement : state._requirements) requirement.validate();
    for (const auto& [id, targets] : state._fixedRequirementTargets) {
        Utils::requireFiniteValues(targets);
    }
    for (const auto& [id, parameter] : state._curveContactParameters) Utils::requireFinite(parameter);
    clear();

    for (const auto& figure : state._figures) {
        if (figure.type == Utils::FigureType::ET_POINT2D) {
            geometry.addFigure(figure);
        }
    }
    for (const auto& figure : state._figures) {
        if (figure.type != Utils::FigureType::ET_POINT2D) {
            geometry.addFigure(figure);
        }
    }
    for (const auto& requirement : state._requirements) {
        requirements._requirementRecords.emplace(*requirement.id, requirement);
        requirements._requirementOrder.push_back(*requirement.id);
    }

    requirements._fixedRequirementTargets = state._fixedRequirementTargets;
    for (const auto& [id, parameter] : state._curveContactParameters)
        (*requirements._reqSystem._curveContactParameters)[id] = std::make_shared<double>(parameter);
    geometry._storage.restoreNextID(state._nextFigureId);
    requirements._reqSystem._reqIdGen.set(state._nextRequirementId);
    solver._solveMode = state._solveMode;
    requirements.rebuildRequirementSystem();
    components.rebuildComponents();
    solver.invalidateSolveCache();
}

void DCMManager::Impl::clear() {
    solver._pendingEditedFigures.clear();
    solver.invalidateSolveCache();
    requirements._reqSystem.clear();
    geometry._storage.clear();
    requirements._requirementRecords.clear();
    requirements._fixedRequirementTargets.clear();
    requirements._requirementOrder.clear();
    geometry._figureRecords.clear();
    components.clear();
    requirements._reqSystemSyncedWithRecords = true;
    solver.invalidateSolveCache();
}

}  // namespace OurPaintDCM
