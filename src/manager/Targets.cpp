#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

using Internal::GeometrySolveState;
using Internal::saveGeometry;

TargetSolveResult DCMManager::Impl::Solver::solveWithTargets(std::span<const PointTarget> targets,
                                                             TargetPolicy                 policy,
                                                             double                       residualTolerance) {
    if (policy != TargetPolicy::Require && policy != TargetPolicy::Prefer) {
        throw std::invalid_argument("Unknown target policy");
    }
    if (!std::isfinite(residualTolerance) || residualTolerance < 0.0) {
        throw std::invalid_argument("Residual tolerance must be finite and non-negative");
    }
    for (const auto& target : targets) {
        doc.geometry.validatePointUpdate({target.point, target.x, target.y});
    }

    GeometrySolveState originalGeometry;
    saveGeometry(originalGeometry, doc.geometry._storage);
    originalGeometry.saveParameters(*doc.requirements._reqSystem._curveContactParameters);
    struct RestoreMode {
        Utils::SolveMode& mode;
        Utils::SolveMode  previous;
        ~RestoreMode() { mode = previous; }
    } restoreMode{_solveMode, _solveMode};
    _solveMode = Utils::SolveMode::GLOBAL;

    doc.requirements.syncRequirementSystemIfNeeded();
    std::unordered_map<Utils::ID, PointTarget> groupTargets;
    for (const auto& target : targets) {
        const auto representative = doc.requirements._reqSystem.resolvePointRepresentative(target.point);
        const auto [it, inserted] = groupTargets.emplace(representative, target);
        if (!inserted && (it->second.x != target.x || it->second.y != target.y)) {
            throw std::invalid_argument("Conflicting targets for one coincidence group");
        }
    }
    doc.requirements._reqSystem.applyDirectAssignments();
    doc.requirements._reqSystem.synchronizeCoincidentPoints();

    const auto matches = [&](const Figures::Point2D& point, const PointTarget& target) {
        return std::abs(point.x() - target.x) <= residualTolerance &&
               std::abs(point.y() - target.y) <= residualTolerance;
    };
    const auto targetsSatisfied = [&] {
        return std::all_of(targets.begin(), targets.end(), [&](const PointTarget& target) {
            return matches(*doc.geometry._storage.get<Figures::Point2D>(target.point), target);
        });
    };

    const auto                  fixedGeometry = doc.geometry.collectFixedGeometry();
    bool                        relaxed       = false;
    std::unordered_set<double*> lockedVars;
    for (const auto& [representative, target] : groupTargets) {
        auto* point = doc.geometry._storage.get<Figures::Point2D>(representative);
        if (doc.geometry.pointGroupHasFixConstraint(representative, fixedGeometry.pointIds)) {
            if (!matches(*point, target)) {
                if (policy == TargetPolicy::Require)
                    return {};
                relaxed = true;
            }
            continue;
        }
        point->x() = target.x;
        point->y() = target.y;
        lockedVars.insert(point->ptrX());
        lockedVars.insert(point->ptrY());
    }
    doc.requirements._reqSystem.synchronizeCoincidentPoints();

    // The relaxed attempt starts with the same guesses, not a failed iterate.
    GeometrySolveState preparedGeometry;
    saveGeometry(preparedGeometry, doc.geometry._storage);
    preparedGeometry.saveParameters(*doc.requirements._reqSystem._curveContactParameters);
    preparedGeometry.accept();
    std::vector<Utils::ID> edited;
    for (const auto& target : targets) edited.push_back(target.point);
    if (solveWithLockedVars(std::nullopt, lockedVars, residualTolerance, edited)) {
        const bool satisfied = targetsSatisfied();
        if (policy == TargetPolicy::Prefer || satisfied) {
            forgetEditedFigures(std::nullopt);
            originalGeometry.accept();
            return {true, satisfied, relaxed};
        }
    }
    if (policy == TargetPolicy::Require || lockedVars.empty()) {
        return {false, false, relaxed};
    }

    preparedGeometry.restore();
    if (!solveWithLockedVars(std::nullopt, {}, residualTolerance, edited)) {
        return {false, false, true};
    }
    const bool satisfied = targetsSatisfied();
    forgetEditedFigures(std::nullopt);
    originalGeometry.accept();
    return {true, satisfied, true};
}

}  // namespace OurPaintDCM
