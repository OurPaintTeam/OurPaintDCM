#include "ManagerImpl.h"
#include <algorithm>
#include <stdexcept>
#include <numeric>

namespace OurPaintDCM {
using Internal::GeometrySolveState;
using Internal::saveGeometry;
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

    state._requirements = requirements.getAllRequirements();
    state._fixedRequirementTargets = requirements._fixedRequirementTargets;
    state._nextFigureId = geometry._storage.currentID();
    state._nextRequirementId = requirements._reqSystem._reqIdGen.current();
    state._solveMode = solver._solveMode;
    return state;
}

void DCMManager::Impl::restoreSnapshot(const Snapshot& state) {
    for (const auto& figure : state._figures) figure.validate();
    for (const auto& requirement : state._requirements) requirement.validate();
    for (const auto& [id, targets] : state._fixedRequirementTargets) {
        Utils::requireFiniteValues(targets);
    }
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
    geometry._storage.restoreNextID(state._nextFigureId);
    requirements._reqSystem._reqIdGen.set(state._nextRequirementId);
    solver._solveMode = state._solveMode;
    requirements.rebuildRequirementSystem();
    components.rebuildComponents();
    solver.invalidateSolveCache();
}

std::vector<ComponentConstraintDiagnosis> DCMManager::Impl::diagnoseConstraints(
    std::optional<ComponentID> componentId, const System::ConstraintDiagnosticOptions& options) const {
    return diagnoseConstraintComponents(componentId, options, nullptr);
}

std::vector<ComponentConstraintDiagnosis> DCMManager::Impl::diagnoseConstraintsWithLimits(
    const System::ConstraintDiagnosticLimits& limits, std::optional<ComponentID> componentId,
    const System::ConstraintDiagnosticOptions& options) const {
    return diagnoseConstraintComponents(componentId, options, &limits);
}

std::vector<ComponentConstraintDiagnosis> DCMManager::Impl::diagnoseConstraintComponents(
    std::optional<ComponentID> componentId, const System::ConstraintDiagnosticOptions& options,
    const System::ConstraintDiagnosticLimits* limits) const {
    options.validate();
    std::vector<ComponentConstraintDiagnosis> result;
    result.reserve(componentId ? 1 : components.getComponentCount());
    if (componentId) {
        validateDiagnosticComponent(*componentId);
        result.push_back(diagnoseComponent(*componentId, options, limits));
        return result;
    }
    for (ComponentID id = 0; id < components.groups().size(); ++id)
        if (!components.groups()[id].empty()) result.push_back(diagnoseComponent(id, options, limits));
    return result;
}

void DCMManager::Impl::validateDiagnosticComponent(ComponentID componentId) const {
    if (componentId >= components.groups().size() || components.groups()[componentId].empty())
        throw std::out_of_range("Diagnostic component does not exist");
}

ComponentConstraintDiagnosis DCMManager::Impl::diagnoseComponent(ComponentID componentId,
    const System::ConstraintDiagnosticOptions& options, const System::ConstraintDiagnosticLimits* limits) const {
    const auto component = solver.componentBindings(componentId, System::GeometryPolicy::PRESERVE);
    auto input = component.system.linearizeConstraints();
    ComponentConstraintDiagnosis result{componentId};
    result.compatibility = limits ? System::diagnoseConstraintCompatibilityWithLimits(input, *limits, options)
        : System::diagnoseConstraintCompatibility(input, options);
    result.equations = std::move(input.equations);
    if (component.decomposition) result.blocks = component.decomposition->blocks;
    else {
        result.blocks.push_back({components.getFiguresInComponent(componentId), components.getRequirementsInComponent(componentId), {}});
        auto& block = result.blocks.back();
        std::ranges::sort(block.figures);
        std::ranges::sort(block.requirements);
        block.functionIndices.resize(result.equations.size());
        std::iota(block.functionIndices.begin(), block.functionIndices.end(), 0);
    }
    result.locations = System::locateConstraintGroups(result.equations, result.compatibility, result.blocks);
    result.conflictOrder = System::orderConstraintConflicts(result.compatibility);
    return result;
}

RequirementChangeDiagnosis DCMManager::Impl::diagnoseRequirementChange(Utils::ID requirementId,
    const System::ConstraintDiagnosticOptions& options) const {
    const auto& requirement = requirements._requirementRecords.at(requirementId);
    const auto component = components.getComponentForFigure(requirement.objectIds.front()).value();
    return {requirementId, diagnoseComponent(component, options)};
}

RequirementChangeDiagnosis DCMManager::Impl::addRequirementWithDiagnosis(
    const Utils::RequirementDescriptor& descriptor, const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    GeometrySolveState originalGeometry;
    saveGeometry(originalGeometry, geometry._storage);
    const auto requirement = requirements.addRequirement(descriptor);
    GeometrySolveState editedGeometry;
    saveGeometry(editedGeometry, geometry._storage);
    // Keep the ordinary edit's geometry while reporting the pre-assignment configuration.
    originalGeometry.restore();
    originalGeometry.accept();
    return diagnoseRequirementChange(requirement, options);
}

RequirementChangeDiagnosis DCMManager::Impl::updateRequirementParamWithDiagnosis(Utils::ID requirementId,
    double newParam, const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    requirements.updateRequirementParam(requirementId, newParam);
    return diagnoseRequirementChange(requirementId, options);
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

ConstraintSolveDiagnosis DCMManager::Impl::solveWithDiagnosis(std::optional<ComponentID> componentId,
    double residualTolerance, const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    const auto scope = solver._solveMode == Utils::SolveMode::GLOBAL ? std::nullopt : componentId;
    if (scope) validateDiagnosticComponent(*scope);
    const bool solved = solver.solve(componentId, residualTolerance);
    return {solved, diagnoseConstraints(scope, options)};
}

} // namespace OurPaintDCM
