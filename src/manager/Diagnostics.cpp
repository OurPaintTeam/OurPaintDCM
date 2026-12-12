#include <algorithm>
#include <numeric>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

using Internal::GeometrySolveState;
using Internal::saveGeometry;

std::vector<ComponentConstraintDiagnosis> DCMManager::Impl::Diagnostics::diagnoseConstraints(
    std::optional<ComponentID>                 componentId,
    const System::ConstraintDiagnosticOptions& options) const {
    return diagnoseConstraintComponents(componentId, options, nullptr);
}

std::vector<ComponentConstraintDiagnosis> DCMManager::Impl::Diagnostics::diagnoseConstraintsWithLimits(
    const System::ConstraintDiagnosticLimits&  limits,
    std::optional<ComponentID>                 componentId,
    const System::ConstraintDiagnosticOptions& options) const {
    return diagnoseConstraintComponents(componentId, options, &limits);
}

std::vector<ComponentConstraintDiagnosis> DCMManager::Impl::Diagnostics::diagnoseConstraintComponents(
    std::optional<ComponentID>                 componentId,
    const System::ConstraintDiagnosticOptions& options,
    const System::ConstraintDiagnosticLimits*  limits) const {
    options.validate();
    std::vector<ComponentConstraintDiagnosis> result;
    result.reserve(componentId ? 1 : doc.components.getComponentCount());
    if (componentId) {
        validateDiagnosticComponent(*componentId);
        result.push_back(diagnoseComponent(*componentId, options, limits));
        return result;
    }
    for (ComponentID id = 0; id < doc.components.groups().size(); ++id)
        if (!doc.components.groups()[id].empty())
            result.push_back(diagnoseComponent(id, options, limits));
    return result;
}

void DCMManager::Impl::Diagnostics::validateDiagnosticComponent(ComponentID componentId) const {
    if (componentId >= doc.components.groups().size() || doc.components.groups()[componentId].empty())
        throw std::out_of_range("Diagnostic component does not exist");
}

ComponentConstraintDiagnosis DCMManager::Impl::Diagnostics::diagnoseComponent(
    ComponentID                                componentId,
    const System::ConstraintDiagnosticOptions& options,
    const System::ConstraintDiagnosticLimits*  limits) const {
    const auto component = doc.solver.componentBindings(componentId, System::GeometryPolicy::PRESERVE);
    auto       input     = component.system.linearizeConstraints();
    ComponentConstraintDiagnosis result{componentId};
    result.compatibility = limits ? System::diagnoseConstraintCompatibilityWithLimits(input, *limits, options)
                                  : System::diagnoseConstraintCompatibility(input, options);
    result.equations     = std::move(input.equations);
    if (component.decomposition)
        result.blocks = component.decomposition->blocks;
    else {
        result.blocks.push_back({doc.components.getFiguresInComponent(componentId),
                                 doc.components.getRequirementsInComponent(componentId),
                                 {}});
        auto& block = result.blocks.back();
        std::ranges::sort(block.figures);
        std::ranges::sort(block.requirements);
        block.functionIndices.resize(result.equations.size());
        std::iota(block.functionIndices.begin(), block.functionIndices.end(), 0);
    }
    result.locations     = System::locateConstraintGroups(result.equations, result.compatibility, result.blocks);
    result.conflictOrder = System::orderConstraintConflicts(result.compatibility);
    return result;
}

RequirementChangeDiagnosis DCMManager::Impl::Diagnostics::diagnoseRequirementChange(
    Utils::ID                                  requirementId,
    const System::ConstraintDiagnosticOptions& options) const {
    const auto& requirement = doc.requirements._requirementRecords.at(requirementId);
    const auto  component   = doc.components.getComponentForFigure(requirement.objectIds.front()).value();
    return {requirementId, diagnoseComponent(component, options)};
}

RequirementChangeDiagnosis DCMManager::Impl::Diagnostics::addRequirementWithDiagnosis(
    const Utils::RequirementDescriptor&        descriptor,
    const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    GeometrySolveState originalGeometry;
    saveGeometry(originalGeometry, doc.geometry._storage);
    originalGeometry.saveParameters(*doc.requirements._reqSystem._curveContactParameters);
    const auto         requirement = doc.requirements.addRequirement(descriptor);
    GeometrySolveState editedGeometry;
    saveGeometry(editedGeometry, doc.geometry._storage);
    // Keep the ordinary edit's geometry while reporting the pre-assignment configuration.
    originalGeometry.restore();
    originalGeometry.accept();
    return diagnoseRequirementChange(requirement, options);
}

RequirementChangeDiagnosis DCMManager::Impl::Diagnostics::updateRequirementParamWithDiagnosis(
    Utils::ID                                  requirementId,
    double                                     newParam,
    const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    doc.requirements.updateRequirementParam(requirementId, newParam);
    return diagnoseRequirementChange(requirementId, options);
}

ConstraintSolveDiagnosis DCMManager::Impl::Diagnostics::solveWithDiagnosis(
    std::optional<ComponentID>                 componentId,
    double                                     residualTolerance,
    const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    const auto scope = doc.solver._solveMode == Utils::SolveMode::GLOBAL ? std::nullopt : componentId;
    if (scope)
        validateDiagnosticComponent(*scope);
    const bool solved = doc.solver.solve(componentId, residualTolerance);
    return {solved, diagnoseConstraints(scope, options)};
}

}  // namespace OurPaintDCM
