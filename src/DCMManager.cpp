#include "DCMManager.h"
#include "manager/ManagerImpl.h"

namespace OurPaintDCM {

DCMManager::DCMManager() : _impl(std::make_unique<Impl>()) {}
DCMManager::~DCMManager()                                = default;
DCMManager::DCMManager(DCMManager&&) noexcept            = default;
DCMManager& DCMManager::operator=(DCMManager&&) noexcept = default;

DCMManager::Snapshot DCMManager::snapshot() const { return _impl->snapshot(); }

void DCMManager::restoreSnapshot(const Snapshot& state) { _impl->restoreSnapshot(state); }

Utils::ID DCMManager::addFigure(const Utils::FigureDescriptor& descriptor) {
    return _impl->geometry.addFigure(descriptor);
}

void DCMManager::removeFigure(Utils::ID figureId, bool forceCascade) {
    _impl->geometry.removeFigure(figureId, forceCascade);
}

void DCMManager::removeFigures(const std::vector<Utils::ID>& figureIds, bool forceCascade) {
    _impl->geometry.removeFigures(figureIds, forceCascade);
}

bool DCMManager::updatePoint(const Utils::PointUpdateDescriptor& descriptor) {
    return _impl->geometry.updatePoint(descriptor);
}

bool DCMManager::updatePoints(const std::vector<Utils::PointUpdateDescriptor>& descriptors) {
    return _impl->geometry.updatePoints(descriptors);
}

bool DCMManager::updateLine(const Utils::LineUpdateDescriptor& descriptor) {
    return _impl->geometry.updateLine(descriptor);
}

bool DCMManager::updateLines(const std::vector<Utils::LineUpdateDescriptor>& descriptors) {
    return _impl->geometry.updateLines(descriptors);
}

bool DCMManager::updateEllipse(const Utils::EllipseUpdateDescriptor& descriptor) {
    return updateFigure(Utils::FigureUpdateDescriptor::ellipse(descriptor));
}

bool DCMManager::updateEllipses(const std::vector<Utils::EllipseUpdateDescriptor>& descriptors) {
    std::vector<Utils::FigureUpdateDescriptor> updates;
    updates.reserve(descriptors.size());
    for (const auto& d : descriptors) updates.push_back(Utils::FigureUpdateDescriptor::ellipse(d));
    return updateFigures(updates);
}

bool DCMManager::updateCircle(const Utils::CircleUpdateDescriptor& descriptor) {
    return _impl->geometry.updateCircle(descriptor);
}

bool DCMManager::updateCircles(const std::vector<Utils::CircleUpdateDescriptor>& descriptors) {
    return _impl->geometry.updateCircles(descriptors);
}

bool DCMManager::updateArc(const Utils::ArcUpdateDescriptor& descriptor) {
    return _impl->geometry.updateArc(descriptor);
}

bool DCMManager::updateArcs(const std::vector<Utils::ArcUpdateDescriptor>& descriptors) {
    return _impl->geometry.updateArcs(descriptors);
}

bool DCMManager::updateFigure(const Utils::FigureUpdateDescriptor& descriptor) {
    return _impl->geometry.updateFigure(descriptor);
}

bool DCMManager::updateFigures(const std::vector<Utils::FigureUpdateDescriptor>& descriptors) {
    return _impl->geometry.updateFigures(descriptors);
}

std::optional<Utils::FigureDescriptor> DCMManager::getFigure(Utils::ID figureId) const {
    return _impl->geometry.getFigure(figureId);
}

bool DCMManager::hasFigure(Utils::ID figureId) const noexcept { return _impl->geometry.hasFigure(figureId); }

std::vector<Utils::FigureDescriptor> DCMManager::getAllFigures() const { return _impl->geometry.getAllFigures(); }

std::vector<Utils::FigureDescriptor> DCMManager::getAllPoints() const { return _impl->geometry.getAllPoints(); }

std::vector<Utils::FigureDescriptor> DCMManager::getAllLines() const { return _impl->geometry.getAllLines(); }

std::vector<Utils::FigureDescriptor> DCMManager::getAllEllipses() const { return _impl->geometry.getAllEllipses(); }
std::vector<Utils::FigureDescriptor> DCMManager::getAllCircles() const { return _impl->geometry.getAllCircles(); }

std::vector<Utils::FigureDescriptor> DCMManager::getAllArcs() const { return _impl->geometry.getAllArcs(); }

std::vector<Utils::FigureDescriptor> DCMManager::getAllCurves() const { return _impl->geometry.getAllCurves(); }

Utils::ID DCMManager::addRequirement(const Utils::RequirementDescriptor& descriptor) {
    return _impl->requirements.addRequirement(descriptor);
}

void DCMManager::removeRequirement(Utils::ID reqId) { _impl->requirements.removeRequirement(reqId); }

void DCMManager::removeRequirements(const std::vector<Utils::ID>& reqIds) {
    _impl->requirements.removeRequirements(reqIds);
}

void DCMManager::updateRequirementParam(Utils::ID reqId, double newParam) {
    _impl->requirements.updateRequirementParam(reqId, newParam);
}

void DCMManager::updateLineCircleTangencySide(Utils::ID reqId, Utils::TangencySide side) {
    _impl->requirements.updateLineCircleTangencySide(reqId, side);
}

void DCMManager::updateCircleCircleTangencyKind(Utils::ID reqId, Utils::CircleTangencyKind kind) {
    _impl->requirements.updateCircleCircleTangencyKind(reqId, kind);
}

void DCMManager::updateRequirementWeight(Utils::ID reqId, double newWeight) {
    _impl->requirements.updateRequirementWeight(reqId, newWeight);
}

std::optional<Utils::RequirementDescriptor> DCMManager::getRequirement(Utils::ID reqId) const noexcept {
    return _impl->requirements.getRequirement(reqId);
}

bool DCMManager::hasRequirement(Utils::ID reqId) const noexcept { return _impl->requirements.hasRequirement(reqId); }

std::vector<Utils::RequirementDescriptor> DCMManager::getAllRequirements() const {
    return _impl->requirements.getAllRequirements();
}

std::size_t DCMManager::getComponentCount() const noexcept { return _impl->components.getComponentCount(); }

std::optional<ComponentID> DCMManager::getComponentForFigure(Utils::ID figureId) const noexcept {
    return _impl->components.getComponentForFigure(figureId);
}

std::vector<Utils::ID> DCMManager::getFiguresInComponent(ComponentID componentId) const {
    return _impl->components.getFiguresInComponent(componentId);
}

std::vector<Utils::ID> DCMManager::getRequirementsInComponent(ComponentID componentId) const {
    return _impl->components.getRequirementsInComponent(componentId);
}

std::vector<std::vector<Utils::ID>> DCMManager::getAllComponents() const {
    return _impl->components.getAllComponents();
}

std::vector<ComponentConstraintDiagnosis> DCMManager::diagnoseConstraints(
    std::optional<ComponentID>                 componentId,
    const System::ConstraintDiagnosticOptions& options) const {
    return _impl->diagnostics.diagnoseConstraints(componentId, options);
}

std::vector<ComponentConstraintDiagnosis> DCMManager::diagnoseConstraintsWithLimits(
    const System::ConstraintDiagnosticLimits&  limits,
    std::optional<ComponentID>                 componentId,
    const System::ConstraintDiagnosticOptions& options) const {
    return _impl->diagnostics.diagnoseConstraintsWithLimits(limits, componentId, options);
}

RequirementChangeDiagnosis DCMManager::addRequirementWithDiagnosis(const Utils::RequirementDescriptor& descriptor,
                                                                   const System::ConstraintDiagnosticOptions& options) {
    return _impl->diagnostics.addRequirementWithDiagnosis(descriptor, options);
}

RequirementChangeDiagnosis DCMManager::updateRequirementParamWithDiagnosis(
    Utils::ID                                  requirementId,
    double                                     newParam,
    const System::ConstraintDiagnosticOptions& options) {
    return _impl->diagnostics.updateRequirementParamWithDiagnosis(requirementId, newParam, options);
}

const Figures::GeometryStorage& DCMManager::getStorage() const noexcept { return _impl->geometry.getStorage(); }

const System::RequirementSystem& DCMManager::getRequirementSystem() const {
    return _impl->requirements.getRequirementSystem();
}

Figures::GeometryStorage& DCMManager::storage() noexcept { return _impl->geometry.storage(); }

System::RequirementSystem& DCMManager::requirementSystem() { return _impl->requirements.requirementSystem(); }

std::size_t DCMManager::figureCount() const noexcept { return _impl->geometry.figureCount(); }

std::size_t DCMManager::requirementCount() const noexcept { return _impl->requirements.requirementCount(); }

void DCMManager::clear() { _impl->clear(); }

void DCMManager::setSolveMode(Utils::SolveMode mode) noexcept { _impl->solver.setSolveMode(mode); }

Utils::SolveMode DCMManager::getSolveMode() const noexcept { return _impl->solver.getSolveMode(); }

void DCMManager::setSolver(Utils::SolverType solver) noexcept { _impl->solver.setSolver(solver); }

Utils::SolverType DCMManager::getSolver() const noexcept { return _impl->solver.getSolver(); }

bool DCMManager::solve(std::optional<ComponentID> componentId, double residualTolerance) {
    return _impl->solver.solve(componentId, residualTolerance);
}

ConstraintSolveDiagnosis DCMManager::solveWithDiagnosis(std::optional<ComponentID>                 componentId,
                                                        double                                     residualTolerance,
                                                        const System::ConstraintDiagnosticOptions& options) {
    return _impl->diagnostics.solveWithDiagnosis(componentId, residualTolerance, options);
}

TargetSolveResult DCMManager::solveWithTargets(std::span<const PointTarget> targets,
                                               TargetPolicy                 policy,
                                               double                       residualTolerance) {
    return _impl->solver.solveWithTargets(targets, policy, residualTolerance);
}

}  // namespace OurPaintDCM
