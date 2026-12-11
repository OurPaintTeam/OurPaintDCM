#include "ManagerImpl.h"
#include <algorithm>
#include <stdexcept>
#include <numeric>
#include "SolvePipeline.h"
#include "ConstraintSolveOrder.h"
#include "SequentialConstraintSolve.h"
#include "MatrixOptimizer.h"
#include "SparseLSMTask.h"
#include "SparseSystemTask.h"
#include "sparse/SparseDogLegSolver.h"
#include "sparse/SparseLevenbergMarquardtSolver.h"
#include "sparse/SparseNewtonGaussSolver.h"
#include "sparse/SparseNewtonSolver.h"
#include <cstdint>

namespace {
std::unique_ptr<MatrixOptimizer> createSolver(OurPaintDCM::Utils::SolverType type,
                                            double residualTolerance) {
    using OurPaintDCM::Utils::SolverType;
    const double tolerance = std::min(residualTolerance, 1e-4);
    const double epsilon = std::min(1e-8, tolerance * 0.01);
    const double errorTolerance = tolerance * tolerance * 0.01;
    switch (type) {
        case SolverType::LEVENBERG_MARQUARDT:
            return std::make_unique<SparseLMSolver>(100, 1e-3, epsilon, epsilon, errorTolerance);
        case SolverType::DOGLEG:
            return std::make_unique<SparseDogLegSolver>(
                100, 1.0, 1e16, 1e-4, epsilon, epsilon, errorTolerance);
        case SolverType::GAUSS_NEWTON:
            return std::make_unique<SparseNewtonGaussSolver>(100, epsilon, epsilon, errorTolerance);
        case SolverType::NEWTON:
            return std::make_unique<SparseNewtonSolver>(100, epsilon, epsilon, errorTolerance);
    }
    throw std::invalid_argument("Unknown solver type");
}

void hashCombine(std::size_t& seed, std::size_t value) {
    seed ^= value + 0x9e3779b9u + (seed << 6u) + (seed >> 2u);
}

struct SolveCacheKey {
    std::optional<OurPaintDCM::ComponentID> componentId;
    std::vector<double*> lockedVars;

    bool operator==(const SolveCacheKey& other) const noexcept {
        return componentId == other.componentId && lockedVars == other.lockedVars;
    }
};

struct SolveCacheKeyHasher {
    std::size_t operator()(const SolveCacheKey& key) const noexcept {
        std::size_t seed = 0;
        hashCombine(seed,
                    std::hash<std::size_t>{}(
                        key.componentId.value_or(static_cast<OurPaintDCM::ComponentID>(-1))));
        for (double* valueRef : key.lockedVars) {
            hashCombine(seed, std::hash<std::uintptr_t>{}(reinterpret_cast<std::uintptr_t>(valueRef)));
        }
        return seed;
    }
};

using FixedAssignmentMap = std::unordered_map<double*, double>;

}
struct OurPaintDCM::DCMManager::Impl::SolveCache {
    struct Entry {
        std::size_t version = 0;
        std::shared_ptr<System::RequirementSystem> subsystem;
        FixedAssignmentMap fixedAssignments;
            std::vector<std::unique_ptr<Variable>> variableOwners;
        std::unique_ptr<TaskMatrix> task;
        std::unique_ptr<MatrixOptimizer> solver;
        double solverResidualTolerance = -1.0;
        bool prepared = false;
        bool hasFunctions = false;
        bool hasFreeVariables = false;
    };

    struct Component {
        struct Block {
            System::SolvePipeline pipeline;
            std::unique_ptr<MatrixOptimizer> solver;
            double tolerance = -1.0;
            bool prepared = false;
        };
        std::shared_ptr<System::RequirementSystem> system;
        std::optional<System::ConstraintDecomposition> decomposition;
        std::vector<Block> blocks;
        bool needsRebuild = false;
    };
    std::unordered_map<ComponentID, Component> components;
    std::size_t version = 0;
    std::unordered_map<SolveCacheKey, Entry, SolveCacheKeyHasher> entries;
};

namespace OurPaintDCM {
using Internal::GeometrySolveState;
using Internal::saveGeometry;
DCMManager::Impl::Impl() : _solveCache(std::make_unique<SolveCache>()) {}
DCMManager::Impl::~Impl() = default;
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
    state._solveMode = _solveMode;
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
    _solveMode = state._solveMode;
    requirements.rebuildRequirementSystem();
    components.rebuildComponents();
    invalidateSolveCache();
}

void DCMManager::Impl::invalidateSolveCache() noexcept {
    if (_solveCache == nullptr) {
        return;
    }
    ++_solveCache->version;
    _solveCache->entries.clear();
    _solveCache->components.clear();
}

void DCMManager::Impl::invalidateRequirementSolveCache(Utils::ID requirementId, bool topologyChanged) {
    const auto& objects = requirements._requirementRecords.at(requirementId).objectIds;
    const auto componentId = objects.empty() ? std::nullopt : components.getComponentForFigure(objects.front());
    if (!componentId) {
        invalidateSolveCache();
        return;
    }
    if (!_solveCache) return;
    const auto affected = [&](ComponentID id) {
        return id == *componentId ||
            (topologyChanged && (id >= components.groups().size() || components.groups()[id].empty()));
    };
    std::erase_if(_solveCache->entries, [&](const auto& entry) {
        return !entry.first.componentId || affected(*entry.first.componentId);
    });
    if (topologyChanged) {
        std::erase_if(_solveCache->components, [&](const auto& entry) { return affected(entry.first); });
    } else if (const auto found = _solveCache->components.find(*componentId); found != _solveCache->components.end()) {
        found->second.needsRebuild = true;
    }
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
    prepareComponentBindings(componentId, System::GeometryPolicy::PRESERVE);
    const auto& component = _solveCache->components.at(componentId);
    auto input = component.system->linearizeConstraints();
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
    _pendingEditedFigures.clear();
    invalidateSolveCache();
    requirements._reqSystem.clear();
    geometry._storage.clear();
    requirements._requirementRecords.clear();
    requirements._fixedRequirementTargets.clear();
    requirements._requirementOrder.clear();
    geometry._figureRecords.clear();
    components.clear();
    requirements._reqSystemSyncedWithRecords = true;
    invalidateSolveCache();
}

void DCMManager::Impl::setSolveMode(Utils::SolveMode mode) noexcept {
    _solveMode = mode;
}

Utils::SolveMode DCMManager::Impl::getSolveMode() const noexcept {
    return _solveMode;
}

void DCMManager::Impl::setSolver(Utils::SolverType solver) noexcept {
    if (_solverType == solver) {
        return;
    }
    _solverType = solver;
    if (_solveCache) {
        _solveCache->entries.clear();
        for (auto& [id, component] : _solveCache->components) component.blocks.clear();
    }
}

Utils::SolverType DCMManager::Impl::getSolver() const noexcept {
    return _solverType;
}

bool DCMManager::Impl::solve(std::optional<ComponentID> componentId, double residualTolerance) {
    const std::unordered_set<double*> noLockedVars;
    const std::vector<Utils::ID> edited(_pendingEditedFigures.begin(), _pendingEditedFigures.end());
    const bool solved = solveWithLockedVars(componentId, noLockedVars, residualTolerance, edited);
    if (solved) forgetEditedFigures(_solveMode == Utils::SolveMode::GLOBAL ? std::nullopt : componentId);
    return solved;
}

ConstraintSolveDiagnosis DCMManager::Impl::solveWithDiagnosis(std::optional<ComponentID> componentId,
    double residualTolerance, const System::ConstraintDiagnosticOptions& options) {
    options.validate();
    const auto scope = _solveMode == Utils::SolveMode::GLOBAL ? std::nullopt : componentId;
    if (scope) validateDiagnosticComponent(*scope);
    const bool solved = solve(componentId, residualTolerance);
    return {solved, diagnoseConstraints(scope, options)};
}

void DCMManager::Impl::forgetEditedFigures(std::optional<ComponentID> componentId) {
    std::erase_if(_pendingEditedFigures, [&](Utils::ID id) {
        const auto component = components.getComponentForFigure(id);
        return !component || !componentId || component == componentId;
    });
}

TargetSolveResult DCMManager::Impl::solveWithTargets(std::span<const PointTarget> targets,
                                             TargetPolicy policy,
                                             double residualTolerance) {
    if (policy != TargetPolicy::Require && policy != TargetPolicy::Prefer) {
        throw std::invalid_argument("Unknown target policy");
    }
    if (!std::isfinite(residualTolerance) || residualTolerance < 0.0) {
        throw std::invalid_argument("Residual tolerance must be finite and non-negative");
    }
    for (const auto& target : targets) {
        geometry.validatePointUpdate({target.point, target.x, target.y});
    }

    GeometrySolveState originalGeometry;
    saveGeometry(originalGeometry, geometry._storage);
    struct RestoreMode {
        Utils::SolveMode& mode;
        Utils::SolveMode previous;
        ~RestoreMode() { mode = previous; }
    } restoreMode{_solveMode, _solveMode};
    _solveMode = Utils::SolveMode::GLOBAL;

    requirements.syncRequirementSystemIfNeeded();
    std::unordered_map<Utils::ID, PointTarget> groupTargets;
    for (const auto& target : targets) {
        const auto representative = requirements._reqSystem.resolvePointRepresentative(target.point);
        const auto [it, inserted] = groupTargets.emplace(representative, target);
        if (!inserted && (it->second.x != target.x || it->second.y != target.y)) {
            throw std::invalid_argument("Conflicting targets for one coincidence group");
        }
    }
    requirements._reqSystem.applyDirectAssignments();
    requirements._reqSystem.synchronizeCoincidentPoints();

    const auto matches = [&](const Figures::Point2D& point, const PointTarget& target) {
        return std::abs(point.x() - target.x) <= residualTolerance &&
               std::abs(point.y() - target.y) <= residualTolerance;
    };
    const auto targetsSatisfied = [&] {
        return std::all_of(targets.begin(), targets.end(), [&](const PointTarget& target) {
            return matches(*geometry._storage.get<Figures::Point2D>(target.point), target);
        });
    };

    const auto fixedGeometry = geometry.collectFixedGeometry();
    bool relaxed = false;
    std::unordered_set<double*> lockedVars;
    for (const auto& [representative, target] : groupTargets) {
        auto* point = geometry._storage.get<Figures::Point2D>(representative);
        if (geometry.pointGroupHasFixConstraint(representative, fixedGeometry.pointIds)) {
            if (!matches(*point, target)) {
                if (policy == TargetPolicy::Require) return {};
                relaxed = true;
            }
            continue;
        }
        point->x() = target.x;
        point->y() = target.y;
        lockedVars.insert(point->ptrX());
        lockedVars.insert(point->ptrY());
    }
    requirements._reqSystem.synchronizeCoincidentPoints();

    // The relaxed attempt starts with the same guesses, not a failed iterate.
    GeometrySolveState preparedGeometry;
    saveGeometry(preparedGeometry, geometry._storage);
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

bool DCMManager::Impl::solveWithLockedVars(std::optional<ComponentID> componentId,
                                     const std::unordered_set<double*>& lockedVars,
                                     double residualTolerance,
                                     std::span<const Utils::ID> editedFigures) {
    if (!std::isfinite(residualTolerance) || residualTolerance < 0.0) {
        throw std::invalid_argument("Residual tolerance must be finite and non-negative");
    }
    SolveCacheKey cacheKey;
    // With no constraints, validate the whole document in every solve mode.
    // Empty LOCAL systems retain the existing behavior of accepting no component ID.
    if (!requirements._requirementRecords.empty() || geometry._storage.arcCount() != 0) {
        switch (_solveMode) {
            case Utils::SolveMode::GLOBAL:
                cacheKey.componentId = std::nullopt;
                break;
            case Utils::SolveMode::LOCAL:
                if (!componentId.has_value()) {
                    throw std::runtime_error("LOCAL mode requires a componentID");
                }
                cacheKey.componentId = componentId;
                break;
            case Utils::SolveMode::DRAG:
                cacheKey.componentId = componentId;
                break;
        }
    }

    GeometrySolveState geometryState;
    if (!cacheKey.componentId || !requirements._reqSystemSyncedWithRecords) {
        for (const auto& ref : geometry._storage.pointsWithIds()) {
            geometryState.savePoint(*geometry._storage.get<Figures::Point2D>(ref.id));
        }
        for (const auto& ref : geometry._storage.circlesWithIds()) {
            geometryState.saveCircle(*geometry._storage.get<Figures::Circle2D>(ref.id));
        }
    } else {
        for (const auto id : components.getFiguresInComponent(*cacheKey.componentId)) {
            if (auto* point = geometry._storage.get<Figures::Point2D>(id)) geometryState.savePoint(*point);
            if (auto* circle = geometry._storage.get<Figures::Circle2D>(id)) geometryState.saveCircle(*circle);
        }
    }
    if (!geometryState.valid()) return false;
    if (requirements._requirementRecords.empty() && geometry._storage.arcCount() == 0) {
        geometryState.accept();
        return true;
    }

    if (_solveCache == nullptr) {
        _solveCache = std::make_unique<SolveCache>();
    }
    cacheKey.lockedVars.assign(lockedVars.begin(), lockedVars.end());
    std::sort(cacheKey.lockedVars.begin(), cacheKey.lockedVars.end());

    const auto componentData = [&](ComponentID id) -> SolveCache::Component& {
        prepareComponentBindings(id, System::GeometryPolicy::APPLY_ASSIGNMENTS);
        return _solveCache->components.at(id);
    };

    auto entryIt = _solveCache->entries.find(cacheKey);
    if (entryIt == _solveCache->entries.end() || entryIt->second.version != _solveCache->version) {
        SolveCache::Entry entry;
        entry.version = _solveCache->version;

        System::RequirementSystem* buildSystem = nullptr;
        if (cacheKey.componentId.has_value()) {
            entry.subsystem = componentData(*cacheKey.componentId).system;
            buildSystem = entry.subsystem.get();
        } else {
            requirements.syncRequirementSystemIfNeeded();
            buildSystem = &requirements._reqSystem;
        }

        entry.fixedAssignments = System::collectFixedAssignments(buildSystem->getFunctions());
        for (const auto& [variable, target] : entry.fixedAssignments) *variable = target;
        entryIt = _solveCache->entries.insert_or_assign(std::move(cacheKey), std::move(entry)).first;
    }

    auto& entry = entryIt->second;
    System::RequirementSystem* systemPtr = nullptr;
    if (entry.subsystem != nullptr) {
        systemPtr = entry.subsystem.get();
    } else {
        requirements.syncRequirementSystemIfNeeded();
        systemPtr = &requirements._reqSystem;
    }

    auto& system = *systemPtr;
    std::vector<std::size_t> invalidEvaluationCounts;
    for (const auto& binding : system.getFunctions())
        invalidEvaluationCounts.push_back(binding->mathematical()->invalidEvaluations());
    const auto constraintsSatisfied = [&]() {
        for (const auto& binding : system.getFunctions()) {
            if (!binding->mathematical()->satisfied(residualTolerance)) return false;
        }
        // Explicit coincidences and arc contacts are eliminated by point aliasing.
        return system.coincidencesSatisfied(residualTolerance);
    };

    const auto finishSolve = [&]() {
        if (!geometryState.valid()) return false;
        const bool solved = constraintsSatisfied();
        if (!geometryState.valid()) return false;
        if (!solved) {
            for (std::size_t i = 0; i < system.getFunctions().size(); ++i)
                if (system.getFunctions()[i]->mathematical()->invalidEvaluations() != invalidEvaluationCounts[i]) return false;
        }
        geometryState.accept();
        return solved;
    };

    for (const auto& [valueRef, target] : entry.fixedAssignments) {
        *valueRef = target;
    }

    // Undefined geometry has no usable linearization. Reject it before sending
    // infinite residuals into the solver, including when fixes or aliases collapse a line.
    for (const auto& function : system.getFunctions()) {
        if (!std::isfinite(function->mathematical()->weightedValue())) {
            return false;
        }
    }

    bool attemptedDecomposition = false;
    const auto solveComponentBlocks = [&](ComponentID id) {
        auto& component = componentData(id);
        component.blocks.resize(component.decomposition ? component.decomposition->blocks.size() : 1);
        const auto solveBlock = [&](std::size_t index, System::RequirementBindings bindings,
            const System::FixedAssignments& fixed, const std::unordered_set<VAR>& locked) {
            auto& block = component.blocks.at(index);
            const auto variables = System::collectSolveVariables(bindings, fixed, locked);
            if (!block.prepared || !std::equal(variables.begin(), variables.end(),
                    block.pipeline.variableOwners.begin(), block.pipeline.variableOwners.end(),
                    [](VAR value, const auto& owner) { return value == owner->value; })) {
                auto pipeline = System::buildSolvePipeline(bindings, fixed, locked, _solverType);
                block.solver.reset();
                block.pipeline = std::move(pipeline);
                block.prepared = true;
            }
            if (!block.pipeline.task) return;
            if (!block.solver || block.tolerance != residualTolerance) {
                block.solver = createSolver(_solverType, residualTolerance);
                block.tolerance = residualTolerance;
            }
            block.solver->setTask(block.pipeline.task.get());
            block.solver->optimize();
        };
        attemptedDecomposition = true;
        if (!component.decomposition) {
            const auto fixed = System::collectFixedAssignments(component.system->getFunctions());
            for (const auto& [variable, target] : fixed) *variable = target;
            for (const auto& binding : component.system->getFunctions())
                if (!std::isfinite(binding->mathematical()->weightedValue())) return false;
            solveBlock(0, component.system->getFunctions(), fixed, lockedVars);
            component.system->synchronizeCoincidentPoints();
            for (const auto& binding : component.system->getFunctions())
                if (!binding->mathematical()->satisfied(residualTolerance)) return false;
            return component.system->coincidencesSatisfied(residualTolerance);
        }
        const auto order = System::chooseConstraintSolveOrder(*component.system, *component.decomposition, editedFigures);
        const bool solved = System::solveSequentialConstraints(*component.system, *component.decomposition,
            order, lockedVars, residualTolerance, solveBlock);
        if (solved) component.system->synchronizeCoincidentPoints();
        return solved;
    };
    bool decomposed = false;
    if (cacheKey.componentId) {
        if (componentData(*cacheKey.componentId).decomposition)
            decomposed = solveComponentBlocks(*cacheKey.componentId);
    } else {
        // GLOBAL still selects every existing connected component; graph searches remain local.
        bool hasSplit = false;
        for (ComponentID id = 0; id < components.groups().size(); ++id)
            if (!components.groups()[id].empty() && componentData(id).decomposition) hasSplit = true;
        if (hasSplit) {
            decomposed = true;
            for (ComponentID id = 0; id < components.groups().size(); ++id) {
                if (components.groups()[id].empty()) continue;
                if (!solveComponentBlocks(id)) { decomposed = false; break; }
            }
        }
    }
    if (decomposed) {
        system.synchronizeCoincidentPoints();
        if (geometryState.valid() && constraintsSatisfied() && geometryState.valid()) {
            geometryState.accept();
            return true;
        }
    }
    if (attemptedDecomposition) {
        geometryState.restore();
        for (const auto& [variable, target] : entry.fixedAssignments) *variable = target;
        system.synchronizeCoincidentPoints();
        invalidEvaluationCounts.clear();
        for (const auto& binding : system.getFunctions())
            invalidEvaluationCounts.push_back(binding->mathematical()->invalidEvaluations());
    }

    if (!entry.prepared) {
        auto pipeline = System::buildSolvePipeline(system.getFunctions(), entry.fixedAssignments, lockedVars, _solverType);
        entry.variableOwners = std::move(pipeline.variableOwners);
        entry.task = std::move(pipeline.task);
        entry.hasFunctions = pipeline.hasFunctions;
        entry.hasFreeVariables = pipeline.hasFreeVariables;
        entry.prepared = true;
    }

    if (!entry.hasFunctions) {
        system.synchronizeCoincidentPoints();
        return finishSolve();
    }

    if (!entry.hasFreeVariables) {
        system.synchronizeCoincidentPoints();
        return finishSolve();
    }

    if (entry.solver == nullptr || entry.solverResidualTolerance != residualTolerance) {
        entry.solver = createSolver(_solverType, residualTolerance);
        entry.solverResidualTolerance = residualTolerance;
    }
    entry.solver->setTask(entry.task.get());
    entry.solver->optimize();
    system.synchronizeCoincidentPoints();

    return finishSolve();
}

void DCMManager::Impl::prepareComponentBindings(ComponentID componentId, System::GeometryPolicy geometryPolicy) const {
    if (!_solveCache) _solveCache = std::make_unique<SolveCache>();
    auto found = _solveCache->components.find(componentId);
    if (found != _solveCache->components.end() && !found->second.needsRebuild) return;
    SolveCache::Component component;
    component.system = buildSubsystem(componentId, geometryPolicy);
    System::ArticulationDecomposition topology;
    if (found != _solveCache->components.end() && found->second.decomposition) {
        auto previous = std::move(*found->second.decomposition);
        found->second.decomposition.reset();
        topology.articulationPoints = std::move(previous.articulationPoints);
        for (auto& block : previous.blocks) topology.blocks.push_back(std::move(block.figures));
    } else {
        topology = System::decomposeByArticulationPoints(component.system->buildDependencyGraph());
    }
    component.decomposition = System::buildConstraintDecomposition(*component.system, std::move(topology));
    _solveCache->components.insert_or_assign(componentId, std::move(component));
}

std::unique_ptr<System::RequirementSystem> DCMManager::Impl::buildSubsystem(ComponentID componentId,
    System::GeometryPolicy geometryPolicy) const {
    auto subsystem = std::make_unique<System::RequirementSystem>(
        &const_cast<Figures::GeometryStorage&>(geometry._storage), components.getFiguresInComponent(componentId), geometryPolicy);

    std::vector<Utils::RequirementDescriptor> descriptors;
    auto reqIds = components.getRequirementsInComponent(componentId);
    for (const auto& reqId : reqIds) {
        auto it = requirements._requirementRecords.find(reqId);
        if (it != requirements._requirementRecords.end()) {
            descriptors.push_back(it->second);
        }
    }

    subsystem->replaceRequirements(descriptors, requirements._reqSystem._reqIdGen.current(), requirements._fixedRequirementTargets);
    return subsystem;
}

} // namespace OurPaintDCM
