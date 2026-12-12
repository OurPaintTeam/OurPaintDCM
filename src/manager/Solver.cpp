#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include "ConstraintSolveOrder.h"
#include "ManagerImpl.h"
#include "MatrixOptimizer.h"
#include "SequentialConstraintSolve.h"
#include "SolvePipeline.h"
#include "SparseLSMTask.h"
#include "SparseSystemTask.h"
#include "sparse/SparseDogLegSolver.h"
#include "sparse/SparseLevenbergMarquardtSolver.h"
#include "sparse/SparseNewtonGaussSolver.h"
#include "sparse/SparseNewtonSolver.h"

namespace {

std::unique_ptr<MatrixOptimizer> createSolver(OurPaintDCM::Utils::SolverType type, double residualTolerance) {
    using OurPaintDCM::Utils::SolverType;
    const double tolerance      = std::min(residualTolerance, 1e-4);
    const double epsilon        = std::min(1e-8, tolerance * 0.01);
    const double errorTolerance = tolerance * tolerance * 0.01;
    switch (type) {
        case SolverType::LEVENBERG_MARQUARDT:
            return std::make_unique<SparseLMSolver>(100, 1e-3, epsilon, epsilon, errorTolerance);
        case SolverType::DOGLEG:
            return std::make_unique<SparseDogLegSolver>(100, 1.0, 1e16, 1e-4, epsilon, epsilon, errorTolerance);
        case SolverType::GAUSS_NEWTON:
            return std::make_unique<SparseNewtonGaussSolver>(100, epsilon, epsilon, errorTolerance);
        case SolverType::NEWTON:
            return std::make_unique<SparseNewtonSolver>(100, epsilon, epsilon, errorTolerance);
    }
    throw std::invalid_argument("Unknown solver type");
}

void hashCombine(std::size_t& seed, std::size_t value) { seed ^= value + 0x9e3779b9u + (seed << 6u) + (seed >> 2u); }

struct SolveCacheKey {
    std::optional<OurPaintDCM::ComponentID> componentId;
    std::vector<double*>                    lockedVars;

    bool operator==(const SolveCacheKey& other) const noexcept {
        return componentId == other.componentId && lockedVars == other.lockedVars;
    }
};

struct SolveCacheKeyHasher {
    std::size_t operator()(const SolveCacheKey& key) const noexcept {
        std::size_t seed = 0;
        hashCombine(seed,
                    std::hash<std::size_t>{}(key.componentId.value_or(static_cast<OurPaintDCM::ComponentID>(-1))));
        for (double* valueRef : key.lockedVars) {
            hashCombine(seed, std::hash<std::uintptr_t>{}(reinterpret_cast<std::uintptr_t>(valueRef)));
        }
        return seed;
    }
};

using FixedAssignmentMap = std::unordered_map<double*, double>;

}  // namespace

struct OurPaintDCM::DCMManager::Impl::Solver::Cache {
    struct Entry {
        std::size_t                                version = 0;
        std::shared_ptr<System::RequirementSystem> subsystem;
        FixedAssignmentMap                         fixedAssignments;
        std::vector<std::unique_ptr<Variable>>     variableOwners;
        std::unique_ptr<TaskMatrix>                task;
        std::unique_ptr<MatrixOptimizer>           solver;
        double                                     solverResidualTolerance = -1.0;
        bool                                       prepared                = false;
        bool                                       hasFunctions            = false;
        bool                                       hasFreeVariables        = false;
    };

    struct Component {
        struct Block {
            System::SolvePipeline            pipeline;
            std::unique_ptr<MatrixOptimizer> solver;
            double                           tolerance = -1.0;
            bool                             prepared  = false;
        };
        std::shared_ptr<System::RequirementSystem>     system;
        std::optional<System::ConstraintDecomposition> decomposition;
        std::vector<Block>                             blocks;
        bool                                           needsRebuild = false;
    };
    std::unordered_map<ComponentID, Component>                    components;
    std::size_t                                                   version = 0;
    std::unordered_map<SolveCacheKey, Entry, SolveCacheKeyHasher> entries;
};

namespace OurPaintDCM {

using Internal::GeometrySolveState;

DCMManager::Impl::Solver::Solver(Impl& document) : _solveCache(std::make_unique<Cache>()), doc(document) {}

DCMManager::Impl::Solver::~Solver() = default;

DCMManager::Impl::Solver::ComponentBindings DCMManager::Impl::Solver::componentBindings(
    ComponentID            id,
    System::GeometryPolicy policy) const {
    prepareComponentBindings(id, policy);
    const auto& component = _solveCache->components.at(id);
    return {*component.system, component.decomposition};
}

void DCMManager::Impl::Solver::invalidateSolveCache() noexcept {
    if (_solveCache == nullptr) {
        return;
    }
    ++_solveCache->version;
    _solveCache->entries.clear();
    _solveCache->components.clear();
}

void DCMManager::Impl::Solver::invalidateRequirementSolveCache(Utils::ID requirementId, bool topologyChanged) {
    const auto& objects     = doc.requirements._requirementRecords.at(requirementId).objectIds;
    const auto  componentId = objects.empty() ? std::nullopt : doc.components.getComponentForFigure(objects.front());
    if (!componentId) {
        invalidateSolveCache();
        return;
    }
    if (!_solveCache)
        return;
    const auto affected = [&](ComponentID id) {
        return id == *componentId ||
               (topologyChanged && (id >= doc.components.groups().size() || doc.components.groups()[id].empty()));
    };
    std::erase_if(_solveCache->entries,
                  [&](const auto& entry) { return !entry.first.componentId || affected(*entry.first.componentId); });
    if (topologyChanged) {
        std::erase_if(_solveCache->components, [&](const auto& entry) { return affected(entry.first); });
    } else if (const auto found = _solveCache->components.find(*componentId); found != _solveCache->components.end()) {
        found->second.needsRebuild = true;
    }
}

void DCMManager::Impl::Solver::setSolveMode(Utils::SolveMode mode) noexcept { _solveMode = mode; }

Utils::SolveMode DCMManager::Impl::Solver::getSolveMode() const noexcept { return _solveMode; }

void DCMManager::Impl::Solver::setSolver(Utils::SolverType solver) noexcept {
    if (_solverType == solver) {
        return;
    }
    _solverType = solver;
    if (_solveCache) {
        _solveCache->entries.clear();
        for (auto& [id, component] : _solveCache->components) component.blocks.clear();
    }
}

Utils::SolverType DCMManager::Impl::Solver::getSolver() const noexcept { return _solverType; }

bool DCMManager::Impl::Solver::solve(std::optional<ComponentID> componentId, double residualTolerance) {
    const std::unordered_set<double*> noLockedVars;
    const std::vector<Utils::ID>      edited(_pendingEditedFigures.begin(), _pendingEditedFigures.end());
    const bool solved = solveWithLockedVars(componentId, noLockedVars, residualTolerance, edited);
    if (solved)
        forgetEditedFigures(_solveMode == Utils::SolveMode::GLOBAL ? std::nullopt : componentId);
    return solved;
}

void DCMManager::Impl::Solver::forgetEditedFigures(std::optional<ComponentID> componentId) {
    std::erase_if(_pendingEditedFigures, [&](Utils::ID id) {
        const auto component = doc.components.getComponentForFigure(id);
        return !component || !componentId || component == componentId;
    });
}

bool DCMManager::Impl::Solver::solveWithLockedVars(std::optional<ComponentID>         componentId,
                                                   const std::unordered_set<double*>& lockedVars,
                                                   double                             residualTolerance,
                                                   std::span<const Utils::ID>         editedFigures) {
    if (!std::isfinite(residualTolerance) || residualTolerance < 0.0) {
        throw std::invalid_argument("Residual tolerance must be finite and non-negative");
    }
    SolveCacheKey cacheKey;
    // With no constraints, validate the whole document in every solve mode.
    // Empty LOCAL systems retain the existing behavior of accepting no component ID.
    if (!doc.requirements._requirementRecords.empty() || doc.geometry._storage.arcCount() != 0) {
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
    geometryState.saveParameters(*doc.requirements._reqSystem._curveContactParameters);
    if (!cacheKey.componentId || !doc.requirements._reqSystemSyncedWithRecords) {
        for (const auto& ref : doc.geometry._storage.pointsWithIds()) {
            geometryState.savePoint(*doc.geometry._storage.get<Figures::Point2D>(ref.id));
        }
        for (const auto& ref : doc.geometry._storage.circlesWithIds()) {
            geometryState.saveCircle(*doc.geometry._storage.get<Figures::Circle2D>(ref.id));
        }
    } else {
        for (const auto id : doc.components.getFiguresInComponent(*cacheKey.componentId)) {
            if (auto* point = doc.geometry._storage.get<Figures::Point2D>(id))
                geometryState.savePoint(*point);
            if (auto* circle = doc.geometry._storage.get<Figures::Circle2D>(id))
                geometryState.saveCircle(*circle);
        }
    }
    if (!geometryState.valid())
        return false;
    if (doc.requirements._requirementRecords.empty() && doc.geometry._storage.arcCount() == 0) {
        geometryState.accept();
        return true;
    }

    if (_solveCache == nullptr) {
        _solveCache = std::make_unique<Cache>();
    }
    cacheKey.lockedVars.assign(lockedVars.begin(), lockedVars.end());
    std::sort(cacheKey.lockedVars.begin(), cacheKey.lockedVars.end());

    const auto componentData = [&](ComponentID id) -> Cache::Component& {
        prepareComponentBindings(id, System::GeometryPolicy::APPLY_ASSIGNMENTS);
        return _solveCache->components.at(id);
    };

    auto entryIt = _solveCache->entries.find(cacheKey);
    if (entryIt == _solveCache->entries.end() || entryIt->second.version != _solveCache->version) {
        Cache::Entry entry;
        entry.version = _solveCache->version;

        System::RequirementSystem* buildSystem = nullptr;
        if (cacheKey.componentId.has_value()) {
            entry.subsystem = componentData(*cacheKey.componentId).system;
            buildSystem     = entry.subsystem.get();
        } else {
            doc.requirements.syncRequirementSystemIfNeeded();
            buildSystem = &doc.requirements._reqSystem;
        }

        entry.fixedAssignments = System::collectFixedAssignments(buildSystem->getFunctions());
        for (const auto& [variable, target] : entry.fixedAssignments) *variable = target;
        entryIt = _solveCache->entries.insert_or_assign(std::move(cacheKey), std::move(entry)).first;
    }

    auto&                      entry     = entryIt->second;
    System::RequirementSystem* systemPtr = nullptr;
    if (entry.subsystem != nullptr) {
        systemPtr = entry.subsystem.get();
    } else {
        doc.requirements.syncRequirementSystemIfNeeded();
        systemPtr = &doc.requirements._reqSystem;
    }

    auto&                    system = *systemPtr;
    std::vector<std::size_t> invalidEvaluationCounts;
    for (const auto& binding : system.getFunctions())
        invalidEvaluationCounts.push_back(binding->mathematical()->invalidEvaluations());
    const auto constraintsSatisfied = [&]() {
        for (const auto& binding : system.getFunctions()) {
            if (!binding->mathematical()->satisfied(residualTolerance))
                return false;
        }
        // Explicit coincidences and arc contacts are eliminated by point aliasing.
        return system.coincidencesSatisfied(residualTolerance);
    };

    const auto finishSolve = [&]() {
        if (!geometryState.valid())
            return false;
        const bool solved = constraintsSatisfied();
        if (!geometryState.valid())
            return false;
        if (!solved) {
            for (std::size_t i = 0; i < system.getFunctions().size(); ++i)
                if (system.getFunctions()[i]->mathematical()->invalidEvaluations() != invalidEvaluationCounts[i])
                    return false;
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

    bool       attemptedDecomposition = false;
    const auto solveComponentBlocks   = [&](ComponentID id) {
        auto& component = componentData(id);
        component.blocks.resize(component.decomposition ? component.decomposition->blocks.size() : 1);
        const auto solveBlock = [&](std::size_t                     index,
                                    System::RequirementBindings     bindings,
                                    const System::FixedAssignments& fixed,
                                    const std::unordered_set<VAR>&  locked) {
            auto&      block     = component.blocks.at(index);
            const auto variables = System::collectSolveVariables(bindings, fixed, locked);
            if (!block.prepared || !std::equal(variables.begin(),
                                               variables.end(),
                                               block.pipeline.variableOwners.begin(),
                                               block.pipeline.variableOwners.end(),
                                               [](VAR value, const auto& owner) { return value == owner->value; })) {
                auto pipeline = System::buildSolvePipeline(bindings, fixed, locked, _solverType);
                block.solver.reset();
                block.pipeline = std::move(pipeline);
                block.prepared = true;
            }
            if (!block.pipeline.task)
                return;
            if (!block.solver || block.tolerance != residualTolerance) {
                block.solver    = createSolver(_solverType, residualTolerance);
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
                if (!std::isfinite(binding->mathematical()->weightedValue()))
                    return false;
            solveBlock(0, component.system->getFunctions(), fixed, lockedVars);
            component.system->synchronizeCoincidentPoints();
            for (const auto& binding : component.system->getFunctions())
                if (!binding->mathematical()->satisfied(residualTolerance))
                    return false;
            return component.system->coincidencesSatisfied(residualTolerance);
        }
        const auto order =
            System::chooseConstraintSolveOrder(*component.system, *component.decomposition, editedFigures);
        const bool solved = System::solveSequentialConstraints(
            *component.system, *component.decomposition, order, lockedVars, residualTolerance, solveBlock);
        if (solved)
            component.system->synchronizeCoincidentPoints();
        return solved;
    };
    bool decomposed = false;
    if (cacheKey.componentId) {
        if (componentData(*cacheKey.componentId).decomposition)
            decomposed = solveComponentBlocks(*cacheKey.componentId);
    } else {
        // GLOBAL still selects every existing connected component; graph searches remain local.
        bool hasSplit = false;
        for (ComponentID id = 0; id < doc.components.groups().size(); ++id)
            if (!doc.components.groups()[id].empty() && componentData(id).decomposition)
                hasSplit = true;
        if (hasSplit) {
            decomposed = true;
            for (ComponentID id = 0; id < doc.components.groups().size(); ++id) {
                if (doc.components.groups()[id].empty())
                    continue;
                if (!solveComponentBlocks(id)) {
                    decomposed = false;
                    break;
                }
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
        auto pipeline =
            System::buildSolvePipeline(system.getFunctions(), entry.fixedAssignments, lockedVars, _solverType);
        entry.variableOwners   = std::move(pipeline.variableOwners);
        entry.task             = std::move(pipeline.task);
        entry.hasFunctions     = pipeline.hasFunctions;
        entry.hasFreeVariables = pipeline.hasFreeVariables;
        entry.prepared         = true;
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
        entry.solver                  = createSolver(_solverType, residualTolerance);
        entry.solverResidualTolerance = residualTolerance;
    }
    entry.solver->setTask(entry.task.get());
    entry.solver->optimize();
    system.synchronizeCoincidentPoints();

    return finishSolve();
}

void DCMManager::Impl::Solver::prepareComponentBindings(ComponentID            componentId,
                                                        System::GeometryPolicy geometryPolicy) const {
    if (!_solveCache)
        _solveCache = std::make_unique<Cache>();
    auto found = _solveCache->components.find(componentId);
    if (found != _solveCache->components.end() && !found->second.needsRebuild)
        return;
    Cache::Component component;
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

std::unique_ptr<System::RequirementSystem> DCMManager::Impl::Solver::buildSubsystem(
    ComponentID            componentId,
    System::GeometryPolicy geometryPolicy) const {
    auto subsystem = std::make_unique<System::RequirementSystem>(
        &doc.geometry._storage, doc.components.getFiguresInComponent(componentId), geometryPolicy);

    std::vector<Utils::RequirementDescriptor> descriptors;
    auto                                      reqIds = doc.components.getRequirementsInComponent(componentId);
    for (const auto& reqId : reqIds) {
        auto it = doc.requirements._requirementRecords.find(reqId);
        if (it != doc.requirements._requirementRecords.end()) {
            descriptors.push_back(it->second);
        }
    }

    subsystem->_curveContactParameters = doc.requirements._reqSystem._curveContactParameters;
    subsystem->replaceRequirements(
        descriptors, doc.requirements._reqSystem._reqIdGen.current(), doc.requirements._fixedRequirementTargets);
    return subsystem;
}

}  // namespace OurPaintDCM
