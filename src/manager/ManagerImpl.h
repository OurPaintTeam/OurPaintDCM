#ifndef OURPAINTDCM_INTERNAL_MANAGERIMPL_H
#define OURPAINTDCM_INTERNAL_MANAGERIMPL_H

#include <initializer_list>
#include "ConstraintDecomposition.h"
#include "DCMManager.h"
#include "GeometrySolveState.h"

namespace OurPaintDCM {

struct DCMManager::Impl {
    struct Geometry {
        Impl&                                                  doc;
        Figures::GeometryStorage                               _storage;
        std::unordered_map<Utils::ID, Utils::FigureDescriptor> _figureRecords;
        explicit Geometry(Impl& document) : doc(document) {}
        struct FixedGeometry {
            std::unordered_set<Utils::ID> pointIds;
            std::unordered_set<Utils::ID> fixedShapes;
        };
        struct BatchUpdateContext {
            std::unordered_map<ComponentID, std::unordered_set<double*>>   lockedVarsByComponent;
            std::unordered_map<ComponentID, std::unordered_set<Utils::ID>> editedFiguresByComponent;
            Internal::GeometrySolveState                                   geometryState;
            bool                                                           needsCoincidentSync = false;
        };
        Utils::ID     addFigure(const Utils::FigureDescriptor& descriptor);
        void          removeFigure(Utils::ID figureId, bool forceCascade = false);
        void          removeFigures(const std::vector<Utils::ID>& figureIds, bool forceCascade = false);
        FixedGeometry collectFixedGeometry() const;
        bool pointGroupHasFixConstraint(Utils::ID pointId, const std::unordered_set<Utils::ID>& fixedPointIds) const;
        void addDragLocks(Utils::ID                      figureId,
                          std::initializer_list<double*> vars,
                          BatchUpdateContext&            context,
                          bool                           edited = false);
        bool solveDragUpdates(BatchUpdateContext& context);
        void validatePointUpdate(const Utils::PointUpdateDescriptor& descriptor) const;
        void validateLineUpdate(const Utils::LineUpdateDescriptor& descriptor) const;
        void validateCircleUpdate(const Utils::CircleUpdateDescriptor& descriptor) const;
        void validateArcUpdate(const Utils::ArcUpdateDescriptor& descriptor) const;
        void validateFigureUpdate(const Utils::FigureUpdateDescriptor& descriptor) const;
        void applyPointUpdateNoSolve(const Utils::PointUpdateDescriptor& descriptor,
                                     const FixedGeometry&                fixedGeometry,
                                     BatchUpdateContext&                 context);
        void applyLineUpdateNoSolve(const Utils::LineUpdateDescriptor& descriptor,
                                    const FixedGeometry&               fixedGeometry,
                                    BatchUpdateContext&                context);
        void applyCircleUpdateNoSolve(const Utils::CircleUpdateDescriptor& descriptor,
                                      const FixedGeometry&                 fixedGeometry,
                                      BatchUpdateContext&                  context);
        void applyArcUpdateNoSolve(const Utils::ArcUpdateDescriptor& descriptor,
                                   const FixedGeometry&              fixedGeometry,
                                   BatchUpdateContext&               context);
        void applyFigureUpdateNoSolve(const Utils::FigureUpdateDescriptor& descriptor,
                                      const FixedGeometry&                 fixedGeometry,
                                      BatchUpdateContext&                  context);
        bool updatePoint(const Utils::PointUpdateDescriptor& descriptor);
        bool updatePoints(const std::vector<Utils::PointUpdateDescriptor>& descriptors);
        bool updateLine(const Utils::LineUpdateDescriptor& descriptor);
        bool updateLines(const std::vector<Utils::LineUpdateDescriptor>& descriptors);
        bool updateCircle(const Utils::CircleUpdateDescriptor& descriptor);
        bool updateCircles(const std::vector<Utils::CircleUpdateDescriptor>& descriptors);
        bool updateArc(const Utils::ArcUpdateDescriptor& descriptor);
        bool updateArcs(const std::vector<Utils::ArcUpdateDescriptor>& descriptors);
        bool updateFigure(const Utils::FigureUpdateDescriptor& descriptor);
        bool updateFigures(const std::vector<Utils::FigureUpdateDescriptor>& descriptors);
        std::optional<Utils::FigureDescriptor> getFigure(Utils::ID figureId) const;
        bool                                   hasFigure(Utils::ID figureId) const noexcept;
        std::vector<Utils::FigureDescriptor>   getAllFigures() const;
        std::vector<Utils::FigureDescriptor>   getAllPoints() const;
        std::vector<Utils::FigureDescriptor>   getAllLines() const;
        std::vector<Utils::FigureDescriptor>   getAllEllipses() const;
        std::vector<Utils::FigureDescriptor>   getAllCircles() const;
        std::vector<Utils::FigureDescriptor>   getAllArcs() const;
        std::vector<Utils::FigureDescriptor>   getAllCurves() const;
        std::vector<Utils::ID>                 collectFiguresForRemoval(const std::vector<Utils::ID>& figureIds,
                                                                        bool                          forceCascade) const;
        const Figures::GeometryStorage&        getStorage() const noexcept;
        Figures::GeometryStorage&              storage() noexcept;
        std::size_t                            figureCount() const noexcept;
    };

    struct Requirements {
        Impl&                                                       doc;
        System::RequirementSystem                                   _reqSystem;
        std::unordered_map<Utils::ID, Utils::RequirementDescriptor> _requirementRecords;
        std::unordered_map<Utils::ID, std::vector<double>>          _fixedRequirementTargets;
        std::vector<Utils::ID>                                      _requirementOrder;
        bool                                                        _reqSystemSyncedWithRecords = true;
        explicit Requirements(Impl& document);
        Utils::ID addRequirement(const Utils::RequirementDescriptor& descriptor);
        void      removeRequirement(Utils::ID reqId);
        void      removeRequirements(const std::vector<Utils::ID>& reqIds);
        void      updateRequirementParam(Utils::ID reqId, double newParam);
        void      updateLineCircleTangencySide(Utils::ID reqId, Utils::TangencySide side);
        void      updateCircleCircleTangencyKind(Utils::ID reqId, Utils::CircleTangencyKind kind);
        void      updateRequirementWeight(Utils::ID reqId, double newWeight);
        std::optional<Utils::RequirementDescriptor> getRequirement(Utils::ID reqId) const noexcept;
        bool                                        hasRequirement(Utils::ID reqId) const noexcept;
        std::vector<Utils::RequirementDescriptor>   getAllRequirements() const;
        void                                        rebuildRequirementSystem();
        void                                        syncRequirementSystemIfNeeded();
        void                                        pruneRequirementsWithMissingObjects();
        const System::RequirementSystem&            getRequirementSystem();
        System::RequirementSystem&                  requirementSystem();
        std::size_t                                 requirementCount() const noexcept;
    };

    struct Components {
       private:
        Impl&                                      doc;
        std::unordered_map<Utils::ID, ComponentID> _figureToComponent;
        std::vector<std::unordered_set<Utils::ID>> _components;
        ComponentID                                _nextComponentId      = 0;
        std::size_t                                _activeComponentCount = 0;

       public:
        explicit Components(Impl& document) : doc(document) {}
        void                                clear();
        const auto&                         groups() const noexcept { return _components; }
        std::size_t                         getComponentCount() const noexcept;
        std::optional<ComponentID>          getComponentForFigure(Utils::ID figureId) const noexcept;
        std::vector<Utils::ID>              getFiguresInComponent(ComponentID componentId) const;
        std::vector<Utils::ID>              getRequirementsInComponent(ComponentID componentId) const;
        std::vector<std::vector<Utils::ID>> getAllComponents() const;
        void                                rebuildComponents();
        void                                mergeComponents(const std::vector<Utils::ID>& figureIds);
        void                                splitComponentsAfterRemoval();
        ComponentID                         createNewComponent();
        void                                addFigureToComponent(Utils::ID figureId, ComponentID componentId);
        void                                removeFigureFromComponent(Utils::ID figureId);
    };

    struct Solver {
       private:
        struct Cache;
        mutable std::unique_ptr<Cache> _solveCache;

       public:
        Impl&                         doc;
        Utils::SolveMode              _solveMode  = Utils::SolveMode::GLOBAL;
        Utils::SolverType             _solverType = Utils::SolverType::LEVENBERG_MARQUARDT;
        std::unordered_set<Utils::ID> _pendingEditedFigures;
        explicit Solver(Impl& document);
        ~Solver();
        struct ComponentBindings {
            const System::RequirementSystem&                      system;
            const std::optional<System::ConstraintDecomposition>& decomposition;
        };
        ComponentBindings componentBindings(ComponentID id, System::GeometryPolicy policy) const;
        void              invalidateSolveCache() noexcept;
        void              invalidateRequirementSolveCache(Utils::ID requirementId, bool topologyChanged = false);
        void              setSolveMode(Utils::SolveMode mode) noexcept;
        Utils::SolveMode  getSolveMode() const noexcept;
        void              setSolver(Utils::SolverType solver) noexcept;
        Utils::SolverType getSolver() const noexcept;
        bool              solve(std::optional<ComponentID> componentId = std::nullopt, double residualTolerance = 1e-6);
        void              forgetEditedFigures(std::optional<ComponentID> componentId);
        TargetSolveResult solveWithTargets(std::span<const PointTarget> targets,
                                           TargetPolicy                 policy            = TargetPolicy::Require,
                                           double                       residualTolerance = 1e-6);
        bool              solveWithLockedVars(std::optional<ComponentID>         componentId,
                                              const std::unordered_set<double*>& lockedVars,
                                              double                             residualTolerance = 1e-6,
                                              std::span<const Utils::ID>         editedFigures     = {});
        void prepareComponentBindings(ComponentID componentId, System::GeometryPolicy geometryPolicy) const;
        std::unique_ptr<System::RequirementSystem> buildSubsystem(
            ComponentID            componentId,
            System::GeometryPolicy geometryPolicy = System::GeometryPolicy::APPLY_ASSIGNMENTS) const;
    };

    struct Diagnostics {
        Impl& doc;
        explicit Diagnostics(Impl& document) : doc(document) {}
        [[nodiscard]] std::vector<ComponentConstraintDiagnosis> diagnoseConstraints(
            std::optional<ComponentID>                 componentId = std::nullopt,
            const System::ConstraintDiagnosticOptions& options     = {}) const;
        [[nodiscard]] std::vector<ComponentConstraintDiagnosis> diagnoseConstraintsWithLimits(
            const System::ConstraintDiagnosticLimits&  limits,
            std::optional<ComponentID>                 componentId = std::nullopt,
            const System::ConstraintDiagnosticOptions& options     = {}) const;
        std::vector<ComponentConstraintDiagnosis> diagnoseConstraintComponents(
            std::optional<ComponentID>                 componentId,
            const System::ConstraintDiagnosticOptions& options,
            const System::ConstraintDiagnosticLimits*  limits) const;
        void                         validateDiagnosticComponent(ComponentID componentId) const;
        ComponentConstraintDiagnosis diagnoseComponent(
            ComponentID                                componentId,
            const System::ConstraintDiagnosticOptions& options,
            const System::ConstraintDiagnosticLimits*  limits = nullptr) const;
        RequirementChangeDiagnosis diagnoseRequirementChange(Utils::ID                                  requirementId,
                                                             const System::ConstraintDiagnosticOptions& options) const;
        [[nodiscard]] RequirementChangeDiagnosis addRequirementWithDiagnosis(
            const Utils::RequirementDescriptor&        descriptor,
            const System::ConstraintDiagnosticOptions& options = {});
        [[nodiscard]] RequirementChangeDiagnosis updateRequirementParamWithDiagnosis(
            Utils::ID                                  requirementId,
            double                                     newParam,
            const System::ConstraintDiagnosticOptions& options = {});
        [[nodiscard]] ConstraintSolveDiagnosis solveWithDiagnosis(
            std::optional<ComponentID>                 componentId       = std::nullopt,
            double                                     residualTolerance = 1e-6,
            const System::ConstraintDiagnosticOptions& options           = {});
    };

    Geometry     geometry{*this};
    Requirements requirements{*this};
    Components   components{*this};
    Solver       solver{*this};
    Diagnostics  diagnostics{*this};

    [[nodiscard]] Snapshot snapshot() const;
    void                   restoreSnapshot(const Snapshot& state);
    void                   clear();
};

}  // namespace OurPaintDCM

#endif
