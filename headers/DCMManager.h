#ifndef OURPAINTDCM_HEADERS_DCMMANAGER_H
#define OURPAINTDCM_HEADERS_DCMMANAGER_H

#include "GeometryStorage.h"
#include "RequirementSystem.h"
#include "ConstraintDiagnosis.h"
#include "ConstraintDiagnosticLimits.h"
#include "RequirementDescriptor.h"
#include "FigureDescriptor.h"
#include "Graph.h"
#include "Function.h"

#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <memory>
#include <cmath>
#include <initializer_list>
#include <span>

namespace OurPaintDCM {

using ComponentID = std::size_t;
using ComponentGraph = Graph<Utils::ID, Utils::ID, UndirectedPolicy, WeightedPolicy>;

struct PointTarget {
    Utils::ID point;
    double x;
    double y;
};

enum class TargetPolicy {
    Require,
    Prefer
};

struct TargetSolveResult {
    bool converged = false;
    bool targetsSatisfied = false;
    bool usedFallback = false;
};

/**
 * @brief Main manager class for the DCM (Dynamic Constraint Manager) system.
 *
 * Provides unified CRUD operations for geometric figures and requirements.
 * Manages connected components of the constraint graph.
 *
 * Change geometry through addFigure / removeFigure / update*; inspect it via getStorage().
 * Mutable storage() is an escape hatch only; the caller bears all consequences (see that method’s docs).
 */
class DCMManager {
public:
    /**
     * @brief Opaque, copyable state of a DCM document.
     *
     * Desktop code may retain snapshots to implement undo/redo, while DCM
     * remains unaware of interaction boundaries and history policy.
     */
    class Snapshot {
        friend class DCMManager;

        std::vector<Utils::FigureDescriptor> _figures;
        std::vector<Utils::RequirementDescriptor> _requirements;
        std::unordered_map<Utils::ID, std::vector<double>> _fixedRequirementTargets;
        std::unordered_map<Utils::ID, double> _curveContactParameters;
        Utils::ID _nextFigureId;
        Utils::ID _nextRequirementId;
        Utils::SolveMode _solveMode = Utils::SolveMode::GLOBAL;
    };

    /**
     * @brief Default constructor.
     */
    DCMManager();

    ~DCMManager();

    DCMManager(const DCMManager&) = delete;
    DCMManager& operator=(const DCMManager&) = delete;
    DCMManager(DCMManager&&) noexcept;
    DCMManager& operator=(DCMManager&&) noexcept;

    /**
     * @brief Capture all persistent DCM state for an externally managed edit transaction.
     *
     * A snapshot includes every figure (including owned points), requirements,
     * fixed-geometry targets, and ID generator states. It contains no solver cache.
     */
    [[nodiscard]] Snapshot snapshot() const;

    /**
     * @brief Replace the current DCM state with a previously captured snapshot.
     *
     * Figure and requirement IDs are restored exactly. Components and the
     * requirement system are rebuilt; solver caches are discarded.
     */
    void restoreSnapshot(const Snapshot& state);

    /**
     * @brief Add a new geometric figure using descriptor.
     * @param descriptor FigureDescriptor containing figure data.
     * @return ID of the created figure.
     * @throws std::invalid_argument if descriptor validation fails. When an
     * explicit descriptor.id is supplied for a non-point figure, pointIds
     * must reference already existing points.
     */
    Utils::ID addFigure(const Utils::FigureDescriptor& descriptor);

    /**
     * @brief Remove a figure by ID.
     * @param figureId ID of the figure to remove.
     * @param forceCascade If true, removes dependent figures and requirements.
     * @throws std::runtime_error if figure not found or has dependencies.
     */
    void removeFigure(Utils::ID figureId, bool forceCascade = false);
    void removeFigures(const std::vector<Utils::ID>& figureIds, bool forceCascade = false);

    /**
     * @brief Update point coordinates.
     * @param descriptor PointUpdateDescriptor with new values.
     * @throws std::runtime_error if point not found.
     */
    bool updatePoint(const Utils::PointUpdateDescriptor& descriptor);

    /**
     * @brief Update multiple point coordinates in one batch.
     *
     * In DRAG mode all changed point representatives are locked, and each touched
     * component is solved after the whole batch is applied.
     *
     * @param descriptors Point updates.
     * @throws std::runtime_error if any point is not found.
     */
    bool updatePoints(const std::vector<Utils::PointUpdateDescriptor>& descriptors);

    /**
     * @brief Update line endpoint coordinates.
     * @param descriptor LineUpdateDescriptor with endpoint values.
     * @throws std::runtime_error if line not found.
     */
    bool updateLine(const Utils::LineUpdateDescriptor& descriptor);

    /**
     * @brief Update multiple lines in one batch.
     * @param descriptors Line updates.
     * @throws std::runtime_error if any line is not found.
     */
    bool updateLines(const std::vector<Utils::LineUpdateDescriptor>& descriptors);

    /**
     * @brief Update any subset of the center, semiaxes and rotation of an ellipse.
     * @param descriptor Ellipse ID and optional replacement values.
     * @return False if the drag solve fails and the edit is rolled back.
     * @throws std::runtime_error If the ID does not identify an ellipse.
     */
    bool updateEllipse(const Utils::EllipseUpdateDescriptor& descriptor);
    /**
     * @brief Apply a batch of ellipse edits.
     * @param descriptors Updates validated before the first edit.
     * @return False if the drag solve fails and the batch is rolled back.
     */
    bool updateEllipses(const std::vector<Utils::EllipseUpdateDescriptor>& descriptors);

    /**
     * @brief Update circle center and/or radius.
     * @param descriptor CircleUpdateDescriptor with new values.
     * @throws std::runtime_error if circle not found.
     */
    bool updateCircle(const Utils::CircleUpdateDescriptor& descriptor);

    /**
     * @brief Update multiple circles in one batch.
     * @param descriptors Circle updates.
     * @throws std::runtime_error if any circle is not found.
     */
    bool updateCircles(const std::vector<Utils::CircleUpdateDescriptor>& descriptors);

    /**
     * @brief Update arc endpoint and center coordinates.
     * @param descriptor ArcUpdateDescriptor with point values.
     * @throws std::runtime_error if arc not found.
     */
    bool updateArc(const Utils::ArcUpdateDescriptor& descriptor);

    /**
     * @brief Update multiple arcs in one batch.
     * @param descriptors Arc updates.
     * @throws std::runtime_error if any arc is not found.
     */
    bool updateArcs(const std::vector<Utils::ArcUpdateDescriptor>& descriptors);

    /**
     * @brief Update any supported figure by unified update descriptor.
     * @param descriptor Figure update.
     * @throws std::runtime_error if figure not found or type does not match.
     */
    bool updateFigure(const Utils::FigureUpdateDescriptor& descriptor);

    /**
     * @brief Update multiple figures of arbitrary types in one batch.
     * @param descriptors Figure updates.
     * @throws std::runtime_error if any figure is not found or type does not match.
     */
    bool updateFigures(const std::vector<Utils::FigureUpdateDescriptor>& descriptors);

    /**
     * @brief Get figure descriptor with current state.
     * @param figureId ID of the figure.
     * @return Optional containing FigureDescriptor or nullopt if not found.
     */
    std::optional<Utils::FigureDescriptor> getFigure(Utils::ID figureId) const;

    /**
     * @brief Check if figure exists.
     * @param figureId ID to check.
     * @return true if figure exists.
     */
    bool hasFigure(Utils::ID figureId) const noexcept;

    /**
     * @brief Get all figure descriptors.
     * @return Vector of FigureDescriptors for all figures.
     */
    std::vector<Utils::FigureDescriptor> getAllFigures() const;

    /**
     * @brief Get all point descriptors.
     * @return Vector of FigureDescriptors for all points.
     */
    std::vector<Utils::FigureDescriptor> getAllPoints() const;

    /**
     * @brief Get all line descriptors.
     * @return Vector of FigureDescriptors for all lines.
     */
    std::vector<Utils::FigureDescriptor> getAllLines() const;

    /**
     * @brief Get all ellipse descriptors.
     * @return Current center IDs, coordinates, semiaxis lengths and rotations.
     */
    std::vector<Utils::FigureDescriptor> getAllEllipses() const;

    /**
     * @brief Get all circle descriptors.
     * @return Vector of FigureDescriptors for all circles.
     */
    std::vector<Utils::FigureDescriptor> getAllCircles() const;

    /**
     * @brief Get all arc descriptors.
     * @return Vector of FigureDescriptors for all arcs.
     */
    std::vector<Utils::FigureDescriptor> getAllArcs() const;

    /// Get all NURBS curve descriptors, including current control coordinates.
    std::vector<Utils::FigureDescriptor> getAllCurves() const;

    /**
     * @brief Add a new requirement using descriptor.
     *
     * If descriptor.id is set, that ID is used (must be unique and non-zero).
     * Otherwise a new ID is allocated. The function layer is updated incrementally;
     * full rebuild from records happens only after remove/param change/prune or on first access while stale.
     *
     * @param descriptor RequirementDescriptor containing requirement data.
     * @return ID of the requirement (assigned or generated).
     * @throws std::invalid_argument if descriptor validation fails, id is zero, or id already exists.
     */
    Utils::ID addRequirement(const Utils::RequirementDescriptor& descriptor);

    /**
     * @brief Remove a requirement by ID.
     * @param reqId ID of the requirement to remove.
     * @throws std::runtime_error if requirement not found.
     */
    void removeRequirement(Utils::ID reqId);
    void removeRequirements(const std::vector<Utils::ID>& reqIds);

    /**
     * @brief Update requirement parameter value.
     * @param reqId ID of the requirement.
     * @param newParam New parameter value.
     * @throws std::runtime_error if requirement not found or has no parameter.
     */
    void updateRequirementParam(Utils::ID reqId, double newParam);
    /// Explicitly switch the saved side of a line tangency with a circle, arc or ellipse.
    void updateLineCircleTangencySide(Utils::ID reqId, Utils::TangencySide side);
    /// Switch containment/external contact for a pair of circles, arcs or ellipses.
    void updateCircleCircleTangencyKind(Utils::ID reqId, Utils::CircleTangencyKind kind);

    /// Update a requirement's residual weight and invalidate cached solve state.
    void updateRequirementWeight(Utils::ID reqId, double newWeight);

    /**
     * @brief Get requirement descriptor by ID.
     * @param reqId ID of the requirement.
     * @return Optional containing RequirementDescriptor or nullopt if not found.
     */
    std::optional<Utils::RequirementDescriptor> getRequirement(Utils::ID reqId) const noexcept;

    /**
     * @brief Check if requirement exists.
     * @param reqId ID to check.
     * @return true if requirement exists.
     */
    bool hasRequirement(Utils::ID reqId) const noexcept;

    /**
     * @brief Get all requirement descriptors.
     * @return Vector of RequirementDescriptors for all requirements.
     */
    std::vector<Utils::RequirementDescriptor> getAllRequirements() const;

    /**
     * @brief Get total number of connected components.
     * @return Number of connected components.
     */
    std::size_t getComponentCount() const noexcept;

    /**
     * @brief Get component ID for a given figure.
     * @param figureId ID of the figure.
     * @return Optional containing component ID or nullopt if figure not found.
     */
    std::optional<ComponentID> getComponentForFigure(Utils::ID figureId) const noexcept;

    /**
     * @brief Get all figure IDs in a component.
     * @param componentId ID of the component.
     * @return Vector of figure IDs in the component.
     */
    std::vector<Utils::ID> getFiguresInComponent(ComponentID componentId) const;

    /**
     * @brief Get all requirement IDs in a component.
     * @param componentId ID of the component.
     * @return Vector of requirement IDs affecting the component.
     */
    std::vector<Utils::ID> getRequirementsInComponent(ComponentID componentId) const;

    /**
     * @brief Get all connected components.
     * @return Vector of vectors containing figure IDs for each component.
     */
    std::vector<std::vector<Utils::ID>> getAllComponents() const;

    /** Analyze one active component or all components, independently of the solve mode.
     * Uses original component coordinates and cached bindings without assigning geometry.
     * @throws std::out_of_range if an explicitly requested component no longer exists.
     */
    [[nodiscard]] std::vector<ComponentConstraintDiagnosis> diagnoseConstraints(
        std::optional<ComponentID> componentId = std::nullopt,
        const System::ConstraintDiagnosticOptions& options = {}) const;

    /** Apply an explicit per-component QR factor-storage budget to the same diagnosis.
     * Existing queries remain unlimited. Throws ConstraintDiagnosticLimitExceeded with
     * no partial result; input/cache, linear workspace, and result memory are separate.
     */
    [[nodiscard]] std::vector<ComponentConstraintDiagnosis> diagnoseConstraintsWithLimits(
        const System::ConstraintDiagnosticLimits& limits,
        std::optional<ComponentID> componentId = std::nullopt,
        const System::ConstraintDiagnosticOptions& options = {}) const;

    /** Add a requirement and analyze its component at the pre-addition geometry.
     * The edit is retained, including ordinary direct assignments and coincidence
     * synchronization. The primary report precedes those geometry changes; no solve runs.
     */
    [[nodiscard]] RequirementChangeDiagnosis addRequirementWithDiagnosis(
        const Utils::RequirementDescriptor& descriptor,
        const System::ConstraintDiagnosticOptions& options = {});

    /** Update a parameter and analyze its component before any geometry assignments or solve.
     * The parameter edit is retained even when its linearization has a potential conflict.
     */
    [[nodiscard]] RequirementChangeDiagnosis updateRequirementParamWithDiagnosis(
        Utils::ID requirementId, double newParam,
        const System::ConstraintDiagnosticOptions& options = {});

    /**
     * @brief Read-only access to GeometryStorage (preferred, safe path).
     * @return Const reference; geometry cannot be modified through this accessor.
     */
    const Figures::GeometryStorage& getStorage() const noexcept;

    /**
     * @brief Get read-only access to RequirementSystem.
     * @return Const reference to internal RequirementSystem.
     */
    const System::RequirementSystem& getRequirementSystem() const;

    /**
     * @brief Mutable GeometryStorage access — use only when absolutely necessary.
     *
     * @warning Normal code should use addFigure, removeFigure, updatePoint, updateCircle, and getStorage().
     * Direct mutation bypasses manager invariants: _figureRecords, connected components, and RequirementSystem
     * consistency. Restoring a coherent state is entirely the caller's responsibility. Any risk of broken solvers,
     * stale IDs, or undefined behaviour is solely on the code that calls this method.
     */
    Figures::GeometryStorage& storage() noexcept;

    /**
     * @brief Get mutable access to RequirementSystem.
     * @return Reference to internal RequirementSystem.
     */
    System::RequirementSystem& requirementSystem();

    /**
     * @brief Number of objects in GeometryStorage (getStorage().size()).
     *
     * Tracks the canonical geometry set; keeps agreement with hasFigure / removeFigure when records and storage stay in sync.
     */
    std::size_t figureCount() const noexcept;

    /**
     * @brief Get total requirement count.
     * @return Number of requirements.
     */
    std::size_t requirementCount() const noexcept;

    /**
     * @brief Clear all figures, requirements, and components.
     */
    void clear();

    /**
     * @brief Switch current solving mode.
     * @param mode New solving mode.
     */
    void setSolveMode(Utils::SolveMode mode) noexcept;

    /// @brief Get current solving mode.
    Utils::SolveMode getSolveMode() const noexcept;

    void setSolver(Utils::SolverType solver) noexcept;
    Utils::SolverType getSolver() const noexcept;

    /**
     * @brief Solve the constraint system according to the current mode.
     *
     * GLOBAL — solves all requirements at once.
     * LOCAL  — solves only the specified component.
     * DRAG   — solves touched components automatically from geometry update methods.
     *
     * @param componentId Component to solve (used only in LOCAL mode).
     * @param residualTolerance Maximum absolute residual per constraint; must be finite and non-negative.
     * @return true if every selected constraint has a finite residual within residualTolerance.
     */
    bool solve(std::optional<ComponentID> componentId = std::nullopt,
               double residualTolerance = 1e-6);

    /** Perform one ordinary solve call, then diagnose the geometry it leaves behind.
     * GLOBAL analyzes all components; LOCAL/DRAG use the requested scope.
     * Invalid diagnostic options or scope are rejected before solving. This explicit
     * operation does not add diagnosis to automatic DRAG updates or optimizer iterations.
     */
    [[nodiscard]] ConstraintSolveDiagnosis solveWithDiagnosis(
        std::optional<ComponentID> componentId = std::nullopt,
        double residualTolerance = 1e-6,
        const System::ConstraintDiagnosticOptions& options = {});

    /**
     * @brief Solve globally with point positions held temporarily for this call.
     *
     * Targets address whole coincidence groups. Identical targets for a group are
     * accepted; different targets for the same group are invalid. Existing Fix
     * requirements always take precedence. Require fails when a target cannot be
     * retained. Prefer may release targets and retry from the prepared geometry.
     * No requirements are created, and the previous solve mode is restored.
     *
     * Failed calls and exceptions restore all pre-call coordinates. Result flags
     * describe an accepted solution; usedFallback also records target relaxation
     * when the final solve fails. Empty targets perform an ordinary global solve.
     * @throws std::invalid_argument for invalid policy, tolerance, or targets.
     * @throws std::runtime_error if a target point does not exist.
     */
    TargetSolveResult solveWithTargets(std::span<const PointTarget> targets,
                                      TargetPolicy policy = TargetPolicy::Require,
                                      double residualTolerance = 1e-6);

private:
    struct Impl;
    std::unique_ptr<Impl> _impl;
};

} // namespace OurPaintDCM

#endif // OURPAINTDCM_HEADERS_DCMMANAGER_H
