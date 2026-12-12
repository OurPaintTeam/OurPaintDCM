#ifndef OURPAINTDCM_HEADERS_SYSTEM_REQUIREMENTSYSTEM_H
#define OURPAINTDCM_HEADERS_SYSTEM_REQUIREMENTSYSTEM_H

#include "RequirementFunctionSystem.h"
#include "RequirementFunctionFactory.h"
#include "GeometryStorage.h"
#include "Enums.h"
#include "IDGenerator.h"
#include "utils/RequirementDescriptor.h"
#include <unordered_map>
#include <utility>

namespace OurPaintDCM {
class DCMManager;
}

namespace OurPaintDCM::System {
enum class GeometryPolicy { APPLY_ASSIGNMENTS, PRESERVE };

/**
 * @brief High-level requirement system bound to GeometryStorage.
 *
 * Adds geometric constraints by IDs and uses RequirementFunctionSystem
 * directly for evaluation and diagnostics.
 *
 * ## Usage Example
 * @code
 * RequirementSystem system(&storage);
 *
 * // Method 1: Using unified addRequirement with descriptor
 * auto desc = RequirementDescriptor::pointPointDist(p1Id, p2Id, 100.0);
 * Utils::ID reqId = system.addRequirement(desc);
 *
 * // Method 2: Using specialized methods (still supported)
 * system.addPointOnLine(pointId, lineId);
 * @endcode
 */
class RequirementSystem : public RequirementFunctionSystem {
    Figures::GeometryStorage* _storage;
    Utils::IDGenerator _reqIdGen;

    struct RequirementEntry {
        Utils::ID id;                            ///< Unique ID of this requirement
        Utils::RequirementType type;             ///< Type of the requirement
        std::vector<Utils::ID> objectIds;        ///< IDs of objects involved
        std::optional<double> param;             ///< Optional parameter (distance, angle)
        std::vector<double> fixedTargets;
        double weight = 1.0;                     ///< Residual multiplier
        Utils::CurveEnd firstEnd = Utils::CurveEnd::END;
        Utils::CurveEnd secondEnd = Utils::CurveEnd::START;
    };

    std::optional<std::vector<Utils::ID>> _figureScope;
    GeometryPolicy _geometryPolicy;
    std::vector<RequirementEntry> _requirements;
    std::unordered_map<Utils::ID, Utils::ID> _pointRepresentative;
    std::unordered_map<Utils::ID, std::vector<Utils::ID>> _coincidentPointGroups;
    using CurveContactParameters = std::unordered_map<Utils::ID, std::shared_ptr<double>>;
    std::shared_ptr<CurveContactParameters> _curveContactParameters = std::make_shared<CurveContactParameters>();

    std::size_t _requirementFunctionCount = 0;
    std::size_t _boundClearGeneration = 0;
    std::optional<std::size_t> _boundTopologyRevision;
    std::vector<std::shared_ptr<Function::RequirementFunction>> createRequirementFunctions(RequirementEntry& entry);
    void rebuildFunctionsAndAliases();
    /** Replaces all records and rebuilds function state once; used by DCM restoration. */
    void replaceRequirements(const std::vector<Utils::RequirementDescriptor>& descriptors,
                             Utils::ID nextRequirementId,
                             const std::unordered_map<Utils::ID,std::vector<double>>& fixedTargets);
    Utils::ID resolvePointRepresentative(Utils::ID pointId) const noexcept;
    Figures::Point2D* resolvePoint(Utils::ID pointId) const;
    std::vector<Utils::ID> getCoincidentPoints(Utils::ID pointId) const;
    void applyDirectAssignments() const;
    void synchronizeCoincidentPoints() const noexcept;
    bool coincidencesSatisfied(double tolerance) const;

    friend class ::OurPaintDCM::DCMManager;

public:
    void addPointPointHorizontal(Utils::ID first, Utils::ID second);
    void addPointPointVertical(Utils::ID first, Utils::ID second);
    void addLineArcMidpoint(Utils::ID lineId, Utils::ID arcId);
    void addArcArcMidpoint(Utils::ID first, Utils::ID second);
    void addLineLineMidpoint(Utils::ID first, Utils::ID second);
    void addPointAtArcMidpoint(Utils::ID pointId, Utils::ID arcId);
    void addPointOnArc(Utils::ID pointId, Utils::ID arcId);
    void addPointArcDist(Utils::ID pointId, Utils::ID arcId, double distance);
    void addLineArcDist(Utils::ID lineId, Utils::ID arcId, double distance);
    void addPointPointVerticalDist(Utils::ID first, Utils::ID second, double distance);
    void addPointPointHorizontalDist(Utils::ID first, Utils::ID second, double distance);
    void addFixArc(Utils::ID arcId);
    /**
     * @brief Construct system bound to a GeometryStorage.
     * @param storage Pointer to the storage (must outlive this object).
     */
    explicit RequirementSystem(Figures::GeometryStorage* storage,
        std::optional<std::vector<Utils::ID>> figureScope = std::nullopt,
        GeometryPolicy geometryPolicy = GeometryPolicy::APPLY_ASSIGNMENTS);

    /** Rank and local degrees of freedom of all geometry in this system's scope.
     * Coincident points share coordinates; mandatory arc conditions are included.
     * rank/degreesOfFreedom are absent when the linearization is undefined.
     */
    Diagnosis diagnoseDetailed() const override;

    /**
     * @brief Add a requirement using a descriptor (unified high-level interface).
     *
     * This is the recommended way to add requirements. It provides a single
     * entry point for all requirement types and validates the descriptor
     * before adding.
     *
     * @param descriptor The requirement descriptor containing type, object IDs, and optional parameter.
     * @return ID of the created requirement.
     * @throws std::invalid_argument if descriptor validation fails.
     * @throws std::runtime_error if object IDs are not found in storage.
     *
     * ## Example
     * @code
     * // Using factory method
     * auto desc = RequirementDescriptor::pointPointDist(p1Id, p2Id, 50.0);
     * Utils::ID reqId = system.addRequirement(desc);
     *
     * // Using direct construction
     * RequirementDescriptor desc2;
     * desc2.type = RequirementType::ET_LINELINEPARALLEL;
     * desc2.objectIds = {line1Id, line2Id};
     * system.addRequirement(desc2);
     * @endcode
     */
    Utils::ID addRequirement(const Utils::RequirementDescriptor& descriptor);

    /**
     * @brief Get all stored requirement entries (read-only).
     * @return Const reference to the vector of requirement entries.
     */
    const std::vector<RequirementEntry>& getRequirements() const noexcept { return _requirements; }

    /**
     * @brief Get requirement entry by ID.
     * @param reqId The requirement ID.
     * @return Pointer to the entry, or nullptr if not found.
     */
    const RequirementEntry* getRequirement(Utils::ID reqId) const noexcept;

    /**
     * @brief Check if requirement with given ID exists.
     * @param reqId The requirement ID to check.
     * @return true if requirement exists, false otherwise.
     */
    bool hasRequirement(Utils::ID reqId) const noexcept;

    /**
     * @brief Get requirement type by ID.
     * @param reqId The requirement ID.
     * @return Optional containing the requirement type, or nullopt if not found.
     */
    std::optional<Utils::RequirementType> getRequirementType(Utils::ID reqId) const noexcept;

    /**
     * @brief Get object IDs involved in requirement.
     * @param reqId The requirement ID.
     * @return Optional containing vector of object IDs, or nullopt if not found.
     */
    std::optional<std::vector<Utils::ID>> getRequirementObjectIds(Utils::ID reqId) const noexcept;

    /**
     * @brief Get parameter value of requirement (distance, angle, etc.).
     * @param reqId The requirement ID.
     * @return Optional containing the parameter value, or nullopt if requirement not found or has no parameter.
     */
    std::optional<double> getRequirementParam(Utils::ID reqId) const noexcept;

    /**
     * @brief Get count of all requirements in the system.
     * @return Number of requirements.
     */
    std::size_t getRequirementCount() const noexcept { return _requirements.size(); }

    // ==================== Specialized Methods (Legacy) ====================

    /// @brief Add point-line distance constraint by IDs.
    void addPointLineDist(Utils::ID pointId, Utils::ID lineId, double dist);

    /// @brief Add point-on-line constraint by IDs.
    void addPointOnLine(Utils::ID pointId, Utils::ID lineId);

    /// @brief Add a line normal to a circle by requiring its center on the line.
    void addNormalToCircle(Utils::ID lineId, Utils::ID circleId);

    /// @brief Add point-point distance constraint by IDs.
    void addPointPointDist(Utils::ID p1Id, Utils::ID p2Id, double dist);

    /// @brief Add point-on-point constraint by IDs.
    void addPointOnPoint(Utils::ID p1Id, Utils::ID p2Id);

    /// @brief Add line-circle distance constraint by IDs.
    void addLineCircleDist(Utils::ID lineId, Utils::ID circleId, double dist);

    /// @brief Add line-on-circle constraint by IDs.
    void addLineOnCircle(Utils::ID lineId, Utils::ID circleId);

    void addPointOnCircle(Utils::ID pointId, Utils::ID circleId);
    void addPointCircleDist(Utils::ID pointId, Utils::ID circleId, double distance);
    void addCircleRadius(Utils::ID circleId, double radius);
    void addArcRadius(Utils::ID arcId, double radius);
    void addArcDiameter(Utils::ID arc, double diameter);
    void addEqualArcRadius(Utils::ID first, Utils::ID second);
    void addEqualCircleArcRadius(Utils::ID circle, Utils::ID arc);
    void addNormalToArc(Utils::ID line, Utils::ID arc);
    void addLineOnArc(Utils::ID line, Utils::ID arc);
    void addPointOnCurve(Utils::ID point, Utils::ID curve);
    void addCurveG1(Utils::ID first, Utils::ID second, Utils::CurveEnd from = Utils::CurveEnd::END,
                    Utils::CurveEnd to = Utils::CurveEnd::START);
    void addCurveG2(Utils::ID first, Utils::ID second, Utils::CurveEnd from = Utils::CurveEnd::END,
                    Utils::CurveEnd to = Utils::CurveEnd::START);
    void addCurveG3(Utils::ID first, Utils::ID second, Utils::CurveEnd from = Utils::CurveEnd::END,
                    Utils::CurveEnd to = Utils::CurveEnd::START);
    void addFixEllipse(Utils::ID ellipse);
    void addEllipseRadiusX(Utils::ID ellipse, double radius);
    void addEllipseRadiusY(Utils::ID ellipse, double radius);
    void addEllipseDiameterX(Utils::ID ellipse, double diameter);
    void addEllipseDiameterY(Utils::ID ellipse, double diameter);
    void addEllipseAngle(Utils::ID ellipse, double radians);
    void addEqualEllipseRadiusX(Utils::ID first, Utils::ID second);
    void addEqualEllipseRadiusY(Utils::ID first, Utils::ID second);
    void addEqualEllipseRadii(Utils::ID first, Utils::ID second);
    void addPointOnEllipse(Utils::ID point, Utils::ID ellipse);
    void addPointEllipseDist(Utils::ID point, Utils::ID ellipse, double distance);
    void addLineOnEllipse(Utils::ID line, Utils::ID ellipse);
    void addLineInEllipse(Utils::ID line, Utils::ID ellipse);
    void addLineEllipseDist(Utils::ID line, Utils::ID ellipse, double distance);
    void addNormalToEllipse(Utils::ID line, Utils::ID ellipse);
    void addLineEllipseTangent(Utils::ID line, Utils::ID ellipse, Utils::TangencySide side);
    void addEllipseCircleTangent(Utils::ID ellipse, Utils::ID circle, Utils::CircleTangencyKind kind);
    void addEllipseArcTangent(Utils::ID ellipse, Utils::ID arc, Utils::CircleTangencyKind kind);
    void addEllipseEllipseTangent(Utils::ID first, Utils::ID second, Utils::CircleTangencyKind kind);
    void addArcAngle(Utils::ID arcId, double angle);
    void addCircleDiameter(Utils::ID circleId, double diameter);
    void addEqualLength(Utils::ID line1Id, Utils::ID line2Id);
    void addEqualRadius(Utils::ID circle1Id, Utils::ID circle2Id);
    void addPointAtMidpoint(Utils::ID pointId, Utils::ID lineId);
    void addLineCircleTangent(Utils::ID line, Utils::ID circle, Utils::TangencySide side);
    void addCircleCircleTangent(Utils::ID first, Utils::ID second, Utils::CircleTangencyKind kind);
    void addArcLineTangent(Utils::ID arc, Utils::ID line, Utils::TangencySide side);
    void addArcArcTangent(Utils::ID first, Utils::ID second, Utils::CircleTangencyKind kind);
    void addSymmetricAboutLine(Utils::ID p, Utils::ID q, Utils::ID axis);
    void addSymmetricAboutHorizontal(Utils::ID p, Utils::ID q, double y = 0);
    void addSymmetricAboutVertical(Utils::ID p, Utils::ID q, double x = 0);
    void addSymmetricAboutPoint(Utils::ID p, Utils::ID q, Utils::ID center);

    /// @brief Add parallel-lines constraint by IDs.
    void addLineLineParallel(Utils::ID l1Id, Utils::ID l2Id);

    /// @brief Add perpendicular-lines constraint by IDs.
    void addLineLinePerpendicular(Utils::ID l1Id, Utils::ID l2Id);

    /// @brief Add angle-between-lines constraint by IDs.
    void addLineLineAngle(Utils::ID l1Id, Utils::ID l2Id, double angle);

    /// @brief Add vertical-line constraint by ID.
    void addVertical(Utils::ID lineId);

    /// @brief Add horizontal-line constraint by ID.
    void addHorizontal(Utils::ID lineId);

    /// @brief Add arc-center perpendicular-bisector constraint by ID.
    void addArcCenterOnPerpendicular(Utils::ID arcId);

    /// @brief Fix a point at its current position.
    void addFixPoint(Utils::ID pointId);

    /// @brief Fix a line (both endpoints) at its current position.
    void addFixLine(Utils::ID lineId);

    /// @brief Fix a circle (center and radius) at its current position.
    void addFixCircle(Utils::ID circleId);

    /**
     * @brief Clear all functions, variables, and requirement metadata.
     * 
     * Overrides base class clear() to also clear the requirement entries.
     */
    void clear();

    /** Temporary topology of this system's figure scope (all storage if unscoped).
     * Vertices are figure IDs; edge weights do not enumerate all constraints between a pair.
     * Numerical constraints remain in getFunctions(), including implicit arc constraints.
     */
    Figures::ObjectGraph buildDependencyGraph() const;

    /** Solvable parameters of a figure, including defining points and resolved point aliases.
     * Returns unique pointers into storage, not copied values; missing figures return an empty list.
     * Re-query after changes to geometry structure or coincidence requirements.
     */
    std::vector<VAR> getFigureVariables(Utils::ID figureId) const;
};

}

#endif
