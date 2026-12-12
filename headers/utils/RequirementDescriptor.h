#ifndef OURPAINTDCM_HEADERS_UTILS_REQUIREMENTDESCRIPTOR_H
#define OURPAINTDCM_HEADERS_UTILS_REQUIREMENTDESCRIPTOR_H

#include "Enums.h"
#include "ID.h"
#include "NumericValidation.h"
#include <vector>
#include <optional>
#include <stdexcept>
#include <cmath>

namespace OurPaintDCM::Utils {

/**
 * @brief High-level descriptor for geometric requirements.
 *
 * Provides a unified way to describe any geometric constraint
 * using object IDs and an optional parameter value.
 * This allows adding requirements through a single interface
 * instead of multiple specialized methods.
 *
 * ## Usage Example
 * @code
 * // Distance between two points
 * RequirementDescriptor desc;
 * desc.type = RequirementType::ET_POINTPOINTDIST;
 * desc.objectIds = {pointId1, pointId2};
 * desc.param = 50.0;  // distance value
 * system.addRequirement(desc);
 *
 * // Or using the builder-style methods
 * auto desc = RequirementDescriptor::pointPointDist(p1, p2, 50.0);
 * system.addRequirement(desc);
 * @endcode
 */
struct RequirementDescriptor {
    std::optional<ID> id;              ///< ID of the requirement (set after creation)
    RequirementType type;              ///< Type of the requirement
    std::vector<ID> objectIds;         ///< IDs of objects involved
    std::optional<double> param;       ///< Optional parameter (distance, angle, etc.)
    double weight = 1.0;               ///< Finite non-negative residual multiplier; objective uses (weight * residual)^2.
                                       ///< Fixed and point-coincidence requirements use 1 (active) or 0 (disabled).

    CurveEnd firstEnd = CurveEnd::END;
    CurveEnd secondEnd = CurveEnd::START;

    /// @brief Default constructor
    RequirementDescriptor() = default;

    /**
     * @brief Full constructor
     * @param t Requirement type
     * @param ids Vector of object IDs
     * @param p Optional parameter value
     * @param w Non-negative residual weight (default 1)
     */
    RequirementDescriptor(RequirementType t,
                          std::vector<ID> ids,
                          std::optional<double> p = std::nullopt,
                          double w = 1.0)
        : type(t), objectIds(std::move(ids)), param(p), weight(w) {}

    // ==================== Factory methods ====================

    /// @brief Create point-line distance descriptor
    static RequirementDescriptor pointLineDist(ID pointId, ID lineId, double dist) {
        return {RequirementType::ET_POINTLINEDIST, {pointId, lineId}, dist};
    }

    /// @brief Create point-on-line descriptor
    static RequirementDescriptor pointOnLine(ID pointId, ID lineId) {
        return {RequirementType::ET_POINTONLINE, {pointId, lineId}};
    }

    /// Point may slide along the NURBS, including the endpoints of an open curve.
    static RequirementDescriptor pointOnCurve(ID pointId, ID curveId) {
        return {RequirementType::ET_POINTONCURVE, {pointId, curveId}};
    }

    /// @brief Create point-point distance descriptor
    static RequirementDescriptor pointPointDist(ID p1Id, ID p2Id, double dist) {
        return {RequirementType::ET_POINTPOINTDIST, {p1Id, p2Id}, dist};
    }

    /// Non-negative horizontal projection of the distance between two points.
    static RequirementDescriptor pointPointHorizontalDist(ID p1, ID p2, double distance) {
        return {RequirementType::ET_POINTPOINTHORIZONTALDIST, {p1, p2}, distance};
    }

    /// Non-negative vertical projection of the distance between two points.
    static RequirementDescriptor pointPointVerticalDist(ID p1, ID p2, double distance) {
        return {RequirementType::ET_POINTPOINTVERTICALDIST, {p1, p2}, distance};
    }

    /// Horizontal alignment of two points: y1 == y2; coincident points are allowed.
    static RequirementDescriptor pointPointHorizontal(ID first, ID second) {
        return {RequirementType::ET_POINTPOINTHORIZONTAL, {first, second}};
    }

    /// Vertical alignment of two points: x1 == x2; coincident points are allowed.
    static RequirementDescriptor pointPointVertical(ID first, ID second) {
        return {RequirementType::ET_POINTPOINTVERTICAL, {first, second}};
    }

    /// @brief Create point-on-point descriptor
    static RequirementDescriptor pointOnPoint(ID p1Id, ID p2Id) {
        return {RequirementType::ET_POINTONPOINT, {p1Id, p2Id}};
    }

    /// @brief Create line-circle distance descriptor
    static RequirementDescriptor lineCircleDist(ID lineId, ID circleId, double dist) {
        return {RequirementType::ET_LINECIRCLEDIST, {lineId, circleId}, dist};
    }

    /// Non-negative clearance to the supporting circle, as for lineCircleDist.
    static RequirementDescriptor lineArcDist(ID lineId, ID arcId, double distance) {
        return {RequirementType::ET_LINEARCDIST, {lineId, arcId}, distance};
    }

    /// @brief Create line-on-circle descriptor
    static RequirementDescriptor lineOnCircle(ID lineId, ID circleId) {
        return {RequirementType::ET_LINEONCIRCLE, {lineId, circleId}};
    }

    /// A line is normal to a circle by passing through its center.
    static RequirementDescriptor normalToCircle(ID lineId, ID circleId) {
        return {RequirementType::ET_NORMALTOCIRCLE, {lineId, circleId}};
    }

    /// @brief Create line-in-circle descriptor
    static RequirementDescriptor lineInCircle(ID lineId, ID circleId) {
        return {RequirementType::ET_LINEINCIRCLE, {lineId, circleId}};
    }

    /// @brief Create parallel lines descriptor
    static RequirementDescriptor lineLineParallel(ID l1Id, ID l2Id) {
        return {RequirementType::ET_LINELINEPARALLEL, {l1Id, l2Id}};
    }

    /// @brief Create perpendicular lines descriptor
    static RequirementDescriptor lineLinePerpendicular(ID l1Id, ID l2Id) {
        return {RequirementType::ET_LINELINEPERPENDICULAR, {l1Id, l2Id}};
    }

    /// @brief Create angle between lines descriptor
    /// @param angle Angle in radians.
    static RequirementDescriptor lineLineAngle(ID l1Id, ID l2Id, double angle) {
        return {RequirementType::ET_LINELINEANGLE, {l1Id, l2Id}, angle};
    }

    /// @brief Create vertical line descriptor
    static RequirementDescriptor vertical(ID lineId) {
        return {RequirementType::ET_VERTICAL, {lineId}};
    }

    /// @brief Create horizontal line descriptor
    static RequirementDescriptor horizontal(ID lineId) {
        return {RequirementType::ET_HORIZONTAL, {lineId}};
    }

    /// @brief Create arc center on perpendicular bisector descriptor
    static RequirementDescriptor arcCenterOnPerpendicular(ID arcId) {
        return {RequirementType::ET_ARCCENTERONPERPENDICULAR, {arcId}};
    }

    /// @brief Create fix-point descriptor
    static RequirementDescriptor fixPoint(ID pointId) {
        return {RequirementType::ET_FIXPOINT, {pointId}};
    }

    /// @brief Create fix-line descriptor
    static RequirementDescriptor fixLine(ID lineId) {
        return {RequirementType::ET_FIXLINE, {lineId}};
    }

    /// @brief Create fix-circle descriptor
    static RequirementDescriptor fixCircle(ID circleId) {
        return {RequirementType::ET_FIXCIRCLE, {circleId}};
    }

    static RequirementDescriptor fixArc(ID arcId) {
        return {RequirementType::ET_FIXARC, {arcId}};
    }

    /// Membership in the arc's supporting circle, matching pointOnCircle.
    static RequirementDescriptor pointOnArc(ID pointId, ID arcId) {
        return {RequirementType::ET_POINTONARC, {pointId, arcId}};
    }

    /// Signed gap to the supporting circle; the arc's angular sector is not restricted.
    static RequirementDescriptor pointArcDist(ID pointId, ID arcId, double distance) {
        return {RequirementType::ET_POINTARCDIST, {pointId, arcId}, distance};
    }

    /// Signed gap: positive outside, negative inside, zero on the circle.
    static RequirementDescriptor pointCircleDist(ID pointId, ID circleId, double distance) {
        return {RequirementType::ET_POINTCIRCLEDIST, {pointId, circleId}, distance};
    }

    static RequirementDescriptor pointOnCircle(ID pointId, ID circleId) {
        return {RequirementType::ET_POINTONCIRCLE, {pointId, circleId}};
    }

    static RequirementDescriptor circleRadius(ID circleId, double radius) {
        return {RequirementType::ET_CIRCLERADIUS, {circleId}, radius};
    }

    static RequirementDescriptor arcRadius(ID arcId, double radius) {
        return {RequirementType::ET_ARCRADIUS, {arcId}, radius};
    }

    /// Counterclockwise sweep from the first endpoint to the second, in (0, 2*pi) radians.
    static RequirementDescriptor arcAngle(ID arcId, double angle) {
        return {RequirementType::ET_ARCANGLE, {arcId}, angle};
    }

    /// The original diameter is stored; its residual is measured in radius units.
    static RequirementDescriptor circleDiameter(ID circleId, double diameter) {
        return {RequirementType::ET_CIRCLEDIAMETER, {circleId}, diameter};
    }

    static RequirementDescriptor equalLength(ID line1Id, ID line2Id) {
        return {RequirementType::ET_EQUALLENGTH, {line1Id, line2Id}};
    }

    static RequirementDescriptor equalRadius(ID circle1Id, ID circle2Id) {
        return {RequirementType::ET_EQUALRADIUS, {circle1Id, circle2Id}};
    }

    /// Halfway along the counterclockwise arc from its first endpoint to its second.
    static RequirementDescriptor pointAtArcMidpoint(ID pointId, ID arcId) {
        return {RequirementType::ET_POINTATARCMIDPOINT, {pointId, arcId}};
    }

    /// Counterclockwise arc midpoints coincide.
    static RequirementDescriptor arcArcMidpoint(ID first, ID second) {
        return {RequirementType::ET_ARCARCMIDPOINT, {first, second}};
    }

    /// Line midpoint coincides with the counterclockwise arc midpoint.
    static RequirementDescriptor lineArcMidpoint(ID lineId, ID arcId) {
        return {RequirementType::ET_LINEARCMIDPOINT, {lineId, arcId}};
    }

    /// The two line midpoints coincide; collapsed lines are allowed.
    static RequirementDescriptor lineLineMidpoint(ID first, ID second) {
        return {RequirementType::ET_LINELINEMIDPOINT, {first, second}};
    }

    static RequirementDescriptor pointAtMidpoint(ID pointId, ID lineId) {
        return {RequirementType::ET_POINTATMIDPOINT, {pointId, lineId}};
    }

    static RequirementDescriptor symmetricAboutLine(ID p, ID q, ID axis) {
        return {RequirementType::ET_SYMMETRICABOUTLINE, {p, q, axis}};
    }
    static RequirementDescriptor symmetricAboutHorizontal(ID p, ID q, double y = 0) {
        return {RequirementType::ET_SYMMETRICABOUTHORIZONTAL, {p, q}, y};
    }
    static RequirementDescriptor symmetricAboutVertical(ID p, ID q, double x = 0) {
        return {RequirementType::ET_SYMMETRICABOUTVERTICAL, {p, q}, x};
    }
    static RequirementDescriptor symmetricAboutPoint(ID p, ID q, ID center) {
        return {RequirementType::ET_SYMMETRICABOUTPOINT, {p, q, center}};
    }

    /// Tangency to the infinite supporting line; circle may also be an arc.
    /// Side is preserved until explicitly edited.
    static RequirementDescriptor lineCircleTangent(ID line, ID circle, TangencySide side) {
        return {RequirementType::ET_LINECIRCLETANGENT, {line, circle}, static_cast<double>(side)};
    }

    /// Either object may be a circle or an arc; containment follows object order.
    static RequirementDescriptor circleCircleTangent(ID first, ID second, CircleTangencyKind kind) {
        return {RequirementType::ET_CIRCLECIRCLETANGENT, {first, second}, static_cast<double>(kind)};
    }

    /// Either object may be a circle or an arc; arc spans do not restrict contact.
    static RequirementDescriptor circleArcTangent(ID first, ID second, CircleTangencyKind kind) {
        return circleCircleTangent(first,second,kind);
    }

    /// Tangency of the arc's supporting circle to the infinite line.
    static RequirementDescriptor arcLineTangent(ID arc, ID line, TangencySide side) {
        return {RequirementType::ET_ARCLINETANGENT,{arc,line},static_cast<double>(side)};
    }
    static RequirementDescriptor arcArcTangent(ID first, ID second, CircleTangencyKind kind) {
        return {RequirementType::ET_ARCARCTANGENT,{first,second},static_cast<double>(kind)};
    }

    static RequirementDescriptor arcDiameter(ID arc, double diameter) {
        return {RequirementType::ET_ARCDIAMETER, {arc}, diameter};
    }

    static RequirementDescriptor equalArcRadius(ID first, ID second) {
        return {RequirementType::ET_EQUALARCRADIUS, {first, second}};
    }

    static RequirementDescriptor equalCircleArcRadius(ID circle, ID arc) {
        return {RequirementType::ET_EQUALCIRCLEARCRADIUS, {circle, arc}};
    }

    static RequirementDescriptor normalToArc(ID line, ID arc) {
        return {RequirementType::ET_NORMALTOARC, {line, arc}};
    }

    static RequirementDescriptor lineOnArc(ID line, ID arc) {
        return {RequirementType::ET_LINEONARC, {line, arc}};
    }

    /// Join two endpoints, oriented into the first endpoint and out of the second.
    /// Each order includes position and all lower orders of geometric continuity.
    static RequirementDescriptor curveG1(ID first, ID second, CurveEnd from = CurveEnd::END,
                                         CurveEnd to = CurveEnd::START) {
        RequirementDescriptor d{RequirementType::ET_CURVEG1, {first, second}};
        d.firstEnd = from;
        d.secondEnd = to;
        return d;
    }

    static RequirementDescriptor curveG2(ID first, ID second, CurveEnd from = CurveEnd::END,
                                         CurveEnd to = CurveEnd::START) {
        RequirementDescriptor d{RequirementType::ET_CURVEG2, {first, second}};
        d.firstEnd = from;
        d.secondEnd = to;
        return d;
    }

    static RequirementDescriptor curveG3(ID first, ID second, CurveEnd from = CurveEnd::END,
                                         CurveEnd to = CurveEnd::START) {
        RequirementDescriptor d{RequirementType::ET_CURVEG3, {first, second}};
        d.firstEnd = from;
        d.secondEnd = to;
        return d;
    }

    static RequirementDescriptor fixEllipse(ID ellipse) {
        return {RequirementType::ET_FIXELLIPSE, {ellipse}};
    }

    static RequirementDescriptor ellipseRadiusX(ID ellipse, double radius) {
        return {RequirementType::ET_ELLIPSERADIUSX, {ellipse}, radius};
    }

    static RequirementDescriptor ellipseRadiusY(ID ellipse, double radius) {
        return {RequirementType::ET_ELLIPSERADIUSY, {ellipse}, radius};
    }

    static RequirementDescriptor ellipseDiameterX(ID ellipse, double diameter) {
        return {RequirementType::ET_ELLIPSEDIAMETERX, {ellipse}, diameter};
    }

    static RequirementDescriptor ellipseDiameterY(ID ellipse, double diameter) {
        return {RequirementType::ET_ELLIPSEDIAMETERY, {ellipse}, diameter};
    }

    /// Orientation modulo pi, measured counterclockwise in radians.
    static RequirementDescriptor ellipseAngle(ID ellipse, double radians) {
        return {RequirementType::ET_ELLIPSEANGLE, {ellipse}, radians};
    }

    static RequirementDescriptor equalEllipseRadiusX(ID first, ID second) {
        return {RequirementType::ET_EQUALELLIPSERADIUSX, {first, second}};
    }

    static RequirementDescriptor equalEllipseRadiusY(ID first, ID second) {
        return {RequirementType::ET_EQUALELLIPSERADIUSY, {first, second}};
    }

    static RequirementDescriptor equalEllipseRadii(ID first, ID second) {
        return {RequirementType::ET_EQUALELLIPSERADII, {first, second}};
    }

    static RequirementDescriptor pointOnEllipse(ID point, ID ellipse) {
        return {RequirementType::ET_POINTONELLIPSE, {point, ellipse}};
    }

    /// Signed Euclidean distance, negative inside the ellipse.
    static RequirementDescriptor pointEllipseDist(ID point, ID ellipse, double distance) {
        return {RequirementType::ET_POINTELLIPSEDIST, {point, ellipse}, distance};
    }

    static RequirementDescriptor lineOnEllipse(ID line, ID ellipse) {
        return {RequirementType::ET_LINEONELLIPSE, {line, ellipse}};
    }

    static RequirementDescriptor lineInEllipse(ID line, ID ellipse) {
        return {RequirementType::ET_LINEINELLIPSE, {line, ellipse}};
    }

    static RequirementDescriptor lineEllipseDist(ID line, ID ellipse, double distance) {
        return {RequirementType::ET_LINEELLIPSEDIST, {line, ellipse}, distance};
    }

    static RequirementDescriptor normalToEllipse(ID line, ID ellipse) {
        return {RequirementType::ET_NORMALTOELLIPSE, {line, ellipse}};
    }

    static RequirementDescriptor lineEllipseTangent(ID line, ID ellipse, TangencySide side) {
        return {RequirementType::ET_LINEELLIPSETANGENT, {line, ellipse}, static_cast<double>(side)};
    }

    static RequirementDescriptor ellipseCircleTangent(ID ellipse, ID circle, CircleTangencyKind kind) {
        return {RequirementType::ET_ELLIPSECIRCLETANGENT, {ellipse, circle}, static_cast<double>(kind)};
    }

    /// Uses the supporting circle of the arc, ignoring the angular sector.
    static RequirementDescriptor ellipseArcTangent(ID ellipse, ID arc, CircleTangencyKind kind) {
        return {RequirementType::ET_ELLIPSEARCTANGENT, {ellipse, arc}, static_cast<double>(kind)};
    }

    static RequirementDescriptor ellipseEllipseTangent(ID first, ID second, CircleTangencyKind kind) {
        return {RequirementType::ET_ELLIPSEELLIPSETANGENT, {first, second}, static_cast<double>(kind)};
    }

    // ==================== Validation ====================

    /**
     * @brief Validate that descriptor has correct number of objects for its type.
     * @return true if valid
     * @throws std::invalid_argument with description of the problem
     */
    bool validate() const {
        if (!std::isfinite(weight) || weight < 0.0) {
            throw std::invalid_argument("Requirement weight must be finite and non-negative");
        }
        if (weight != 1.0 && weight != 0.0 &&
            (type == RequirementType::ET_POINTONPOINT ||
             type == RequirementType::ET_FIXPOINT ||
             type == RequirementType::ET_FIXLINE ||
             type == RequirementType::ET_FIXARC ||
             type == RequirementType::ET_FIXELLIPSE ||
             type == RequirementType::ET_FIXCIRCLE)) {
            throw std::invalid_argument("Eliminated and fixed requirements must use weight 0 or 1");
        }
        for (auto end : {firstEnd, secondEnd})
            if (end != CurveEnd::START && end != CurveEnd::END)
                throw std::invalid_argument("Invalid curve endpoint");
        switch (type) {
            case RequirementType::ET_SYMMETRICABOUTLINE:
            case RequirementType::ET_SYMMETRICABOUTPOINT:
                if (objectIds.size() != 3)
                    throw std::invalid_argument("Symmetry requires exactly 3 object IDs");
                break;
            case RequirementType::ET_EQUALARCRADIUS:
            case RequirementType::ET_EQUALCIRCLEARCRADIUS:
            case RequirementType::ET_NORMALTOARC:
            case RequirementType::ET_LINEONARC:
            case RequirementType::ET_EQUALELLIPSERADIUSX:
            case RequirementType::ET_EQUALELLIPSERADIUSY:
            case RequirementType::ET_EQUALELLIPSERADII:
            case RequirementType::ET_POINTONELLIPSE:
            case RequirementType::ET_POINTELLIPSEDIST:
            case RequirementType::ET_LINEONELLIPSE:
            case RequirementType::ET_LINEINELLIPSE:
            case RequirementType::ET_LINEELLIPSEDIST:
            case RequirementType::ET_NORMALTOELLIPSE:
            case RequirementType::ET_LINEELLIPSETANGENT:
            case RequirementType::ET_ELLIPSECIRCLETANGENT:
            case RequirementType::ET_ELLIPSEARCTANGENT:
            case RequirementType::ET_ELLIPSEELLIPSETANGENT:
            case RequirementType::ET_POINTLINEDIST:
            case RequirementType::ET_POINTONLINE:
            case RequirementType::ET_CURVEG1:
            case RequirementType::ET_CURVEG2:
            case RequirementType::ET_CURVEG3:
            case RequirementType::ET_POINTONCURVE:
            case RequirementType::ET_POINTPOINTDIST:
            case RequirementType::ET_POINTPOINTHORIZONTALDIST:
            case RequirementType::ET_POINTPOINTVERTICALDIST:
            case RequirementType::ET_POINTPOINTHORIZONTAL:
            case RequirementType::ET_POINTPOINTVERTICAL:
            case RequirementType::ET_POINTONPOINT:
            case RequirementType::ET_LINECIRCLEDIST:
            case RequirementType::ET_LINEARCDIST:
            case RequirementType::ET_LINEONCIRCLE:
            case RequirementType::ET_LINEINCIRCLE:
            case RequirementType::ET_NORMALTOCIRCLE:
            case RequirementType::ET_LINELINEPARALLEL:
            case RequirementType::ET_LINELINEPERPENDICULAR:
            case RequirementType::ET_LINELINEANGLE:
            case RequirementType::ET_POINTONCIRCLE:
            case RequirementType::ET_POINTCIRCLEDIST:
            case RequirementType::ET_POINTONARC:
            case RequirementType::ET_POINTARCDIST:
            case RequirementType::ET_EQUALLENGTH:
            case RequirementType::ET_EQUALRADIUS:
            case RequirementType::ET_POINTATMIDPOINT:
            case RequirementType::ET_LINELINEMIDPOINT:
            case RequirementType::ET_ARCARCMIDPOINT:
            case RequirementType::ET_LINEARCMIDPOINT:
            case RequirementType::ET_POINTATARCMIDPOINT:
            case RequirementType::ET_LINECIRCLETANGENT:
            case RequirementType::ET_CIRCLECIRCLETANGENT:
            case RequirementType::ET_ARCLINETANGENT:
            case RequirementType::ET_ARCARCTANGENT:
            case RequirementType::ET_SYMMETRICABOUTHORIZONTAL:
            case RequirementType::ET_SYMMETRICABOUTVERTICAL:
                if (objectIds.size() != 2) {
                    throw std::invalid_argument("Requirement type requires exactly 2 object IDs");
                }
                break;
            case RequirementType::ET_ARCDIAMETER:
            case RequirementType::ET_FIXELLIPSE:
            case RequirementType::ET_ELLIPSERADIUSX:
            case RequirementType::ET_ELLIPSERADIUSY:
            case RequirementType::ET_ELLIPSEDIAMETERX:
            case RequirementType::ET_ELLIPSEDIAMETERY:
            case RequirementType::ET_ELLIPSEANGLE:
            case RequirementType::ET_VERTICAL:
            case RequirementType::ET_HORIZONTAL:
            case RequirementType::ET_ARCCENTERONPERPENDICULAR:
            case RequirementType::ET_FIXPOINT:
            case RequirementType::ET_FIXLINE:
            case RequirementType::ET_FIXARC:
            case RequirementType::ET_FIXCIRCLE:
            case RequirementType::ET_CIRCLERADIUS:
            case RequirementType::ET_ARCRADIUS:
            case RequirementType::ET_ARCANGLE:
            case RequirementType::ET_CIRCLEDIAMETER:
                if (objectIds.size() != 1) {
                    throw std::invalid_argument("Requirement type requires exactly 1 object ID");
                }
                break;
            default:
                throw std::invalid_argument("Unsupported requirement type");
        }
        validateRequirementParameter(type, param);
        return true;
    }
};

} // namespace OurPaintDCM::Utils

#endif // OURPAINTDCM_HEADERS_UTILS_REQUIREMENTDESCRIPTOR_H
