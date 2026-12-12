#ifndef HEADERS_UTILS_ENUM_H
#define HEADERS_UTILS_ENUM_H
#include <cstdint>
#include <string_view>

namespace OurPaintDCM::Utils {
/**
 * @brief Enum which illustrates every requirement type
 * Each value describes a geometric constraint that can be applied
 * to points, sections (lines), circles, or arcs in the system.
 * These constraints are used by solvers to maintain relationships
 * between geometric objects.
 */
enum class RequirementType: uint8_t {
    /// Fixed distance between point and section.
    ET_POINTLINEDIST,

    /// Point must lie on a section (distance == 0).
    ET_POINTONLINE,

    /// Fixed distance between two points.
    ET_POINTPOINTDIST,

    /// Two points must coincide(distance == 0).
    ET_POINTONPOINT,

    /// Fixed distance between section and circle.
    ET_LINECIRCLEDIST,

    /// Section endpoints must be on a circle.
    ET_LINEONCIRCLE,

    /// Section lies entirely inside a circle.
    ET_LINEINCIRCLE,

    /// Two sections must be parallel.
    ET_LINELINEPARALLEL,

    /// Two sections must be perpendicular.
    ET_LINELINEPERPENDICULAR,

    /// Fixed angle between two sections.
    ET_LINELINEANGLE,

    /// Section must be vertical (along Y-axis).
    ET_VERTICAL,

    /// Section must be horizontal (along X-axis).
    ET_HORIZONTAL,

    /// Default constraints for every arc, for making 3 points working like a arc
    ET_ARCCENTERONPERPENDICULAR,

    /// Fix a point at its current position.
    ET_FIXPOINT,

    /// Fix a line (both endpoints) at its current position.
    ET_FIXLINE,

    /// Fix a circle (center and radius) at its current position.
    ET_FIXCIRCLE,

    /// Point lies on a circle.
    ET_POINTONCIRCLE,
    /// Circle has a prescribed radius; its center remains free.
    ET_CIRCLERADIUS,
    /// Circle has a prescribed diameter; its center remains free.
    ET_CIRCLEDIAMETER,
    /// Two sections have equal lengths, including zero lengths.
    ET_EQUALLENGTH,
    /// Two circles have equal positive radii.
    ET_EQUALRADIUS,
    /// Point is the midpoint of a section (two independent scalar equations).
    ET_POINTATMIDPOINT,
    ET_SYMMETRICABOUTLINE,
    ET_SYMMETRICABOUTHORIZONTAL,
    ET_SYMMETRICABOUTVERTICAL,
    ET_SYMMETRICABOUTPOINT,
    ET_LINECIRCLETANGENT,
    ET_CIRCLECIRCLETANGENT,
    ET_ARCLINETANGENT,
    ET_ARCARCTANGENT,
    ET_FIXARC,
    ET_POINTPOINTHORIZONTALDIST,
    ET_POINTPOINTVERTICALDIST,
    ET_POINTONARC,
    ET_POINTATARCMIDPOINT,
    ET_LINELINEMIDPOINT,
    ET_ARCARCMIDPOINT,
    ET_LINEARCMIDPOINT,
    /// Two points have equal Y coordinates.
    ET_POINTPOINTHORIZONTAL,
    /// Two points have equal X coordinates.
    ET_POINTPOINTVERTICAL,
    /// Signed gap from a point to a circle: |P-C| - radius.
    ET_POINTCIRCLEDIST,
    /// Prescribed positive radius of an arc.
    ET_ARCRADIUS,
    /// Counterclockwise arc angle in radians, including major arcs.
    ET_ARCANGLE,
    /// Signed gap from a point to an arc's supporting circle.
    ET_POINTARCDIST,
    /// Non-negative clearance from a segment to an arc's supporting circle.
    ET_LINEARCDIST,
    /// A line passes through the center of a circle.
    ET_NORMALTOCIRCLE,
    /// Point lies on a NURBS and may slide along its parameter domain.
    ET_POINTONCURVE,
    /// Set the positive diameter of the supporting circle. The residual uses radius units.
    ET_ARCDIAMETER,
    /// Constrain two arcs to have equal radii.
    ET_EQUALARCRADIUS,
    /// Match the radius of an arc to the radius of a circle.
    ET_EQUALCIRCLEARCRADIUS,
    /// Require the supporting line to pass through the arc center.
    ET_NORMALTOARC,
    /// Place both endpoints on the supporting circle, regardless of the arc sweep.
    ET_LINEONARC,
    /// Join open NURBS endpoints with coincident positions and matching tangent directions.
    ET_CURVEG1,
    /// Enforce G1 continuity and equal signed curvature at the selected open NURBS endpoints.
    ET_CURVEG2,
    /// Enforce G2 continuity and equal curvature derivatives with respect to arc length.
    ET_CURVEG3,
    /// Fix the center, both semiaxes and orientation of the ellipse.
    ET_FIXELLIPSE,
    /// Set the positive length of the local X semiaxis.
    ET_ELLIPSERADIUSX,
    /// Set the positive length of the local Y semiaxis.
    ET_ELLIPSERADIUSY,
    /// Set the full length of the local X axis. The residual uses half that length.
    ET_ELLIPSEDIAMETERX,
    /// Set the full length of the local Y axis. The residual uses half that length.
    ET_ELLIPSEDIAMETERY,
    /// Set the counterclockwise orientation of the local X axis in radians, modulo pi.
    ET_ELLIPSEANGLE,
    /// Match the local X semiaxis lengths of two ellipses.
    ET_EQUALELLIPSERADIUSX,
    /// Match the local Y semiaxis lengths of two ellipses.
    ET_EQUALELLIPSERADIUSY,
    /// Match both corresponding semiaxes, leaving centers and orientations free.
    ET_EQUALELLIPSERADII,
    /// Place a point on the ellipse boundary.
    ET_POINTONELLIPSE,
    /// Set the signed shortest distance from a point to the ellipse, negative inside.
    ET_POINTELLIPSEDIST,
    /// Place both endpoints of the segment on the ellipse boundary.
    ET_LINEONELLIPSE,
    /// Keep the entire segment inside the ellipse or on its boundary.
    ET_LINEINELLIPSE,
    /// Set the non-negative clearance from the finite segment to the ellipse.
    ET_LINEELLIPSEDIST,
    /// Require the supporting line to be normal to the ellipse at a point of contact.
    ET_NORMALTOELLIPSE,
    ET_LINEELLIPSETANGENT,
    ET_ELLIPSECIRCLETANGENT,
    ET_ELLIPSEARCTANGENT,
    ET_ELLIPSEELLIPSETANGENT
};

enum class CurveEnd : uint8_t { START, END };

/// Signed normal of the supporting line directed from its first endpoint to its second.
enum class TangencySide : int8_t { NEGATIVE = -1, POSITIVE = 1 };
enum class CircleTangencyKind : uint8_t {
    EXTERNAL = 0, FIRST_CONTAINS_SECOND = 1, SECOND_CONTAINS_FIRST = 2
};

/**
 * @brief Enum for all geometric figure types.
 */
enum class FigureType : uint8_t {
    /// 2D point object.
    ET_POINT2D,

    /// Line or line segment.
    ET_LINE,

    /// Circle object.
    ET_CIRCLE,

    /// Circular arc object.
    ET_ARC,

    /// NURBS curve, including Bezier and polynomial B-splines.
    ET_CURVE2D,
    /// Oriented ellipse with a center point and two local semiaxes.
    ET_ELLIPSE
};
/**
 * @brief Different modes of constraint solving.
 */
enum class SolveMode {
    GLOBAL, ///< Solve the entire system
    LOCAL,  ///< Solve only affected subgraphs/subsystems
    DRAG    ///< Interactive drag mode (tracking free DoF)
};
enum class SolverType {
    LEVENBERG_MARQUARDT,
    DOGLEG,
    GAUSS_NEWTON,
    NEWTON
};
enum class SystemStatus {
    WELL_CONSTRAINED,
    UNDER_CONSTRAINED,
    OVER_CONSTRAINED,
    SINGULAR_SYSTEM,
    EMPTY,
    UNKNOWN
};

}
#endif //HEADERS_UTILS_ENUM_H
