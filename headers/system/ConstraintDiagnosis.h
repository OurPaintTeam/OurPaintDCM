#ifndef OURPAINTDCM_HEADERS_SYSTEM_CONSTRAINTDIAGNOSIS_H
#define OURPAINTDCM_HEADERS_SYSTEM_CONSTRAINTDIAGNOSIS_H

#include "ConstraintCompatibilityDiagnosis.h"
#include "ConstraintDecomposition.h"
#include <span>

namespace OurPaintDCM::System {

struct ConstraintGroupLocation {
    std::vector<Utils::ID> figures;
    std::vector<std::size_t> blockIndices;
    bool complete = false;
};

/** Attach original figures and all touched blocks to each numerical group.
 * Inputs must refer to the same snapshot. Missing or ambiguous origins produce an
 * incomplete location; numerical groups remain separate and their status is preserved.
 */
[[nodiscard]] std::vector<ConstraintGroupLocation> locateConstraintGroups(
    std::span<const ConstraintEquation> equations, const ConstraintCompatibilityDiagnosis& diagnosis,
    std::span<const ConstraintBlock> blocks);

/** Order reliable potential conflicts by decreasing normalized error.
 * Smaller reconstruction error breaks ties; equal metrics preserve the group order.
 */
[[nodiscard]] std::vector<std::size_t> orderConstraintConflicts(const ConstraintCompatibilityDiagnosis& diagnosis);

} // namespace OurPaintDCM::System

namespace OurPaintDCM {

/** Owned diagnostic metadata for one current manager component.
 * locations[i] describes compatibility.groups[i]. Equation and block indices are
 * local to this result; geometry edits require a new query.
 */
struct ComponentConstraintDiagnosis {
    std::size_t componentId;
    std::vector<System::ConstraintEquation> equations;
    System::ConstraintCompatibilityDiagnosis compatibility;
    std::vector<System::ConstraintBlock> blocks;
    std::vector<System::ConstraintGroupLocation> locations;
    std::vector<std::size_t> conflictOrder;
};

/** Primary analysis of an applied requirement edit at the pre-edit geometry.
 * The component reflects the updated requirements and their current IDs.
 */
struct RequirementChangeDiagnosis {
    Utils::ID requirementId;
    ComponentConstraintDiagnosis component;
};

/** Solve acceptance and a separate analysis of the geometry left by that call.
 * Failure to satisfy constraints does not establish a conflict or global infeasibility.
 */
struct ConstraintSolveDiagnosis {
    bool constraintsSatisfied = false;
    std::vector<ComponentConstraintDiagnosis> components;
};

} // namespace OurPaintDCM

#endif
