#ifndef OURPAINTDCM_HEADERS_SYSTEM_CONSTRAINTDIAGNOSTICLIMITS_H
#define OURPAINTDCM_HEADERS_SYSTEM_CONSTRAINTDIAGNOSTICLIMITS_H

#include "ConstraintCompatibilityDiagnosis.h"
#include <stdexcept>

namespace OurPaintDCM::System {

/** Bound the combined allocated row-index/value buffers of R and Householder vectors.
 * Includes their spare capacity and transient growth/reordering copies. Input snapshots,
 * symbolic data, linear work arrays, returned groups, and allocator overhead are separate;
 * this is a factor-storage budget, not a bound on the process RSS or the Jacobian cache.
 */
struct ConstraintDiagnosticLimits {
    std::size_t maxFactorStorageBytes = std::numeric_limits<std::size_t>::max();
};

class ConstraintDiagnosticLimitExceeded : public std::length_error {
public:
    ConstraintDiagnosticLimitExceeded() : std::length_error("Constraint diagnosis factor storage limit exceeded.") {}
};

/** Perform the same numerical diagnosis with an explicit factor-storage budget.
 * Throws ConstraintDiagnosticLimitExceeded when the factors cannot fit; no partial
 * diagnosis is returned and resource exhaustion is not a numerical or conflict status.
 */
[[nodiscard]] ConstraintCompatibilityDiagnosis diagnoseConstraintCompatibilityWithLimits(
    const ConstraintLinearization& input, const ConstraintDiagnosticLimits& limits,
    const ConstraintDiagnosticOptions& options = {});

} // namespace OurPaintDCM::System

#endif
