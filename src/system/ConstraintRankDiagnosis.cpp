#include "ConstraintRankAnalysis.h"

namespace OurPaintDCM::System {

ConstraintRankDiagnosis diagnoseConstraintRank(const ConstraintLinearization& input, double relativeTolerance) {
    return Detail::analyzeConstraintRank(input, relativeTolerance).diagnosis;
}

} // namespace OurPaintDCM::System
