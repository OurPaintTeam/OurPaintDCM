#ifndef OURPAINTDCM_SRC_SYSTEM_CONSTRAINTRANKANALYSIS_H
#define OURPAINTDCM_SRC_SYSTEM_CONSTRAINTRANKANALYSIS_H

#include "ConstraintRankDiagnosis.h"
#include "SparseQR.h"
#include <memory>

namespace OurPaintDCM::System::Detail {

struct ConstraintRankAnalysis {
    ConstraintRankDiagnosis diagnosis;
    SparseMatrix<> transpose;
    std::vector<long double> equationScales;
    std::unique_ptr<SparseQR> qr;
    double columnNorm = 0;
};

ConstraintRankAnalysis analyzeConstraintRank(const ConstraintLinearization& input, double relativeTolerance);
std::optional<ConstraintRankAnalysis> prepareConstraintRankAnalysis(const ConstraintLinearization& input);
ConstraintRankAnalysis factorizeConstraintRankAnalysis(const ConstraintLinearization& input,
    std::optional<ConstraintRankAnalysis> prepared, double relativeTolerance,
    std::optional<std::size_t> maxFactorStorageBytes = std::nullopt);

} // namespace OurPaintDCM::System::Detail

#endif
