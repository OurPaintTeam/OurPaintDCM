#ifndef OURPAINTDCM_SRC_SYSTEM_CACHENUMERICALFEATURES_H
#define OURPAINTDCM_SRC_SYSTEM_CACHENUMERICALFEATURES_H

#include <cstddef>
#include <utility>
#include <vector>

namespace OurPaintDCM::System::MLFeatures {
using Rows = std::vector<std::vector<std::pair<std::size_t, double>>>;
void appendNumerical(std::vector<float>& result, const Rows& rows, std::size_t columns,
    const std::vector<double>& residual);
}

#endif
