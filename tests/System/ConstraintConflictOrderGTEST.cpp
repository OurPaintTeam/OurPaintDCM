#include "ConstraintDiagnosis.h"
#include <gtest/gtest.h>
#include <limits>

using namespace OurPaintDCM::System;

namespace {

ConstraintDependency conflict(double normalizedError, double reconstructionError) {
    ConstraintDependency result;
    result.status = LinearizedCompatibility::POTENTIAL_CONFLICT;
    result.normalizedCompatibilityError = normalizedError;
    result.relativeDependencyError = reconstructionError;
    return result;
}

TEST(ConstraintConflictOrder, NormalizedErrorAndReconstructionAccuracyDeterminePriority) {
    ConstraintCompatibilityDiagnosis diagnosis;
    diagnosis.groups = {conflict(2, 1e-12), conflict(10, 1e-8), conflict(10, 1e-12)};
    EXPECT_EQ(orderConstraintConflicts(diagnosis), (std::vector<std::size_t>{2, 1, 0}));
    EXPECT_DOUBLE_EQ(diagnosis.groups[0].normalizedCompatibilityError, 2);
}

TEST(ConstraintConflictOrder, EqualMetricsKeepOriginalOrder) {
    ConstraintCompatibilityDiagnosis diagnosis;
    diagnosis.groups = {conflict(5, 1e-12), conflict(5, 1e-12), conflict(5, 1e-12)};
    EXPECT_EQ(orderConstraintConflicts(diagnosis), (std::vector<std::size_t>{0, 1, 2}));
}

TEST(ConstraintConflictOrder, CompatibleUndefinedAndNonFiniteResultsAreNotRanked) {
    ConstraintCompatibilityDiagnosis diagnosis;
    diagnosis.groups = {conflict(10, 1e-12), conflict(100, 1e-12), conflict(1000, 1e-12),
        conflict(std::numeric_limits<double>::quiet_NaN(), 0)};
    diagnosis.groups[1].status = LinearizedCompatibility::COMPATIBLE;
    diagnosis.groups[2].status = LinearizedCompatibility::NUMERICALLY_UNDEFINED;
    EXPECT_EQ(orderConstraintConflicts(diagnosis), (std::vector<std::size_t>{0}));
}

} // namespace
