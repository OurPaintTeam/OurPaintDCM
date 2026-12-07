#include "support/DiagnosticBenchmarkModel.h"
#include "../src/system/ConstraintDependencyAnalysis.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <numeric>
#include <string>
#if defined(__linux__)
#include <sys/resource.h>
#endif

using namespace DiagnosticBenchmark;
using namespace OurPaintDCM::System;

namespace {

using Clock = std::chrono::steady_clock;

template<class Operation>
void measure(double& milliseconds, Operation operation) {
    const auto start = Clock::now();
    operation();
    milliseconds += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

template<class Operation>
double medianTime(Operation operation) {
    std::array<double, 3> samples{};
    for (auto& sample : samples) measure(sample, operation);
    std::ranges::sort(samples);
    return samples[1];
}

struct Profile {
    double linearization = 0, scaling = 0, rank = 0, conditioning = 0, setup = 0;
    double recovery = 0, compatibility = 0, topology = 0, localization = 0, ordering = 0, total = 0;
    std::size_t variables = 0, jacobianEntries = 0, scaledEntries = 0, factorEntries = 0;
    std::size_t numericalRank = 0, factorizations = 0, groups = 0, conflicts = 0, undefined = 0;
    std::size_t coefficients = 0, largestGroup = 0;
};

std::vector<ConstraintBlock> blocksFor(Model& model, const RequirementSystem& system) {
    auto plan = buildConstraintDecomposition(system, decomposeByArticulationPoints(system.buildDependencyGraph()));
    if (plan) return std::move(plan->blocks);
    ConstraintBlock block;
    const auto component = model.manager.getComponentForFigure(model.manager.getAllFigures().front().id.value()).value();
    block.figures = model.manager.getFiguresInComponent(component);
    block.requirements = model.manager.getRequirementsInComponent(component);
    block.functionIndices.resize(system.getFunctions().size());
    std::iota(block.functionIndices.begin(), block.functionIndices.end(), 0);
    std::vector<ConstraintBlock> result;
    result.push_back(std::move(block));
    return result;
}

Profile profile(Model& model) {
    const auto& system = model.manager.getRequirementSystem();
    const ConstraintDiagnosticOptions options;
    Profile result;
    const auto start = Clock::now();
    ConstraintLinearization input;
    measure(result.linearization, [&] { input = system.linearizeConstraints(); });
    std::optional<Detail::ConstraintRankAnalysis> prepared;
    measure(result.scaling, [&] { prepared = Detail::prepareConstraintRankAnalysis(input); });
    Detail::ConstraintRankAnalysis analysis;
    measure(result.rank, [&] { analysis = Detail::factorizeConstraintRankAnalysis(input, std::move(prepared), options.relativeRankTolerance); });
    if (!analysis.diagnosis.rank) throw std::runtime_error("Undefined benchmark linearization");
    result.numericalRank = *analysis.diagnosis.rank;
    result.variables = input.variables.size();
    result.jacobianEntries = input.jacobian.nonZeros();
    result.scaledEntries = analysis.transpose.nonZeros();
    result.factorEntries = analysis.qr ? analysis.qr->factorNonZeros() : 0;
    result.factorizations = analysis.qr ? 1 : 0;
    ConstraintCompatibilityDiagnosis numerical;
    numerical.basis = analysis.diagnosis;
    measure(result.conditioning, [&] {
        numerical.reciprocalConditionBound = analysis.qr ? analysis.qr->leadingBlockReciprocalConditionBound() : 1;
    });
    std::optional<Detail::ConstraintDependencyAnalysis> analyzer;
    measure(result.setup, [&] { analyzer.emplace(input, analysis, options, numerical.reciprocalConditionBound); });
    if (analysis.qr) {
        const auto& permutation = analysis.qr->colsPermutation();
        for (std::size_t column = result.numericalRank; column < permutation.size(); ++column) {
            std::vector<double> coefficients;
            measure(result.recovery, [&] { coefficients = analysis.qr->columnDependency(column); });
            measure(result.compatibility, [&] { numerical.groups.push_back(analyzer->group(permutation[column], std::move(coefficients))); });
        }
    }
    std::vector<ConstraintBlock> blocks;
    measure(result.topology, [&] { blocks = blocksFor(model, system); });
    std::vector<ConstraintGroupLocation> locations;
    measure(result.localization, [&] { locations = locateConstraintGroups(input.equations, numerical, blocks); });
    std::vector<std::size_t> order;
    measure(result.ordering, [&] { order = orderConstraintConflicts(numerical); });
    result.total = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    result.groups = numerical.groups.size();
    result.conflicts = order.size();
    for (const auto& group : numerical.groups) {
        result.undefined += group.status == LinearizedCompatibility::NUMERICALLY_UNDEFINED;
        result.coefficients += group.independentTerms.size();
        result.largestGroup = std::max(result.largestGroup, group.independentTerms.size() + 1);
    }
    return result;
}

void printPeakMemory() {
#if defined(__linux__)
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) == 0) {
        std::cout << " peak_process_rss_kib=" << usage.ru_maxrss;
        return;
    }
#endif
    std::cout << " peak_process_rss_kib=unavailable";
}

class ConstraintDiagnosticsBenchmark : public ::testing::TestWithParam<Case> {};

TEST_P(ConstraintDiagnosticsBenchmark, PhasesAndEndToEnd) {
    const auto configuration = GetParam();
    Model model(configuration);
    const auto staged = profile(model);
    ASSERT_EQ(staged.numericalRank, model.expectedRank());
    ASSERT_EQ(staged.groups, configuration.equations - model.expectedRank());
    EXPECT_EQ(staged.conflicts, model.expectedConflicts());
    std::vector<ComponentConstraintDiagnosis> reports;
    double cold = 0;
    measure(cold, [&] { reports = model.manager.diagnoseConstraints(); });
    const double warm = medianTime([&] { reports = model.manager.diagnoseConstraints(); });
    ASSERT_EQ(reports.size(), 1U);
    EXPECT_EQ(reports.front().compatibility.basis.rank, staged.numericalRank);
    EXPECT_EQ(reports.front().compatibility.groups.size(), staged.groups);
    EXPECT_EQ(reports.front().conflictOrder.size(), staged.conflicts);
    const auto& system = model.manager.getRequirementSystem();
    RequirementFunctionSystem::Diagnosis legacy{};
    const double legacyTime = medianTime([&] { legacy = system.diagnoseDetailed(); });
    EXPECT_EQ(legacy.rank, model.expectedRank());
    const auto input = system.linearizeConstraints();
    ConstraintRankDiagnosis rank;
    const double rankTime = medianTime([&] { rank = diagnoseConstraintRank(input); });
    EXPECT_EQ(rank.rank, model.expectedRank());
    std::cout << "diagnostic_bench shape=" << name(configuration.shape) << " equations=" << configuration.equations
        << " variables=" << staged.variables << " rank=" << staged.numericalRank
        << " nnz_j=" << staged.jacobianEntries << " nnz_scaled=" << staged.scaledEntries << " nnz_r=" << staged.factorEntries
        << " groups=" << staged.groups << " conflicts=" << staged.conflicts << " undefined=" << staged.undefined
        << " reported_coefficients=" << staged.coefficients << " max_reported_group=" << staged.largestGroup
        << " profile_qr_factorizations=" << staged.factorizations
        << " linearization_ms=" << staged.linearization << " scaling_ms=" << staged.scaling
        << " qr_and_basis_ms=" << staged.rank << " conditioning_ms=" << staged.conditioning << " setup_ms=" << staged.setup
        << " recovery_ms=" << staged.recovery << " compatibility_ms=" << staged.compatibility
        << " topology_ms=" << staged.topology << " localization_ms=" << staged.localization << " ordering_ms=" << staged.ordering
        << " staged_total_ms=" << staged.total << " manager_cold_ms=" << cold << " manager_warm_ms=" << warm
        << " legacy_ms=" << legacyTime << " rank_only_ms=" << rankTime;
    printPeakMemory();
    std::cout << '\n';
}

std::vector<Case> cases() {
    std::vector<Case> result;
    for (auto shape : shapes)
        for (std::size_t equations : {32, 64, 128, 256, 512, 1024, 2048}) result.push_back({shape, equations});
    return result;
}

INSTANTIATE_TEST_SUITE_P(Cases, ConstraintDiagnosticsBenchmark, ::testing::ValuesIn(cases()),
    [](const ::testing::TestParamInfo<Case>& info) { return std::string(name(info.param.shape)) + std::to_string(info.param.equations); });

} // namespace
