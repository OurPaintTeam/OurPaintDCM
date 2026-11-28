#include "support/ArticulationComparison.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <iostream>

using namespace ArticulationComparison;

namespace {

struct Case {
    std::string shape;
    std::size_t points;
    bool drag;
};

template<class Operation>
double duration(Operation operation) {
    const auto start = std::chrono::steady_clock::now();
    operation();
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

double median(std::vector<double> values) {
    std::ranges::sort(values);
    return values[values.size() / 2];
}

class ConstraintSolveRegressionBenchmark : public ::testing::TestWithParam<Case> {};

TEST_P(ConstraintSolveRegressionBenchmark, OrdinarySolveAndDragWithoutDiagnosis) {
    const auto configuration = GetParam();
    std::vector<double> cold, warm;
    constexpr int events = 20;
    for (int sample = 0; sample < 5; ++sample) {
        Model model(configuration.points, configuration.shape, !configuration.drag);
        bool solved = false;
        cold.push_back(duration([&] { solved = model.solve(); }));
        ASSERT_TRUE(solved);
        if (configuration.drag) {
            model.manager.setSolveMode(SolveMode::DRAG);
            const auto point = model.manager.getFigure(model.points.back()).value();
            ASSERT_TRUE(model.manager.updatePoint({model.points.back(), *point.x + 0.01, *point.y + 0.01}));
        }
        double total = 0;
        for (int event = 0; event < events; ++event) {
            if (configuration.drag) {
                const auto point = model.manager.getFigure(model.points.back()).value();
                total += duration([&] {
                    solved = model.manager.updatePoint({model.points.back(), *point.x + 0.01, *point.y + 0.01});
                });
            } else {
                model.perturb(0.01);
                total += duration([&] { solved = model.solve(); });
            }
            ASSERT_TRUE(solved);
            ASSERT_TRUE(model.satisfied());
        }
        warm.push_back(total / events);
    }
    std::cout << "solve_cache_bench shape=" << configuration.shape << " points=" << configuration.points
        << " operation=" << (configuration.drag ? "drag" : "solve")
        << " samples=5 events_per_sample=" << events << " cold_ms=" << median(cold)
        << " warm_event_ms=" << median(warm) << '\n';
}

std::vector<Case> cases() {
    std::vector<Case> result;
    for (const auto* shape : {"chain", "star", "cycle"})
        for (std::size_t points : {32, 128, 512}) result.push_back({shape, points, false});
    for (std::size_t points : {32, 128, 512}) result.push_back({"star", points, true});
    return result;
}

INSTANTIATE_TEST_SUITE_P(Cases, ConstraintSolveRegressionBenchmark, ::testing::ValuesIn(cases()),
    [](const ::testing::TestParamInfo<Case>& info) {
        return info.param.shape + std::to_string(info.param.points) + (info.param.drag ? "Drag" : "Solve");
    });

} // namespace
