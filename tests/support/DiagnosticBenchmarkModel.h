#ifndef OURPAINTDCM_TESTS_SUPPORT_DIAGNOSTICBENCHMARKMODEL_H
#define OURPAINTDCM_TESTS_SUPPORT_DIAGNOSTICBENCHMARKMODEL_H

#include "DCMManager.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <string_view>
#include <unordered_map>

namespace DiagnosticBenchmark {

using namespace OurPaintDCM;
using namespace OurPaintDCM::Utils;

enum class Shape { CHAIN, STAR, GRID, DENSE, REDUNDANT, LOCAL_CONFLICT, MULTIPLE_CONFLICTS };
inline constexpr std::array shapes{Shape::CHAIN, Shape::STAR, Shape::GRID, Shape::DENSE,
    Shape::REDUNDANT, Shape::LOCAL_CONFLICT, Shape::MULTIPLE_CONFLICTS};

inline std::string_view name(Shape shape) {
    switch (shape) {
        case Shape::CHAIN: return "Chain";
        case Shape::STAR: return "Star";
        case Shape::GRID: return "Grid";
        case Shape::DENSE: return "Dense";
        case Shape::REDUNDANT: return "Redundant";
        case Shape::LOCAL_CONFLICT: return "LocalConflict";
        case Shape::MULTIPLE_CONFLICTS: return "MultipleConflicts";
    }
    throw std::invalid_argument("Unknown diagnostic benchmark shape");
}

struct Case {
    Shape shape;
    std::size_t equations;
};

class Model {
    Case configuration;
    std::size_t gridSide;
    std::unordered_map<std::size_t, ID> pointIds;

    std::pair<double, double> coordinates(std::size_t index) const {
        if (configuration.shape == Shape::GRID) return {4 * (index % gridSide), 3 * (index / gridSide)};
        if (configuration.shape == Shape::DENSE) return {index, 0.3 * ((index * index) % 17)};
        if (configuration.shape == Shape::STAR && index == 0) return {0, 0};
        return {4 * index, 3 * (index % 2)};
    }

    ID point(std::size_t index) {
        if (const auto found = pointIds.find(index); found != pointIds.end()) return found->second;
        const auto [x, y] = coordinates(index);
        const auto id = manager.addFigure(FigureDescriptor::point(x, y));
        pointIds.emplace(index, id);
        return id;
    }

    void edge(std::size_t first, std::size_t second, double offset = 0) {
        const auto [ax, ay] = coordinates(first);
        const auto [bx, by] = coordinates(second);
        const auto a = point(first);
        const auto b = point(second);
        manager.addRequirement(RequirementDescriptor::pointPointDist(a, b,
            std::hypot(ax - bx, ay - by) + offset));
    }

    void chain(std::size_t count) {
        for (std::size_t index = 0; index < count; ++index) edge(index, index + 1);
    }

    void grid(std::size_t count) {
        std::size_t emitted = 0;
        for (std::size_t row = 0; row < gridSide && emitted < count; ++row) {
            for (std::size_t column = 0; column < gridSide && emitted < count; ++column) {
                const auto index = row * gridSide + column;
                if (column + 1 < gridSide && emitted < count) { edge(index, index + 1); ++emitted; }
                if (row + 1 < gridSide && emitted < count) { edge(index, index + gridSide); ++emitted; }
            }
        }
    }

    void dense(std::size_t count) {
        std::size_t points = 2;
        while (points * (points - 1) / 2 < count) ++points;
        std::size_t emitted = 0;
        for (std::size_t first = 0; first < points && emitted < count; ++first)
            for (std::size_t second = first + 1; second < points && emitted < count; ++second, ++emitted)
                edge(first, second);
    }

    std::size_t conflictCount() const {
        return configuration.shape == Shape::LOCAL_CONFLICT ? 1 : std::min(std::size_t{4}, configuration.equations / 4);
    }

public:
    DCMManager manager;

    explicit Model(Case configuration)
        : configuration(configuration), gridSide(static_cast<std::size_t>(std::ceil(std::sqrt(configuration.equations / 2.0))) + 1) {
        if (configuration.equations < 8) throw std::invalid_argument("Diagnostic benchmark needs at least eight equations");
        const auto count = configuration.equations;
        switch (configuration.shape) {
            case Shape::CHAIN: chain(count); break;
            case Shape::STAR:
                for (std::size_t index = 1; index <= count; ++index) edge(0, index);
                break;
            case Shape::GRID: grid(count); break;
            case Shape::DENSE: dense(count); break;
            case Shape::REDUNDANT:
                chain(count / 2);
                for (std::size_t index = 0; index < count - count / 2; ++index)
                    edge(index % (count / 2), index % (count / 2) + 1);
                break;
            case Shape::LOCAL_CONFLICT: case Shape::MULTIPLE_CONFLICTS: {
                const auto conflicts = conflictCount();
                const auto base = count - conflicts;
                chain(base);
                for (std::size_t index = 0; index < conflicts; ++index) {
                    const auto selected = (index + 1) * base / (conflicts + 1);
                    edge(selected, selected + 1, index + 1);
                }
                break;
            }
        }
    }

    std::size_t expectedRank() const {
        switch (configuration.shape) {
            case Shape::DENSE: return 2 * pointIds.size() - 3;
            case Shape::REDUNDANT: return configuration.equations / 2;
            case Shape::LOCAL_CONFLICT: case Shape::MULTIPLE_CONFLICTS: return configuration.equations - conflictCount();
            default: return configuration.equations;
        }
    }

    std::size_t expectedConflicts() const {
        return configuration.shape == Shape::LOCAL_CONFLICT || configuration.shape == Shape::MULTIPLE_CONFLICTS ? conflictCount() : 0;
    }
};

} // namespace DiagnosticBenchmark

#endif
