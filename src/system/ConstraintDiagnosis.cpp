#include "ConstraintDiagnosis.h"
#include <algorithm>
#include <stdexcept>
#include <unordered_map>

namespace OurPaintDCM::System {
namespace {

template<class T>
void sortUnique(std::vector<T>& values) {
    std::ranges::sort(values);
    const auto tail = std::ranges::unique(values);
    values.erase(tail.begin(), tail.end());
}

using FunctionOwners = std::unordered_map<std::size_t, std::optional<std::size_t>>;

FunctionOwners indexFunctions(std::span<const ConstraintBlock> blocks) {
    FunctionOwners result;
    for (std::size_t block = 0; block < blocks.size(); ++block) {
        for (auto function : blocks[block].functionIndices) {
            const auto [it, inserted] = result.try_emplace(function, block);
            if (!inserted) it->second.reset();
        }
    }
    return result;
}

ConstraintGroupLocation locateGroup(std::span<const ConstraintEquation> equations,
    const ConstraintDependency& group, const FunctionOwners& owners) {
    ConstraintGroupLocation result;
    result.complete = group.status != LinearizedCompatibility::NUMERICALLY_UNDEFINED;
    const auto append = [&](std::size_t row) {
        if (row >= equations.size()) throw std::out_of_range("Diagnostic equation index is outside its snapshot");
        const auto& equation = equations[row];
        result.figures.insert(result.figures.end(), equation.figureIds.begin(), equation.figureIds.end());
        const auto owner = owners.find(equation.functionIndex);
        if (equation.figureIds.empty() || owner == owners.end() || !owner->second) result.complete = false;
        if (owner != owners.end() && owner->second) result.blockIndices.push_back(*owner->second);
    };
    append(group.dependentEquation);
    for (const auto& term : group.independentTerms) append(term.equation);
    sortUnique(result.figures);
    sortUnique(result.blockIndices);
    return result;
}

} // namespace

std::vector<ConstraintGroupLocation> locateConstraintGroups(std::span<const ConstraintEquation> equations,
    const ConstraintCompatibilityDiagnosis& diagnosis, std::span<const ConstraintBlock> blocks) {
    const auto owners = indexFunctions(blocks);
    std::vector<ConstraintGroupLocation> result;
    result.reserve(diagnosis.groups.size());
    for (const auto& group : diagnosis.groups) result.push_back(locateGroup(equations, group, owners));
    return result;
}

} // namespace OurPaintDCM::System
