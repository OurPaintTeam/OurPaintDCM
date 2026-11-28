#include "ConstraintDiagnosis.h"
#include <gtest/gtest.h>

using namespace OurPaintDCM::System;
using namespace OurPaintDCM::Utils;

namespace {

ConstraintDependency group(std::size_t dependent, std::vector<ConstraintDependencyTerm> terms) {
    ConstraintDependency result;
    result.dependentEquation = dependent;
    result.independentTerms = std::move(terms);
    result.status = LinearizedCompatibility::POTENTIAL_CONFLICT;
    return result;
}

TEST(ConstraintGroupLocation, UsesOriginalFunctionIndicesAcrossMultipleBlocks) {
    const std::vector<ConstraintEquation> equations{{17, ID{4}, 1, {ID{9}}}, {3, ID{5}, 1, {ID{7}, ID{9}}}};
    const std::vector<ConstraintBlock> blocks{{{ID{7}}, {}, {3}}, {{ID{9}}, {}, {17}}};
    ConstraintCompatibilityDiagnosis numerical;
    numerical.groups.push_back(group(1, {{0, 2}}));
    const auto locations = locateConstraintGroups(equations, numerical, blocks);
    ASSERT_EQ(locations.size(), 1U);
    EXPECT_TRUE(locations.front().complete);
    EXPECT_EQ(locations.front().figures, (std::vector<ID>{ID{7}, ID{9}}));
    EXPECT_EQ(locations.front().blockIndices, (std::vector<std::size_t>{0, 1}));
    EXPECT_EQ(numerical.groups.front().status, LinearizedCompatibility::POTENTIAL_CONFLICT);
}

TEST(ConstraintGroupLocation, ImplicitOriginsDoNotNeedAUserRequirementId) {
    const std::vector<ConstraintEquation> equations{{0, std::nullopt, 1, {ID{42}}}};
    const std::vector<ConstraintBlock> blocks{{{ID{42}}, {}, {0}}};
    ConstraintCompatibilityDiagnosis numerical;
    numerical.groups.push_back(group(0, {}));
    const auto locations = locateConstraintGroups(equations, numerical, blocks);
    ASSERT_EQ(locations.size(), 1U);
    EXPECT_TRUE(locations.front().complete);
    EXPECT_EQ(locations.front().figures, (std::vector<ID>{ID{42}}));
}

TEST(ConstraintGroupLocation, OverlappingGroupsStaySeparateAndConnectorBlocksAreNotInvented) {
    const std::vector<ConstraintEquation> equations{{0, ID{1}, 1, {ID{7}}},
        {1, ID{2}, 1, {ID{8}}}, {2, ID{3}, 1, {ID{9}}}};
    const std::vector<ConstraintBlock> blocks{{{}, {}, {0}}, {{ID{7}, ID{8}}, {}, {}}, {{}, {}, {1, 2}}};
    ConstraintCompatibilityDiagnosis numerical;
    numerical.groups = {group(1, {{0, 1}}), group(2, {{0, 2}})};
    const auto locations = locateConstraintGroups(equations, numerical, blocks);
    ASSERT_EQ(locations.size(), 2U);
    for (const auto& location : locations) {
        EXPECT_TRUE(location.complete);
        EXPECT_EQ(location.blockIndices, (std::vector<std::size_t>{0, 2}));
    }
    EXPECT_NE(locations[0].figures, locations[1].figures);
}

TEST(ConstraintGroupLocation, MissingAmbiguousAndUncertainOriginsAreExplicitlyIncomplete) {
    std::vector<ConstraintEquation> equations{{0, std::nullopt, 1, {ID{7}}}};
    ConstraintCompatibilityDiagnosis numerical;
    numerical.groups.push_back(group(0, {}));
    EXPECT_FALSE(locateConstraintGroups(equations, numerical, {}).front().complete);
    const std::vector<ConstraintBlock> ambiguous{{{}, {}, {0}}, {{}, {}, {0}}};
    EXPECT_FALSE(locateConstraintGroups(equations, numerical, ambiguous).front().complete);
    const std::vector<ConstraintBlock> single{{{}, {}, {0}}};
    equations.front().figureIds.clear();
    EXPECT_FALSE(locateConstraintGroups(equations, numerical, single).front().complete);
    equations.front().figureIds = {ID{7}};
    numerical.groups.front().status = LinearizedCompatibility::NUMERICALLY_UNDEFINED;
    EXPECT_FALSE(locateConstraintGroups(equations, numerical, single).front().complete);
    numerical.groups.front().dependentEquation = 1;
    EXPECT_THROW(locateConstraintGroups(equations, numerical, single), std::out_of_range);
}

} // namespace
