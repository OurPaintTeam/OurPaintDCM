#ifndef OURPAINTDCM_SRC_SYSTEM_MLSOLVERSELECTION_H
#define OURPAINTDCM_SRC_SYSTEM_MLSOLVERSELECTION_H

#include "GeometryStorage.h"
#include "RequirementSystem.h"
#include "FigureDescriptor.h"
#include <unordered_map>

namespace OurPaintDCM::System {

Utils::SolverType selectMLSolver(Figures::GeometryStorage& storage,
    const RequirementSystem& system, std::vector<Utils::FigureDescriptor> figures,
    const std::vector<Utils::RequirementDescriptor>& requirements,
    const std::unordered_map<Utils::ID, Utils::ID>& representatives);

}

#endif
