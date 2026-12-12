#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

DCMManager::Impl::Requirements::Requirements(Impl& document) : doc(document), _reqSystem(&document.geometry._storage) {}

Utils::ID DCMManager::Impl::Requirements::addRequirement(const Utils::RequirementDescriptor& descriptor) {
    descriptor.validate();

    if (descriptor.id.has_value()) {
        if (descriptor.id->id == 0ULL) {
            throw std::invalid_argument("Requirement id must not be 0");
        }
        if (_requirementRecords.contains(*descriptor.id)) {
            throw std::invalid_argument("Requirement id already exists");
        }
    }

    syncRequirementSystemIfNeeded();

    Utils::ID reqId = _reqSystem.addRequirement(descriptor);

    Utils::RequirementDescriptor storedDesc = descriptor;
    storedDesc.id                           = reqId;
    _requirementRecords[reqId]              = storedDesc;
    switch (storedDesc.type) {
        case Utils::RequirementType::ET_FIXPOINT: {
            auto* point = doc.geometry._storage.get<Figures::Point2D>(storedDesc.objectIds[0]);
            if (point == nullptr) {
                throw std::runtime_error("Point not found");
            }
            _fixedRequirementTargets[reqId] = {point->x(), point->y()};
            break;
        }
        case Utils::RequirementType::ET_FIXLINE: {
            const auto dependencies = doc.geometry._storage.getDependencies(storedDesc.objectIds[0]);
            if (dependencies.size() != 2) {
                throw std::runtime_error("Line dependencies are inconsistent");
            }
            auto* p1 = doc.geometry._storage.get<Figures::Point2D>(dependencies[0]);
            auto* p2 = doc.geometry._storage.get<Figures::Point2D>(dependencies[1]);
            if (p1 == nullptr || p2 == nullptr) {
                throw std::runtime_error("Line point not found");
            }
            _fixedRequirementTargets[reqId] = {p1->x(), p1->y(), p2->x(), p2->y()};
            break;
        }
        case Utils::RequirementType::ET_FIXARC: {
            for (const auto id : doc.geometry._storage.getDependencies(storedDesc.objectIds[0])) {
                auto* point = doc.geometry._storage.get<Figures::Point2D>(id);
                _fixedRequirementTargets[reqId].push_back(point->x());
                _fixedRequirementTargets[reqId].push_back(point->y());
            }
            break;
        }
        case Utils::RequirementType::ET_FIXELLIPSE:
            _fixedRequirementTargets[reqId] = _reqSystem.getRequirements().back().fixedTargets;
            break;
        case Utils::RequirementType::ET_FIXCIRCLE: {
            auto*      circle       = doc.geometry._storage.get<Figures::Circle2D>(storedDesc.objectIds[0]);
            const auto dependencies = doc.geometry._storage.getDependencies(storedDesc.objectIds[0]);
            if (circle == nullptr || dependencies.size() != 1) {
                throw std::runtime_error("Circle dependencies are inconsistent");
            }
            auto* center = doc.geometry._storage.get<Figures::Point2D>(dependencies[0]);
            if (center == nullptr) {
                throw std::runtime_error("Circle center not found");
            }
            _fixedRequirementTargets[reqId] = {center->x(), center->y(), circle->radius};
            break;
        }
        default:
            _fixedRequirementTargets.erase(reqId);
            break;
    }
    _requirementOrder.push_back(reqId);

    doc.components.mergeComponents(descriptor.objectIds);
    doc.solver.invalidateRequirementSolveCache(reqId, true);

    return reqId;
}

void DCMManager::Impl::Requirements::removeRequirement(Utils::ID reqId) { removeRequirements({reqId}); }

void DCMManager::Impl::Requirements::removeRequirements(const std::vector<Utils::ID>& reqIds) {
    if (reqIds.empty()) {
        return;
    }
    for (const auto reqId : reqIds) {
        if (!_requirementRecords.contains(reqId)) {
            throw std::runtime_error("Requirement not found");
        }
    }

    for (const auto reqId : reqIds) {
        _requirementRecords.erase(reqId);
        _fixedRequirementTargets.erase(reqId);
        _reqSystem._curveContactParameters->erase(reqId);
    }
    std::erase_if(_requirementOrder, [this](Utils::ID id) { return !_requirementRecords.contains(id); });

    _reqSystemSyncedWithRecords = false;
    doc.components.rebuildComponents();
    doc.solver.invalidateSolveCache();
}

void DCMManager::Impl::Requirements::updateRequirementParam(Utils::ID reqId, double newParam) {
    auto it = _requirementRecords.find(reqId);
    if (it == _requirementRecords.end()) {
        throw std::runtime_error("Requirement not found");
    }

    if (!it->second.param.has_value()) {
        throw std::runtime_error("Requirement has no parameter");
    }

    auto updated  = it->second;
    updated.param = newParam;
    updated.validate();
    it->second.param            = newParam;
    _reqSystemSyncedWithRecords = false;
    doc.solver.invalidateRequirementSolveCache(reqId);
}

void DCMManager::Impl::Requirements::updateLineCircleTangencySide(Utils::ID reqId, Utils::TangencySide side) {
    const auto descriptor = getRequirement(reqId);
    if (!descriptor || (descriptor->type != Utils::RequirementType::ET_LINECIRCLETANGENT &&
                        descriptor->type != Utils::RequirementType::ET_LINEELLIPSETANGENT &&
                        descriptor->type != Utils::RequirementType::ET_ARCLINETANGENT))
        throw std::invalid_argument("Requirement is not a line/circle tangency");
    updateRequirementParam(reqId, static_cast<double>(side));
}

void DCMManager::Impl::Requirements::updateCircleCircleTangencyKind(Utils::ID reqId, Utils::CircleTangencyKind kind) {
    const auto descriptor = getRequirement(reqId);
    if (!descriptor || (descriptor->type != Utils::RequirementType::ET_CIRCLECIRCLETANGENT &&
                        descriptor->type != Utils::RequirementType::ET_ELLIPSECIRCLETANGENT &&
                        descriptor->type != Utils::RequirementType::ET_ELLIPSEARCTANGENT &&
                        descriptor->type != Utils::RequirementType::ET_ELLIPSEELLIPSETANGENT &&
                        descriptor->type != Utils::RequirementType::ET_ARCARCTANGENT))
        throw std::invalid_argument("Requirement is not a circle/circle tangency");
    updateRequirementParam(reqId, static_cast<double>(kind));
}

void DCMManager::Impl::Requirements::updateRequirementWeight(Utils::ID reqId, double newWeight) {
    auto it = _requirementRecords.find(reqId);
    if (it == _requirementRecords.end()) {
        throw std::runtime_error("Requirement not found");
    }
    auto updated   = it->second;
    updated.weight = newWeight;
    updated.validate();
    it->second.weight           = newWeight;
    _reqSystemSyncedWithRecords = false;
    doc.solver.invalidateRequirementSolveCache(reqId);
}

std::optional<Utils::RequirementDescriptor> DCMManager::Impl::Requirements::getRequirement(
    Utils::ID reqId) const noexcept {
    auto it = _requirementRecords.find(reqId);
    if (it != _requirementRecords.end()) {
        return it->second;
    }
    return std::nullopt;
}

bool DCMManager::Impl::Requirements::hasRequirement(Utils::ID reqId) const noexcept {
    return _requirementRecords.contains(reqId);
}

std::vector<Utils::RequirementDescriptor> DCMManager::Impl::Requirements::getAllRequirements() const {
    std::vector<Utils::RequirementDescriptor> result;
    result.reserve(_requirementRecords.size());
    for (const auto& reqId : _requirementOrder) {
        const auto it = _requirementRecords.find(reqId);
        if (it != _requirementRecords.end()) {
            result.push_back(it->second);
        }
    }
    return result;
}

void DCMManager::Impl::Requirements::rebuildRequirementSystem() {
    std::vector<Utils::RequirementDescriptor> descriptors;
    descriptors.reserve(_requirementOrder.size());
    for (const auto& reqId : _requirementOrder) {
        const auto it = _requirementRecords.find(reqId);
        if (it != _requirementRecords.end()) {
            descriptors.push_back(it->second);
        }
    }
    _reqSystem.replaceRequirements(descriptors, _reqSystem._reqIdGen.current(), _fixedRequirementTargets);
    _reqSystemSyncedWithRecords = true;
}

void DCMManager::Impl::Requirements::syncRequirementSystemIfNeeded() {
    if (_reqSystemSyncedWithRecords) {
        return;
    }
    rebuildRequirementSystem();
}

void DCMManager::Impl::Requirements::pruneRequirementsWithMissingObjects() {
    const auto removed = std::erase_if(_requirementRecords, [this](const auto& entry) {
        const auto& objectIds = entry.second.objectIds;
        const bool  stale     = std::any_of(
            objectIds.begin(), objectIds.end(), [this](Utils::ID id) { return !doc.geometry._storage.contains(id); });
        if (stale) {
            _fixedRequirementTargets.erase(entry.first);
            _reqSystem._curveContactParameters->erase(entry.first);
        }
        return stale;
    });
    if (removed == 0) {
        return;
    }

    std::erase_if(_requirementOrder, [this](Utils::ID id) { return !_requirementRecords.contains(id); });
    _reqSystemSyncedWithRecords = false;
}

const System::RequirementSystem& DCMManager::Impl::Requirements::getRequirementSystem() {
    syncRequirementSystemIfNeeded();
    return _reqSystem;
}

System::RequirementSystem& DCMManager::Impl::Requirements::requirementSystem() {
    syncRequirementSystemIfNeeded();
    return _reqSystem;
}

std::size_t DCMManager::Impl::Requirements::requirementCount() const noexcept { return _requirementRecords.size(); }

}  // namespace OurPaintDCM
