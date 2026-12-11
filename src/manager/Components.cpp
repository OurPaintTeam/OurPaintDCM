#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

std::size_t DCMManager::Impl::Components::getComponentCount() const noexcept { return _activeComponentCount; }

std::optional<ComponentID> DCMManager::Impl::Components::getComponentForFigure(Utils::ID figureId) const noexcept {
    auto it = _figureToComponent.find(figureId);
    if (it != _figureToComponent.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<Utils::ID> DCMManager::Impl::Components::getFiguresInComponent(ComponentID componentId) const {
    if (componentId >= _components.size()) {
        return {};
    }
    return {_components[componentId].begin(), _components[componentId].end()};
}

std::vector<Utils::ID> DCMManager::Impl::Components::getRequirementsInComponent(ComponentID componentId) const {
    if (componentId >= _components.size() || _components[componentId].empty()) {
        return {};
    }

    std::vector<Utils::ID> result;
    const auto&            compFigures = _components[componentId];

    for (const auto& reqId : doc.requirements._requirementOrder) {
        const auto it = doc.requirements._requirementRecords.find(reqId);
        if (it == doc.requirements._requirementRecords.end()) {
            continue;
        }

        const auto& desc = it->second;
        for (const auto& objId : desc.objectIds) {
            if (compFigures.contains(objId)) {
                result.push_back(reqId);
                break;
            }
        }
    }

    return result;
}

std::vector<std::vector<Utils::ID>> DCMManager::Impl::Components::getAllComponents() const {
    std::vector<std::vector<Utils::ID>> result;
    result.reserve(_activeComponentCount);
    for (const auto& comp : _components) {
        if (!comp.empty()) {
            result.emplace_back(comp.begin(), comp.end());
        }
    }
    return result;
}

void DCMManager::Impl::Components::clear() {
    _figureToComponent.clear();
    _components.clear();
    _nextComponentId      = 0;
    _activeComponentCount = 0;
}

void DCMManager::Impl::Components::rebuildComponents() {
    clear();

    for (const auto& entry : doc.geometry._figureRecords) {
        const ComponentID compId = createNewComponent();
        addFigureToComponent(entry.first, compId);
    }

    // Geometry links remain even when no requirement connects the objects
    for (const auto& entry : doc.geometry._figureRecords) {
        auto relatedFigures = doc.geometry._storage.getDependencies(entry.first);
        if (!relatedFigures.empty()) {
            relatedFigures.push_back(entry.first);
            mergeComponents(relatedFigures);
        }
    }

    for (const auto& entry : doc.requirements._requirementRecords) {
        mergeComponents(entry.second.objectIds);
    }
}

void DCMManager::Impl::Components::mergeComponents(const std::vector<Utils::ID>& figureIds) {
    if (figureIds.empty()) {
        return;
    }

    std::unordered_set<ComponentID> componentsToMerge;
    for (const auto& fid : figureIds) {
        auto it = _figureToComponent.find(fid);
        if (it != _figureToComponent.end()) {
            componentsToMerge.insert(it->second);
        }
    }

    if (componentsToMerge.size() <= 1) {
        return;
    }

    const ComponentID targetCompId =
        *std::max_element(componentsToMerge.begin(), componentsToMerge.end(), [&](ComponentID lhs, ComponentID rhs) {
            return _components[lhs].size() < _components[rhs].size();
        });
    auto targetIt = componentsToMerge.begin();
    while (targetIt != componentsToMerge.end()) {
        ComponentID srcCompId = *targetIt;
        if (srcCompId == targetCompId) {
            ++targetIt;
            continue;
        }

        for (const auto& figId : _components[srcCompId]) {
            _components[targetCompId].insert(figId);
            _figureToComponent[figId] = targetCompId;
        }
        _components[srcCompId].clear();
        --_activeComponentCount;

        ++targetIt;
    }
}

void DCMManager::Impl::Components::splitComponentsAfterRemoval() { rebuildComponents(); }

ComponentID DCMManager::Impl::Components::createNewComponent() {
    ComponentID id = _nextComponentId++;
    if (id >= _components.size()) {
        _components.resize(id + 1);
    }
    ++_activeComponentCount;
    return id;
}

void DCMManager::Impl::Components::addFigureToComponent(Utils::ID figureId, ComponentID componentId) {
    if (componentId >= _components.size()) {
        _components.resize(componentId + 1);
    }
    _components[componentId].insert(figureId);
    _figureToComponent[figureId] = componentId;
}

void DCMManager::Impl::Components::removeFigureFromComponent(Utils::ID figureId) {
    auto it = _figureToComponent.find(figureId);
    if (it != _figureToComponent.end()) {
        ComponentID compId = it->second;
        _components[compId].erase(figureId);
        if (_components[compId].empty()) {
            --_activeComponentCount;
        }
        _figureToComponent.erase(it);
    }
}

}  // namespace OurPaintDCM
