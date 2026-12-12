#include <algorithm>
#include <stdexcept>
#include "ManagerImpl.h"

namespace OurPaintDCM {

std::optional<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getFigure(Utils::ID figureId) const {
    auto it = _figureRecords.find(figureId);
    if (it == _figureRecords.end() || !_storage.contains(figureId)) {
        return std::nullopt;
    }

    Utils::FigureDescriptor desc = it->second;

    switch (desc.type) {
        case Utils::FigureType::ET_POINT2D: {
            auto* point = _storage.get<Figures::Point2D>(figureId);
            if (!point) {
                return std::nullopt;
            }
            desc.coords = {point->x(), point->y()};
            desc.x      = point->x();
            desc.y      = point->y();
            break;
        }
        case Utils::FigureType::ET_LINE: {
            if (desc.pointIds.size() < 2) {
                return std::nullopt;
            }
            const auto* line = _storage.get<Figures::Line2D>(figureId);
            if (line == nullptr || line->p1 == nullptr || line->p2 == nullptr) {
                return std::nullopt;
            }
            desc.coords = {line->p1->x(), line->p1->y(), line->p2->x(), line->p2->y()};
            break;
        }
        case Utils::FigureType::ET_ELLIPSE: {
            const auto* ellipse = _storage.get<Figures::Ellipse2D>(figureId);
            if (!ellipse) return std::nullopt;
            desc.coords = {ellipse->center->x(), ellipse->center->y()};
            desc.radiusX = ellipse->radiusX;
            desc.radiusY = ellipse->radiusY;
            desc.angle = ellipse->angle;
            break;
        }
        case Utils::FigureType::ET_CIRCLE: {
            if (desc.pointIds.empty()) {
                return std::nullopt;
            }
            const auto* circle = _storage.get<Figures::Circle2D>(figureId);
            if (circle == nullptr || circle->center == nullptr) {
                return std::nullopt;
            }
            desc.coords = {circle->center->x(), circle->center->y()};
            desc.radius = circle->radius;
            break;
        }
        case Utils::FigureType::ET_ARC: {
            if (desc.pointIds.size() < 3) {
                return std::nullopt;
            }
            const auto* arc = _storage.get<Figures::Arc2D>(figureId);
            if (arc == nullptr || arc->p1 == nullptr || arc->p2 == nullptr || arc->p_center == nullptr) {
                return std::nullopt;
            }
            desc.coords = {
                arc->p1->x(), arc->p1->y(), arc->p2->x(), arc->p2->y(), arc->p_center->x(), arc->p_center->y()};
            break;
        }
        case Utils::FigureType::ET_CURVE2D: {
            const auto* curve = _storage.get<Figures::Curve2D>(figureId);
            if (!curve)
                return std::nullopt;
            desc.pointIds = curve->pointIds;
            desc.degree   = curve->degree;
            desc.weights  = curve->weights;
            desc.knots    = curve->knots;
            desc.periodic = curve->periodic;
            desc.coords.clear();
            for (const auto pointId : curve->pointIds) {
                const auto* point = _storage.get<Figures::Point2D>(pointId);
                if (!point)
                    return std::nullopt;
                desc.coords.push_back(point->x());
                desc.coords.push_back(point->y());
            }
            break;
        }
        default:
            return std::nullopt;
    }

    return desc;
}

bool DCMManager::Impl::Geometry::hasFigure(Utils::ID figureId) const noexcept {
    return _figureRecords.contains(figureId) && _storage.contains(figureId);
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllFigures() const {
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(_figureRecords.size());
    for (const auto& [id, desc] : _figureRecords) {
        auto fullDesc = getFigure(id);
        if (fullDesc.has_value()) {
            result.push_back(std::move(*fullDesc));
        }
    }
    return result;
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllPoints() const {
    const auto&                          points = _storage.pointsWithIds();
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(points.size());
    for (const auto& ref : points) {
        if (ref.ptr == nullptr) {
            continue;
        }
        Utils::FigureDescriptor desc;
        desc.id     = ref.id;
        desc.type   = Utils::FigureType::ET_POINT2D;
        desc.coords = {ref.ptr->x(), ref.ptr->y()};
        desc.x      = ref.ptr->x();
        desc.y      = ref.ptr->y();
        result.push_back(std::move(desc));
    }
    return result;
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllLines() const {
    const auto&                          lines = _storage.linesWithIds();
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(lines.size());
    for (const auto& ref : lines) {
        const auto rec = _figureRecords.find(ref.id);
        if (rec == _figureRecords.end() || rec->second.pointIds.size() < 2 || ref.ptr == nullptr) {
            continue;
        }
        const Figures::Point2D* p1 = ref.ptr->p1;
        const Figures::Point2D* p2 = ref.ptr->p2;
        if (p1 == nullptr || p2 == nullptr) {
            continue;
        }
        Utils::FigureDescriptor desc;
        desc.id       = ref.id;
        desc.type     = Utils::FigureType::ET_LINE;
        desc.pointIds = rec->second.pointIds;
        desc.coords   = {p1->x(), p1->y(), p2->x(), p2->y()};
        result.push_back(std::move(desc));
    }
    return result;
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllCircles() const {
    const auto&                          circles = _storage.circlesWithIds();
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(circles.size());
    for (const auto& ref : circles) {
        const auto rec = _figureRecords.find(ref.id);
        if (rec == _figureRecords.end() || rec->second.pointIds.empty() || ref.ptr == nullptr) {
            continue;
        }
        const Figures::Point2D* center = ref.ptr->center;
        if (center == nullptr) {
            continue;
        }
        Utils::FigureDescriptor desc;
        desc.id       = ref.id;
        desc.type     = Utils::FigureType::ET_CIRCLE;
        desc.pointIds = rec->second.pointIds;
        desc.coords   = {center->x(), center->y()};
        desc.radius   = ref.ptr->radius;
        result.push_back(std::move(desc));
    }
    return result;
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllArcs() const {
    const auto&                          arcs = _storage.arcsWithIds();
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(arcs.size());
    for (const auto& ref : arcs) {
        const auto rec = _figureRecords.find(ref.id);
        if (rec == _figureRecords.end() || rec->second.pointIds.size() < 3 || ref.ptr == nullptr) {
            continue;
        }
        const Figures::Point2D* p1     = ref.ptr->p1;
        const Figures::Point2D* p2     = ref.ptr->p2;
        const Figures::Point2D* center = ref.ptr->p_center;
        if (p1 == nullptr || p2 == nullptr || center == nullptr) {
            continue;
        }
        Utils::FigureDescriptor desc;
        desc.id       = ref.id;
        desc.type     = Utils::FigureType::ET_ARC;
        desc.pointIds = rec->second.pointIds;
        desc.coords   = {p1->x(), p1->y(), p2->x(), p2->y(), center->x(), center->y()};
        result.push_back(std::move(desc));
    }
    return result;
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllEllipses() const {
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(_storage.ellipseCount());
    for (const auto& ref : _storage.ellipsesWithIds()) {
        if (auto desc = getFigure(ref.id)) result.push_back(std::move(*desc));
    }
    return result;
}

std::vector<Utils::FigureDescriptor> DCMManager::Impl::Geometry::getAllCurves() const {
    std::vector<Utils::FigureDescriptor> result;
    result.reserve(_storage.curveCount());
    for (const auto& ref : _storage.curvesWithIds()) {
        if (auto desc = getFigure(ref.id))
            result.push_back(std::move(*desc));
    }
    return result;
}

const Figures::GeometryStorage& DCMManager::Impl::Geometry::getStorage() const noexcept { return _storage; }

Figures::GeometryStorage& DCMManager::Impl::Geometry::storage() noexcept { return _storage; }

std::size_t DCMManager::Impl::Geometry::figureCount() const noexcept { return _storage.size(); }

}  // namespace OurPaintDCM
