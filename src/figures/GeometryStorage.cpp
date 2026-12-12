#include "GeometryStorage.h"
#include "GeometryGraphBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace OurPaintDCM::Figures {

void GeometryStorage::registerPointCache(ID id, const Point2D* ptr) {
    m_pointWithIdPos.emplace(id, m_pointsWithIds.size());
    m_pointsWithIds.push_back(FigureRef<Point2D>{id, ptr});
}

void GeometryStorage::registerLineCache(ID id, const Line2D* ptr) {
    m_lineWithIdPos.emplace(id, m_linesWithIds.size());
    m_linesWithIds.push_back(FigureRef<Line2D>{id, ptr});
}

void GeometryStorage::registerCircleCache(ID id, const Circle2D* ptr) {
    m_circleWithIdPos.emplace(id, m_circlesWithIds.size());
    m_circlesWithIds.push_back(FigureRef<Circle2D>{id, ptr});
}

void GeometryStorage::registerArcCache(ID id, const Arc2D* ptr) {
    m_arcWithIdPos.emplace(id, m_arcsWithIds.size());
    m_arcsWithIds.push_back(FigureRef<Arc2D>{id, ptr});
}

void GeometryStorage::erasePointCache(ID id) noexcept {
    eraseCachedById(id, m_pointsWithIds, m_pointWithIdPos);
}

void GeometryStorage::eraseLineCache(ID id) noexcept {
    eraseCachedById(id, m_linesWithIds, m_lineWithIdPos);
}

void GeometryStorage::eraseCircleCache(ID id) noexcept {
    eraseCachedById(id, m_circlesWithIds, m_circleWithIdPos);
}

void GeometryStorage::eraseArcCache(ID id) noexcept {
    eraseCachedById(id, m_arcsWithIds, m_arcWithIdPos);
}

std::size_t GeometryStorage::allocPoint(double x, double y) {
    if (!m_pointFree.empty()) {
        const std::size_t i = m_pointFree.back();
        m_pointFree.pop_back();
        m_pointSlots[i] = std::make_unique<Point2D>(x, y);
        return i;
    }
    m_pointSlots.push_back(std::make_unique<Point2D>(x, y));
    return m_pointSlots.size() - 1;
}

std::size_t GeometryStorage::allocLine(Point2D* a, Point2D* b) {
    if (!m_lineFree.empty()) {
        const std::size_t i = m_lineFree.back();
        m_lineFree.pop_back();
        m_lineSlots[i] = std::make_unique<Line2D>(a, b);
        return i;
    }
    m_lineSlots.push_back(std::make_unique<Line2D>(a, b));
    return m_lineSlots.size() - 1;
}

std::size_t GeometryStorage::allocCircle(Point2D* c, double r) {
    if (!m_circleFree.empty()) {
        const std::size_t i = m_circleFree.back();
        m_circleFree.pop_back();
        m_circleSlots[i] = std::make_unique<Circle2D>(c, r);
        return i;
    }
    m_circleSlots.push_back(std::make_unique<Circle2D>(c, r));
    return m_circleSlots.size() - 1;
}

std::size_t GeometryStorage::allocArc(Point2D* p1, Point2D* p2, Point2D* c) {
    if (!m_arcFree.empty()) {
        const std::size_t i = m_arcFree.back();
        m_arcFree.pop_back();
        m_arcSlots[i] = std::make_unique<Arc2D>(p1, p2, c);
        return i;
    }
    m_arcSlots.push_back(std::make_unique<Arc2D>(p1, p2, c));
    return m_arcSlots.size() - 1;
}

void GeometryStorage::freePoint(std::size_t slot) {
    m_pointSlots[slot].reset();
    m_pointFree.push_back(slot);
}

void GeometryStorage::freeLine(std::size_t slot) {
    m_lineSlots[slot].reset();
    m_lineFree.push_back(slot);
}

void GeometryStorage::freeCircle(std::size_t slot) {
    m_circleSlots[slot].reset();
    m_circleFree.push_back(slot);
}

void GeometryStorage::freeArc(std::size_t slot) {
    m_arcSlots[slot].reset();
    m_arcFree.push_back(slot);
}

std::optional<ID> GeometryStorage::tryPointId(ID id) const noexcept {
    auto it = m_index.find(id);
    if (it == m_index.end() || it->second.type != FigureType::ET_POINT2D) {
        return std::nullopt;
    }
    return id;
}

ID GeometryStorage::acquireID(std::optional<ID> requestedId) {
    if (!requestedId.has_value()) {
        return m_idGen.nextID();
    }

    const ID id = *requestedId;
    if (id.id == 0ULL || id.id == std::numeric_limits<unsigned long long>::max()) {
        throw std::invalid_argument("Figure ID is outside the restorable range");
    }
    if (m_index.contains(id)) {
        throw std::invalid_argument("Figure ID already exists");
    }
    if (id.id >= m_idGen.current().id) {
        m_idGen.set(ID(id.id + 1ULL));
    }
    return id;
}

ID GeometryStorage::createPoint(double x, double y, std::optional<ID> requestedId) {
    Utils::requireFinite(x);
    Utils::requireFinite(y);
    const ID id = acquireID(requestedId);
    const std::size_t slot = allocPoint(x, y);
    m_index.emplace(id, FigureEntry{FigureType::ET_POINT2D, static_cast<std::uint32_t>(slot)});
    registerPointCache(id, m_pointSlots[slot].get());
    ++m_topologyRevision;
    return id;
}

std::optional<ID> GeometryStorage::createLine(ID p1, ID p2, std::optional<ID> requestedId) {
    auto it1 = m_index.find(p1);
    auto it2 = m_index.find(p2);
    if (it1 == m_index.end() || it2 == m_index.end()) {
        return std::nullopt;
    }
    if (it1->second.type != FigureType::ET_POINT2D || it2->second.type != FigureType::ET_POINT2D) {
        return std::nullopt;
    }
    Point2D* a = m_pointSlots[it1->second.slot].get();
    Point2D* b = m_pointSlots[it2->second.slot].get();
    a->validate();
    b->validate();
    const ID id = acquireID(requestedId);
    const std::size_t slot = allocLine(a, b);
    m_index.emplace(id, FigureEntry{FigureType::ET_LINE, static_cast<std::uint32_t>(slot)});
    m_deps.linkLine(id, p1, p2);
    registerLineCache(id, m_lineSlots[slot].get());
    ++m_topologyRevision;
    return id;
}

std::optional<ID> GeometryStorage::createCircle(ID center,
                                                 double radius,
                                                 std::optional<ID> requestedId) {
    Utils::requirePositiveRadius(radius);
    auto it = m_index.find(center);
    if (it == m_index.end() || it->second.type != FigureType::ET_POINT2D) {
        return std::nullopt;
    }
    Point2D* c = m_pointSlots[it->second.slot].get();
    c->validate();
    const ID id = acquireID(requestedId);
    const std::size_t slot = allocCircle(c, radius);
    m_index.emplace(id, FigureEntry{FigureType::ET_CIRCLE, static_cast<std::uint32_t>(slot)});
    m_deps.linkCircle(id, center);
    registerCircleCache(id, m_circleSlots[slot].get());
    ++m_topologyRevision;
    return id;
}

std::optional<ID> GeometryStorage::createEllipse(ID center, double radiusX, double radiusY,
                                                  double angle, std::optional<ID> requestedId) {
    auto* point = get<Point2D>(center);
    if (!point) return std::nullopt;
    auto ellipse = std::make_unique<Ellipse2D>(point, radiusX, radiusY, angle);
    const ID id = acquireID(requestedId);
    const auto slot = m_ellipseFree.empty() ? m_ellipseSlots.size() : m_ellipseFree.back();
    if (m_ellipseFree.empty()) m_ellipseSlots.push_back(std::move(ellipse));
    else {
        m_ellipseFree.pop_back();
        m_ellipseSlots[slot] = std::move(ellipse);
    }
    m_index.emplace(id, FigureEntry{FigureType::ET_ELLIPSE, static_cast<std::uint32_t>(slot)});
    m_deps.linkCircle(id, center);
    m_ellipseWithIdPos.emplace(id, m_ellipsesWithIds.size());
    m_ellipsesWithIds.push_back({id, m_ellipseSlots[slot].get()});
    ++m_topologyRevision;
    return id;
}

std::optional<ID> GeometryStorage::createArc(ID p1,
                                              ID p2,
                                              ID center,
                                              std::optional<ID> requestedId) {
    auto it1 = m_index.find(p1);
    auto it2 = m_index.find(p2);
    auto itc = m_index.find(center);
    if (it1 == m_index.end() || it2 == m_index.end() || itc == m_index.end()) {
        return std::nullopt;
    }
    if (it1->second.type != FigureType::ET_POINT2D ||
        it2->second.type != FigureType::ET_POINT2D ||
        itc->second.type != FigureType::ET_POINT2D) {
        return std::nullopt;
    }
    Point2D* a = m_pointSlots[it1->second.slot].get();
    Point2D* b = m_pointSlots[it2->second.slot].get();
    Point2D* c = m_pointSlots[itc->second.slot].get();
    a->validate();
    b->validate();
    c->validate();
    const ID id = acquireID(requestedId);
    const std::size_t slot = allocArc(a, b, c);
    m_index.emplace(id, FigureEntry{FigureType::ET_ARC, static_cast<std::uint32_t>(slot)});
    m_deps.linkArc(id, p1, p2, center);
    registerArcCache(id, m_arcSlots[slot].get());
    ++m_topologyRevision;
    return id;
}

std::optional<ID> GeometryStorage::createCurve(unsigned degree, const std::vector<ID>& pointIds,
                                               const std::vector<double>& weights,
                                               const std::vector<double>& knots, bool periodic,
                                               std::optional<ID> requestedId) {
    auto curve = std::make_unique<Curve2D>(Curve2D{degree, pointIds, weights, knots, periodic});
    curve->validate();
    for (ID pointId : pointIds) {
        const auto* point = get<Point2D>(pointId);
        if (!point) return std::nullopt;
        point->validate();
    }
    const ID id = acquireID(requestedId);
    const std::size_t slot = m_curveFree.empty() ? m_curveSlots.size() : m_curveFree.back();
    if (m_curveFree.empty()) m_curveSlots.push_back(std::move(curve));
    else {
        m_curveFree.pop_back();
        m_curveSlots[slot] = std::move(curve);
    }
    m_index.emplace(id, FigureEntry{FigureType::ET_CURVE2D, static_cast<std::uint32_t>(slot)});
    m_deps.linkCurve(id, pointIds);
    m_curveWithIdPos.emplace(id, m_curvesWithIds.size());
    m_curvesWithIds.push_back({id, m_curveSlots[slot].get()});
    ++m_topologyRevision;
    return id;
}

Point2D GeometryStorage::evaluateCurve(ID id, double parameter) const {
    Utils::requireFinite(parameter);
    const auto* curve = get<Curve2D>(id);
    if (!curve) throw std::runtime_error("Curve not found");
    long double x = 0, y = 0;
    for (const auto& term : curve->basis(parameter)) {
        const auto* point = get<Point2D>(curve->pointIds[term.index]);
        if (!point) throw std::runtime_error("Curve control point not found");
        point->validate();
        x += static_cast<long double>(term.coefficient) * point->x();
        y += static_cast<long double>(term.coefficient) * point->y();
    }
    return {static_cast<double>(x), static_cast<double>(y)};
}

ID GeometryStorage::createFigure(FigureType type, const FigureData& data) {
    // Validate all supplied numbers before creating any nested point or consuming an ID.
    for (const auto& point : data.points) {
        Utils::requireFinite(point.x);
        Utils::requireFinite(point.y);
    }
    Utils::requireFinite(data.center.x);
    Utils::requireFinite(data.center.y);
    Utils::requireNonNegative(data.radius);
    if (type == FigureType::ET_CIRCLE) Utils::requirePositiveRadius(data.radius);
    if (type == FigureType::ET_ELLIPSE) {
        Utils::requirePositiveRadius(data.radiusX);
        Utils::requirePositiveRadius(data.radiusY);
        Utils::requireFinite(data.angle);
    }
    if (type == FigureType::ET_CURVE2D)
        Curve2D::validateData(data.degree, data.points.size(), data.weights, data.knots, data.periodic);
    switch (type) {
        case FigureType::ET_POINT2D: {
            if (data.points.empty()) {
                throw std::runtime_error("Point data not provided");
            }
            const auto& p = data.points.front();
            return createPoint(p.x, p.y);
        }
        case FigureType::ET_LINE: {
            if (data.points.size() < 2) {
                throw std::runtime_error("Line requires two points");
            }
            const ID idA = createPoint(data.points[0].x, data.points[0].y);
            const ID idB = createPoint(data.points[1].x, data.points[1].y);
            auto lineId = createLine(idA, idB);
            if (!lineId) {
                throw std::runtime_error("Line creation failed");
            }
            return *lineId;
        }
        case FigureType::ET_ELLIPSE: {
            const ID center = createPoint(data.center.x, data.center.y);
            return createEllipse(center, data.radiusX, data.radiusY, data.angle).value();
        }
        case FigureType::ET_CIRCLE: {
            const ID c = createPoint(data.center.x, data.center.y);
            auto circ = createCircle(c, data.radius);
            if (!circ) {
                throw std::runtime_error("Circle creation failed");
            }
            return *circ;
        }
        case FigureType::ET_ARC: {
            if (data.points.size() < 2) {
                throw std::runtime_error("Arc requires two endpoints");
            }
            const ID id1 = createPoint(data.points[0].x, data.points[0].y);
            const ID id2 = createPoint(data.points[1].x, data.points[1].y);
            const ID idC = createPoint(data.center.x, data.center.y);
            auto arcId = createArc(id1, id2, idC);
            if (!arcId) {
                throw std::runtime_error("Arc creation failed");
            }
            return *arcId;
        }
        case FigureType::ET_CURVE2D: {
            std::vector<ID> points;
            points.reserve(data.points.size());
            for (const auto& point : data.points) points.push_back(createPoint(point.x, point.y));
            return *createCurve(data.degree, points, data.weights, data.knots, data.periodic);
        }
        default:
            throw std::runtime_error("Unknown figure type");
    }
}

RemoveResult GeometryStorage::removeFigureOnly(ID id) noexcept {
    auto it = m_index.find(id);
    if (it == m_index.end() || it->second.type == FigureType::ET_POINT2D) {
        return RemoveResult::NotFound;
    }
    const FigureEntry ent = it->second;
    m_deps.unlinkFigure(id);

    switch (ent.type) {
        case FigureType::ET_LINE:
            eraseLineCache(id);
            m_lineSlots[ent.slot].reset();
            m_lineFree.push_back(ent.slot);
            break;
        case FigureType::ET_ELLIPSE:
            eraseCachedById(id, m_ellipsesWithIds, m_ellipseWithIdPos);
            m_ellipseSlots[ent.slot].reset();
            m_ellipseFree.push_back(ent.slot);
            break;
        case FigureType::ET_CIRCLE:
            eraseCircleCache(id);
            m_circleSlots[ent.slot].reset();
            m_circleFree.push_back(ent.slot);
            break;
        case FigureType::ET_ARC:
            eraseArcCache(id);
            m_arcSlots[ent.slot].reset();
            m_arcFree.push_back(ent.slot);
            break;
        case FigureType::ET_CURVE2D:
            eraseCachedById(id, m_curvesWithIds, m_curveWithIdPos);
            m_curveSlots[ent.slot].reset();
            m_curveFree.push_back(ent.slot);
            break;
        default:
            return RemoveResult::NotFound;
    }
    m_index.erase(it);
    ++m_topologyRevision;
    return RemoveResult::Ok;
}

RemoveResult GeometryStorage::remove(ID id, bool forceCascade) noexcept {
    auto it = m_index.find(id);
    if (it == m_index.end()) {
        return RemoveResult::NotFound;
    }

    if (it->second.type == FigureType::ET_POINT2D) {
        if (m_deps.hasDependents(id)) {
            if (!forceCascade) {
                return RemoveResult::BlockedByDependents;
            }
            const std::vector<ID> toRemove = m_deps.dependentsOfPoint(id);
            for (ID fig : toRemove) {
                (void)removeFigureOnly(fig);
            }
        }
        auto itPt = m_index.find(id);
        if (itPt == m_index.end() || itPt->second.type != FigureType::ET_POINT2D) {
            return RemoveResult::NotFound;
        }
        const std::uint32_t slot = itPt->second.slot;
        erasePointCache(id);
        freePoint(slot);
        m_index.erase(itPt);
        ++m_topologyRevision;
        return RemoveResult::Ok;
    }

    return removeFigureOnly(id);
}

void GeometryStorage::clear() noexcept {
    ++m_topologyRevision;
    m_pointSlots.clear();
    m_lineSlots.clear();
    m_ellipseSlots.clear();
    m_circleSlots.clear();
    m_arcSlots.clear();
    m_curveSlots.clear();
    m_pointFree.clear();
    m_lineFree.clear();
    m_ellipseFree.clear();
    m_circleFree.clear();
    m_arcFree.clear();
    m_curveFree.clear();
    m_index.clear();
    m_deps.clear();
    m_pointsWithIds.clear();
    m_linesWithIds.clear();
    m_ellipsesWithIds.clear();
    m_circlesWithIds.clear();
    m_arcsWithIds.clear();
    m_curvesWithIds.clear();
    m_pointWithIdPos.clear();
    m_lineWithIdPos.clear();
    m_ellipseWithIdPos.clear();
    m_circleWithIdPos.clear();
    m_arcWithIdPos.clear();
    m_curveWithIdPos.clear();
    m_idGen.reset();
}

std::optional<FigureType> GeometryStorage::getType(ID id) const noexcept {
    auto it = m_index.find(id);
    if (it == m_index.end()) {
        return std::nullopt;
    }
    return it->second.type;
}

std::optional<FigureEntry> GeometryStorage::getEntry(ID id) const noexcept {
    auto it = m_index.find(id);
    if (it == m_index.end()) {
        return std::nullopt;
    }
    return it->second;
}

bool GeometryStorage::contains(ID id) const noexcept {
    return m_index.contains(id);
}

std::vector<ID> GeometryStorage::getIDsByType(FigureType type) const {
    switch (type) {
        case FigureType::ET_POINT2D: {
            std::vector<ID> ids;
            ids.reserve(m_pointsWithIds.size());
            for (const auto& r : m_pointsWithIds) {
                ids.push_back(r.id);
            }
            return ids;
        }
        case FigureType::ET_LINE: {
            std::vector<ID> ids;
            ids.reserve(m_linesWithIds.size());
            for (const auto& r : m_linesWithIds) {
                ids.push_back(r.id);
            }
            return ids;
        }
        case FigureType::ET_ELLIPSE: {
            std::vector<ID> ids;
            ids.reserve(ellipseCount());
            for (const auto& r : m_ellipsesWithIds) ids.push_back(r.id);
            return ids;
        }
        case FigureType::ET_CIRCLE: {
            std::vector<ID> ids;
            ids.reserve(m_circlesWithIds.size());
            for (const auto& r : m_circlesWithIds) {
                ids.push_back(r.id);
            }
            return ids;
        }
        case FigureType::ET_ARC: {
            std::vector<ID> ids;
            ids.reserve(m_arcsWithIds.size());
            for (const auto& r : m_arcsWithIds) {
                ids.push_back(r.id);
            }
            return ids;
        }
        case FigureType::ET_CURVE2D: {
            std::vector<ID> ids;
            ids.reserve(m_curvesWithIds.size());
            for (const auto& r : m_curvesWithIds) ids.push_back(r.id);
            return ids;
        }
        default:
            return {};
    }
}

std::size_t GeometryStorage::size() const noexcept {
    return m_index.size();
}

std::size_t GeometryStorage::pointCount() const noexcept {
    return m_pointsWithIds.size();
}

std::size_t GeometryStorage::lineCount() const noexcept {
    return m_linesWithIds.size();
}

std::size_t GeometryStorage::circleCount() const noexcept {
    return m_circlesWithIds.size();
}

std::size_t GeometryStorage::arcCount() const noexcept {
    return m_arcsWithIds.size();
}

std::size_t GeometryStorage::curveCount() const noexcept {
    return m_curvesWithIds.size();
}

bool GeometryStorage::empty() const noexcept {
    return m_index.empty();
}

const ID& GeometryStorage::currentID() const noexcept {
    return m_idGen.current();
}

void GeometryStorage::restoreNextID(ID nextId) noexcept {
    m_idGen.set(nextId);
}

std::vector<ID> GeometryStorage::getDependents(ID pointId) const {
    if (!tryPointId(pointId)) {
        return {};
    }
    return m_deps.dependentsOfPoint(pointId);
}

std::vector<ID> GeometryStorage::getDependencies(ID id) const {
    auto it = m_index.find(id);
    if (it == m_index.end() || it->second.type == FigureType::ET_POINT2D) {
        return {};
    }
    const auto& v = m_deps.pointsForFigure(id);
    return {v.begin(), v.end()};
}

ObjectGraph GeometryStorage::buildObjectGraph() const {
    return GeometryGraphBuilder::buildObjectGraph(*this);
}

std::optional<ObjectGraph> GeometryStorage::buildObjectSubgraph(ID id) const {
    return GeometryGraphBuilder::buildObjectSubgraph(*this, id);
}

#ifndef NDEBUG
bool GeometryStorage::validate() const noexcept {
    const std::size_t totalCached =
        m_pointsWithIds.size() + m_linesWithIds.size() + m_circlesWithIds.size() +
        m_ellipsesWithIds.size() + m_arcsWithIds.size() + m_curvesWithIds.size();
    if (m_index.size() != totalCached) {
        return false;
    }
    if (m_index.size() != m_pointWithIdPos.size() + m_lineWithIdPos.size() + m_circleWithIdPos.size() +
                               m_ellipseWithIdPos.size() + m_arcWithIdPos.size() + m_curveWithIdPos.size()) {
        return false;
    }
    for (const auto& [id, ent] : m_index) {
        switch (ent.type) {
            case FigureType::ET_POINT2D:
                if (ent.slot >= m_pointSlots.size() || !m_pointSlots[ent.slot]) {
                    return false;
                }
                if (m_pointSlots[ent.slot].get() != get<Point2D>(id)) {
                    return false;
                }
                break;
            case FigureType::ET_LINE:
                if (ent.slot >= m_lineSlots.size() || !m_lineSlots[ent.slot]) {
                    return false;
                }
                break;
            case FigureType::ET_ELLIPSE:
                if (ent.slot >= m_ellipseSlots.size() || !m_ellipseSlots[ent.slot]) return false;
                break;
            case FigureType::ET_CIRCLE:
                if (ent.slot >= m_circleSlots.size() || !m_circleSlots[ent.slot]) {
                    return false;
                }
                break;
            case FigureType::ET_ARC:
                if (ent.slot >= m_arcSlots.size() || !m_arcSlots[ent.slot]) {
                    return false;
                }
                break;
            case FigureType::ET_CURVE2D:
                if (ent.slot >= m_curveSlots.size() || !m_curveSlots[ent.slot]) return false;
                break;
            default:
                return false;
        }
    }
    for (const auto& r : m_pointsWithIds) {
        if (!contains(r.id) || get<Point2D>(r.id) != r.ptr) {
            return false;
        }
    }
    for (const auto& r : m_linesWithIds) {
        if (!contains(r.id) || get<Line2D>(r.id) != r.ptr) {
            return false;
        }
        const auto& pts = m_deps.pointsForFigure(r.id);
        if (pts.size() != 2) {
            return false;
        }
    }
    for (const auto& r : m_ellipsesWithIds) {
        if (get<Ellipse2D>(r.id) != r.ptr || m_deps.pointsForFigure(r.id).size() != 1) return false;
    }
    for (const auto& r : m_circlesWithIds) {
        if (!contains(r.id) || get<Circle2D>(r.id) != r.ptr) {
            return false;
        }
        if (m_deps.pointsForFigure(r.id).size() != 1) {
            return false;
        }
    }
    for (const auto& r : m_arcsWithIds) {
        if (!contains(r.id) || get<Arc2D>(r.id) != r.ptr) {
            return false;
        }
        if (m_deps.pointsForFigure(r.id).size() != 3) {
            return false;
        }
    }
    for (const auto& r : m_curvesWithIds) {
        if (!contains(r.id) || get<Curve2D>(r.id) != r.ptr ||
            m_deps.pointsForFigure(r.id) != r.ptr->pointIds) return false;
        for (ID pointId : r.ptr->pointIds) {
            if (!get<Point2D>(pointId)) return false;
        }
    }
    return true;
}
#endif

} // namespace OurPaintDCM::Figures
