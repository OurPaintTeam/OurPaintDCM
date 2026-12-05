#include "MLSolverSelection.h"
#include "SolvePipeline.h"
#include <Eigen/SVD>
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <future>
#include <limits>
#include <numeric>
#include <string>
#include <thread>
#ifdef OURPAINTDCM_USE_LAPACKE
#include <lapacke.h>
#endif

namespace OurPaintDCM::System {
extern const unsigned char solverModel[];
extern const std::size_t solverModelSize;
namespace {
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
constexpr double infinity = std::numeric_limits<double>::infinity();

struct Features {
    std::vector<float> nodes;
    std::vector<std::string> nodeTypes;
    std::vector<std::int64_t> sources, destinations;
    std::vector<std::string> edgeTypes;
    std::vector<float> numerical;
    std::int64_t target = 0;

    void edge(std::size_t source, std::size_t destination, const std::string& role) {
        sources.insert(sources.end(), {static_cast<std::int64_t>(source), static_cast<std::int64_t>(destination)});
        destinations.insert(destinations.end(), {static_cast<std::int64_t>(destination), static_cast<std::int64_t>(source)});
        edgeTypes.insert(edgeTypes.end(), {role + ":forward", role + ":reverse"});
    }
};

double signedLog(double value) {
    return std::isfinite(value) ? std::copysign(std::log1p(std::abs(value)), value) : missing;
}

void append(std::vector<float>& output, std::initializer_list<double> values, bool logarithmic = false) {
    for (double value : values) output.push_back(static_cast<float>(logarithmic ? signedLog(value) : value));
}

std::string requirementName(Utils::RequirementType type) {
    using enum Utils::RequirementType;
    switch (type) {
        case ET_POINTLINEDIST: return "pointLineDist";
        case ET_POINTONLINE: return "pointOnLine";
        case ET_POINTPOINTDIST: return "pointPointDist";
        case ET_POINTONPOINT: return "pointOnPoint";
        case ET_LINECIRCLEDIST: return "lineCircleDist";
        case ET_LINEONCIRCLE: return "lineOnCircle";
        case ET_LINEINCIRCLE: return "lineInCircle";
        case ET_LINELINEPARALLEL: return "lineLineParallel";
        case ET_LINELINEPERPENDICULAR: return "lineLinePerpendicular";
        case ET_LINELINEANGLE: return "lineLineAngle";
        case ET_VERTICAL: return "vertical";
        case ET_HORIZONTAL: return "horizontal";
        case ET_ARCCENTERONPERPENDICULAR: return "arcCenterOnPerpendicular";
        case ET_FIXPOINT: return "fixPoint";
        case ET_FIXLINE: return "fixLine";
        case ET_FIXCIRCLE: return "fixCircle";
        case ET_FIXARC: return "fixArc";
        case ET_POINTONCIRCLE: return "pointOnCircle";
        case ET_CIRCLERADIUS: return "circleRadius";
        case ET_CIRCLEDIAMETER: return "circleDiameter";
        case ET_EQUALLENGTH: return "equalLength";
        case ET_EQUALRADIUS: return "equalRadius";
        case ET_POINTATMIDPOINT: return "pointAtMidpoint";
        case ET_SYMMETRICABOUTLINE: return "symmetricAboutLine";
        case ET_SYMMETRICABOUTHORIZONTAL: return "symmetricAboutHorizontal";
        case ET_SYMMETRICABOUTVERTICAL: return "symmetricAboutVertical";
        case ET_SYMMETRICABOUTPOINT: return "symmetricAboutPoint";
        case ET_LINECIRCLETANGENT: return "lineCircleTangent";
        case ET_CIRCLECIRCLETANGENT: return "circleCircleTangent";
        case ET_ARCLINETANGENT: return "arcLineTangent";
        case ET_ARCARCTANGENT: return "arcArcTangent";
        case ET_POINTPOINTHORIZONTALDIST: return "pointPointHorizontalDist";
        case ET_POINTPOINTVERTICALDIST: return "pointPointVerticalDist";
        case ET_POINTONARC: return "pointOnArc";
        case ET_POINTATARCMIDPOINT: return "pointAtArcMidpoint";
        case ET_LINELINEMIDPOINT: return "lineLineMidpoint";
        case ET_ARCARCMIDPOINT: return "arcArcMidpoint";
        case ET_LINEARCMIDPOINT: return "lineArcMidpoint";
        case ET_POINTPOINTHORIZONTAL: return "pointPointHorizontal";
        case ET_POINTPOINTVERTICAL: return "pointPointVertical";
        case ET_POINTCIRCLEDIST: return "pointCircleDist";
        case ET_ARCRADIUS: return "arcRadius";
        case ET_ARCANGLE: return "arcAngle";
        case ET_POINTARCDIST: return "pointArcDist";
        case ET_LINEARCDIST: return "lineArcDist";
    }
    return "unknown";
}

bool isFixed(Utils::RequirementType type) {
    return type == Utils::RequirementType::ET_FIXPOINT || type == Utils::RequirementType::ET_FIXLINE ||
        type == Utils::RequirementType::ET_FIXCIRCLE || type == Utils::RequirementType::ET_FIXARC;
}

bool buildGraph(Features& result, const std::vector<Utils::FigureDescriptor>& figures,
    const std::vector<Utils::RequirementDescriptor>& requirements) {
    using enum Utils::FigureType;
    std::unordered_map<Utils::ID, std::size_t> indices;
    std::unordered_map<Utils::ID, Eigen::Vector2d> points, anchors;
    std::unordered_set<Utils::ID> fixed;
    indices.reserve(figures.size());
    points.reserve(figures.size());
    anchors.reserve(figures.size());
    result.nodes.reserve((figures.size() + requirements.size()) * 11);
    result.nodeTypes.reserve(figures.size() + requirements.size());
    result.numerical.reserve(94);
    std::size_t edges = 0;
    for (const auto& figure : figures) edges += figure.pointIds.size() * 2;
    for (const auto& requirement : requirements) edges += requirement.objectIds.size() * 2;
    result.sources.reserve(edges);
    result.destinations.reserve(edges);
    result.edgeTypes.reserve(edges);
    for (const auto& requirement : requirements)
        if (isFixed(requirement.type)) fixed.insert(requirement.objectIds.begin(), requirement.objectIds.end());
    for (std::size_t i = 0; i < figures.size(); ++i) {
        const auto& figure = figures[i];
        if (figure.type == ET_CURVE2D) return false;
        indices[*figure.id] = i;
        if (figure.type == ET_POINT2D) points[*figure.id] = {figure.coords[0], figure.coords[1]};
        if (fixed.contains(*figure.id)) fixed.insert(figure.pointIds.begin(), figure.pointIds.end());
    }
    if (points.empty()) return false;
    auto selected = requirements.empty() ? points.begin()->first : requirements.back().objectIds.front();
    const auto& selectedFigure = figures[indices.at(selected)];
    if (selectedFigure.type != ET_POINT2D) selected = selectedFigure.pointIds.front();
    result.target = static_cast<std::int64_t>(indices.at(selected));
    auto minimum = points.begin()->second, maximum = minimum;
    for (const auto& [id, point] : points) {
        minimum = minimum.cwiseMin(point);
        maximum = maximum.cwiseMax(point);
    }
    const Eigen::Vector2d origin = (minimum + maximum) / 2;
    const double extent = (maximum - minimum).norm();
    const double scale = extent > 0 ? extent : 1;
    for (const auto& figure : figures) {
        const auto id = *figure.id;
        Eigen::Vector2d position = Eigen::Vector2d::Zero(), delta = position;
        double radius = figure.radius.value_or(missing);
        std::string kind;
        if (figure.type == ET_POINT2D) {
            kind = "point";
            position = points.at(id);
        } else {
            kind = figure.type == ET_LINE ? "line" : figure.type == ET_CIRCLE ? "circle" : "arc";
            if (figure.type == ET_LINE) {
                position = (points.at(figure.pointIds[0]) + points.at(figure.pointIds[1])) / 2;
            } else position = points.at(figure.pointIds.back());
            if (figure.type != ET_CIRCLE)
                delta = points.at(figure.pointIds[1]) - points.at(figure.pointIds[0]);
            if (figure.type == ET_ARC) radius = (points.at(figure.pointIds[0]) - position).norm();
            for (std::size_t i = 0; i < figure.pointIds.size(); ++i) {
                const char* role = figure.type == ET_CIRCLE || i == 2 ? "center" : i == 0 ? "start" : "end";
                result.edge(indices.at(id), indices.at(figure.pointIds[i]), std::string("support:") + role);
            }
        }
        anchors[id] = position;
        result.nodeTypes.push_back("figure:" + kind);
        append(result.nodes, {(position.x() - origin.x()) / scale, (position.y() - origin.y()) / scale,
            delta.x() / scale, delta.y() / scale, delta.norm() / scale, radius / scale,
            missing, missing, double(id == selected), double(fixed.contains(id)), 0});
    }
    for (const auto& requirement : requirements) {
        Eigen::Vector2d position = Eigen::Vector2d::Zero();
        const auto index = result.nodeTypes.size();
        for (std::size_t i = 0; i < requirement.objectIds.size(); ++i) {
            position += anchors.at(requirement.objectIds[i]);
            result.edge(index, indices.at(requirement.objectIds[i]), "argument:" + std::to_string(i));
        }
        position /= static_cast<double>(requirement.objectIds.size());
        result.nodeTypes.push_back("constraint:" + requirementName(requirement.type));
        append(result.nodes, {(position.x() - origin.x()) / scale, (position.y() - origin.y()) / scale,
            missing, missing, missing, missing, signedLog(requirement.param.value_or(missing)),
            signedLog(requirement.weight), 0, double(isFixed(requirement.type)), 0});
    }
    std::vector<std::size_t> degree(result.nodeTypes.size()), parent(degree.size());
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](std::size_t index) {
        while (parent[index] != index) index = parent[index] = parent[parent[index]];
        return index;
    };
    for (std::size_t i = 0; i < result.sources.size(); ++i) {
        ++degree[result.sources[i]];
        parent[root(result.sources[i])] = root(result.destinations[i]);
    }
    std::unordered_set<std::size_t> components;
    for (std::size_t i = 0; i < parent.size(); ++i) components.insert(root(i));
    // Native DCM objects have no importer alias table or auxiliary-figure flags.
    append(result.numerical, {double(figures.size()), double(requirements.size()), double(points.size()),
        double(components.size()), 0, double(fixed.size()), double(result.sources.size()) / degree.size(),
        double(*std::max_element(degree.begin(), degree.end())), double(degree[result.target]), extent}, true);
    return true;
}

void appendSummary(std::vector<float>& output, const Eigen::VectorXd& values) {
    if (values.size() == 0) append(output, {missing, missing, missing});
    else append(output, {values.minCoeff(), values.maxCoeff(), values.mean()}, true);
}

struct MatrixBlock {
    std::vector<Eigen::Index> rows, columns;
};

std::vector<MatrixBlock> independentBlocks(const Eigen::MatrixXd& matrix) {
    const auto rows = matrix.rows(), columns = matrix.cols();
    std::vector<Eigen::Index> parent(rows + columns), blockOf(parent.size(), -1);
    std::vector<bool> active(parent.size());
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](Eigen::Index index) {
        while (parent[index] != index) index = parent[index] = parent[parent[index]];
        return index;
    };
    for (Eigen::Index column = 0; column < columns; ++column) {
        for (Eigen::Index row = 0; row < rows; ++row) {
            if (matrix(row, column) == 0) continue;
            parent[root(row)] = root(rows + column);
            active[row] = active[rows + column] = true;
        }
    }
    std::vector<MatrixBlock> blocks;
    for (Eigen::Index index = 0; index < rows + columns; ++index) {
        if (!active[index]) continue;
        auto& block = blockOf[root(index)];
        if (block == -1) {
            block = static_cast<Eigen::Index>(blocks.size());
            blocks.emplace_back();
        }
        if (index < rows) blocks[block].rows.push_back(index);
        else blocks[block].columns.push_back(index - rows);
    }
    return blocks;
}

Eigen::VectorXd denseSingularValues(const Eigen::MatrixXd& matrix) {
    if (std::min(matrix.rows(), matrix.cols()) < 32)
        return Eigen::JacobiSVD<Eigen::MatrixXd>(matrix).singularValues();
#ifdef OURPAINTDCM_USE_LAPACKE
    if (matrix.rows() <= std::numeric_limits<lapack_int>::max()
        && matrix.cols() <= std::numeric_limits<lapack_int>::max()) {
        Eigen::MatrixXd values = matrix;
        Eigen::VectorXd singular(std::min(matrix.rows(), matrix.cols()));
        if (LAPACKE_dgesdd(LAPACK_COL_MAJOR, 'N', values.rows(), values.cols(), values.data(),
            values.rows(), singular.data(), nullptr, 1, nullptr, 1) == 0) return singular;
    }
#endif
    return Eigen::BDCSVD<Eigen::MatrixXd>(matrix).singularValues();
}

Eigen::VectorXd singularValues(const Eigen::MatrixXd& matrix) {
    const auto size = std::min(matrix.rows(), matrix.cols());
    if (!size) return {};
    if (size < 32) return denseSingularValues(matrix);
    const auto blocks = independentBlocks(matrix);
    if (blocks.size() == 1 && blocks[0].rows.size() == matrix.rows()
        && blocks[0].columns.size() == matrix.cols()) return denseSingularValues(matrix);
    // Independent blocks preserve the spectrum; empty rows/columns contribute zeros.
    Eigen::VectorXd singular = Eigen::VectorXd::Zero(size);
    Eigen::Index offset = 0;
    for (const auto& block : blocks) {
        Eigen::MatrixXd values(block.rows.size(), block.columns.size());
        for (std::size_t column = 0; column < block.columns.size(); ++column)
            for (std::size_t row = 0; row < block.rows.size(); ++row)
                values(row, column) = matrix(block.rows[row], block.columns[column]);
        const auto spectrum = denseSingularValues(values);
        singular.segment(offset, spectrum.size()) = spectrum;
        offset += spectrum.size();
    }
    std::sort(singular.data(), singular.data() + singular.size(), [](double a, double b) { return a > b; });
    return singular;
}

class SpectrumCache {
    Eigen::MatrixXd _matrix;
    Eigen::VectorXd _singular;
public:
    const Eigen::VectorXd& get(const Eigen::MatrixXd& matrix) {
        if (_matrix.rows() != matrix.rows() || _matrix.cols() != matrix.cols()
            || !(_matrix.array() == matrix.array()).all()) {
            _singular = singularValues(matrix);
            _matrix = matrix;
        }
        return _singular;
    }
};

struct MatrixStatistics {
    Eigen::Index rows, columns;
    double nonzeros, norm, gradientNorm;
    Eigen::VectorXd rowNorms, columnNorms;
};

MatrixStatistics matrixStatistics(const Eigen::MatrixXd& jacobian, const Eigen::VectorXd& residual) {
    return {jacobian.rows(), jacobian.cols(), double((jacobian.array() != 0).count()), jacobian.norm(),
        (jacobian.transpose() * residual).norm(), jacobian.rowwise().norm(), jacobian.colwise().norm().transpose()};
}

MatrixStatistics matrixStatistics(const Eigen::SparseMatrix<double>& jacobian, const Eigen::VectorXd& residual) {
    MatrixStatistics result{jacobian.rows(), jacobian.cols(), double(jacobian.nonZeros()), 0, 0,
        Eigen::VectorXd::Zero(jacobian.rows()), Eigen::VectorXd::Zero(jacobian.cols())};
    Eigen::VectorXd gradient = Eigen::VectorXd::Zero(jacobian.cols());
    for (Eigen::Index column = 0; column < jacobian.cols(); ++column) {
        for (Eigen::SparseMatrix<double>::InnerIterator entry(jacobian, column); entry; ++entry) {
            const double square = entry.value() * entry.value();
            result.rowNorms[entry.row()] += square;
            result.columnNorms[column] += square;
            gradient[column] += entry.value() * residual[entry.row()];
        }
    }
    result.norm = std::sqrt(result.columnNorms.sum());
    result.rowNorms = result.rowNorms.cwiseSqrt();
    result.columnNorms = result.columnNorms.cwiseSqrt();
    result.gradientNorm = gradient.norm();
    return result;
}

std::vector<float> numericalSummary(const MatrixStatistics& statistics, const Eigen::VectorXd& residual,
    const Eigen::VectorXd& singular) {
    std::vector<float> output;
    output.reserve(28);
    const auto rows = statistics.rows, columns = statistics.columns;
    const double threshold = std::max({rows, columns, Eigen::Index(1)}) *
        std::numeric_limits<double>::epsilon() * (singular.size() ? singular[0] : 0);
    const auto rank = (singular.array() > threshold).count();
    const double condition = singular.size() && rank == singular.size() ? singular[0] / singular[singular.size() - 1] : infinity;
    const double nonzeroCondition = rank ? singular[0] / singular[rank - 1] : infinity;
    const double nnz = statistics.nonzeros;
    append(output, {double(rank), double(columns - rank), double(rows - rank), nnz, nnz, condition,
        nonzeroCondition, residual.norm(), residual.size() ? residual.cwiseAbs().maxCoeff() : 0,
        statistics.norm, threshold, double(rows), double(columns), double(rows == 0 || columns == 0),
        1, 1, double(std::isinf(condition)), nnz / std::max<double>(rows * columns, 1)}, true);
    appendSummary(output, singular);
    appendSummary(output, statistics.rowNorms);
    appendSummary(output, statistics.columnNorms);
    append(output, {statistics.gradientNorm}, true);
    return output;
}

std::vector<float> numericalSummary(const Eigen::MatrixXd& jacobian, const Eigen::VectorXd& residual,
    const Eigen::VectorXd& singular) {
    return numericalSummary(matrixStatistics(jacobian, residual), residual, singular);
}

struct NumericalSystem {
    Eigen::MatrixXd jacobian;
    Eigen::VectorXd residual;
    Eigen::MatrixXd spectralMatrix;
    Eigen::Index unitSingularValues = 0;
    Eigen::SparseMatrix<double> sparseJacobian;
};

std::vector<float> numericalSummary(const NumericalSystem& system, SpectrumCache& cache) {
    if (!system.sparseJacobian.size())
        return numericalSummary(system.jacobian, system.residual, cache.get(system.jacobian));
    const auto& compact = cache.get(system.spectralMatrix);
    Eigen::VectorXd spectrum(compact.size() + system.unitSingularValues);
    spectrum.head(compact.size()) = compact;
    spectrum.tail(system.unitSingularValues).setOnes();
    std::sort(spectrum.data(), spectrum.data() + spectrum.size(), [](double a, double b) { return a > b; });
    return numericalSummary(matrixStatistics(system.sparseJacobian, system.residual), system.residual, spectrum);
}

void compactAliasSpectrum(NumericalSystem& system, const Eigen::MatrixXd& full,
    const std::vector<VAR>& raw, const std::vector<VAR>& canonical,
    const std::unordered_map<VAR, std::size_t>& columnOf, std::size_t aliases) {
    std::vector<std::size_t> counts(full.cols());
    for (std::size_t i = 0; i < raw.size(); ++i)
        if (raw[i] != canonical[i]) ++counts[columnOf.at(canonical[i])];
    const auto groups = std::count_if(counts.begin(), counts.end(), [](auto count) { return count != 0; });
    system.unitSingularValues = aliases - groups;
    system.spectralMatrix = Eigen::MatrixXd::Zero(full.rows() + groups, full.cols() + groups);
    system.spectralMatrix.topLeftCorner(full.rows(), full.cols()) = full;
    Eigen::Index group = 0;
    for (std::size_t column = 0; column < counts.size(); ++column) {
        if (!counts[column]) continue;
        // Orthogonal alias differences contribute k-1 unit singular values;
        // the normalized alias mean leaves one row [-sqrt(k), 1].
        system.spectralMatrix(full.rows() + group, column) = -std::sqrt(double(counts[column]));
        system.spectralMatrix(full.rows() + group, full.cols() + group) = 1;
        ++group;
    }
}

NumericalSystem expandAliases(const Eigen::MatrixXd& full, const Eigen::VectorXd& residual,
    const std::vector<VAR>& raw, const std::vector<VAR>& canonical,
    const std::unordered_map<VAR, std::size_t>& columnOf, std::size_t aliases) {
    const auto rows = full.rows();
    NumericalSystem result;
    result.residual.resize(rows + aliases);
    result.sparseJacobian.resize(rows + aliases, raw.size());
    std::vector<Eigen::Triplet<double>> entries;
    entries.reserve((full.array() != 0).count() + 2 * aliases);
    result.residual.head(rows) = residual;
    std::unordered_map<VAR, std::size_t> rawColumn;
    rawColumn.reserve(raw.size());
    for (std::size_t column = 0; column < raw.size(); ++column) {
        rawColumn[raw[column]] = column;
        if (!columnOf.contains(raw[column])) continue;
        const auto source = columnOf.at(raw[column]);
        for (Eigen::Index row = 0; row < rows; ++row)
            if (full(row, source) != 0) entries.emplace_back(row, column, full(row, source));
    }
    std::size_t row = rows;
    for (std::size_t column = 0; column < raw.size(); ++column) {
        if (raw[column] == canonical[column]) continue;
        entries.emplace_back(row, column, 1);
        entries.emplace_back(row, rawColumn.at(canonical[column]), -1);
        result.residual[row++] = *raw[column] - *canonical[column];
    }
    result.sparseJacobian.setFromTriplets(entries.begin(), entries.end());
    compactAliasSpectrum(result, full, raw, canonical, columnOf, aliases);
    return result;
}

NumericalSystem reduceSystem(const Eigen::MatrixXd& full, const Eigen::VectorXd& residual,
    const std::vector<VAR>& free, const std::vector<std::size_t>& activeRows,
    const std::unordered_map<VAR, std::size_t>& columnOf) {
    NumericalSystem result{Eigen::MatrixXd(activeRows.size(), free.size()), Eigen::VectorXd(activeRows.size())};
    for (std::size_t i = 0; i < activeRows.size(); ++i) {
        result.residual[i] = residual[activeRows[i]];
        for (std::size_t column = 0; column < free.size(); ++column)
            result.jacobian(i, column) = full(activeRows[i], columnOf.at(free[column]));
    }
    return result;
}

void appendNumericalSystems(std::vector<float>& output, const Eigen::MatrixXd& full,
    const Eigen::VectorXd& residual, const std::optional<NumericalSystem>& expanded,
    const std::optional<NumericalSystem>& reduced) {
    static thread_local std::array<SpectrumCache, 3> caches;
    const auto summarize = [](const NumericalSystem* system, SpectrumCache& cache) {
        const bool large = system && (system->sparseJacobian.size()
            ? std::min(system->spectralMatrix.rows(), system->spectralMatrix.cols())
            : std::min(system->jacobian.rows(), system->jacobian.cols())) >= 64;
        const auto policy = large
            ? std::launch::async : std::launch::deferred;
        return std::async(policy, [system, &cache] {
            return system ? numericalSummary(*system, cache) : std::vector<float>{};
        });
    };
    // A submatrix retaining all nonzeros only removes null singular values.
    const bool sharedSpectrum = reduced && (full.array() != 0).count() == (reduced->jacobian.array() != 0).count();
    auto expandedSummary = summarize(expanded ? &*expanded : nullptr, caches[1]);
    auto reducedSummary = summarize(reduced && !sharedSpectrum ? &*reduced : nullptr, caches[2]);
    const auto& spectrum = caches[0].get(full);
    const auto summary = numericalSummary(full, residual, spectrum);
    const auto add = [&](const auto& values) { output.insert(output.end(), values.begin(), values.end()); };
    add(expanded ? expandedSummary.get() : summary);
    add(summary);
    if (!reduced) add(summary);
    else if (sharedSpectrum) add(numericalSummary(reduced->jacobian, reduced->residual,
        spectrum.head(std::min(reduced->jacobian.rows(), reduced->jacobian.cols()))));
    else add(reducedSummary.get());
}

bool buildNumerical(Features& result, Figures::GeometryStorage& storage,
    const RequirementSystem& system, const std::unordered_map<Utils::ID, Utils::ID>& representatives) {
    const auto view = system.definedLinearizationView();
    if (!view) return false;
    const auto& [cachedResidual, cachedJacobian] = *view;
    const auto variables = system.getAllVars();
    std::vector<VAR> raw, canonical, coordinates;
    std::unordered_map<VAR, std::size_t> columnOf;
    auto points = storage.pointsWithIds();
    auto circles = storage.circlesWithIds();
    raw.reserve(points.size() * 2 + circles.size());
    canonical.reserve(raw.capacity());
    coordinates.reserve(raw.capacity());
    columnOf.reserve(raw.capacity());
    const auto byId = [](const auto& a, const auto& b) { return a.id.id < b.id.id; };
    std::sort(points.begin(), points.end(), byId);
    std::sort(circles.begin(), circles.end(), byId);
    const auto coordinate = [&](VAR value, VAR representative) {
        raw.push_back(value);
        canonical.push_back(representative);
        if (!columnOf.contains(representative)) {
            columnOf[representative] = coordinates.size();
            coordinates.push_back(representative);
        }
    };
    for (const auto& ref : points) {
        auto* point = storage.get<Figures::Point2D>(ref.id);
        auto* representative = storage.get<Figures::Point2D>(representatives.at(ref.id));
        coordinate(point->ptrX(), representative->ptrX());
        coordinate(point->ptrY(), representative->ptrY());
    }
    for (const auto& ref : circles) {
        auto* radius = storage.get<Figures::Circle2D>(ref.id)->ptrRadius();
        coordinate(radius, radius);
    }
    for (auto* variable : variables)
        if (!columnOf.contains(variable)) return false;
    const auto rows = cachedResidual.get().rows_size();
    Eigen::MatrixXd full = Eigen::MatrixXd::Zero(rows, coordinates.size());
    Eigen::VectorXd residual(rows);
    for (std::size_t row = 0; row < rows; ++row) residual[row] = cachedResidual.get()(row, 0);
    const auto& outer = cachedJacobian.get().outerIndexData();
    const auto& inner = cachedJacobian.get().innerIndexData();
    const auto& values = cachedJacobian.get().valueData();
    for (std::size_t column = 0; column < variables.size(); ++column)
        for (auto i = outer[column]; i < outer[column + 1]; ++i)
            full(inner[i], columnOf.at(variables[column])) = values[i];
    const auto aliases = std::count_if(raw.begin(), raw.end(), [&](VAR variable) {
        return !columnOf.contains(variable);
    });
    const std::optional<NumericalSystem> expanded = aliases
        ? std::optional{expandAliases(full, residual, raw, canonical, columnOf, aliases)} : std::nullopt;
    const auto fixed = collectFixedAssignments(system.getFunctions());
    const auto free = collectSolveVariables(system.getFunctions(), fixed, {});
    std::vector<std::size_t> activeRows;
    for (std::size_t i = 0; i < system.getFunctions().size(); ++i) {
        const auto& binding = system.getFunctions()[i];
        if (binding->getWeight() != 0 && !isFixed(binding->getType())) activeRows.push_back(i);
    }
    const bool sameReduced = activeRows.size() == rows && free.size() == coordinates.size();
    // Row/column permutations preserve every summary used by the model.
    const std::optional<NumericalSystem> reduced = sameReduced ? std::nullopt
        : std::optional{reduceSystem(full, residual, free, activeRows, columnOf)};
    appendNumericalSystems(result.numerical, full, residual, expanded, reduced);
    return true;
}

class SolverModel {
    Ort::Env _environment{ORT_LOGGING_LEVEL_WARNING, "OurPaintDCM"};
    Ort::Session _session{nullptr};
    std::unordered_map<std::string, std::int64_t> _types;
    Ort::MemoryInfo _memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

public:
    SolverModel() {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(std::clamp(std::thread::hardware_concurrency() / 2, 1u, 4u));
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_DISABLE_ALL);
        options.AddConfigEntry("session.intra_op.allow_spinning", "1");
        options.AddConfigEntry("session.force_spinning_stop", "1");
        options.AddConfigEntry("session.use_ort_model_bytes_directly", "1");
        options.AddConfigEntry("session.use_ort_model_bytes_for_initializers", "1");
        _session = Ort::Session(_environment, solverModel, solverModelSize, options);
        Ort::AllocatorWithDefaultOptions allocator;
        auto metadata = _session.GetModelMetadata();
        for (const auto& key : metadata.GetCustomMetadataMapKeysAllocated(allocator)) {
            const std::string name = key.get();
            if (name.starts_with("node.") || name.starts_with("edge."))
                _types[name] = std::stoll(metadata.LookupCustomMetadataMapAllocated(key.get(), allocator).get());
        }
    }

    Utils::SolverType predict(Features& features) {
        std::vector<std::int64_t> nodes, edges;
        nodes.reserve(features.nodeTypes.size());
        edges.reserve(features.edgeTypes.size());
        const auto type = [&](const std::string& name) {
            const auto found = _types.find(name);
            return found == _types.end() ? 0 : found->second;
        };
        for (const auto& name : features.nodeTypes) nodes.push_back(type("node." + name));
        for (const auto& name : features.edgeTypes) edges.push_back(type("edge." + name));
        auto edgeIndex = features.sources;
        edgeIndex.insert(edgeIndex.end(), features.destinations.begin(), features.destinations.end());
        const auto tensor = [&](auto& values, std::initializer_list<std::int64_t> shape) {
            using Value = typename std::remove_reference_t<decltype(values)>::value_type;
            return Ort::Value::CreateTensor<Value>(_memory, values.data(), values.size(), shape.begin(), shape.size());
        };
        std::array<std::int64_t, 1> target{features.target};
        const std::int64_t n = nodes.size(), e = edges.size();
        std::array inputs{tensor(features.nodes, {n, 11}), tensor(nodes, {n}), tensor(edgeIndex, {2, e}),
            tensor(edges, {e}), tensor(features.numerical, {1, 94}), tensor(target, {1})};
        const char* names[]{"node_values", "node_types", "edge_index", "edge_types", "numerical", "target"};
        const char* outputs[]{"solver"};
        auto output = _session.Run(Ort::RunOptions{nullptr}, names, inputs.data(), inputs.size(), outputs, 1);
        const auto choice = output[0].GetTensorData<std::int64_t>()[0];
        constexpr std::array solvers{Utils::SolverType::LEVENBERG_MARQUARDT, Utils::SolverType::DOGLEG,
            Utils::SolverType::GAUSS_NEWTON, Utils::SolverType::NEWTON};
        return solvers.at(choice);
    }
};
}

Utils::SolverType selectMLSolver(Figures::GeometryStorage& storage, const RequirementSystem& system,
    std::vector<Utils::FigureDescriptor> figures, const std::vector<Utils::RequirementDescriptor>& requirements,
    const std::unordered_map<Utils::ID, Utils::ID>& representatives) {
    std::sort(figures.begin(), figures.end(), [](const auto& a, const auto& b) { return a.id->id < b.id->id; });
    Features features;
    if (!buildGraph(features, figures, requirements) || !buildNumerical(features, storage, system, representatives))
        return Utils::SolverType::LEVENBERG_MARQUARDT;
    static SolverModel model;
    return model.predict(features);
}

}
