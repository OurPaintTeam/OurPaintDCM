#include "MLSolverSelection.h"
#include "SolvePipeline.h"
#include <Eigen/SVD>
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <string>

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

void appendNumerical(std::vector<float>& output, const Eigen::MatrixXd& jacobian, const Eigen::VectorXd& residual) {
    const auto rows = jacobian.rows(), columns = jacobian.cols();
    Eigen::VectorXd singular;
    if (rows && columns) singular = Eigen::JacobiSVD<Eigen::MatrixXd>(jacobian).singularValues();
    const double threshold = std::max({rows, columns, Eigen::Index(1)}) *
        std::numeric_limits<double>::epsilon() * (singular.size() ? singular[0] : 0);
    const auto rank = (singular.array() > threshold).count();
    const double condition = singular.size() && rank == singular.size() ? singular[0] / singular[singular.size() - 1] : infinity;
    const double nonzeroCondition = rank ? singular[0] / singular[rank - 1] : infinity;
    const double nnz = (jacobian.array() != 0).count();
    append(output, {double(rank), double(columns - rank), double(rows - rank), nnz, nnz, condition,
        nonzeroCondition, residual.norm(), residual.size() ? residual.cwiseAbs().maxCoeff() : 0,
        jacobian.norm(), threshold, double(rows), double(columns), double(rows == 0 || columns == 0),
        1, 1, double(std::isinf(condition)), nnz / std::max<double>(rows * columns, 1)}, true);
    appendSummary(output, singular);
    appendSummary(output, jacobian.rowwise().norm());
    appendSummary(output, jacobian.colwise().norm().transpose());
    append(output, {(jacobian.transpose() * residual).norm()}, true);
}

bool buildNumerical(Features& result, Figures::GeometryStorage& storage,
    const RequirementSystem& system, const std::unordered_map<Utils::ID, Utils::ID>& representatives) {
    const auto snapshot = system.linearizeConstraints();
    if (!snapshot.defined) return false;
    std::vector<VAR> raw, canonical, coordinates;
    std::unordered_map<VAR, std::size_t> columnOf;
    auto points = storage.pointsWithIds();
    auto circles = storage.circlesWithIds();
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
    for (auto* variable : snapshot.variables)
        if (!columnOf.contains(variable)) return false;
    const auto rows = snapshot.residuals.rows_size();
    Eigen::MatrixXd full = Eigen::MatrixXd::Zero(rows, coordinates.size());
    Eigen::VectorXd residual(rows);
    for (std::size_t row = 0; row < rows; ++row) residual[row] = snapshot.residuals(row, 0);
    const auto& outer = snapshot.jacobian.outerIndexData();
    const auto& inner = snapshot.jacobian.innerIndexData();
    const auto& values = snapshot.jacobian.valueData();
    for (std::size_t column = 0; column < snapshot.variables.size(); ++column)
        for (auto i = outer[column]; i < outer[column + 1]; ++i)
            full(inner[i], columnOf.at(snapshot.variables[column])) = values[i];
    const auto aliases = std::count_if(raw.begin(), raw.end(), [&](VAR variable) {
        return !columnOf.contains(variable);
    });
    Eigen::MatrixXd expanded = Eigen::MatrixXd::Zero(rows + aliases, raw.size());
    Eigen::VectorXd expandedResidual(rows + aliases);
    expandedResidual.head(rows) = residual;
    std::unordered_map<VAR, std::size_t> rawColumn;
    for (std::size_t column = 0; column < raw.size(); ++column) {
        rawColumn[raw[column]] = column;
        if (columnOf.contains(raw[column])) expanded.col(column).head(rows) = full.col(columnOf.at(raw[column]));
    }
    std::size_t row = rows;
    for (std::size_t column = 0; column < raw.size(); ++column) {
        if (raw[column] == canonical[column]) continue;
        expanded(row, column) = 1;
        expanded(row, rawColumn.at(canonical[column])) = -1;
        expandedResidual[row++] = *raw[column] - *canonical[column];
    }
    const auto fixed = collectFixedAssignments(system.getFunctions());
    const auto free = collectSolveVariables(system.getFunctions(), fixed, {});
    std::vector<std::size_t> activeRows;
    for (std::size_t i = 0; i < system.getFunctions().size(); ++i) {
        const auto& binding = system.getFunctions()[i];
        if (binding->getWeight() != 0 && !isFixed(binding->getType())) activeRows.push_back(i);
    }
    Eigen::MatrixXd reduced(activeRows.size(), free.size());
    Eigen::VectorXd reducedResidual(activeRows.size());
    for (std::size_t i = 0; i < activeRows.size(); ++i) {
        reducedResidual[i] = residual[activeRows[i]];
        for (std::size_t column = 0; column < free.size(); ++column)
            reduced(i, column) = full(activeRows[i], columnOf.at(free[column]));
    }
    appendNumerical(result.numerical, expanded, expandedResidual);
    appendNumerical(result.numerical, full, residual);
    appendNumerical(result.numerical, reduced, reducedResidual);
    return true;
}

class SolverModel {
    Ort::Env _environment{ORT_LOGGING_LEVEL_WARNING, "OurPaintDCM"};
    Ort::Session _session{nullptr};
    std::unordered_map<std::string, std::int64_t> _types;

public:
    SolverModel() {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(1);
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_DISABLE_ALL);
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
        for (const auto& name : features.nodeTypes) nodes.push_back(_types.contains("node." + name) ? _types.at("node." + name) : 0);
        for (const auto& name : features.edgeTypes) edges.push_back(_types.contains("edge." + name) ? _types.at("edge." + name) : 0);
        auto edgeIndex = features.sources;
        edgeIndex.insert(edgeIndex.end(), features.destinations.begin(), features.destinations.end());
        auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        const auto tensor = [&](auto& values, std::initializer_list<std::int64_t> shape) {
            using Value = typename std::remove_reference_t<decltype(values)>::value_type;
            return Ort::Value::CreateTensor<Value>(memory, values.data(), values.size(), shape.begin(), shape.size());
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
