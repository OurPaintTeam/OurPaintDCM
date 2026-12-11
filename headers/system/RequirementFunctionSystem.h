#ifndef OURPAINTDCM_HEADERS_SYSTEM_REQUIREMENTFUNCTIONSYSTEM_H
#define OURPAINTDCM_HEADERS_SYSTEM_REQUIREMENTFUNCTIONSYSTEM_H

#include "RequirementFunction.h"
#include "ConstraintLinearization.h"
#include "ConstraintCompatibilityDiagnosis.h"
#include "tasks/matrix/SparseLSMTask.h"
#include <vector>
#include <unordered_set>

namespace OurPaintDCM::System {
class RequirementFunctionSystem {
    std::vector<std::shared_ptr<Function::RequirementFunction>> _functions;
    std::vector<VAR> _allVars;
    std::unordered_set<VAR> _allVarSet;
    std::size_t _clearGeneration = 0;
    std::vector<std::shared_ptr<Function::RequirementFunction>> _assignmentFunctions;
    void indexFunction(const std::shared_ptr<Function::RequirementFunction>& function);
    mutable std::vector<std::unique_ptr<Variable>> _variables;
    mutable std::unique_ptr<SparseLSMTask> _task;
    const SparseLSMTask& task() const;
public:
    struct Diagnosis {
        Utils::SystemStatus status;
        std::size_t variableCount;
        std::size_t constraintCount;
        std::optional<std::size_t> rank;
        std::optional<std::size_t> degreesOfFreedom;
    };

    RequirementFunctionSystem() = default;
    virtual ~RequirementFunctionSystem() = default;
    RequirementFunctionSystem(RequirementFunctionSystem&&) = default;
    RequirementFunctionSystem& operator=(RequirementFunctionSystem&&) = default;
    void addFunction(std::shared_ptr<Function::RequirementFunction> function);
    void updateJ() { task().jacobianRef(); }
    Eigen::SparseMatrix<double> J() const { return task().J(); }
    Eigen::SparseMatrix<double> JTJ() const { return task().JTJ(); }
    Eigen::VectorXd residuals() const { return task().residualVector(); }
    // Native weighted J/F and equation origins from the existing cache; never solves or assigns geometry.
    // Includes bound coordinates rather than unused geometry in a RequirementSystem scope.
    ConstraintLinearization linearizeConstraints() const;
    ConstraintCompatibilityDiagnosis diagnoseCompatibility(const ConstraintDiagnosticOptions& options = {}) const;
    std::vector<VAR> getAllVars() const { return _allVars; }
    Utils::SystemStatus diagnose() const { return diagnoseDetailed().status; }
    virtual Diagnosis diagnoseDetailed() const;
    const auto& getFunctions() const { return _functions; }
    void clear() { ++_clearGeneration; _task.reset(); _variables.clear(); _allVars.clear(); _allVarSet.clear(); _assignmentFunctions.clear(); _functions.clear(); }
protected:
    std::size_t clearGeneration() const noexcept { return _clearGeneration; }
    void insertFunctions(std::size_t position,
        std::vector<std::shared_ptr<Function::RequirementFunction>> functions);
    const auto& assignmentFunctions() const { return _assignmentFunctions; }
    Diagnosis diagnoseWithVariables(const std::vector<VAR>& coordinates) const;
};
}

#endif
