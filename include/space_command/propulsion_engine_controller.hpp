#pragma once

#include "space_command/propulsion_engine.hpp"

#include <string_view>

namespace space_command {

class PropulsionEngineController {
public:
    [[nodiscard]] bool prepare_step(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        NodeId engine_node,
        PropulsionEngineStepPlan& plan,
        std::string_view& error) const;

    [[nodiscard]] bool calculate_step(
        const BranchRegistry& branches,
        const PropulsionEngineStepPlan& plan,
        PropulsionEngineStepResult& result,
        std::string_view& error) const;

    [[nodiscard]] bool commit_step(
        NodeRegistry& nodes,
        const PropulsionEngineStepPlan& plan,
        const PropulsionEngineStepResult& result,
        std::string_view& error) const;
};

} // namespace space_command
