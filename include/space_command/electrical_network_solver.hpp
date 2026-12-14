#pragma once

#include "space_command/branch_registry.hpp"

#include <cstddef>
#include <string_view>

namespace space_command {

struct ElectricalNetworkSolveResult {
    double generated_power_w{0.0};
    double consumed_power_w{0.0};
    double resistive_loss_power_w{0.0};
    double unmet_load_power_w{0.0};
    double power_balance_error_w{0.0};
    double maximum_kcl_residual_a{0.0};
    std::size_t overloaded_branch_count{0};
    std::size_t undervoltage_bus_count{0};
    std::size_t overvoltage_bus_count{0};
    std::size_t disconnected_bus_count{0};
};

class ElectricalNetworkSolver {
public:
    [[nodiscard]] bool solve(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        ElectricalNetworkSolveResult& result,
        std::string_view& error) const;
};

} // namespace space_command
