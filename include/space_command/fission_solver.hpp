#pragma once

#include "space_command/branch_registry.hpp"

#include <string_view>

namespace space_command {

struct FissionStepPlan {
    NodeId fuel_inventory_node;
    NodeId thermal_storage_node;
    double previous_available_power_w;
    double available_power_w;
    double fuel_mass_kg;
    double fuel_specific_energy_j_per_kg;
    double electrical_efficiency;
};

struct FissionEnergyAccounting {
    double generated_power_w;
    double fuel_consumed_kg;
    double fission_energy_j;
    double electrical_energy_j;
    double waste_heat_energy_j;
};

class FissionSolver {
public:
    [[nodiscard]] bool prepare_step(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        BranchId generator_branch,
        FissionStepPlan& plan,
        std::string_view& error) const;

    [[nodiscard]] bool calculate_energy(
        double generated_power_w,
        const FissionStepPlan& plan,
        FissionEnergyAccounting& accounting,
        std::string_view& error) const;

    [[nodiscard]] bool commit_fuel(
        NodeRegistry& nodes,
        const FissionStepPlan& plan,
        const FissionEnergyAccounting& accounting,
        std::string_view& error) const;
};

} // namespace space_command
