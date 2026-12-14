#pragma once

#include "space_command/branch_registry.hpp"

#include <cstddef>
#include <span>
#include <string_view>

namespace space_command {

/**
 * @brief Heat energy injected into one thermal-storage node for a solver step.
 *
 * @p energy_j is a finite, non-negative quantity in joules. The node must be
 * live and have a ThermalStorageComponent.
 */
struct ThermalHeatInput {
    NodeId node;
    double energy_j;
};

/**
 * @brief Results for one thermal-network step.
 *
 * Energy fields are in joules and temperatures are in kelvin.
 * @p stored_heat_change_j is final minus initial total sensible energy;
 * @p energy_balance_error_j is injected minus rejected minus stored change.
 * Component counts include thermal-storage and radiator components.
 */
struct ThermalNetworkStepResult {
    double injected_heat_energy_j{0.0};
    double rejected_heat_energy_j{0.0};
    double stored_heat_change_j{0.0};
    double energy_balance_error_j{0.0};
    double maximum_temperature_kelvin{0.0};
    std::size_t over_temperature_component_count{0};
    std::size_t damaged_component_count{0};
};

/**
 * @brief Advances all thermal storage and thermal paths by one fixed step.
 *
 * The duration is simulation_step_seconds (currently one second). Heat inputs
 * are applied before path transfer and radiator rejection; the solver then
 * checks the energy balance
 * `injected = rejected + stored change` within a relative tolerance of 1e-8,
 * scaled by the largest of 1 J, injected energy, rejected energy, and the
 * absolute stored-energy change.
 *
 * A false return leaves node and branch components and the output result
 * unchanged; @p error contains the failure reason. On success, the result is
 * committed and @p error is cleared. Invalid component state, invalid heat
 * inputs, missing thermal storage on a heat-input/path/radiator node, stale
 * branch endpoints, numerical overflow, or a failed balance check cause
 * failure.
 */
class ThermalNetworkSolver {
public:
    /**
     * @brief Steps the network with heat injected at one node.
     * @param nodes Registry whose thermal components are stepped.
     * @param branches Registry providing thermal paths; every live branch
     * endpoint must reference a live node.
     * @param heat_source_node Live node with thermal storage.
     * @param heat_input_energy_j Energy in joules; must be finite and
     * non-negative.
     * @param result Receives the step result only on success.
     * @param error Receives a diagnostic on failure and is cleared on success.
     * @return true if the thermal step commits; false if validation,
     * calculation, or energy-balance checking fails.
     */
    [[nodiscard]] bool step(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        NodeId heat_source_node,
        double heat_input_energy_j,
        ThermalNetworkStepResult& result,
        std::string_view& error) const;

    /**
     * @brief Steps the network with simultaneous heat inputs at multiple nodes.
     *
     * Every input must reference a live node with thermal storage and contain
     * finite, non-negative energy in joules. All thermal-storage nodes and
     * thermal-path branches in the registries participate in the step.
     * @param nodes Registry whose thermal components are stepped.
     * @param branches Registry providing thermal paths; every live branch
     * endpoint must reference a live node.
     * @param heat_inputs Heat-energy inputs applied during this step.
     * @param result Receives the step result only on success.
     * @param error Receives a diagnostic on failure and is cleared on success.
     * @return true if the thermal step commits; false if validation,
     * calculation, or energy-balance checking fails.
     */
    [[nodiscard]] bool step(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        std::span<const ThermalHeatInput> heat_inputs,
        ThermalNetworkStepResult& result,
        std::string_view& error) const;
};

} // namespace space_command
