#pragma once

#include "space_command/branch_registry.hpp"

#include <cstdint>

namespace space_command {

enum class EngineRequestedState : std::uint8_t {
    stopped,
    running
};

enum class PropulsionEngineState : std::uint8_t {
    off,
    starting,
    running,
    starved,
    damaged
};

struct PropellantInventoryComponent {
    double mass_kg;
    double capacity_kg;
    double specific_energy_j_per_kg;
};

struct PropulsionEngineControlComponent {
    EngineRequestedState requested_state;
    int throttle_percent;
};

struct PropulsionEngineComponent {
    BranchId electrical_load_branch;
    NodeId propellant_inventory_node;
    NodeId thermal_storage_node;
    double maximum_thrust_newtons;
    double maximum_propellant_flow_kg_per_second;
    double thermal_fraction;
    PropulsionEngineState state;
    double condition;
    double thrust_newtons;
    double propellant_consumed_kg;
    double heat_output_w;
};

struct PropulsionEngineStepPlan {
    NodeId engine_node;
    NodeId propellant_inventory_node;
    BranchId electrical_load_branch;
    EngineRequestedState requested_state;
    int throttle_percent;
    bool previous_load_enabled;
    double initial_propellant_mass_kg;
    double specific_energy_j_per_kg;
    double maximum_thrust_newtons;
    double maximum_propellant_flow_kg_per_second;
    double thermal_fraction;
    double condition;
};

struct PropulsionEngineStepResult {
    PropulsionEngineState state;
    double propellant_consumed_kg;
    double thrust_newtons;
    double heat_energy_j;
};

struct PropulsionEngineTelemetry {
    EngineRequestedState requested_state;
    PropulsionEngineState state;
    int throttle_percent;
    double thrust_newtons;
    double condition;
    double propellant_mass_kg;
    double propellant_consumed_kg;
    double heat_energy_j;
    double thermal_energy_j;
    double temperature_kelvin;
};

} // namespace space_command
