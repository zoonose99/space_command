#pragma once

#include "space_command/electrical_network_solver.hpp"
#include "space_command/fission_solver.hpp"
#include "space_command/propulsion_engine_controller.hpp"
#include "space_command/thermal_network_solver.hpp"

#include <cstddef>
#include <string_view>

namespace space_command {

/**
 * @brief Telemetry produced by one successful fixed-duration simulation step.
 *
 * Power is in watts, current in amperes, voltage in volts, energy in joules,
 * temperature in kelvin, and mass in kilograms. Fields named with
 * @c _percent use percent; condition and integrity fields are fractions.
 * Most fields describe the completed step or its resulting state;
 * radiator_rejected_energy_j is cumulative, while rejected_heat_energy_j is
 * the energy rejected during this step. Ship gameplay fields (hull, life
 * support, sensors, weapons, repair materials, and contacts) are populated by
 * Ship::telemetry() from their current ECS components.
 */
struct SimulationStepReport {
    double generator_output_power_w{0.0};
    double load_consumed_power_w{0.0};
    double fuel_consumed_kg{0.0};
    double fuel_mass_kg{0.0};
    double propellant_consumed_kg{0.0};
    double propellant_mass_kg{0.0};
    double propulsion_thrust_newtons{0.0};
    double propulsion_condition{0.0};
    double propulsion_heat_energy_j{0.0};
    double propulsion_thermal_energy_j{0.0};
    double propulsion_temperature_kelvin{0.0};
    double fission_energy_j{0.0};
    double electrical_energy_j{0.0};
    double waste_heat_energy_j{0.0};
    double thermal_injected_heat_energy_j{0.0};
    double rejected_heat_energy_j{0.0};
    double radiator_rejected_energy_j{0.0};
    double thermal_storage_change_j{0.0};
    double thermal_energy_j{0.0};
    double reactor_thermal_energy_j{0.0};
    double radiator_thermal_energy_j{0.0};
    double generator_current_a{0.0};
    double bus_voltage_volts{0.0};
    double unmet_load_power_w{0.0};
    double resistive_loss_power_w{0.0};
    double electrical_power_balance_error_w{0.0};
    double maximum_kcl_residual_a{0.0};
    double thermal_energy_balance_error_j{0.0};
    std::size_t overloaded_branch_count{0};
    std::size_t undervoltage_bus_count{0};
    std::size_t overvoltage_bus_count{0};
    std::size_t disconnected_bus_count{0};
    std::size_t over_temperature_component_count{0};
    std::size_t damaged_thermal_component_count{0};
    double reactor_temperature_kelvin{0.0};
    double radiator_temperature_kelvin{0.0};
    double radiator_integrity{0.0};
    double radiator_rejection_rate_w{0.0};
    double reactor_to_radiator_heat_rate_w{0.0};
    double hull_integrity_percent{0.0};
    int repair_material_units{0};
    double life_support_environment_percent{0.0};
    double crew_health_percent{0.0};
    double weapon_charge_percent{0.0};
    int secondary_power_megawatts{0};
    std::size_t detected_target_count{0};
    bool reactor_over_temperature{false};
    bool radiator_over_temperature{false};
    bool radiator_deployed{false};
    bool sensors_operational{false};
    EngineRequestedState engine_requested_state{EngineRequestedState::stopped};
    PropulsionEngineState engine_state{PropulsionEngineState::off};
    int engine_throttle_percent{0};
};

/**
 * @brief Coordinates one fixed-duration ship simulation step.
 *
 * The step order is: prepare fission availability; prepare the optional
 * propulsion load; solve the electrical network; calculate fission and
 * propulsion results; solve thermal inputs from fission waste heat and
 * propulsion heat; commit fuel and propulsion state; then capture telemetry.
 * Each completed step advances by simulation_step_seconds.
 *
 * A false return leaves the caller's report unchanged and sets @p error.
 * The pipeline is not transactional: it restores prepared generator/load
 * settings on several failure paths, but does not guarantee rollback of
 * electrical-solver writes or domain state already committed by an earlier
 * stage. Treat the simulation state as potentially changed after failure.
 * On success, the report is replaced and @p error is cleared.
 */
class SimulationPipeline {
public:
    /**
     * @brief Advances a step without a propulsion engine.
     * @param nodes Mutable simulation entity/component registry.
     * @param branches Mutable branch/component registry.
     * @param generator_branch Live fission generator branch used for this step.
     * @param result Receives telemetry only if every stage succeeds.
     * @param error Receives the failed stage's diagnostic or is cleared on
     * success.
     * @return true if the step completes; false if a stage fails.
     */
    [[nodiscard]] bool step(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        BranchId generator_branch,
        SimulationStepReport& result,
        std::string_view& error) const;

    /**
     * @brief Advances a step, including propulsion when its node is live.
     *
     * A non-live @p propulsion_engine_node is treated as no propulsion engine.
     * Missing or invalid components required by an active stage cause failure.
     * @param nodes Mutable simulation entity/component registry.
     * @param branches Mutable branch/component registry.
     * @param generator_branch Live fission generator branch used for this step.
     * @param propulsion_engine_node Optional propulsion engine node.
     * @param result Receives telemetry only if every stage succeeds.
     * @param error Receives the failed stage's diagnostic or is cleared on
     * success.
     * @return true if the step completes; false if a stage fails.
     */
    [[nodiscard]] bool step(
        NodeRegistry& nodes,
        BranchRegistry& branches,
        BranchId generator_branch,
        NodeId propulsion_engine_node,
        SimulationStepReport& result,
        std::string_view& error) const;

    /**
     * @brief Captures current state without advancing simulation time.
     *
     * On success, replaces @p report and clears @p error. If required
     * components are missing, returns false with a diagnostic.
     * @param nodes Entity/component registry to inspect.
     * @param branches Branch/component registry to inspect.
     * @param generator_branch Live fission generator branch to report.
     * @param report Receives captured telemetry on success.
     * @param error Receives a diagnostic on failure and is cleared on success.
     * @return true if all required report components are available.
     */
    [[nodiscard]] bool refresh_report_state(
        const NodeRegistry& nodes,
        const BranchRegistry& branches,
        BranchId generator_branch,
        SimulationStepReport& report,
        std::string_view& error) const;

    /**
     * @brief Captures current state, including propulsion when its node is live.
     * @param nodes Entity/component registry to inspect.
     * @param branches Branch/component registry to inspect.
     * @param generator_branch Live fission generator branch to report.
     * @param propulsion_engine_node Optional propulsion engine node.
     * @param report Receives captured telemetry on success.
     * @param error Receives a diagnostic on failure and is cleared on success.
     * @return true if all required report components are available.
     */
    [[nodiscard]] bool refresh_report_state(
        const NodeRegistry& nodes,
        const BranchRegistry& branches,
        BranchId generator_branch,
        NodeId propulsion_engine_node,
        SimulationStepReport& report,
        std::string_view& error) const;

private:
    FissionSolver fission_solver_;
    PropulsionEngineController propulsion_engine_controller_;
    ElectricalNetworkSolver electrical_solver_;
    ThermalNetworkSolver thermal_solver_;
};

} // namespace space_command
