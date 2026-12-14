#include "space_command/propulsion_engine_controller.hpp"

#include "space_command/simulation_time.hpp"

#include <algorithm>
#include <cmath>

namespace space_command {

bool PropulsionEngineController::prepare_step(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    NodeId engine_node,
    PropulsionEngineStepPlan& plan,
    std::string_view& error) const {
    auto* engine = nodes.get_component<PropulsionEngineComponent>(engine_node);
    auto* control =
        nodes.get_component<PropulsionEngineControlComponent>(engine_node);
    if (engine == nullptr || control == nullptr) {
        error = "Propulsion engine is missing its engine or control component.";
        return false;
    }

    auto* inventory =
        nodes.get_component<PropellantInventoryComponent>(
            engine->propellant_inventory_node);
    auto* thermal =
        nodes.get_component<ThermalStorageComponent>(
            engine->thermal_storage_node);
    auto* load = branches.get_component<ElectricalLoadBranchComponent>(
        engine->electrical_load_branch);
    if (!nodes.contains(engine->propellant_inventory_node) ||
        !nodes.contains(engine->thermal_storage_node) ||
        inventory == nullptr || thermal == nullptr || load == nullptr) {
        error = "Propulsion engine references a missing propellant, thermal, or electrical component.";
        return false;
    }

    if (control->requested_state != EngineRequestedState::stopped &&
        control->requested_state != EngineRequestedState::running) {
        error = "Propulsion engine request is invalid.";
        return false;
    }
    if (control->throttle_percent < 0 || control->throttle_percent > 100 ||
        !std::isfinite(engine->maximum_thrust_newtons) ||
        !std::isfinite(engine->maximum_propellant_flow_kg_per_second) ||
        !std::isfinite(engine->thermal_fraction) ||
        !std::isfinite(engine->condition) ||
        engine->maximum_thrust_newtons <= 0.0 ||
        engine->maximum_propellant_flow_kg_per_second < 0.0 ||
        engine->thermal_fraction < 0.0 || engine->thermal_fraction > 1.0 ||
        engine->condition < 0.0 || engine->condition > 1.0 ||
        !std::isfinite(inventory->mass_kg) ||
        !std::isfinite(inventory->capacity_kg) ||
        !std::isfinite(inventory->specific_energy_j_per_kg) ||
        inventory->mass_kg < 0.0 ||
        inventory->capacity_kg < 0.0 ||
        inventory->mass_kg > inventory->capacity_kg ||
        inventory->specific_energy_j_per_kg <= 0.0 ||
        !std::isfinite(load->requested_power_w) ||
        load->requested_power_w < 0.0) {
        error = "Propulsion engine, propellant, or electrical-load state is invalid.";
        return false;
    }

    plan = {
        engine_node,
        engine->propellant_inventory_node,
        engine->electrical_load_branch,
        control->requested_state,
        control->throttle_percent,
        load->enabled,
        inventory->mass_kg,
        inventory->specific_energy_j_per_kg,
        engine->maximum_thrust_newtons,
        engine->maximum_propellant_flow_kg_per_second,
        engine->thermal_fraction,
        engine->condition};

    load->enabled =
        control->requested_state == EngineRequestedState::running &&
        inventory->mass_kg > 0.0 && engine->condition > 0.0 &&
        load->requested_power_w > 0.0;
    error = {};
    return true;
}

bool PropulsionEngineController::calculate_step(
    const BranchRegistry& branches,
    const PropulsionEngineStepPlan& plan,
    PropulsionEngineStepResult& result,
    std::string_view& error) const {
    const auto* load =
        branches.get_component<ElectricalLoadBranchComponent>(
            plan.electrical_load_branch);
    if (load == nullptr || !std::isfinite(load->requested_power_w) ||
        !std::isfinite(load->consumed_power_w) ||
        load->requested_power_w < 0.0 || load->consumed_power_w < 0.0) {
        error = "Propulsion engine electrical-load result is invalid.";
        return false;
    }

    PropulsionEngineStepResult staged{
        PropulsionEngineState::off, 0.0, 0.0, 0.0};
    if (plan.requested_state == EngineRequestedState::running) {
        if (plan.condition == 0.0) {
            staged.state = PropulsionEngineState::damaged;
        } else if (plan.initial_propellant_mass_kg == 0.0) {
            staged.state = PropulsionEngineState::starved;
        } else {
            const double power_fraction =
                load->requested_power_w > 0.0 && load->enabled
                    ? std::clamp(
                          load->consumed_power_w / load->requested_power_w,
                          0.0,
                          1.0)
                    : 0.0;
            if (power_fraction == 0.0) {
                staged.state = PropulsionEngineState::starting;
            } else {
                staged.state = PropulsionEngineState::running;
                const double throttle_fraction =
                    static_cast<double>(plan.throttle_percent) / 100.0;
                const double desired_propellant_kg =
                    plan.maximum_propellant_flow_kg_per_second *
                    throttle_fraction * plan.condition * power_fraction *
                    static_cast<double>(simulation_step_seconds);
                staged.propellant_consumed_kg =
                    std::min(plan.initial_propellant_mass_kg,
                             desired_propellant_kg);
                const double propellant_fraction =
                    desired_propellant_kg > 0.0
                        ? staged.propellant_consumed_kg /
                              desired_propellant_kg
                        : 1.0;
                staged.thrust_newtons =
                    plan.maximum_thrust_newtons * throttle_fraction *
                    plan.condition * power_fraction * propellant_fraction;
                staged.heat_energy_j =
                    staged.propellant_consumed_kg *
                    plan.specific_energy_j_per_kg * plan.thermal_fraction;
            }
        }
    }

    if (!std::isfinite(staged.propellant_consumed_kg) ||
        !std::isfinite(staged.thrust_newtons) ||
        !std::isfinite(staged.heat_energy_j) ||
        staged.propellant_consumed_kg < 0.0 ||
        staged.propellant_consumed_kg > plan.initial_propellant_mass_kg ||
        staged.thrust_newtons < 0.0 || staged.heat_energy_j < 0.0) {
        error = "Propulsion engine step calculation is invalid.";
        return false;
    }

    result = staged;
    error = {};
    return true;
}

bool PropulsionEngineController::commit_step(
    NodeRegistry& nodes,
    const PropulsionEngineStepPlan& plan,
    const PropulsionEngineStepResult& result,
    std::string_view& error) const {
    auto* engine =
        nodes.get_component<PropulsionEngineComponent>(plan.engine_node);
    const auto* control =
        nodes.get_component<PropulsionEngineControlComponent>(plan.engine_node);
    auto* inventory =
        nodes.get_component<PropellantInventoryComponent>(
            plan.propellant_inventory_node);
    if (engine == nullptr || control == nullptr || inventory == nullptr ||
        control->requested_state != plan.requested_state ||
        control->throttle_percent != plan.throttle_percent ||
        engine->condition != plan.condition ||
        inventory->mass_kg != plan.initial_propellant_mass_kg ||
        !std::isfinite(result.propellant_consumed_kg) ||
        !std::isfinite(result.thrust_newtons) ||
        !std::isfinite(result.heat_energy_j) ||
        result.propellant_consumed_kg < 0.0 ||
        result.propellant_consumed_kg > inventory->mass_kg ||
        result.thrust_newtons < 0.0 || result.heat_energy_j < 0.0) {
        error = "Propulsion engine state changed or became invalid during the step.";
        return false;
    }

    const double remaining_propellant_kg =
        inventory->mass_kg - result.propellant_consumed_kg;
    if (!std::isfinite(remaining_propellant_kg) ||
        remaining_propellant_kg < 0.0) {
        error = "Propulsion step would produce an invalid propellant inventory.";
        return false;
    }

    inventory->mass_kg = remaining_propellant_kg;
    engine->state = result.state;
    engine->thrust_newtons = result.thrust_newtons;
    engine->propellant_consumed_kg = result.propellant_consumed_kg;
    engine->heat_output_w =
        result.heat_energy_j / static_cast<double>(simulation_step_seconds);
    error = {};
    return true;
}

} // namespace space_command
