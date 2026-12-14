#include "space_command/simulation_pipeline.hpp"

#include "space_command/simulation_time.hpp"

#include <algorithm>
#include <array>

namespace space_command {
namespace {

bool capture_state(
    const NodeRegistry& nodes,
    const BranchRegistry& branches,
    BranchId generator_branch,
    NodeId propulsion_engine_node,
    SimulationStepReport& report,
    std::string_view& error) {
    const auto* generator =
        branches.get_component<ElectricalGeneratorBranchComponent>(generator_branch);
    const auto* endpoints =
        branches.get_component<BranchEndpointsComponent>(generator_branch);
    const auto* fission =
        branches.get_component<FissionGeneratorComponent>(generator_branch);
    const auto* bus = endpoints == nullptr
                          ? nullptr
                          : nodes.get_component<ElectricalBusComponent>(
                                endpoints->port_b);
    const auto* fuel = fission == nullptr
                           ? nullptr
                           : nodes.get_component<FuelInventoryComponent>(
                                 fission->fuel_inventory_node);
    const auto* reactor = fission == nullptr
                              ? nullptr
                              : nodes.get_component<ThermalStorageComponent>(
                                    fission->thermal_storage_node);
    const bool has_propulsion_engine =
        nodes.contains(propulsion_engine_node);
    const auto* propulsion_engine =
        nodes.get_component<PropulsionEngineComponent>(propulsion_engine_node);
    const auto* engine_control =
        nodes.get_component<PropulsionEngineControlComponent>(
            propulsion_engine_node);
    const auto* propellant =
        propulsion_engine == nullptr
            ? nullptr
            : nodes.get_component<PropellantInventoryComponent>(
                  propulsion_engine->propellant_inventory_node);
    const auto* engine_thermal =
        propulsion_engine == nullptr
            ? nullptr
            : nodes.get_component<ThermalStorageComponent>(
                  propulsion_engine->thermal_storage_node);
    if (generator == nullptr || endpoints == nullptr || bus == nullptr ||
        fuel == nullptr || reactor == nullptr ||
        (has_propulsion_engine &&
         (propulsion_engine == nullptr || engine_control == nullptr ||
          propellant == nullptr || engine_thermal == nullptr))) {
        error = "Cannot report simulation state; required ECS components are missing.";
        return false;
    }

    report.generator_output_power_w = generator->output_power_w;
    report.generator_current_a = generator->current_a;
    report.bus_voltage_volts = bus->solved_voltage_volts;
    report.fuel_mass_kg = fuel->mass_kg;
    report.propellant_mass_kg = 0.0;
    report.propellant_consumed_kg = 0.0;
    report.propulsion_thrust_newtons = 0.0;
    report.propulsion_condition = 0.0;
    report.propulsion_heat_energy_j = 0.0;
    report.propulsion_thermal_energy_j = 0.0;
    report.propulsion_temperature_kelvin = 0.0;
    report.engine_requested_state = EngineRequestedState::stopped;
    report.engine_state = PropulsionEngineState::off;
    report.engine_throttle_percent = 0;
    if (has_propulsion_engine) {
        report.propellant_mass_kg = propellant->mass_kg;
        report.propellant_consumed_kg =
            propulsion_engine->propellant_consumed_kg;
        report.propulsion_thrust_newtons = propulsion_engine->thrust_newtons;
        report.propulsion_condition = propulsion_engine->condition;
        report.propulsion_heat_energy_j =
            propulsion_engine->heat_output_w *
            static_cast<double>(simulation_step_seconds);
        report.propulsion_thermal_energy_j =
            engine_thermal->sensible_energy_j;
        report.propulsion_temperature_kelvin =
            engine_thermal->reference_temperature_kelvin +
            engine_thermal->sensible_energy_j /
                engine_thermal->heat_capacity_j_per_kelvin;
        report.engine_requested_state = engine_control->requested_state;
        report.engine_state = propulsion_engine->state;
        report.engine_throttle_percent = engine_control->throttle_percent;
    }
    report.reactor_thermal_energy_j = reactor->sensible_energy_j;
    report.reactor_temperature_kelvin =
        reactor->reference_temperature_kelvin +
        reactor->sensible_energy_j / reactor->heat_capacity_j_per_kelvin;
    report.reactor_over_temperature = reactor->over_temperature;

    report.load_consumed_power_w = 0.0;
    report.unmet_load_power_w = 0.0;
    report.resistive_loss_power_w = 0.0;
    report.thermal_energy_j = 0.0;
    report.radiator_rejected_energy_j = 0.0;
    report.radiator_thermal_energy_j = 0.0;
    report.radiator_rejection_rate_w = 0.0;
    report.radiator_integrity = 0.0;
    report.radiator_temperature_kelvin = 0.0;
    report.radiator_over_temperature = false;
    report.radiator_deployed = false;
    report.reactor_to_radiator_heat_rate_w = 0.0;
    report.overloaded_branch_count = 0;
    report.undervoltage_bus_count = 0;
    report.overvoltage_bus_count = 0;
    report.over_temperature_component_count =
        static_cast<std::size_t>(reactor->over_temperature);
    if (has_propulsion_engine && engine_thermal->over_temperature) {
        ++report.over_temperature_component_count;
    }

    bool found_radiator = false;
    nodes.for_each_node([&](NodeId node) {
        const auto* storage =
            nodes.get_component<ThermalStorageComponent>(node);
        const auto* radiator =
            nodes.get_component<RadiatorComponent>(node);
        const auto* electrical_bus =
            nodes.get_component<ElectricalBusComponent>(node);
        if (storage != nullptr) {
            report.thermal_energy_j += storage->sensible_energy_j;
            if (storage->over_temperature &&
                node != fission->thermal_storage_node &&
                (!has_propulsion_engine ||
                 node != propulsion_engine->thermal_storage_node)) {
                ++report.over_temperature_component_count;
            }
        }
        if (electrical_bus != nullptr) {
            if (electrical_bus->undervoltage) {
                ++report.undervoltage_bus_count;
            }
            if (electrical_bus->overvoltage) {
                ++report.overvoltage_bus_count;
            }
        }
        if (radiator == nullptr) {
            return;
        }

        if (!found_radiator) {
            report.radiator_integrity = radiator->integrity;
            report.radiator_deployed = radiator->deployed;
        } else {
            report.radiator_integrity =
                std::min(report.radiator_integrity, radiator->integrity);
            report.radiator_deployed =
                report.radiator_deployed && radiator->deployed;
        }
        found_radiator = true;
        report.radiator_rejected_energy_j +=
            radiator->cumulative_rejected_energy_j;
        report.radiator_rejection_rate_w += radiator->rejection_rate_w;
        report.radiator_over_temperature =
            report.radiator_over_temperature || radiator->over_temperature;
        report.radiator_deployed =
            report.radiator_deployed && radiator->deployed;
        if (storage != nullptr) {
            report.radiator_thermal_energy_j += storage->sensible_energy_j;
            const double temperature =
                storage->reference_temperature_kelvin +
                storage->sensible_energy_j /
                    storage->heat_capacity_j_per_kelvin;
            report.radiator_temperature_kelvin =
                std::max(report.radiator_temperature_kelvin, temperature);
        }
        if (radiator->over_temperature) {
            ++report.over_temperature_component_count;
        }
    });
    if (!found_radiator) {
        report.radiator_deployed = false;
    }

    branches.for_each_branch([&](BranchId branch) {
        const auto* load =
            branches.get_component<ElectricalLoadBranchComponent>(branch);
        const auto* resistor =
            branches.get_component<ElectricalResistorBranchComponent>(branch);
        const auto* branch_generator =
            branches.get_component<ElectricalGeneratorBranchComponent>(branch);
        const auto* thermal_path =
            branches.get_component<ThermalPathComponent>(branch);
        const auto* branch_endpoints =
            branches.get_component<BranchEndpointsComponent>(branch);

        if (load != nullptr) {
            report.load_consumed_power_w += load->consumed_power_w;
            report.unmet_load_power_w += load->unmet_power_w;
            if (load->overloaded) {
                ++report.overloaded_branch_count;
            }
        }
        if (resistor != nullptr) {
            report.resistive_loss_power_w += resistor->dissipated_power_w;
            if (resistor->overloaded) {
                ++report.overloaded_branch_count;
            }
        }
        if (branch_generator != nullptr && branch_generator->overloaded) {
            ++report.overloaded_branch_count;
        }
        if (thermal_path != nullptr && branch_endpoints != nullptr) {
            const auto* port_a_radiator =
                nodes.get_component<RadiatorComponent>(branch_endpoints->port_a);
            const auto* port_b_radiator =
                nodes.get_component<RadiatorComponent>(branch_endpoints->port_b);
            if (branch_endpoints->port_a == fission->thermal_storage_node &&
                port_b_radiator != nullptr) {
                report.reactor_to_radiator_heat_rate_w +=
                    thermal_path->heat_transfer_rate_w;
            } else if (branch_endpoints->port_b == fission->thermal_storage_node &&
                       port_a_radiator != nullptr) {
                report.reactor_to_radiator_heat_rate_w -=
                    thermal_path->heat_transfer_rate_w;
            }
        }
    });

    error = {};
    return true;
}

} // namespace

bool SimulationPipeline::step(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    BranchId generator_branch,
    SimulationStepReport& result,
    std::string_view& error) const {
    return step(
        nodes, branches, generator_branch, NodeId{}, result, error);
}

bool SimulationPipeline::step(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    BranchId generator_branch,
    NodeId propulsion_engine_node,
    SimulationStepReport& result,
    std::string_view& error) const {
    FissionStepPlan fission_plan{};
    if (!fission_solver_.prepare_step(
            nodes, branches, generator_branch, fission_plan, error)) {
        return false;
    }

    auto* generator =
        branches.get_component<ElectricalGeneratorBranchComponent>(generator_branch);
    if (generator == nullptr) {
        error = "Fission generator branch lost its electrical component.";
        return false;
    }
    const bool has_propulsion_engine =
        nodes.contains(propulsion_engine_node);
    PropulsionEngineStepPlan engine_plan{};
    if (has_propulsion_engine &&
        !propulsion_engine_controller_.prepare_step(
            nodes, branches, propulsion_engine_node, engine_plan, error)) {
        return false;
    }

    const auto restore_prepared_state = [&]() {
        generator->available_power_w = fission_plan.previous_available_power_w;
        if (has_propulsion_engine) {
            auto* engine_load =
                branches.get_component<ElectricalLoadBranchComponent>(
                    engine_plan.electrical_load_branch);
            if (engine_load != nullptr) {
                engine_load->enabled = engine_plan.previous_load_enabled;
            }
        }
    };
    generator->available_power_w = fission_plan.available_power_w;

    ElectricalNetworkSolveResult electrical_result{};
    if (!electrical_solver_.solve(
            nodes, branches, electrical_result, error)) {
        restore_prepared_state();
        return false;
    }

    FissionEnergyAccounting energy_accounting{};
    if (!fission_solver_.calculate_energy(
            generator->output_power_w, fission_plan, energy_accounting, error)) {
        restore_prepared_state();
        return false;
    }

    PropulsionEngineStepResult engine_result{};
    if (has_propulsion_engine &&
        !propulsion_engine_controller_.calculate_step(
            branches, engine_plan, engine_result, error)) {
        restore_prepared_state();
        return false;
    }

    std::array<ThermalHeatInput, 2> heat_inputs{{
        {fission_plan.thermal_storage_node,
         energy_accounting.waste_heat_energy_j},
        {NodeId{}, 0.0}}};
    if (has_propulsion_engine) {
        const auto* propulsion_engine =
            nodes.get_component<PropulsionEngineComponent>(
                propulsion_engine_node);
        if (propulsion_engine == nullptr) {
            restore_prepared_state();
            error = "Propulsion engine component disappeared during the step.";
            return false;
        }
        heat_inputs[1] = {
            propulsion_engine->thermal_storage_node,
            engine_result.heat_energy_j};
    }
    ThermalNetworkStepResult thermal_result{};
    if (!thermal_solver_.step(
            nodes,
            branches,
            std::span<const ThermalHeatInput>{
                heat_inputs.data(), has_propulsion_engine ? 2U : 1U},
            thermal_result,
            error)) {
        restore_prepared_state();
        return false;
    }

    if (!fission_solver_.commit_fuel(
            nodes, fission_plan, energy_accounting, error)) {
        restore_prepared_state();
        return false;
    }

    if (has_propulsion_engine &&
        !propulsion_engine_controller_.commit_step(
            nodes, engine_plan, engine_result, error)) {
        restore_prepared_state();
        return false;
    }

    SimulationStepReport staged_report{};
    if (!capture_state(
            nodes,
            branches,
            generator_branch,
            propulsion_engine_node,
            staged_report,
            error)) {
        return false;
    }
    staged_report.fuel_consumed_kg = energy_accounting.fuel_consumed_kg;
    staged_report.fission_energy_j = energy_accounting.fission_energy_j;
    staged_report.electrical_energy_j = energy_accounting.electrical_energy_j;
    staged_report.waste_heat_energy_j = energy_accounting.waste_heat_energy_j;
    staged_report.thermal_injected_heat_energy_j =
        thermal_result.injected_heat_energy_j;
    staged_report.propellant_consumed_kg =
        engine_result.propellant_consumed_kg;
    staged_report.propulsion_heat_energy_j = engine_result.heat_energy_j;
    staged_report.rejected_heat_energy_j = thermal_result.rejected_heat_energy_j;
    staged_report.thermal_storage_change_j =
        thermal_result.stored_heat_change_j;
    staged_report.electrical_power_balance_error_w =
        electrical_result.power_balance_error_w;
    staged_report.maximum_kcl_residual_a =
        electrical_result.maximum_kcl_residual_a;
    staged_report.thermal_energy_balance_error_j =
        thermal_result.energy_balance_error_j;
    staged_report.disconnected_bus_count =
        electrical_result.disconnected_bus_count;
    staged_report.damaged_thermal_component_count =
        thermal_result.damaged_component_count;
    result = staged_report;
    error = {};
    return true;
}

bool SimulationPipeline::refresh_report_state(
    const NodeRegistry& nodes,
    const BranchRegistry& branches,
    BranchId generator_branch,
    SimulationStepReport& report,
    std::string_view& error) const {
    return refresh_report_state(
        nodes, branches, generator_branch, NodeId{}, report, error);
}

bool SimulationPipeline::refresh_report_state(
    const NodeRegistry& nodes,
    const BranchRegistry& branches,
    BranchId generator_branch,
    NodeId propulsion_engine_node,
    SimulationStepReport& report,
    std::string_view& error) const {
    return capture_state(
        nodes, branches, generator_branch, propulsion_engine_node, report, error);
}

} // namespace space_command
