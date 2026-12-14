#include "space_command/fission_solver.hpp"

#include "space_command/electrical_rules.hpp"
#include "space_command/simulation_time.hpp"

#include <algorithm>
#include <cmath>

namespace space_command {

bool FissionSolver::prepare_step(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    BranchId generator_branch,
    FissionStepPlan& plan,
    std::string_view& error) const {
    if (!branches.contains(generator_branch)) {
        error = "Fission generator branch ID is invalid.";
        return false;
    }

    const auto* generator =
        branches.get_component<ElectricalGeneratorBranchComponent>(generator_branch);
    const auto* fission =
        branches.get_component<FissionGeneratorComponent>(generator_branch);
    const auto* endpoints =
        branches.get_component<BranchEndpointsComponent>(generator_branch);
    if (generator == nullptr || fission == nullptr || endpoints == nullptr) {
        error = "Branch is missing required fission-generator components.";
        return false;
    }
    if (!is_valid_electrical_generator(*generator)) {
        error = "Electrical generator power state is invalid.";
        return false;
    }
    if (!std::isfinite(fission->electrical_efficiency) ||
        fission->electrical_efficiency <= 0.0 ||
        fission->electrical_efficiency > 1.0 ||
        !std::isfinite(fission->maximum_fission_power_w) ||
        fission->maximum_fission_power_w <= 0.0) {
        error = "Fission generator efficiency or thermal rating is invalid.";
        return false;
    }

    const auto* bus = nodes.get_component<ElectricalBusComponent>(endpoints->port_b);
    if (!is_fixed_electrical_ground(nodes, endpoints->port_a) || bus == nullptr ||
        !is_valid_electrical_bus(*bus)) {
        error = "Fission generator must connect fixed 0 V ground to an electrical bus.";
        return false;
    }
    if (!nodes.contains(fission->fuel_inventory_node) ||
        !nodes.contains(fission->thermal_storage_node)) {
        error = "Fission fuel or thermal-storage node is invalid.";
        return false;
    }

    const auto* fuel =
        nodes.get_component<FuelInventoryComponent>(fission->fuel_inventory_node);
    const auto* thermal =
        nodes.get_component<ThermalStorageComponent>(fission->thermal_storage_node);
    if (fuel == nullptr || thermal == nullptr) {
        error = "Fission generator requires fuel inventory and thermal storage components.";
        return false;
    }
    if (!std::isfinite(fuel->mass_kg) || !std::isfinite(fuel->capacity_kg) ||
        !std::isfinite(fuel->specific_energy_j_per_kg) || fuel->mass_kg < 0.0 ||
        fuel->capacity_kg < 0.0 || fuel->mass_kg > fuel->capacity_kg ||
        fuel->specific_energy_j_per_kg <= 0.0 ||
        !std::isfinite(thermal->sensible_energy_j) ||
        !std::isfinite(thermal->heat_capacity_j_per_kelvin) ||
        !std::isfinite(thermal->reference_temperature_kelvin) ||
        thermal->heat_capacity_j_per_kelvin <= 0.0) {
        error = "Fission fuel inventory or thermal storage state is invalid.";
        return false;
    }

    const double current_temperature_kelvin =
        thermal->reference_temperature_kelvin +
        thermal->sensible_energy_j / thermal->heat_capacity_j_per_kelvin;
    const double available_fission_energy_j =
        fuel->mass_kg * fuel->specific_energy_j_per_kg;
    if (!std::isfinite(current_temperature_kelvin) ||
        current_temperature_kelvin < 0.0 ||
        !std::isfinite(available_fission_energy_j)) {
        error = "Fission energy or reactor temperature is outside the valid range.";
        return false;
    }

    bool another_active_generator = false;
    branches.for_each_branch([&](BranchId branch) {
        if (branch == generator_branch) {
            return;
        }
        const auto* other_generator =
            branches.get_component<ElectricalGeneratorBranchComponent>(branch);
        if (other_generator != nullptr && other_generator->available_power_w > 0.0) {
            another_active_generator = true;
        }
    });
    if (another_active_generator) {
        error = "Fission stepping currently supports one active energy source.";
        return false;
    }

    const double step_seconds = static_cast<double>(simulation_step_seconds);
    const double ramp_limit_w =
        generator->output_power_w + generator->ramp_rate_w_per_second * step_seconds;
    const double fuel_power_limit_w =
        available_fission_energy_j * fission->electrical_efficiency / step_seconds;
    const double thermal_power_limit_w =
        fission->maximum_fission_power_w * fission->electrical_efficiency;
    if (!std::isfinite(ramp_limit_w) || !std::isfinite(fuel_power_limit_w) ||
        !std::isfinite(thermal_power_limit_w)) {
        error = "Fission power limit overflow.";
        return false;
    }

    double available_power_w = std::min(
        {generator->setpoint_power_w,
         generator->rated_power_w,
         ramp_limit_w,
         fuel_power_limit_w,
         thermal_power_limit_w});
    if (available_power_w > 0.0 &&
        available_power_w == fuel_power_limit_w) {
        available_power_w *= 1.0 - 1.0e-12;
    }

    plan = {
        fission->fuel_inventory_node,
        fission->thermal_storage_node,
        generator->available_power_w,
        available_power_w,
        fuel->mass_kg,
        fuel->specific_energy_j_per_kg,
        fission->electrical_efficiency};
    error = {};
    return true;
}

bool FissionSolver::calculate_energy(
    double generated_power_w,
    const FissionStepPlan& plan,
    FissionEnergyAccounting& accounting,
    std::string_view& error) const {
    if (!std::isfinite(generated_power_w) || generated_power_w < 0.0 ||
        !std::isfinite(plan.available_power_w) ||
        plan.available_power_w < 0.0 ||
        generated_power_w >
            plan.available_power_w * (1.0 + 1.0e-8) ||
        !std::isfinite(plan.electrical_efficiency) ||
        plan.electrical_efficiency <= 0.0 ||
        plan.electrical_efficiency > 1.0 ||
        !std::isfinite(plan.fuel_specific_energy_j_per_kg) ||
        plan.fuel_specific_energy_j_per_kg <= 0.0 ||
        !std::isfinite(plan.fuel_mass_kg) || plan.fuel_mass_kg < 0.0) {
        error = "Electrical solution exceeded available fission power or fuel.";
        return false;
    }

    const double electrical_energy_j =
        generated_power_w * static_cast<double>(simulation_step_seconds);
    const double fission_energy_j =
        electrical_energy_j / plan.electrical_efficiency;
    const double fuel_consumed_kg =
        fission_energy_j / plan.fuel_specific_energy_j_per_kg;
    const double waste_heat_energy_j =
        fission_energy_j - electrical_energy_j;
    if (!std::isfinite(electrical_energy_j) ||
        !std::isfinite(fission_energy_j) ||
        !std::isfinite(fuel_consumed_kg) ||
        !std::isfinite(waste_heat_energy_j) ||
        fuel_consumed_kg < 0.0 || fuel_consumed_kg > plan.fuel_mass_kg ||
        waste_heat_energy_j < 0.0) {
        error = "Fission energy accounting is invalid.";
        return false;
    }

    accounting = {
        generated_power_w,
        fuel_consumed_kg,
        fission_energy_j,
        electrical_energy_j,
        waste_heat_energy_j};
    error = {};
    return true;
}

bool FissionSolver::commit_fuel(
    NodeRegistry& nodes,
    const FissionStepPlan& plan,
    const FissionEnergyAccounting& accounting,
    std::string_view& error) const {
    auto* fuel =
        nodes.get_component<FuelInventoryComponent>(plan.fuel_inventory_node);
    if (fuel == nullptr || fuel->mass_kg != plan.fuel_mass_kg ||
        !std::isfinite(fuel->mass_kg) ||
        !std::isfinite(fuel->capacity_kg) ||
        fuel->mass_kg < 0.0 || fuel->mass_kg > fuel->capacity_kg ||
        !std::isfinite(accounting.fuel_consumed_kg) ||
        accounting.fuel_consumed_kg < 0.0 ||
        accounting.fuel_consumed_kg > fuel->mass_kg) {
        error = "Fission fuel inventory changed or became invalid during the step.";
        return false;
    }

    const double remaining_fuel_kg =
        fuel->mass_kg - accounting.fuel_consumed_kg;
    if (!std::isfinite(remaining_fuel_kg) || remaining_fuel_kg < 0.0) {
        error = "Fission step would produce an invalid fuel inventory.";
        return false;
    }
    fuel->mass_kg = remaining_fuel_kg;
    error = {};
    return true;
}

} // namespace space_command
