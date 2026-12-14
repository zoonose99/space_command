#include "space_command/ship.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace space_command {
namespace {

// Keep entries in SystemId order because the enum value indexes this catalog.
constexpr std::array<SystemDefinition, system_count> definitions{{
    {SystemId::engines, "engines", 0, 100, 40},
    {SystemId::shields, "shields", 0, 100, 30},
    {SystemId::weapons, "weapons", 0, 100, 0},
}};

constexpr std::array<SecondarySystemDefinition, secondary_system_count>
    secondary_definitions{{
        {SecondarySystemId::life_support, "life_support", 0, 100, 5},
        {SecondarySystemId::sensors, "sensors", 0, 100, 0},
    }};

template <typename Component>
Component& require_component(NodeRegistry& nodes, NodeId node, const char* message) {
    auto* component = nodes.get_component<Component>(node);
    if (component == nullptr) {
        throw std::logic_error(message);
    }
    return *component;
}

template <typename Component>
const Component& require_component(
    const NodeRegistry& nodes,
    NodeId node,
    const char* message) {
    const auto* component = nodes.get_component<Component>(node);
    if (component == nullptr) {
        throw std::logic_error(message);
    }
    return *component;
}

std::size_t index_of(SystemId id) {
    const auto index = static_cast<std::size_t>(id);
    if (index >= system_count) {
        throw std::out_of_range("Unknown system ID.");
    }
    return index;
}

std::size_t index_of(SecondarySystemId id) {
    const auto index = static_cast<std::size_t>(id);
    if (index >= secondary_system_count) {
        throw std::out_of_range("Unknown secondary system ID.");
    }
    return index;
}

double served_power_fraction(
    const BranchRegistry& branches,
    BranchId branch) {
    const auto* load = branches.get_component<ElectricalLoadBranchComponent>(branch);
    if (load == nullptr || !load->enabled || load->requested_power_w <= 0.0) {
        return 0.0;
    }
    return std::clamp(load->consumed_power_w / load->requested_power_w, 0.0, 1.0);
}

void apply_damage(
    double damage,
    double& shield_charge_percent,
    double& hull_integrity_percent) {
    const double absorbed =
        std::min(damage, shield_charge_percent);
    shield_charge_percent -= absorbed;
    hull_integrity_percent =
        std::max(0.0, hull_integrity_percent - (damage - absorbed));
}

bool valid_target_id(std::string_view id) {
    if (id.empty() || id == "main") {
        return false;
    }
    for (const char character : id) {
        const bool valid =
            (character >= 'a' && character <= 'z') ||
            (character >= 'A' && character <= 'Z') ||
            (character >= '0' && character <= '9') ||
            character == '_' || character == '-';
        if (!valid) {
            return false;
        }
    }
    return true;
}

} // namespace

const std::array<SystemDefinition, system_count>& system_definitions() noexcept {
    return definitions;
}

const std::array<SecondarySystemDefinition, secondary_system_count>&
secondary_system_definitions() noexcept {
    return secondary_definitions;
}

Ship::Ship() {
    ship_node_ = nodes_.create_node("SHIP_MAIN");
    systems_assembly_node_ = nodes_.create_node("SYSTEMS");
    combat_targets_assembly_node_ = nodes_.create_node("COMBAT_TARGETS");
    power_plant_node_ = nodes_.create_node("POWER_PLANT");
    propulsion_assembly_node_ = nodes_.create_node("PROPULSION_ASSEMBLY");
    nodes_.add_component(ship_node_, HullIntegrityComponent{});
    nodes_.add_component(ship_node_, RepairMaterialsComponent{});

    std::string_view error;
    if (!nodes_.attach_module(
            systems_assembly_node_, ship_node_, "systems", error) ||
        !nodes_.attach_module(
            combat_targets_assembly_node_, ship_node_, "combat_targets", error) ||
        !nodes_.attach_module(power_plant_node_, ship_node_, "power_plant", error) ||
        !nodes_.attach_module(
            propulsion_assembly_node_, ship_node_, "propulsion", error)) {
        throw std::logic_error(std::string{error});
    }

    boundaries_ = create_simulation_boundary_nodes(nodes_);

    clock_node_ = nodes_.create_node("SHIP_CLOCK");
    nodes_.add_component(clock_node_, SimulationClockComponent{0});
    if (!nodes_.attach_module(clock_node_, ship_node_, "clock", error)) {
        throw std::logic_error(std::string{error});
    }

    electrical_bus_node_ = nodes_.create_node("EPS_MAIN");
    nodes_.add_component(
        electrical_bus_node_, ElectricalBusComponent{100000.0, 0.0});
    if (!nodes_.attach_module(electrical_bus_node_, ship_node_, "electrical_bus", error)) {
        throw std::logic_error(std::string{error});
    }

    fuel_node_ = nodes_.create_node("FISSION_FUEL");
    nodes_.add_component(fuel_node_, FuelInventoryComponent{1.0, 1.0, 8.2e13});
    if (!nodes_.attach_module(fuel_node_, power_plant_node_, "fuel", error)) {
        throw std::logic_error(std::string{error});
    }

    thermal_node_ = nodes_.create_node("REACTOR_THERMAL");
    nodes_.add_component(
        thermal_node_, ThermalStorageComponent{0.0, 1.0e6, 300.0});
    if (!nodes_.attach_module(thermal_node_, power_plant_node_, "reactor_thermal", error)) {
        throw std::logic_error(std::string{error});
    }
    radiator_node_ = nodes_.create_node("RADIATOR_THERMAL");
    nodes_.add_component(
        radiator_node_, ThermalStorageComponent{0.0, 1.0e6, 300.0});
    nodes_.add_component(
        radiator_node_,         RadiatorComponent{150.0e6, 1.0, true, 0.0, 300.0, 10.0e6});
    if (!nodes_.attach_module(radiator_node_, ship_node_, "radiator", error)) {
        throw std::logic_error(std::string{error});
    }
    radiator_path_branch_ = branches_.create_thermal_path_branch(
        nodes_,
        "REACTOR_TO_RADIATOR",
        thermal_node_,
        radiator_node_,
        ThermalPathComponent{1.0e6, 200.0e6});

    propellant_node_ = nodes_.create_node("PROPULSION_PROPELLANT");
    nodes_.add_component(
        propellant_node_, PropellantInventoryComponent{100.0, 100.0, 4.0e7});
    if (!nodes_.attach_module(
            propellant_node_, propulsion_assembly_node_, "propellant", error)) {
        throw std::logic_error(std::string{error});
    }
    propulsion_thermal_node_ = nodes_.create_node("ENGINE_THERMAL");
    nodes_.add_component(
        propulsion_thermal_node_,
        ThermalStorageComponent{0.0, 1.0e6, 300.0});
    propulsion_engine_node_ = nodes_.create_node("ENGINE_MAIN");
    nodes_.add_component(
        propulsion_engine_node_,
        PropulsionEngineControlComponent{EngineRequestedState::stopped, 50});
    if (!nodes_.attach_module(
            propulsion_engine_node_,
            propulsion_assembly_node_,
            "main_engine",
            error) ||
        !nodes_.attach_module(
            propulsion_thermal_node_,
            propulsion_engine_node_,
            "thermal_storage",
            error)) {
        throw std::logic_error(std::string{error});
    }
    propulsion_thermal_path_branch_ = branches_.create_thermal_path_branch(
        nodes_,
        "ENGINE_TO_RADIATOR",
        propulsion_thermal_node_,
        radiator_node_,
        ThermalPathComponent{5.0e4, 5.0e6});

    generator_branch_ = branches_.create_generator_branch(
        nodes_,
        "GEN_FISSION",
        electrical_bus_node_,
        boundaries_.ground,
        ElectricalGeneratorBranchComponent{
            300.0e6, 300.0e6, 150.0e6, 0.0});
    branches_.add_component(
        generator_branch_,
        FissionGeneratorComponent{fuel_node_, thermal_node_, 0.4, 750.0e6});

    for (std::size_t index = 0; index < system_count; ++index) {
        const auto& definition = definitions[index];
        system_nodes_[index] = nodes_.create_node(std::string{definition.name});
        nodes_.add_component(
            system_nodes_[index], SystemPowerComponent{definition.initial_power});
        if (!nodes_.attach_module(
                system_nodes_[index],
                systems_assembly_node_,
                std::string{definition.name},
                error)) {
            throw std::logic_error(std::string{error});
        }
        if (definition.id == SystemId::shields) {
            nodes_.add_component(system_nodes_[index], ShieldChargeComponent{0.0});
        } else if (definition.id == SystemId::weapons) {
            nodes_.add_component(system_nodes_[index], WeaponBatteryComponent{});
        }

        const double requested_power_w =
            static_cast<double>(definition.initial_power) * watts_per_power_percent;
        const std::string branch_name = "LOAD_" + std::string{definition.name};
        load_branches_[index] = branches_.create_load_branch(
            nodes_,
            branch_name,
            electrical_bus_node_,
            boundaries_.ground,
            ElectricalLoadBranchComponent{
                requested_power_w,
                0.0,
                definition.initial_power > 0 &&
                    definition.id != SystemId::engines});
    }

    for (std::size_t index = 0; index < secondary_system_count; ++index) {
        const auto& definition = secondary_definitions[index];
        secondary_system_nodes_[index] =
            nodes_.create_node(std::string{definition.name});
        nodes_.add_component(
            secondary_system_nodes_[index],
            SecondarySystemPowerComponent{definition.initial_power_megawatts});
        if (definition.id == SecondarySystemId::life_support) {
            nodes_.add_component(
                secondary_system_nodes_[index], LifeSupportComponent{});
        } else if (definition.id == SecondarySystemId::sensors) {
            nodes_.add_component(
                secondary_system_nodes_[index], SensorArrayComponent{});
        }
        if (!nodes_.attach_module(
                secondary_system_nodes_[index],
                systems_assembly_node_,
                std::string{definition.name},
                error)) {
            throw std::logic_error(std::string{error});
        }

        const double requested_power_w =
            static_cast<double>(definition.initial_power_megawatts) *
            watts_per_secondary_megawatt;
        const std::string branch_name = "LOAD_" + std::string{definition.name};
        secondary_load_branches_[index] = branches_.create_load_branch(
            nodes_,
            branch_name,
            electrical_bus_node_,
            boundaries_.ground,
            ElectricalLoadBranchComponent{
                requested_power_w,
                0.0,
                definition.initial_power_megawatts > 0});
    }
    nodes_.add_component(
        propulsion_engine_node_,
        PropulsionEngineComponent{
            load_branches_[static_cast<std::size_t>(SystemId::engines)],
            propellant_node_,
            propulsion_thermal_node_,
            500.0e3,
            0.02,
            0.25,
            PropulsionEngineState::off,
            1.0,
            0.0,
            0.0,
            0.0});

    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        throw std::logic_error(std::string{error});
    }
}

const NodeRegistry& Ship::entities() const noexcept {
    return nodes_;
}

const BranchRegistry& Ship::branches() const noexcept {
    return branches_;
}

bool Ship::attach_module(
    NodeId module,
    NodeId parent,
    std::string slot,
    std::string_view& error) {
    return nodes_.attach_module(module, parent, std::move(slot), error);
}

bool Ship::detach_module(NodeId module, std::string_view& error) {
    return nodes_.detach_module(module, error);
}

std::array<SystemState, system_count> Ship::systems() const {
    std::array<SystemState, system_count> result{};
    for (std::size_t index = 0; index < system_count; ++index) {
        const auto& power = require_component<SystemPowerComponent>(
            nodes_, system_nodes_[index], "Ship system is missing its power component.");
        result[index] = {definitions[index].id, power.allocation_percent};
    }
    return result;
}

std::array<SecondarySystemState, secondary_system_count>
Ship::secondary_systems() const {
    std::array<SecondarySystemState, secondary_system_count> result{};
    for (std::size_t index = 0; index < secondary_system_count; ++index) {
        const auto& power = require_component<SecondarySystemPowerComponent>(
            nodes_,
            secondary_system_nodes_[index],
            "Ship secondary system is missing its power component.");
        result[index] = {
            secondary_definitions[index].id, power.allocation_megawatts};
    }
    return result;
}

int Ship::allocated_power() const {
    int total = 0;
    for (const auto node : system_nodes_) {
        total += require_component<SystemPowerComponent>(
                     nodes_, node, "Ship system is missing its power component.")
                     .allocation_percent;
    }
    return total;
}

int Ship::allocated_secondary_power_megawatts() const {
    int total = 0;
    for (const auto node : secondary_system_nodes_) {
        total += require_component<SecondarySystemPowerComponent>(
                     nodes_,
                     node,
                     "Ship secondary system is missing its power component.")
                     .allocation_megawatts;
    }
    return total;
}

int Ship::total_allocated_power_megawatts() const {
    return allocated_power() + allocated_secondary_power_megawatts();
}

std::uint64_t Ship::elapsed_seconds() const {
    return require_component<SimulationClockComponent>(
               nodes_, clock_node_, "Ship is missing its simulation clock.")
        .elapsed_seconds;
}

double Ship::shield_charge() const {
    const auto shield_index = index_of(SystemId::shields);
    return require_component<ShieldChargeComponent>(
               nodes_, system_nodes_[shield_index], "Shields are missing their charge component.")
        .charge_percent;
}

ShipTelemetry Ship::telemetry() const {
    auto report = last_step_report_;
    const auto* hull = nodes_.get_component<HullIntegrityComponent>(ship_node_);
    const auto* repair_materials =
        nodes_.get_component<RepairMaterialsComponent>(ship_node_);
    const auto* life_support = nodes_.get_component<LifeSupportComponent>(
        secondary_system_nodes_[index_of(SecondarySystemId::life_support)]);
    const auto* sensors = nodes_.get_component<SensorArrayComponent>(
        secondary_system_nodes_[index_of(SecondarySystemId::sensors)]);
    const auto* weapon_battery = nodes_.get_component<WeaponBatteryComponent>(
        system_nodes_[index_of(SystemId::weapons)]);
    const auto* sensor_power = nodes_.get_component<SecondarySystemPowerComponent>(
        secondary_system_nodes_[index_of(SecondarySystemId::sensors)]);
    if (hull == nullptr || repair_materials == nullptr ||
        life_support == nullptr || sensors == nullptr ||
        weapon_battery == nullptr || sensor_power == nullptr) {
        throw std::logic_error("Ship gameplay telemetry is missing an ECS component.");
    }

    report.hull_integrity_percent = hull->integrity_percent;
    report.repair_material_units = repair_materials->units;
    report.life_support_environment_percent =
        life_support->environment_quality_percent;
    report.crew_health_percent = life_support->crew_health_percent;
    report.weapon_charge_percent = weapon_battery->charge_percent;
    report.secondary_power_megawatts =
        allocated_secondary_power_megawatts();
    report.sensors_operational =
        sensors->operational && sensor_power->allocation_megawatts > 0;
    report.detected_target_count =
        report.sensors_operational ? sensors->detected_target_count : 0;
    return report;
}

std::vector<CombatTargetTelemetry> Ship::combat_targets() const {
    std::vector<CombatTargetTelemetry> result;
    nodes_.for_each_node([this, &result](NodeId node) {
        const auto* target = nodes_.get_component<CombatTargetComponent>(node);
        if (target != nullptr) {
            result.push_back({
                target->address,
                target->hull_integrity_percent,
                target->shield_charge_percent,
                target->detected});
        }
    });
    return result;
}

bool Ship::create_combat_target(
    std::string_view id,
    std::string_view& error) {
    if (!valid_target_id(id)) {
        error = "Target ID must use letters, numbers, underscores, or hyphens.";
        return false;
    }

    const std::string address = "ship." + std::string{id};
    for (const auto& target : combat_targets()) {
        if (target.address == address) {
            error = "A target already exists at that ship address.";
            return false;
        }
    }

    const NodeId target_node =
        nodes_.create_node("SHIP_TARGET_" + std::string{id});
    nodes_.add_component(target_node, CombatTargetComponent{address});
    if (!nodes_.attach_module(
            target_node, combat_targets_assembly_node_, std::string{id}, error)) {
        (void)nodes_.destroy_node(target_node);
        return false;
    }

    error = {};
    return true;
}

bool Ship::resolve_target_address(
    std::string_view address,
    NodeId& target_node,
    std::string_view& error) const {
    bool found = false;
    nodes_.for_each_node([this, address, &found, &target_node](NodeId node) {
        const auto* target = nodes_.get_component<CombatTargetComponent>(node);
        if (target != nullptr && target->address == address) {
            target_node = node;
            found = true;
        }
    });
    if (!found) {
        error = "Unknown target ship address.";
        return false;
    }
    error = {};
    return true;
}

bool Ship::fire_weapon(
    std::string_view target_address,
    std::string_view& error) {
    NodeId target_node{};
    if (!resolve_target_address(target_address, target_node, error)) {
        return false;
    }

    auto* target = nodes_.get_component<CombatTargetComponent>(target_node);
    auto* battery = nodes_.get_component<WeaponBatteryComponent>(
        system_nodes_[index_of(SystemId::weapons)]);
    const auto* sensors = nodes_.get_component<SensorArrayComponent>(
        secondary_system_nodes_[index_of(SecondarySystemId::sensors)]);
    const auto* sensor_power = nodes_.get_component<SecondarySystemPowerComponent>(
        secondary_system_nodes_[index_of(SecondarySystemId::sensors)]);
    if (target == nullptr || battery == nullptr || sensors == nullptr ||
        sensor_power == nullptr) {
        error = "Combat systems are missing a required ECS component.";
        return false;
    }
    if (sensor_power->allocation_megawatts == 0 || !sensors->operational ||
        !target->detected) {
        error = "Target is not detected; power the sensors and advance the simulation.";
        return false;
    }
    if (target->hull_integrity_percent <= 0.0) {
        error = "Target ship is destroyed.";
        return false;
    }
    if (battery->charge_percent < 100.0) {
        error = "Weapon battery is not fully charged.";
        return false;
    }

    battery->charge_percent = 0.0;
    double damage = static_cast<double>(weapon_damage_per_shot);
    const double absorbed = std::min(damage, target->shield_charge_percent);
    target->shield_charge_percent -= absorbed;
    damage -= absorbed;
    target->hull_integrity_percent =
        std::max(0.0, target->hull_integrity_percent - damage);
    error = {};
    return true;
}

bool Ship::repair_hull(int integrity_points, std::string_view& error) {
    if (integrity_points <= 0) {
        error = "Repair amount must be a positive whole number.";
        return false;
    }

    auto* hull = nodes_.get_component<HullIntegrityComponent>(ship_node_);
    auto* materials = nodes_.get_component<RepairMaterialsComponent>(ship_node_);
    if (hull == nullptr || materials == nullptr) {
        error = "Ship is missing hull integrity or repair materials.";
        return false;
    }
    if (hull->integrity_percent >= 100.0) {
        error = "Hull integrity is already at maximum.";
        return false;
    }
    if (static_cast<double>(integrity_points) >
        100.0 - hull->integrity_percent + 1.0e-9) {
        error = "Repair amount exceeds missing hull integrity.";
        return false;
    }
    if (materials->units < integrity_points) {
        error = "Insufficient repair materials.";
        return false;
    }

    hull->integrity_percent += static_cast<double>(integrity_points);
    materials->units -= integrity_points;
    error = {};
    return true;
}

bool Ship::resolve_engine_address(
    std::string_view address,
    NodeId& engine_node,
    std::string_view& error) const {
    if (address != "engine.main") {
        error = "Unknown engine address. Use engine.main.";
        return false;
    }
    if (!nodes_.contains(propulsion_engine_node_) ||
        nodes_.get_component<PropulsionEngineComponent>(
            propulsion_engine_node_) == nullptr ||
        nodes_.get_component<PropulsionEngineControlComponent>(
            propulsion_engine_node_) == nullptr) {
        error = "Ship ECS is missing the addressed propulsion engine.";
        return false;
    }

    engine_node = propulsion_engine_node_;
    error = {};
    return true;
}

bool Ship::request_engine_start(
    std::string_view address,
    std::string_view& error) {
    NodeId engine_node{};
    if (!resolve_engine_address(address, engine_node, error)) {
        return false;
    }
    auto* control =
        nodes_.get_component<PropulsionEngineControlComponent>(engine_node);
    if (control == nullptr) {
        error = "Propulsion engine is missing its control component.";
        return false;
    }

    const auto previous_request = control->requested_state;
    control->requested_state = EngineRequestedState::running;
    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        control->requested_state = previous_request;
        return false;
    }
    error = {};
    return true;
}

bool Ship::request_engine_stop(
    std::string_view address,
    std::string_view& error) {
    NodeId engine_node{};
    if (!resolve_engine_address(address, engine_node, error)) {
        return false;
    }
    auto* control =
        nodes_.get_component<PropulsionEngineControlComponent>(engine_node);
    if (control == nullptr) {
        error = "Propulsion engine is missing its control component.";
        return false;
    }

    const auto previous_request = control->requested_state;
    control->requested_state = EngineRequestedState::stopped;
    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        control->requested_state = previous_request;
        return false;
    }
    error = {};
    return true;
}

bool Ship::set_engine_throttle(
    std::string_view address,
    int throttle_percent,
    std::string_view& error) {
    if (throttle_percent < 0 || throttle_percent > 100) {
        error = "Engine throttle must be between 0 and 100 percent.";
        return false;
    }
    NodeId engine_node{};
    if (!resolve_engine_address(address, engine_node, error)) {
        return false;
    }
    auto* control =
        nodes_.get_component<PropulsionEngineControlComponent>(engine_node);
    if (control == nullptr) {
        error = "Propulsion engine is missing its control component.";
        return false;
    }

    const int previous_throttle = control->throttle_percent;
    control->throttle_percent = throttle_percent;
    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        control->throttle_percent = previous_throttle;
        return false;
    }
    error = {};
    return true;
}

bool Ship::engine_telemetry(
    std::string_view address,
    PropulsionEngineTelemetry& telemetry,
    std::string_view& error) const {
    NodeId engine_node{};
    if (!resolve_engine_address(address, engine_node, error)) {
        return false;
    }
    const auto* engine =
        nodes_.get_component<PropulsionEngineComponent>(engine_node);
    const auto* control =
        nodes_.get_component<PropulsionEngineControlComponent>(engine_node);
    const auto* propellant =
        engine == nullptr
            ? nullptr
            : nodes_.get_component<PropellantInventoryComponent>(
                  engine->propellant_inventory_node);
    const auto* thermal =
        engine == nullptr
            ? nullptr
            : nodes_.get_component<ThermalStorageComponent>(
                  engine->thermal_storage_node);
    if (engine == nullptr || control == nullptr || propellant == nullptr ||
        thermal == nullptr) {
        error = "Propulsion engine telemetry is missing a required ECS component.";
        return false;
    }

    telemetry = {
        control->requested_state,
        engine->state,
        control->throttle_percent,
        engine->thrust_newtons,
        engine->condition,
        propellant->mass_kg,
        engine->propellant_consumed_kg,
        engine->heat_output_w *
            static_cast<double>(simulation_step_seconds),
        thermal->sensible_energy_j,
        thermal->reference_temperature_kelvin +
            thermal->sensible_energy_j / thermal->heat_capacity_j_per_kelvin};
    error = {};
    return true;
}

bool Ship::set_power(SystemId id, int power, std::string_view& error) {
    const auto index = static_cast<std::size_t>(id);
    if (index >= system_count) {
        error = "Unknown system.";
        return false;
    }

    const auto& definition = definitions[index];
    if (power < definition.minimum_power || power > definition.maximum_power) {
        error = "Power is outside the allowed range for this system.";
        return false;
    }

    auto* system_power =
        nodes_.get_component<SystemPowerComponent>(system_nodes_[index]);
    auto* load =
        branches_.get_component<ElectricalLoadBranchComponent>(load_branches_[index]);
    if (system_power == nullptr || load == nullptr) {
        error = "Ship ECS is missing a system power or load component.";
        return false;
    }
    const auto* engine_control =
        id == SystemId::engines
            ? nodes_.get_component<PropulsionEngineControlComponent>(
                  propulsion_engine_node_)
            : nullptr;
    if (id == SystemId::engines && engine_control == nullptr) {
        error = "Ship ECS is missing the propulsion engine control component.";
        return false;
    }

    const int new_total =
        total_allocated_power_megawatts() - system_power->allocation_percent +
        power;
    if (new_total > reactor_capacity) {
        error = "Requested power exceeds reactor capacity.";
        return false;
    }

    system_power->allocation_percent = power;
    load->requested_power_w =
        static_cast<double>(power) * watts_per_power_percent;
    if (id == SystemId::engines) {
        load->enabled =
            power > 0 &&
            engine_control->requested_state == EngineRequestedState::running;
    } else {
        load->enabled = power > 0;
    }
    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        return false;
    }
    error = {};
    return true;
}

bool Ship::set_secondary_power(
    SecondarySystemId id,
    int power_megawatts,
    std::string_view& error) {
    const auto index = static_cast<std::size_t>(id);
    if (index >= secondary_system_count) {
        error = "Unknown secondary system.";
        return false;
    }

    const auto& definition = secondary_definitions[index];
    if (power_megawatts < definition.minimum_power_megawatts ||
        power_megawatts > definition.maximum_power_megawatts) {
        error = "Power is outside the allowed range for this secondary system.";
        return false;
    }

    auto* system_power = nodes_.get_component<SecondarySystemPowerComponent>(
        secondary_system_nodes_[index]);
    auto* load = branches_.get_component<ElectricalLoadBranchComponent>(
        secondary_load_branches_[index]);
    auto* sensors = id == SecondarySystemId::sensors
                        ? nodes_.get_component<SensorArrayComponent>(
                              secondary_system_nodes_[index])
                        : nullptr;
    if (system_power == nullptr || load == nullptr ||
        (id == SecondarySystemId::sensors && sensors == nullptr)) {
        error = "Ship ECS is missing a secondary power or load component.";
        return false;
    }

    const int new_total = total_allocated_power_megawatts() -
                          system_power->allocation_megawatts + power_megawatts;
    if (new_total > reactor_capacity) {
        error = "Requested power exceeds reactor capacity.";
        return false;
    }

    const int previous_allocation = system_power->allocation_megawatts;
    const double previous_request = load->requested_power_w;
    const bool previous_enabled = load->enabled;
    system_power->allocation_megawatts = power_megawatts;
    load->requested_power_w =
        static_cast<double>(power_megawatts) * watts_per_secondary_megawatt;
    load->enabled = power_megawatts > 0;
    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        system_power->allocation_megawatts = previous_allocation;
        load->requested_power_w = previous_request;
        load->enabled = previous_enabled;
        return false;
    }

    if (id == SecondarySystemId::sensors && power_megawatts == 0) {
        sensors->operational = false;
        sensors->detected_target_count = 0;
        nodes_.for_each_node([this](NodeId node) {
            auto* target = nodes_.get_component<CombatTargetComponent>(node);
            if (target != nullptr) {
                target->detected = false;
            }
        });
    }

    error = {};
    return true;
}

bool Ship::set_radiator_deployed(bool deployed, std::string_view& error) {
    auto* radiator = nodes_.get_component<RadiatorComponent>(radiator_node_);
    if (radiator == nullptr) {
        error = "Ship ECS is missing its radiator component.";
        return false;
    }
    if (deployed && radiator->integrity == 0.0) {
        error = "Radiator condition is depleted; it cannot be deployed.";
        return false;
    }
    radiator->deployed = deployed;
    if (!simulation_pipeline_.refresh_report_state(
            nodes_,
            branches_,
            generator_branch_,
            propulsion_engine_node_,
            last_step_report_,
            error)) {
        return false;
    }
    error = {};
    return true;
}

bool Ship::advance(std::uint64_t steps, std::string_view& error) {
    if (steps == 0) {
        error = "Tick duration must be greater than zero.";
        return false;
    }

    if (steps > max_simulation_steps_per_advance) {
        error = "A tick may advance at most 3600 seconds.";
        return false;
    }

    auto* clock = nodes_.get_component<SimulationClockComponent>(clock_node_);
    auto* shield_charge = nodes_.get_component<ShieldChargeComponent>(
        system_nodes_[index_of(SystemId::shields)]);
    const auto* shield_power = nodes_.get_component<SystemPowerComponent>(
        system_nodes_[index_of(SystemId::shields)]);
    auto* weapon_battery = nodes_.get_component<WeaponBatteryComponent>(
        system_nodes_[index_of(SystemId::weapons)]);
    const auto* weapon_power = nodes_.get_component<SystemPowerComponent>(
        system_nodes_[index_of(SystemId::weapons)]);
    if (clock == nullptr || shield_charge == nullptr || shield_power == nullptr ||
        weapon_battery == nullptr || weapon_power == nullptr) {
        error = "Ship ECS is missing clock, shield, or weapon state.";
        return false;
    }

    const auto elapsed_delta = steps * simulation_step_seconds;
    if (elapsed_delta > std::numeric_limits<std::uint64_t>::max() -
                            clock->elapsed_seconds) {
        error = "Simulation time limit reached.";
        return false;
    }

    for (std::uint64_t step = 0; step < steps; ++step) {
        SimulationStepReport result{};
        if (!simulation_pipeline_.step(
                nodes_,
                branches_,
                generator_branch_,
                propulsion_engine_node_,
                result,
                error)) {
            return false;
        }

        last_step_report_ = result;
        const double shield_recharge_per_step =
            static_cast<double>(shield_power->allocation_percent) * 0.01 *
            served_power_fraction(
                branches_, load_branches_[index_of(SystemId::shields)]) *
            static_cast<double>(simulation_step_seconds);
        const double weapon_charge_per_step =
            static_cast<double>(weapon_power->allocation_percent) * 0.1 *
            served_power_fraction(
                branches_, load_branches_[index_of(SystemId::weapons)]) *
            static_cast<double>(simulation_step_seconds);
        shield_charge->charge_percent =
            std::min(100.0, shield_charge->charge_percent + shield_recharge_per_step);
        weapon_battery->charge_percent =
            std::min(100.0, weapon_battery->charge_percent + weapon_charge_per_step);
        advance_gameplay_state();
        clock->elapsed_seconds += simulation_step_seconds;
    }

    error = {};
    return true;
}

void Ship::advance_gameplay_state() {
    auto& life_support = require_component<LifeSupportComponent>(
        nodes_,
        secondary_system_nodes_[index_of(SecondarySystemId::life_support)],
        "Life support is missing its simulation component.");
    auto& sensors = require_component<SensorArrayComponent>(
        nodes_,
        secondary_system_nodes_[index_of(SecondarySystemId::sensors)],
        "Sensors are missing their simulation component.");
    auto& hull = require_component<HullIntegrityComponent>(
        nodes_, ship_node_, "Ship is missing hull integrity.");
    auto& shield_charge = require_component<ShieldChargeComponent>(
        nodes_,
        system_nodes_[index_of(SystemId::shields)],
        "Shields are missing their charge component.");

    const double life_support_fraction = served_power_fraction(
        branches_,
        secondary_load_branches_[index_of(SecondarySystemId::life_support)]);
    life_support.environment_quality_percent = std::clamp(
        life_support.environment_quality_percent +
            (2.0 * life_support_fraction - 1.0),
        0.0,
        100.0);
    if (life_support.environment_quality_percent < 50.0) {
        life_support.crew_health_percent =
            std::max(0.0, life_support.crew_health_percent - 0.5);
    }

    sensors.operational =
        served_power_fraction(
            branches_,
            secondary_load_branches_[index_of(SecondarySystemId::sensors)]) >=
        0.95;
    sensors.detected_target_count = 0;
    nodes_.for_each_node([this, &sensors, &shield_charge, &hull](NodeId node) {
        auto* target = nodes_.get_component<CombatTargetComponent>(node);
        if (target == nullptr) {
            return;
        }

        if (target->hull_integrity_percent <= 0.0) {
            target->detected = false;
            return;
        }

        target->detected = sensors.operational;
        if (target->detected) {
            ++sensors.detected_target_count;
        }
        if (target->seconds_until_attack > 0) {
            --target->seconds_until_attack;
        }
        if (target->seconds_until_attack == 0) {
            apply_damage(
                target->damage_per_attack,
                shield_charge.charge_percent,
                hull.integrity_percent);
            target->seconds_until_attack = target->attack_interval_seconds;
        }
    });
}

bool parse_system_id(std::string_view name, SystemId& id) noexcept {
    for (const auto& definition : definitions) {
        if (definition.name == name) {
            id = definition.id;
            return true;
        }
    }
    return false;
}

bool parse_secondary_system_id(
    std::string_view name,
    SecondarySystemId& id) noexcept {
    for (const auto& definition : secondary_definitions) {
        if (definition.name == name) {
            id = definition.id;
            return true;
        }
    }
    return false;
}

} // namespace space_command
