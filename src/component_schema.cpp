#include "space_command/component_schema.hpp"

#include "space_command/propulsion_engine.hpp"
#include "space_command/ship.hpp"

#include <array>
#include <iomanip>
#include <sstream>
#include <type_traits>
#include <utility>

namespace space_command {
namespace {

std::string value_string(bool value) {
    return value ? "true" : "false";
}

std::string value_string(NodeId value) {
    return "node#" + std::to_string(value.index) + ':' +
           std::to_string(value.generation);
}

std::string value_string(BranchId value) {
    return "branch#" + std::to_string(value.index) + ':' +
           std::to_string(value.generation);
}

std::string value_string(BoundaryKind value) {
    switch (value) {
    case BoundaryKind::electrical_ground:
        return "electrical_ground";
    case BoundaryKind::void_space:
        return "void_space";
    }
    return "unknown";
}

std::string value_string(EngineRequestedState value) {
    switch (value) {
    case EngineRequestedState::stopped:
        return "stopped";
    case EngineRequestedState::running:
        return "running";
    }
    return "unknown";
}

std::string value_string(PropulsionEngineState value) {
    switch (value) {
    case PropulsionEngineState::off:
        return "off";
    case PropulsionEngineState::starting:
        return "starting";
    case PropulsionEngineState::running:
        return "running";
    case PropulsionEngineState::starved:
        return "starved";
    case PropulsionEngineState::damaged:
        return "damaged";
    }
    return "unknown";
}

template <typename Value>
std::string value_string(const Value& value) {
    std::ostringstream output;
    if constexpr (std::is_floating_point_v<Value>) {
        output << std::setprecision(8) << value;
    } else {
        output << value;
    }
    return output.str();
}

template <typename Value>
constexpr ComponentFieldType field_type() {
    if constexpr (std::is_same_v<Value, bool>) {
        return ComponentFieldType::boolean;
    } else if constexpr (std::is_same_v<Value, NodeId> ||
                         std::is_same_v<Value, BranchId>) {
        return ComponentFieldType::entity_reference;
    } else if constexpr (std::is_enum_v<Value>) {
        return ComponentFieldType::enumeration;
    } else if constexpr (std::is_integral_v<Value>) {
        return ComponentFieldType::integer;
    } else if constexpr (std::is_floating_point_v<Value>) {
        return ComponentFieldType::real;
    } else {
        return ComponentFieldType::text;
    }
}

template <typename Component, auto Member>
std::string read_member(const void* component) {
    return value_string(static_cast<const Component*>(component)->*Member);
}

template <typename Component, auto Member>
constexpr ComponentFieldSchema field(
    std::string_view name,
    std::string_view unit = {}) {
    using Value =
        std::remove_cvref_t<decltype(std::declval<Component>().*Member)>;
    return {name, field_type<Value>(), unit, &read_member<Component, Member>};
}

template <typename Component>
const void* get_node_component(const NodeRegistry& nodes, NodeId node) {
    return nodes.get_component<Component>(node);
}

template <typename Component>
const void* get_branch_component(
    const BranchRegistry& branches,
    BranchId branch) {
    return branches.get_component<Component>(branch);
}

const std::array<ComponentFieldSchema, 2> assembly_membership_fields{{
    field<AssemblyMembershipComponent, &AssemblyMembershipComponent::parent>(
        "parent"),
    field<AssemblyMembershipComponent, &AssemblyMembershipComponent::slot>(
        "slot")}};

const std::array<ComponentFieldSchema, 1> boundary_fields{{
    field<BoundaryComponent, &BoundaryComponent::kind>("kind")}};

const std::array<ComponentFieldSchema, 2> electrical_potential_fields{{
    field<ElectricalPotentialComponent,
          &ElectricalPotentialComponent::voltage_volts>("voltage", "V"),
    field<ElectricalPotentialComponent,
          &ElectricalPotentialComponent::fixed>("fixed")}};

const std::array<ComponentFieldSchema, 1> fluid_pressure_fields{{
    field<FluidPressureBoundaryComponent,
          &FluidPressureBoundaryComponent::pressure_pascals>("pressure", "Pa")}};

const std::array<ComponentFieldSchema, 5> electrical_bus_fields{{
    field<ElectricalBusComponent,
          &ElectricalBusComponent::nominal_voltage_volts>("nominal_voltage", "V"),
    field<ElectricalBusComponent,
          &ElectricalBusComponent::solved_voltage_volts>("solved_voltage", "V"),
    field<ElectricalBusComponent,
          &ElectricalBusComponent::voltage_tolerance_fraction>(
        "voltage_tolerance_fraction"),
    field<ElectricalBusComponent, &ElectricalBusComponent::undervoltage>(
        "undervoltage"),
    field<ElectricalBusComponent, &ElectricalBusComponent::overvoltage>(
        "overvoltage")}};

const std::array<ComponentFieldSchema, 3> fuel_inventory_fields{{
    field<FuelInventoryComponent, &FuelInventoryComponent::mass_kg>(
        "mass", "kg"),
    field<FuelInventoryComponent, &FuelInventoryComponent::capacity_kg>(
        "capacity", "kg"),
    field<FuelInventoryComponent,
          &FuelInventoryComponent::specific_energy_j_per_kg>(
        "specific_energy", "J/kg")}};

const std::array<ComponentFieldSchema, 7> thermal_storage_fields{{
    field<ThermalStorageComponent, &ThermalStorageComponent::sensible_energy_j>(
        "sensible_energy", "J"),
    field<ThermalStorageComponent,
          &ThermalStorageComponent::heat_capacity_j_per_kelvin>(
        "heat_capacity", "J/K"),
    field<ThermalStorageComponent,
          &ThermalStorageComponent::reference_temperature_kelvin>(
        "reference_temperature", "K"),
    field<ThermalStorageComponent,
          &ThermalStorageComponent::maximum_operating_temperature_kelvin>(
        "maximum_temperature", "K"),
    field<ThermalStorageComponent,
          &ThermalStorageComponent::damage_rate_per_second>(
        "damage_rate", "1/s"),
    field<ThermalStorageComponent, &ThermalStorageComponent::integrity>(
        "integrity"),
    field<ThermalStorageComponent, &ThermalStorageComponent::over_temperature>(
        "over_temperature")}};

const std::array<ComponentFieldSchema, 10> radiator_fields{{
    field<RadiatorComponent, &RadiatorComponent::maximum_rejection_rate_w>(
        "maximum_rejection_rate", "W"),
    field<RadiatorComponent, &RadiatorComponent::integrity>("integrity"),
    field<RadiatorComponent, &RadiatorComponent::deployed>("deployed"),
    field<RadiatorComponent,
          &RadiatorComponent::cumulative_rejected_energy_j>(
        "cumulative_rejected_energy", "J"),
    field<RadiatorComponent, &RadiatorComponent::ambient_temperature_kelvin>(
        "ambient_temperature", "K"),
    field<RadiatorComponent,
          &RadiatorComponent::thermal_conductance_w_per_kelvin>(
        "thermal_conductance", "W/K"),
    field<RadiatorComponent,
          &RadiatorComponent::maximum_operating_temperature_kelvin>(
        "maximum_temperature", "K"),
    field<RadiatorComponent, &RadiatorComponent::damage_rate_per_second>(
        "damage_rate", "1/s"),
    field<RadiatorComponent, &RadiatorComponent::rejection_rate_w>(
        "rejection_rate", "W"),
    field<RadiatorComponent, &RadiatorComponent::over_temperature>(
        "over_temperature")}};

const std::array<ComponentFieldSchema, 1> system_power_fields{{
    field<SystemPowerComponent, &SystemPowerComponent::allocation_percent>(
        "allocation", "%")}};

const std::array<ComponentFieldSchema, 1> shield_charge_fields{{
    field<ShieldChargeComponent, &ShieldChargeComponent::charge_percent>(
        "charge", "%")}};

const std::array<ComponentFieldSchema, 1> secondary_system_power_fields{{
    field<SecondarySystemPowerComponent,
          &SecondarySystemPowerComponent::allocation_megawatts>(
        "allocation", "MW")}};

const std::array<ComponentFieldSchema, 1> weapon_battery_fields{{
    field<WeaponBatteryComponent, &WeaponBatteryComponent::charge_percent>(
        "charge", "%")}};

const std::array<ComponentFieldSchema, 2> life_support_fields{{
    field<LifeSupportComponent,
          &LifeSupportComponent::environment_quality_percent>(
        "environment_quality", "%"),
    field<LifeSupportComponent, &LifeSupportComponent::crew_health_percent>(
        "crew_health", "%")}};

const std::array<ComponentFieldSchema, 2> sensor_array_fields{{
    field<SensorArrayComponent, &SensorArrayComponent::operational>(
        "operational"),
    field<SensorArrayComponent,
          &SensorArrayComponent::detected_target_count>("detected_targets")}};

const std::array<ComponentFieldSchema, 1> hull_integrity_fields{{
    field<HullIntegrityComponent, &HullIntegrityComponent::integrity_percent>(
        "integrity", "%")}};

const std::array<ComponentFieldSchema, 1> repair_materials_fields{{
    field<RepairMaterialsComponent, &RepairMaterialsComponent::units>(
        "units", "parts")}};

const std::array<ComponentFieldSchema, 7> combat_target_fields{{
    field<CombatTargetComponent, &CombatTargetComponent::address>("address"),
    field<CombatTargetComponent,
          &CombatTargetComponent::hull_integrity_percent>("hull", "%"),
    field<CombatTargetComponent,
          &CombatTargetComponent::shield_charge_percent>("shields", "%"),
    field<CombatTargetComponent, &CombatTargetComponent::damage_per_attack>(
        "damage_per_attack", "hull points/attack"),
    field<CombatTargetComponent,
          &CombatTargetComponent::attack_interval_seconds>(
        "attack_interval", "s"),
    field<CombatTargetComponent,
          &CombatTargetComponent::seconds_until_attack>("attack_in", "s"),
    field<CombatTargetComponent, &CombatTargetComponent::detected>("detected")}};

const std::array<ComponentFieldSchema, 1> simulation_clock_fields{{
    field<SimulationClockComponent,
          &SimulationClockComponent::elapsed_seconds>("elapsed_seconds", "s")}};

const std::array<ComponentFieldSchema, 3> propellant_inventory_fields{{
    field<PropellantInventoryComponent,
          &PropellantInventoryComponent::mass_kg>("mass", "kg"),
    field<PropellantInventoryComponent,
          &PropellantInventoryComponent::capacity_kg>("capacity", "kg"),
    field<PropellantInventoryComponent,
          &PropellantInventoryComponent::specific_energy_j_per_kg>(
        "specific_energy", "J/kg")}};

const std::array<ComponentFieldSchema, 2> engine_control_fields{{
    field<PropulsionEngineControlComponent,
          &PropulsionEngineControlComponent::requested_state>("requested_state"),
    field<PropulsionEngineControlComponent,
          &PropulsionEngineControlComponent::throttle_percent>(
        "throttle", "%")}};

const std::array<ComponentFieldSchema, 11> propulsion_engine_fields{{
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::electrical_load_branch>(
        "electrical_load"),
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::propellant_inventory_node>(
        "propellant_inventory"),
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::thermal_storage_node>("thermal_storage"),
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::maximum_thrust_newtons>(
        "maximum_thrust", "N"),
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::maximum_propellant_flow_kg_per_second>(
        "maximum_propellant_flow", "kg/s"),
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::thermal_fraction>("thermal_fraction"),
    field<PropulsionEngineComponent, &PropulsionEngineComponent::state>("state"),
    field<PropulsionEngineComponent, &PropulsionEngineComponent::condition>(
        "condition"),
    field<PropulsionEngineComponent, &PropulsionEngineComponent::thrust_newtons>(
        "thrust", "N"),
    field<PropulsionEngineComponent,
          &PropulsionEngineComponent::propellant_consumed_kg>(
        "propellant_consumed", "kg"),
    field<PropulsionEngineComponent, &PropulsionEngineComponent::heat_output_w>(
        "heat_output", "W")}};

const std::array<ComponentFieldSchema, 2> branch_endpoints_fields{{
    field<BranchEndpointsComponent, &BranchEndpointsComponent::port_a>(
        "port_a"),
    field<BranchEndpointsComponent, &BranchEndpointsComponent::port_b>(
        "port_b")}};

const std::array<ComponentFieldSchema, 9> generator_fields{{
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::setpoint_power_w>(
        "setpoint", "W"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::rated_power_w>(
        "rated_power", "W"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::ramp_rate_w_per_second>(
        "ramp_rate", "W/s"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::output_power_w>(
        "output_power", "W"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::available_power_w>(
        "available_power", "W"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::current_a>("current", "A"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::voltage_droop_fraction>(
        "voltage_droop_fraction"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::current_limited>(
        "current_limited"),
    field<ElectricalGeneratorBranchComponent,
          &ElectricalGeneratorBranchComponent::overloaded>("overloaded")}};

const std::array<ComponentFieldSchema, 7> electrical_load_fields{{
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::requested_power_w>(
        "requested_power", "W"),
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::consumed_power_w>(
        "consumed_power", "W"),
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::enabled>("enabled"),
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::current_a>("current", "A"),
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::voltage_volts>("voltage", "V"),
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::unmet_power_w>("unmet_power", "W"),
    field<ElectricalLoadBranchComponent,
          &ElectricalLoadBranchComponent::overloaded>("overloaded")}};

const std::array<ComponentFieldSchema, 5> resistor_fields{{
    field<ElectricalResistorBranchComponent,
          &ElectricalResistorBranchComponent::conductance_siemens>(
        "conductance", "S"),
    field<ElectricalResistorBranchComponent,
          &ElectricalResistorBranchComponent::maximum_current_a>(
        "maximum_current", "A"),
    field<ElectricalResistorBranchComponent,
          &ElectricalResistorBranchComponent::current_a>("current", "A"),
    field<ElectricalResistorBranchComponent,
          &ElectricalResistorBranchComponent::dissipated_power_w>(
        "dissipated_power", "W"),
    field<ElectricalResistorBranchComponent,
          &ElectricalResistorBranchComponent::overloaded>("overloaded")}};

const std::array<ComponentFieldSchema, 5> thermal_path_fields{{
    field<ThermalPathComponent,
          &ThermalPathComponent::conductance_w_per_kelvin>(
        "conductance", "W/K"),
    field<ThermalPathComponent,
          &ThermalPathComponent::maximum_transfer_rate_w>(
        "maximum_transfer_rate", "W"),
    field<ThermalPathComponent, &ThermalPathComponent::integrity>("integrity"),
    field<ThermalPathComponent, &ThermalPathComponent::enabled>("enabled"),
    field<ThermalPathComponent,
          &ThermalPathComponent::heat_transfer_rate_w>(
        "heat_transfer_rate", "W")}};

const std::array<ComponentFieldSchema, 4> fission_generator_fields{{
    field<FissionGeneratorComponent,
          &FissionGeneratorComponent::fuel_inventory_node>("fuel_inventory"),
    field<FissionGeneratorComponent,
          &FissionGeneratorComponent::thermal_storage_node>("thermal_storage"),
    field<FissionGeneratorComponent,
          &FissionGeneratorComponent::electrical_efficiency>(
        "electrical_efficiency"),
    field<FissionGeneratorComponent,
          &FissionGeneratorComponent::maximum_fission_power_w>(
        "maximum_fission_power", "W")}};

} // namespace

std::span<const NodeComponentSchema> node_component_schemas() noexcept {
    static const std::array<NodeComponentSchema, 21> schemas{{
        {"AssemblyMembershipComponent",
         &get_node_component<AssemblyMembershipComponent>,
         assembly_membership_fields},
        {"BoundaryComponent", &get_node_component<BoundaryComponent>, boundary_fields},
        {"ElectricalPotentialComponent",
         &get_node_component<ElectricalPotentialComponent>,
         electrical_potential_fields},
        {"FluidPressureBoundaryComponent",
         &get_node_component<FluidPressureBoundaryComponent>,
         fluid_pressure_fields},
        {"ElectricalBusComponent",
         &get_node_component<ElectricalBusComponent>,
         electrical_bus_fields},
        {"FuelInventoryComponent",
         &get_node_component<FuelInventoryComponent>,
         fuel_inventory_fields},
        {"ThermalStorageComponent",
         &get_node_component<ThermalStorageComponent>,
         thermal_storage_fields},
        {"RadiatorComponent", &get_node_component<RadiatorComponent>, radiator_fields},
        {"SystemPowerComponent",
         &get_node_component<SystemPowerComponent>,
         system_power_fields},
        {"ShieldChargeComponent",
         &get_node_component<ShieldChargeComponent>,
         shield_charge_fields},
        {"SecondarySystemPowerComponent",
         &get_node_component<SecondarySystemPowerComponent>,
         secondary_system_power_fields},
        {"WeaponBatteryComponent",
         &get_node_component<WeaponBatteryComponent>,
         weapon_battery_fields},
        {"LifeSupportComponent",
         &get_node_component<LifeSupportComponent>,
         life_support_fields},
        {"SensorArrayComponent",
         &get_node_component<SensorArrayComponent>,
         sensor_array_fields},
        {"HullIntegrityComponent",
         &get_node_component<HullIntegrityComponent>,
         hull_integrity_fields},
        {"RepairMaterialsComponent",
         &get_node_component<RepairMaterialsComponent>,
         repair_materials_fields},
        {"CombatTargetComponent",
         &get_node_component<CombatTargetComponent>,
         combat_target_fields},
        {"SimulationClockComponent",
         &get_node_component<SimulationClockComponent>,
         simulation_clock_fields},
        {"PropellantInventoryComponent",
         &get_node_component<PropellantInventoryComponent>,
         propellant_inventory_fields},
        {"PropulsionEngineControlComponent",
         &get_node_component<PropulsionEngineControlComponent>,
         engine_control_fields},
        {"PropulsionEngineComponent",
         &get_node_component<PropulsionEngineComponent>,
         propulsion_engine_fields},
    }};
    return schemas;
}

std::span<const BranchComponentSchema> branch_component_schemas() noexcept {
    static const std::array<BranchComponentSchema, 6> schemas{{
        {"BranchEndpointsComponent",
         &get_branch_component<BranchEndpointsComponent>,
         branch_endpoints_fields},
        {"ElectricalGeneratorBranchComponent",
         &get_branch_component<ElectricalGeneratorBranchComponent>,
         generator_fields},
        {"ElectricalLoadBranchComponent",
         &get_branch_component<ElectricalLoadBranchComponent>,
         electrical_load_fields},
        {"ElectricalResistorBranchComponent",
         &get_branch_component<ElectricalResistorBranchComponent>,
         resistor_fields},
        {"ThermalPathComponent",
         &get_branch_component<ThermalPathComponent>,
         thermal_path_fields},
        {"FissionGeneratorComponent",
         &get_branch_component<FissionGeneratorComponent>,
         fission_generator_fields},
    }};
    return schemas;
}

} // namespace space_command
