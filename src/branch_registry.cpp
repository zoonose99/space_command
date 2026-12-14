#include "space_command/branch_registry.hpp"

#include "space_command/electrical_rules.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace space_command {
namespace {

bool is_electrical_endpoint(const NodeRegistry& nodes, NodeId node) {
    return is_fixed_electrical_ground(nodes, node) ||
           is_valid_electrical_bus(nodes, node);
}

void validate_electrical_endpoints(
    const NodeRegistry& nodes,
    NodeId bus,
    NodeId ground_reference) {
    if (!is_valid_electrical_bus(nodes, bus)) {
        throw std::invalid_argument("Electrical branch requires a valid electrical-bus node.");
    }
    if (!is_fixed_electrical_ground(nodes, ground_reference)) {
        throw std::invalid_argument("Electrical branch requires the fixed 0 V ground node.");
    }
}

void validate_generator(const ElectricalGeneratorBranchComponent& generator) {
    if (!is_valid_electrical_generator(generator)) {
        throw std::invalid_argument("Electrical generator power values are invalid.");
    }
}

void validate_load(const ElectricalLoadBranchComponent& load) {
    if (!std::isfinite(load.requested_power_w) ||
        !std::isfinite(load.consumed_power_w) ||
        !std::isfinite(load.current_a) ||
        !std::isfinite(load.voltage_volts) ||
        !std::isfinite(load.unmet_power_w) ||
        load.requested_power_w < 0.0 || load.consumed_power_w < 0.0 ||
        load.unmet_power_w < 0.0 ||
        (!load.enabled && load.consumed_power_w != 0.0)) {
        throw std::invalid_argument("Electrical load power values are invalid.");
    }
}

void validate_resistor(const ElectricalResistorBranchComponent& resistor) {
    if (!std::isfinite(resistor.conductance_siemens) ||
        !std::isfinite(resistor.maximum_current_a) ||
        !std::isfinite(resistor.current_a) ||
        !std::isfinite(resistor.dissipated_power_w) ||
        resistor.conductance_siemens < 0.0 ||
        resistor.maximum_current_a < 0.0 ||
        resistor.dissipated_power_w < 0.0) {
        throw std::invalid_argument("Electrical resistor values are invalid.");
    }
}

void validate_thermal_path(const ThermalPathComponent& thermal_path) {
    if (!std::isfinite(thermal_path.conductance_w_per_kelvin) ||
        !std::isfinite(thermal_path.maximum_transfer_rate_w) ||
        !std::isfinite(thermal_path.integrity) ||
        !std::isfinite(thermal_path.heat_transfer_rate_w) ||
        thermal_path.conductance_w_per_kelvin < 0.0 ||
        thermal_path.maximum_transfer_rate_w < 0.0 ||
        thermal_path.integrity < 0.0 || thermal_path.integrity > 1.0) {
        throw std::invalid_argument("Thermal path values are invalid.");
    }
}

} // namespace

BranchId BranchRegistry::create_branch(
    const NodeRegistry& nodes,
    std::string name,
    NodeId port_a,
    NodeId port_b) {
    if (name.empty()) {
        throw std::invalid_argument("Branch name must not be empty.");
    }
    if (!nodes.contains(port_a) || !nodes.contains(port_b)) {
        throw std::invalid_argument("Branch endpoints must refer to live nodes.");
    }
    if (port_a == port_b) {
        throw std::invalid_argument("Branch endpoints must be distinct nodes.");
    }

    std::uint32_t index = 0;
    if (free_slots_.empty()) {
        if (slots_.size() >=
            static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
            throw std::length_error("Branch registry is out of IDs.");
        }

        index = static_cast<std::uint32_t>(slots_.size());
        slots_.emplace_back();
        components_.resize(slots_.size());
    } else {
        index = free_slots_.back();
        free_slots_.pop_back();
    }

    auto& slot = slots_[index];
    slot.alive = true;
    slot.value.name = std::move(name);
    const BranchId branch{index, slot.generation};
    components_.add(branch.index, BranchEndpointsComponent{port_a, port_b});
    return branch;
}

BranchId BranchRegistry::create_generator_branch(
    const NodeRegistry& nodes,
    std::string name,
    NodeId electrical_bus,
    NodeId ground_reference,
    ElectricalGeneratorBranchComponent generator) {
    validate_electrical_endpoints(nodes, electrical_bus, ground_reference);
    validate_generator(generator);

    // Positive generation flows from the 0 V reference into the bus.
    const auto branch =
        create_branch(nodes, std::move(name), ground_reference, electrical_bus);
    add_component(branch, std::move(generator));
    return branch;
}

BranchId BranchRegistry::create_load_branch(
    const NodeRegistry& nodes,
    std::string name,
    NodeId electrical_bus,
    NodeId ground_reference,
    ElectricalLoadBranchComponent load) {
    validate_electrical_endpoints(nodes, electrical_bus, ground_reference);
    validate_load(load);

    // Positive consumption flows from the bus back to the 0 V reference.
    const auto branch =
        create_branch(nodes, std::move(name), electrical_bus, ground_reference);
    add_component(branch, std::move(load));
    return branch;
}

BranchId BranchRegistry::create_resistor_branch(
    const NodeRegistry& nodes,
    std::string name,
    NodeId port_a,
    NodeId port_b,
    ElectricalResistorBranchComponent resistor) {
    if (!nodes.contains(port_a) || !nodes.contains(port_b) ||
        !is_electrical_endpoint(nodes, port_a) ||
        !is_electrical_endpoint(nodes, port_b) ||
        (is_fixed_electrical_ground(nodes, port_a) &&
         is_fixed_electrical_ground(nodes, port_b))) {
        throw std::invalid_argument(
            "Electrical resistor endpoints must be buses or one ground reference.");
    }
    validate_resistor(resistor);

    const auto branch = create_branch(
        nodes, std::move(name), port_a, port_b);
    add_component(branch, std::move(resistor));
    return branch;
}

BranchId BranchRegistry::create_thermal_path_branch(
    const NodeRegistry& nodes,
    std::string name,
    NodeId port_a,
    NodeId port_b,
    ThermalPathComponent thermal_path) {
    if (!nodes.contains(port_a) || !nodes.contains(port_b) ||
        nodes.get_component<ThermalStorageComponent>(port_a) == nullptr ||
        nodes.get_component<ThermalStorageComponent>(port_b) == nullptr ||
        port_a == port_b) {
        throw std::invalid_argument(
            "Thermal paths require two distinct nodes with thermal storage.");
    }
    validate_thermal_path(thermal_path);

    const auto branch = create_branch(
        nodes, std::move(name), port_a, port_b);
    add_component(branch, std::move(thermal_path));
    return branch;
}

bool BranchRegistry::destroy_branch(BranchId branch) {
    if (!contains(branch)) {
        return false;
    }

    auto& slot = slots_[branch.index];
    slot.alive = false;
    slot.value.name.clear();
    components_.erase(branch.index);

    if (slot.generation < std::numeric_limits<std::uint32_t>::max()) {
        ++slot.generation;
        free_slots_.push_back(branch.index);
    }
    return true;
}

bool BranchRegistry::contains(BranchId branch) const noexcept {
    return branch.index < slots_.size() && slots_[branch.index].alive &&
           slots_[branch.index].generation == branch.generation;
}

Branch* BranchRegistry::get_branch(BranchId branch) noexcept {
    return contains(branch) ? &slots_[branch.index].value : nullptr;
}

const Branch* BranchRegistry::get_branch(BranchId branch) const noexcept {
    return contains(branch) ? &slots_[branch.index].value : nullptr;
}

bool BranchRegistry::connections_are_live(const NodeRegistry& nodes) const noexcept {
    for (std::size_t index = 0; index < slots_.size(); ++index) {
        const auto& slot = slots_[index];
        if (!slot.alive) {
            continue;
        }

        const auto* endpoints = components_.get<BranchEndpointsComponent>(index);
        if (endpoints == nullptr || !nodes.contains(endpoints->port_a) ||
            !nodes.contains(endpoints->port_b)) {
            return false;
        }
    }
    return true;
}

} // namespace space_command
