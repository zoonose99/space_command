#pragma once

#include "space_command/branch_registry.hpp"

#include <cmath>

namespace space_command {

[[nodiscard]] inline bool is_fixed_electrical_ground(
    const NodeRegistry& nodes,
    NodeId node) noexcept {
    const auto* boundary = nodes.get_component<BoundaryComponent>(node);
    const auto* potential =
        nodes.get_component<ElectricalPotentialComponent>(node);
    return boundary != nullptr &&
           boundary->kind == BoundaryKind::electrical_ground &&
           potential != nullptr && potential->fixed &&
           potential->voltage_volts == 0.0;
}

[[nodiscard]] inline bool is_valid_electrical_bus(
    const ElectricalBusComponent& bus) noexcept {
    return std::isfinite(bus.nominal_voltage_volts) &&
           bus.nominal_voltage_volts > 0.0;
}

[[nodiscard]] inline bool is_valid_electrical_bus(
    const NodeRegistry& nodes,
    NodeId node) noexcept {
    const auto* bus = nodes.get_component<ElectricalBusComponent>(node);
    return bus != nullptr && is_valid_electrical_bus(*bus);
}

[[nodiscard]] inline bool is_valid_electrical_generator(
    const ElectricalGeneratorBranchComponent& generator) noexcept {
    return std::isfinite(generator.setpoint_power_w) &&
           std::isfinite(generator.rated_power_w) &&
           std::isfinite(generator.ramp_rate_w_per_second) &&
           std::isfinite(generator.output_power_w) &&
           std::isfinite(generator.available_power_w) &&
           std::isfinite(generator.current_a) &&
           std::isfinite(generator.voltage_droop_fraction) &&
           generator.rated_power_w > 0.0 &&
           generator.setpoint_power_w >= 0.0 &&
           generator.setpoint_power_w <= generator.rated_power_w &&
           generator.ramp_rate_w_per_second >= 0.0 &&
           generator.output_power_w >= 0.0 &&
           generator.output_power_w <= generator.rated_power_w &&
           generator.available_power_w >= 0.0 &&
           generator.available_power_w <= generator.rated_power_w &&
           generator.current_a >= 0.0 &&
           generator.voltage_droop_fraction > 0.0 &&
           generator.voltage_droop_fraction < 1.0;
}

} // namespace space_command
