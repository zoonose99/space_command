#include "space_command/thermal_network_solver.hpp"

#include "space_command/simulation_time.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace space_command {
namespace {

struct ThermalNodeEntry {
    NodeId id;
    ThermalStorageComponent* storage{nullptr};
    RadiatorComponent* radiator{nullptr};
    double initial_energy_j{0.0};
    double energy_after_input_j{0.0};
    double final_energy_j{0.0};
    double temperature_kelvin{0.0};
    double radiator_rejection_rate_w{0.0};
};

struct ThermalPathEntry {
    ThermalPathComponent* component;
    std::size_t port_a_index;
    std::size_t port_b_index;
    double transfer_rate_w;
};

double temperature_of(
    double sensible_energy_j,
    const ThermalStorageComponent& storage) {
    return storage.reference_temperature_kelvin +
           sensible_energy_j / storage.heat_capacity_j_per_kelvin;
}

double apply_over_temperature_damage(
    double temperature_kelvin,
    double limit_kelvin,
    double damage_rate_per_second,
    double step_seconds,
    double& integrity) {
    if (temperature_kelvin <= limit_kelvin) {
        return 0.0;
    }

    const double excess_fraction =
        (temperature_kelvin - limit_kelvin) / limit_kelvin;
    const double damage = damage_rate_per_second * excess_fraction * step_seconds;
    const double previous_integrity = integrity;
    integrity = std::max(0.0, integrity - damage);
    return previous_integrity - integrity;
}

} // namespace

bool ThermalNetworkSolver::step(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    NodeId heat_source_node,
    double heat_input_energy_j,
    ThermalNetworkStepResult& result,
    std::string_view& error) const {
    const ThermalHeatInput input{heat_source_node, heat_input_energy_j};
    return step(
        nodes,
        branches,
        std::span<const ThermalHeatInput>{&input, 1},
        result,
        error);
}

bool ThermalNetworkSolver::step(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    std::span<const ThermalHeatInput> heat_inputs,
    ThermalNetworkStepResult& result,
    std::string_view& error) const {
    if (!branches.connections_are_live(nodes)) {
        error = "Thermal network has a missing or stale branch endpoint.";
        return false;
    }

    std::vector<ThermalNodeEntry> thermal_nodes;
    bool valid_network = true;
    nodes.for_each_node([&](NodeId node) {
        auto* storage = nodes.get_component<ThermalStorageComponent>(node);
        auto* radiator = nodes.get_component<RadiatorComponent>(node);
        if (radiator != nullptr && storage == nullptr) {
            valid_network = false;
            return;
        }
        if (storage == nullptr) {
            return;
        }

        if (!std::isfinite(storage->sensible_energy_j) ||
            !std::isfinite(storage->heat_capacity_j_per_kelvin) ||
            !std::isfinite(storage->reference_temperature_kelvin) ||
            !std::isfinite(storage->maximum_operating_temperature_kelvin) ||
            !std::isfinite(storage->damage_rate_per_second) ||
            !std::isfinite(storage->integrity) ||
            storage->heat_capacity_j_per_kelvin <= 0.0 ||
            storage->reference_temperature_kelvin < 0.0 ||
            storage->maximum_operating_temperature_kelvin <= 0.0 ||
            storage->damage_rate_per_second < 0.0 ||
            storage->integrity < 0.0 || storage->integrity > 1.0) {
            valid_network = false;
            return;
        }
        const double temperature =
            temperature_of(storage->sensible_energy_j, *storage);
        if (!std::isfinite(temperature) || temperature < 0.0) {
            valid_network = false;
            return;
        }
        if (radiator != nullptr &&
            (!std::isfinite(radiator->maximum_rejection_rate_w) ||
             !std::isfinite(radiator->integrity) ||
             !std::isfinite(radiator->cumulative_rejected_energy_j) ||
             !std::isfinite(radiator->ambient_temperature_kelvin) ||
             !std::isfinite(radiator->thermal_conductance_w_per_kelvin) ||
             !std::isfinite(radiator->maximum_operating_temperature_kelvin) ||
             !std::isfinite(radiator->damage_rate_per_second) ||
             !std::isfinite(radiator->rejection_rate_w) ||
             radiator->maximum_rejection_rate_w < 0.0 ||
             radiator->integrity < 0.0 || radiator->integrity > 1.0 ||
             radiator->cumulative_rejected_energy_j < 0.0 ||
             radiator->ambient_temperature_kelvin < 0.0 ||
             radiator->thermal_conductance_w_per_kelvin < 0.0 ||
             radiator->maximum_operating_temperature_kelvin <= 0.0 ||
             radiator->damage_rate_per_second < 0.0 ||
             radiator->rejection_rate_w < 0.0)) {
            valid_network = false;
            return;
        }

        thermal_nodes.push_back({
            node,
            storage,
            radiator,
            storage->sensible_energy_j,
            storage->sensible_energy_j,
            storage->sensible_energy_j,
            temperature});
    });
    if (!valid_network) {
        error = "Thermal storage or radiator component is invalid.";
        return false;
    }

    const auto node_index = [&thermal_nodes](NodeId node) {
        for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
            if (thermal_nodes[index].id == node) {
                return index;
            }
        }
        return thermal_nodes.size();
    };

    std::vector<double> heat_input_by_node_j(thermal_nodes.size(), 0.0);
    double total_heat_input_j = 0.0;
    for (const auto& input : heat_inputs) {
        if (!nodes.contains(input.node) || !std::isfinite(input.energy_j) ||
            input.energy_j < 0.0) {
            error = "Thermal heat source or input energy is invalid.";
            return false;
        }
        const std::size_t input_node_index = node_index(input.node);
        if (input_node_index == thermal_nodes.size()) {
            error = "Thermal heat source node has no thermal storage component.";
            return false;
        }
        heat_input_by_node_j[input_node_index] += input.energy_j;
        total_heat_input_j += input.energy_j;
        if (!std::isfinite(heat_input_by_node_j[input_node_index]) ||
            !std::isfinite(total_heat_input_j)) {
            error = "Thermal heat input accumulation overflow.";
            return false;
        }
    }

    std::vector<ThermalPathEntry> paths;
    branches.for_each_branch([&](BranchId branch) {
        if (!valid_network) {
            return;
        }
        auto* path = branches.get_component<ThermalPathComponent>(branch);
        if (path == nullptr) {
            return;
        }
        const auto* endpoints =
            branches.get_component<BranchEndpointsComponent>(branch);
        if (endpoints == nullptr ||
            !std::isfinite(path->conductance_w_per_kelvin) ||
            !std::isfinite(path->maximum_transfer_rate_w) ||
            !std::isfinite(path->integrity) ||
            !std::isfinite(path->heat_transfer_rate_w) ||
            path->conductance_w_per_kelvin < 0.0 ||
            path->maximum_transfer_rate_w < 0.0 ||
            path->integrity < 0.0 || path->integrity > 1.0) {
            valid_network = false;
            return;
        }
        const std::size_t port_a_index = node_index(endpoints->port_a);
        const std::size_t port_b_index = node_index(endpoints->port_b);
        if (port_a_index == thermal_nodes.size() ||
            port_b_index == thermal_nodes.size() ||
            port_a_index == port_b_index) {
            valid_network = false;
            return;
        }
        paths.push_back({path, port_a_index, port_b_index, 0.0});
    });
    if (!valid_network) {
        error = "Thermal path component or endpoint is invalid.";
        return false;
    }

    const double step_seconds = static_cast<double>(simulation_step_seconds);
    for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
        auto& node = thermal_nodes[index];
        node.energy_after_input_j += heat_input_by_node_j[index];
        node.temperature_kelvin =
            temperature_of(node.energy_after_input_j, *node.storage);
        if (!std::isfinite(node.temperature_kelvin) ||
            node.temperature_kelvin < 0.0) {
            error = "Thermal input produced an invalid temperature.";
            return false;
        }
    }

    std::vector<double> outgoing_energy_j(thermal_nodes.size(), 0.0);
    for (auto& path : paths) {
        if (!path.component->enabled || path.component->integrity == 0.0) {
            continue;
        }
        const double temperature_difference =
            thermal_nodes[path.port_a_index].temperature_kelvin -
            thermal_nodes[path.port_b_index].temperature_kelvin;
        const double condition =
            path.component->integrity *
            std::min(
                thermal_nodes[path.port_a_index].storage->integrity,
                thermal_nodes[path.port_b_index].storage->integrity);
        const double rate_limit =
            path.component->maximum_transfer_rate_w *
            condition;
        const double requested_rate =
            path.component->conductance_w_per_kelvin *
            condition * temperature_difference;
        if (!std::isfinite(rate_limit) || !std::isfinite(requested_rate)) {
            error = "Thermal path heat-transfer rate overflow.";
            return false;
        }
        path.transfer_rate_w = std::clamp(
            requested_rate,
            -rate_limit,
            rate_limit);
        const std::size_t source_index =
            path.transfer_rate_w >= 0.0
                ? path.port_a_index
                : path.port_b_index;
        outgoing_energy_j[source_index] +=
            std::abs(path.transfer_rate_w) * step_seconds;
        if (!std::isfinite(outgoing_energy_j[source_index])) {
            error = "Thermal path energy accumulation overflow.";
            return false;
        }
    }

    for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
        auto& node = thermal_nodes[index];
        if (node.radiator == nullptr || !node.radiator->deployed ||
            node.radiator->integrity == 0.0) {
            continue;
        }
        const double temperature_difference =
            std::max(0.0, node.temperature_kelvin -
                              node.radiator->ambient_temperature_kelvin);
        const double requested_radiation_rate_w =
            node.radiator->thermal_conductance_w_per_kelvin *
            temperature_difference;
        if (!std::isfinite(requested_radiation_rate_w)) {
            error = "Radiator heat-rejection rate overflow.";
            return false;
        }
        const double available_radiation_rate_w =
            node.storage->heat_capacity_j_per_kelvin *
            temperature_difference / step_seconds;
        node.radiator_rejection_rate_w = std::min(
            {node.radiator->maximum_rejection_rate_w,
             requested_radiation_rate_w,
             available_radiation_rate_w}) *
            node.radiator->integrity;
        outgoing_energy_j[index] +=
            node.radiator_rejection_rate_w * step_seconds;
        if (!std::isfinite(outgoing_energy_j[index])) {
            error = "Radiator energy accumulation overflow.";
            return false;
        }
    }

    std::vector<double> outgoing_scale(thermal_nodes.size(), 1.0);
    for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
        const auto& node = thermal_nodes[index];
        if (outgoing_energy_j[index] == 0.0) {
            continue;
        }
        const double minimum_temperature_kelvin =
            node.radiator != nullptr && node.radiator->deployed
                ? node.radiator->ambient_temperature_kelvin
                : 0.0;
        const double available_energy_j =
            node.storage->heat_capacity_j_per_kelvin *
            std::max(0.0, node.temperature_kelvin -
                              minimum_temperature_kelvin);
        if (!std::isfinite(available_energy_j)) {
            error = "Thermal storage energy limit overflow.";
            return false;
        }
        outgoing_scale[index] = std::min(
            1.0, available_energy_j / outgoing_energy_j[index]);
    }

    std::vector<double> energy_delta_j(thermal_nodes.size(), 0.0);
    for (auto& path : paths) {
        const std::size_t source_index =
            path.transfer_rate_w >= 0.0
                ? path.port_a_index
                : path.port_b_index;
        path.transfer_rate_w *= outgoing_scale[source_index];
        const double transferred_energy_j =
            path.transfer_rate_w * step_seconds;
        energy_delta_j[path.port_a_index] -= transferred_energy_j;
        energy_delta_j[path.port_b_index] += transferred_energy_j;
    }

    ThermalNetworkStepResult staged_result{};
    staged_result.injected_heat_energy_j = total_heat_input_j;
    for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
        auto& node = thermal_nodes[index];
        if (node.radiator != nullptr) {
            node.radiator_rejection_rate_w *= outgoing_scale[index];
            const double rejected_energy_j =
                node.radiator_rejection_rate_w * step_seconds;
            energy_delta_j[index] -= rejected_energy_j;
            staged_result.rejected_heat_energy_j += rejected_energy_j;
        }
        node.final_energy_j =
            node.energy_after_input_j + energy_delta_j[index];
        node.temperature_kelvin =
            temperature_of(node.final_energy_j, *node.storage);
        if (!std::isfinite(node.final_energy_j) ||
            !std::isfinite(node.temperature_kelvin) ||
            node.temperature_kelvin < 0.0) {
            error = "Thermal network produced an invalid energy or temperature.";
            return false;
        }
        staged_result.stored_heat_change_j +=
            node.final_energy_j - node.initial_energy_j;
        staged_result.maximum_temperature_kelvin =
            std::max(staged_result.maximum_temperature_kelvin,
                     node.temperature_kelvin);
        if (!std::isfinite(staged_result.rejected_heat_energy_j) ||
            !std::isfinite(staged_result.stored_heat_change_j) ||
            !std::isfinite(staged_result.maximum_temperature_kelvin)) {
            error = "Thermal energy accounting overflow.";
            return false;
        }
    }
    staged_result.energy_balance_error_j =
        total_heat_input_j - staged_result.rejected_heat_energy_j -
        staged_result.stored_heat_change_j;
    const double energy_scale = std::max(
        {1.0,
         total_heat_input_j,
         staged_result.rejected_heat_energy_j,
         std::abs(staged_result.stored_heat_change_j)});
    if (!std::isfinite(staged_result.energy_balance_error_j) ||
        std::abs(staged_result.energy_balance_error_j) >
            energy_scale * 1.0e-8) {
        error = "Thermal network failed its energy-balance tolerance.";
        return false;
    }

    std::vector<double> updated_storage_integrity(thermal_nodes.size(), 0.0);
    std::vector<double> updated_radiator_integrity(thermal_nodes.size(), 0.0);
    std::vector<double> updated_radiator_cumulative_energy_j(thermal_nodes.size(), 0.0);
    for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
        const auto& node = thermal_nodes[index];
        updated_storage_integrity[index] = node.storage->integrity;
        const double storage_damage = apply_over_temperature_damage(
            node.temperature_kelvin,
            node.storage->maximum_operating_temperature_kelvin,
            node.storage->damage_rate_per_second,
            step_seconds,
            updated_storage_integrity[index]);
        if (!std::isfinite(storage_damage)) {
            error = "Thermal over-temperature damage calculation overflow.";
            return false;
        }
        if (node.radiator != nullptr) {
            updated_radiator_integrity[index] = node.radiator->integrity;
            const double radiator_damage = apply_over_temperature_damage(
                node.temperature_kelvin,
                node.radiator->maximum_operating_temperature_kelvin,
                node.radiator->damage_rate_per_second,
                step_seconds,
                updated_radiator_integrity[index]);
            updated_radiator_cumulative_energy_j[index] =
                node.radiator->cumulative_rejected_energy_j +
                node.radiator_rejection_rate_w * step_seconds;
            if (!std::isfinite(radiator_damage) ||
                !std::isfinite(updated_radiator_cumulative_energy_j[index])) {
                error = "Radiator damage or cumulative heat calculation overflow.";
                return false;
            }
        }
    }

    for (std::size_t index = 0; index < thermal_nodes.size(); ++index) {
        auto& node = thermal_nodes[index];
        auto& storage = *node.storage;
        storage.sensible_energy_j = node.final_energy_j;
        storage.over_temperature =
            node.temperature_kelvin >
            storage.maximum_operating_temperature_kelvin;
        const double storage_damage = storage.integrity -
                                      updated_storage_integrity[index];
        storage.integrity = updated_storage_integrity[index];
        if (storage.over_temperature) {
            ++staged_result.over_temperature_component_count;
        }
        if (storage_damage > 0.0) {
            ++staged_result.damaged_component_count;
        }
        if (node.radiator != nullptr) {
            auto& radiator = *node.radiator;
            radiator.rejection_rate_w = node.radiator_rejection_rate_w;
            radiator.cumulative_rejected_energy_j =
                updated_radiator_cumulative_energy_j[index];
            radiator.over_temperature =
                node.temperature_kelvin >
                radiator.maximum_operating_temperature_kelvin;
            const double radiator_damage = radiator.integrity -
                                           updated_radiator_integrity[index];
            radiator.integrity = updated_radiator_integrity[index];
            if (radiator.over_temperature) {
                ++staged_result.over_temperature_component_count;
            }
            if (radiator_damage > 0.0) {
                ++staged_result.damaged_component_count;
            }
        }
    }
    for (auto& path : paths) {
        path.component->heat_transfer_rate_w = path.transfer_rate_w;
    }

    result = staged_result;
    error = {};
    return true;
}

} // namespace space_command
