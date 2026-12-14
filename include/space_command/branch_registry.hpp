#pragma once

#include "space_command/detail/component_pools.hpp"
#include "space_command/node_registry.hpp"

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace space_command {

/**
 * @brief Generation-checked, non-owning handle to a branch in a BranchRegistry.
 *
 * Destroying a branch invalidates its handle; reusing the slot advances its
 * generation so stale handles do not identify the new branch.
 */
struct BranchId {
    std::uint32_t index;
    std::uint32_t generation;

    friend constexpr bool operator==(const BranchId&, const BranchId&) = default;
};

struct Branch {
    std::string name;
};

/**
 * @brief Non-owning references to the nodes connected by a branch.
 *
 * These NodeIds do not keep endpoint nodes alive. Destroying an endpoint
 * through NodeRegistry can leave this branch stale; use
 * BranchRegistry::connections_are_live() to detect that condition.
 */
struct BranchEndpointsComponent {
    NodeId port_a;
    NodeId port_b;
};

struct ElectricalGeneratorBranchComponent {
    double setpoint_power_w;
    double rated_power_w;
    double ramp_rate_w_per_second;
    double output_power_w;
    double available_power_w{0.0};
    double current_a{0.0};
    double voltage_droop_fraction{0.05};
    bool current_limited{false};
    bool overloaded{false};
};

struct ElectricalLoadBranchComponent {
    double requested_power_w;
    double consumed_power_w;
    bool enabled;
    double current_a{0.0};
    double voltage_volts{0.0};
    double unmet_power_w{0.0};
    bool overloaded{false};
};

struct ElectricalResistorBranchComponent {
    double conductance_siemens;
    double maximum_current_a;
    double current_a{0.0};
    double dissipated_power_w{0.0};
    bool overloaded{false};
};

struct ThermalPathComponent {
    double conductance_w_per_kelvin;
    double maximum_transfer_rate_w;
    double integrity{1.0};
    bool enabled{true};
    // Positive heat transfer is from the branch's port_a to port_b.
    double heat_transfer_rate_w{0.0};
};

struct FissionGeneratorComponent {
    NodeId fuel_inventory_node;
    NodeId thermal_storage_node;
    double electrical_efficiency;
    double maximum_fission_power_w;
};

/**
 * @brief Owns branches and their component storage, but not endpoint nodes.
 *
 * BranchIds are generation-checked handles. Pointers and references returned
 * by this registry are borrowed and may be invalidated by mutations that grow
 * or resize storage, add or remove a component, or destroy a branch. Reacquire
 * borrowed access after mutations.
 */
class BranchRegistry {
public:
    BranchRegistry() = default;
    BranchRegistry(const BranchRegistry&) = delete;
    BranchRegistry& operator=(const BranchRegistry&) = delete;

    /**
     * @brief Creates a branch between two distinct live nodes.
     *
     * Endpoint IDs are non-owning. The caller must coordinate endpoint and
     * branch lifetimes; destroying an endpoint does not destroy this branch.
     * @throws std::invalid_argument for an empty name, stale endpoint, or
     * identical endpoints.
     * @throws std::length_error if no further branch IDs can be allocated.
     */
    [[nodiscard]] BranchId create_branch(
        const NodeRegistry& nodes,
        std::string name,
        NodeId port_a,
        NodeId port_b);

    /**
     * @brief Creates a generator branch from fixed 0 V ground to an electrical
     * bus.
     * @throws std::invalid_argument if the endpoints or generator values are
     * invalid.
     */
    [[nodiscard]] BranchId create_generator_branch(
        const NodeRegistry& nodes,
        std::string name,
        NodeId electrical_bus,
        NodeId ground_reference,
        ElectricalGeneratorBranchComponent generator);
    /**
     * @brief Creates an electrical load branch from a bus to fixed 0 V ground.
     * @throws std::invalid_argument if the endpoints or load values are
     * invalid.
     */
    [[nodiscard]] BranchId create_load_branch(
        const NodeRegistry& nodes,
        std::string name,
        NodeId electrical_bus,
        NodeId ground_reference,
        ElectricalLoadBranchComponent load);
    /**
     * @brief Creates a resistor branch between eligible electrical endpoints.
     * @throws std::invalid_argument if endpoints or resistor values are
     * invalid.
     */
    [[nodiscard]] BranchId create_resistor_branch(
        const NodeRegistry& nodes,
        std::string name,
        NodeId port_a,
        NodeId port_b,
        ElectricalResistorBranchComponent resistor);
    /**
     * @brief Creates a thermal path between two distinct nodes with thermal
     * storage.
     * @throws std::invalid_argument if either endpoint or path values are
     * invalid.
     */
    [[nodiscard]] BranchId create_thermal_path_branch(
        const NodeRegistry& nodes,
        std::string name,
        NodeId port_a,
        NodeId port_b,
        ThermalPathComponent thermal_path);

    /**
     * @brief Destroys a branch and removes its components, not its endpoints.
     * @return true if destroyed; false if @p branch is stale.
     */
    [[nodiscard]] bool destroy_branch(BranchId branch);
    [[nodiscard]] bool contains(BranchId branch) const noexcept;

    /**
     * @brief Gets a borrowed branch pointer.
     * @return A pointer valid until an invalidating registry mutation, or
     * nullptr if @p branch is stale.
     */
    [[nodiscard]] Branch* get_branch(BranchId branch) noexcept;
    /** @copydoc get_branch(BranchId) */
    [[nodiscard]] const Branch* get_branch(BranchId branch) const noexcept;

    /**
     * @brief Checks whether every live branch has two live node endpoints.
     *
     * This is a validation only; it does not repair or remove stale branches.
     */
    [[nodiscard]] bool connections_are_live(const NodeRegistry& nodes) const noexcept;

    template <typename Visitor>
    void for_each_branch(Visitor&& visitor) const {
        for (std::size_t index = 0; index < slots_.size(); ++index) {
            const auto& slot = slots_[index];
            if (slot.alive) {
                visitor(BranchId{static_cast<std::uint32_t>(index), slot.generation});
            }
        }
    }

    /**
     * @brief Adds a component value owned by this registry.
     * @return A borrowed reference that may be invalidated by storage-changing
     * registry mutations.
     * @throws std::invalid_argument if @p branch is stale.
     * @throws std::logic_error if the branch already has this component type.
     */
    template <typename Component>
    Component& add_component(BranchId branch, Component component) {
        if (!contains(branch)) {
            throw std::invalid_argument("Cannot add a component to an invalid branch ID.");
        }
        return components_.add(branch.index, std::move(component));
    }

    /**
     * @brief Gets a borrowed pointer to a branch component.
     * @return A pointer valid until an invalidating registry mutation, or
     * nullptr if @p branch is stale or lacks the component.
     */
    template <typename Component>
    [[nodiscard]] Component* get_component(BranchId branch) noexcept {
        if (!contains(branch)) {
            return nullptr;
        }
        return components_.get<Component>(branch.index);
    }

    /** @copydoc BranchRegistry::get_component(BranchId) */
    template <typename Component>
    [[nodiscard]] const Component* get_component(BranchId branch) const noexcept {
        if (!contains(branch)) {
            return nullptr;
        }
        return components_.get<Component>(branch.index);
    }

private:
    struct BranchSlot {
        std::uint32_t generation{1};
        bool alive{false};
        Branch value;
    };

    std::vector<BranchSlot> slots_;
    std::vector<std::uint32_t> free_slots_;
    detail::ComponentPools components_;
};

} // namespace space_command
