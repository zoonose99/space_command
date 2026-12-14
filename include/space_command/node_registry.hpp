#pragma once

#include "space_command/detail/component_pools.hpp"

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace space_command {

/**
 * @brief Generation-checked, non-owning handle to a node in a NodeRegistry.
 *
 * A handle is valid only while its registry contains the same live slot
 * generation. Destroying a node invalidates its handle; a reused slot receives
 * a different generation. The default value has generation zero and is
 * intentionally invalid; live slots start at generation one.
 */
struct NodeId {
    std::uint32_t index{0};
    std::uint32_t generation{0};

    friend constexpr bool operator==(const NodeId&, const NodeId&) = default;
};

/**
 * @brief Named entity stored in a NodeRegistry.
 */
struct Node {
    std::string name{};
};

/**
 * @brief Records a node's parent assembly and slot.
 *
 * A default-constructed value has an invalid parent and empty slot; create
 * valid membership through NodeRegistry::attach_module().
 */
struct AssemblyMembershipComponent {
    NodeId parent{};
    std::string slot{};
};

enum class BoundaryKind : std::uint8_t {
    electrical_ground,
    void_space
};

struct BoundaryComponent {
    BoundaryKind kind; ///< Must be explicitly set to a valid boundary kind.
};

struct ElectricalPotentialComponent {
    double voltage_volts{0.0};
    bool fixed{false};
};

struct FluidPressureBoundaryComponent {
    double pressure_pascals{0.0};
};

struct ElectricalBusComponent {
    // Zero denotes an unconfigured bus; a usable bus requires a positive value.
    double nominal_voltage_volts{0.0};
    // Solver result relative to the electrical ground node.
    double solved_voltage_volts{0.0};
    double voltage_tolerance_fraction{0.1};
    bool undervoltage{false};
    bool overvoltage{false};
};

struct FuelInventoryComponent {
    double mass_kg{0.0};
    double capacity_kg{0.0};
    // Available fuel energy before conversion losses is mass_kg times this value.
    // Zero is an unconfigured value; energy per kilogram must be positive to use.
    double specific_energy_j_per_kg{0.0};
};

struct ThermalStorageComponent {
    // Sensible energy is relative to the reference temperature; heat capacity
    // must be positive, and temperature is reference + energy / heat capacity.
    double sensible_energy_j{0.0};
    // Zero is an unconfigured value; usable storage requires positive capacity.
    double heat_capacity_j_per_kelvin{0.0};
    double reference_temperature_kelvin{0.0};
    double maximum_operating_temperature_kelvin{1200.0};
    // Integrity loss per second is scaled by the fractional temperature excess.
    double damage_rate_per_second{0.01};
    double integrity{1.0};
    bool over_temperature{false};
};

struct RadiatorComponent {
    double maximum_rejection_rate_w{0.0};
    double integrity{1.0};
    bool deployed{false};
    double cumulative_rejected_energy_j{0.0};
    double ambient_temperature_kelvin{3.0};
    double thermal_conductance_w_per_kelvin{1.0e6};
    double maximum_operating_temperature_kelvin{1200.0};
    // Integrity loss per second is scaled by the fractional temperature excess.
    double damage_rate_per_second{0.01};
    double rejection_rate_w{0.0};
    bool over_temperature{false};
};

struct SimulationBoundaryNodes {
    NodeId ground{};
    NodeId void_space{};
};

/**
 * @brief Owns nodes and their component storage.
 *
 * NodeIds do not own nodes. Pointers and references returned by this registry
 * are borrowed: registry mutations that grow or resize storage, remove a
 * component, or destroy a node may invalidate them. Reacquire borrowed access
 * after mutations.
 *
 * Assembly membership is maintained within this registry. Branch endpoints
 * are managed by BranchRegistry and are not checked or cleaned up here.
 */
class NodeRegistry {
public:
    NodeRegistry() = default;
    NodeRegistry(const NodeRegistry&) = delete;
    NodeRegistry& operator=(const NodeRegistry&) = delete;

    /**
     * @brief Creates a node and returns its generation-checked handle.
     * @throws std::invalid_argument if @p name is empty.
     * @throws std::length_error if no further node IDs can be allocated.
     */
    [[nodiscard]] NodeId create_node(std::string name);

    /**
     * @brief Destroys a node and removes its components.
     *
     * Destruction is refused if the node has attached child modules. Branch
     * endpoints are not inspected or removed; destroy dependent branches first
     * to avoid leaving stale endpoints.
     *
     * @return true if destroyed; false for a stale handle or a node with
     * attached children.
     */
    [[nodiscard]] bool destroy_node(NodeId node);
    [[nodiscard]] bool contains(NodeId node) const noexcept;

    /**
     * @brief Gets a borrowed node pointer.
     * @return A pointer valid until an invalidating registry mutation, or
     * nullptr if @p node is stale.
     */
    [[nodiscard]] Node* get_node(NodeId node) noexcept;
    /** @copydoc get_node(NodeId) */
    [[nodiscard]] const Node* get_node(NodeId node) const noexcept;

    /**
     * @brief Attaches or moves a node into a parent's named slot.
     *
     * The parent and module must be live and distinct, the slot must be
     * non-empty and unoccupied under that parent, and the operation must not
     * create a cycle. Repeating the current parent/slot succeeds unchanged.
     * On success, @p error is cleared; on failure it describes the reason and
     * membership is unchanged.
     */
    [[nodiscard]] bool attach_module(
        NodeId module,
        NodeId parent,
        std::string slot,
        std::string_view& error);

    /**
     * @brief Removes a node's assembly membership without destroying the node.
     * @param module A live node that currently has a parent/slot membership.
     * @param error Cleared on success; set to the failure reason otherwise.
     * @return true if membership was removed; false for a stale or unattached
     * node.
     */
    [[nodiscard]] bool detach_module(NodeId module, std::string_view& error);

    template <typename Visitor>
    void for_each_node(Visitor&& visitor) const {
        for (std::size_t index = 0; index < slots_.size(); ++index) {
            const auto& slot = slots_[index];
            if (slot.alive) {
                visitor(NodeId{static_cast<std::uint32_t>(index), slot.generation});
            }
        }
    }

    /**
     * @brief Adds a component value owned by this registry.
     * @return A borrowed reference that may be invalidated by storage-changing
     * registry mutations.
     * @throws std::invalid_argument if @p node is stale.
     * @throws std::logic_error if the node already has this component type.
     */
    template <typename Component>
    Component& add_component(NodeId node, Component component) {
        if (!contains(node)) {
            throw std::invalid_argument("Cannot add a component to an invalid node ID.");
        }
        return components_.add(node.index, std::move(component));
    }

    /**
     * @brief Removes a component from a node.
     * @return true if present and removed; false for a stale node or absent
     * component. Any pointer or reference to the removed component is invalid.
     */
    template <typename Component>
    [[nodiscard]] bool remove_component(NodeId node) noexcept {
        return contains(node) && components_.remove<Component>(node.index);
    }

    /**
     * @brief Gets a borrowed pointer to a node component.
     * @return A pointer valid until an invalidating registry mutation, or
     * nullptr if @p node is stale or lacks the component.
     */
    template <typename Component>
    [[nodiscard]] Component* get_component(NodeId node) noexcept {
        if (!contains(node)) {
            return nullptr;
        }

        return components_.get<Component>(node.index);
    }

    /** @copydoc NodeRegistry::get_component(NodeId) */
    template <typename Component>
    [[nodiscard]] const Component* get_component(NodeId node) const noexcept {
        if (!contains(node)) {
            return nullptr;
        }

        return components_.get<Component>(node.index);
    }

private:
    struct NodeSlot {
        std::uint32_t generation{1};
        bool alive{false};
        Node value;
    };

    std::vector<NodeSlot> slots_;
    std::vector<std::uint32_t> free_slots_;
    detail::ComponentPools components_;
};

[[nodiscard]] SimulationBoundaryNodes create_simulation_boundary_nodes(NodeRegistry& nodes);

} // namespace space_command
