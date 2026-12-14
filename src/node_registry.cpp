#include "space_command/node_registry.hpp"

#include <limits>
#include <stdexcept>
#include <utility>

namespace space_command {

NodeId NodeRegistry::create_node(std::string name) {
    if (name.empty()) {
        throw std::invalid_argument("Node name must not be empty.");
    }

    std::uint32_t index = 0;
    if (free_slots_.empty()) {
        if (slots_.size() >=
            static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
            throw std::length_error("Node registry is out of IDs.");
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
    return {index, slot.generation};
}

bool NodeRegistry::destroy_node(NodeId node) {
    if (!contains(node)) {
        return false;
    }

    bool has_children = false;
    for_each_node([this, node, &has_children](NodeId candidate) {
        const auto* membership =
            get_component<AssemblyMembershipComponent>(candidate);
        if (membership != nullptr && membership->parent == node) {
            has_children = true;
        }
    });
    if (has_children) {
        return false;
    }

    auto& slot = slots_[node.index];
    slot.alive = false;
    slot.value.name.clear();
    components_.erase(node.index);

    if (slot.generation < std::numeric_limits<std::uint32_t>::max()) {
        ++slot.generation;
        free_slots_.push_back(node.index);
    }
    return true;
}

bool NodeRegistry::attach_module(
    NodeId module,
    NodeId parent,
    std::string slot,
    std::string_view& error) {
    if (!contains(module) || !contains(parent)) {
        error = "Module and parent must refer to live nodes.";
        return false;
    }
    if (module == parent) {
        error = "A module cannot contain itself.";
        return false;
    }
    if (slot.empty()) {
        error = "Module slot must not be empty.";
        return false;
    }

    const auto* current =
        get_component<AssemblyMembershipComponent>(module);
    if (current != nullptr && current->parent == parent &&
        current->slot == slot) {
        error = {};
        return true;
    }

    bool occupied = false;
    for_each_node([this, module, parent, &slot, &occupied](NodeId candidate) {
        if (candidate == module) {
            return;
        }
        const auto* membership =
            get_component<AssemblyMembershipComponent>(candidate);
        if (membership != nullptr && membership->parent == parent &&
            membership->slot == slot) {
            occupied = true;
        }
    });
    if (occupied) {
        error = "Module slot is already occupied.";
        return false;
    }

    NodeId ancestor = parent;
    while (true) {
        if (ancestor == module) {
            error = "Module attachment would create a cycle.";
            return false;
        }
        const auto* membership =
            get_component<AssemblyMembershipComponent>(ancestor);
        if (membership == nullptr) {
            break;
        }
        if (!contains(membership->parent)) {
            error = "Module hierarchy contains an invalid parent.";
            return false;
        }
        ancestor = membership->parent;
    }

    if (current != nullptr) {
        auto* mutable_membership =
            get_component<AssemblyMembershipComponent>(module);
        mutable_membership->parent = parent;
        mutable_membership->slot = std::move(slot);
    } else {
        add_component(
            module, AssemblyMembershipComponent{parent, std::move(slot)});
    }
    error = {};
    return true;
}

bool NodeRegistry::detach_module(NodeId module, std::string_view& error) {
    if (!contains(module)) {
        error = "Module must refer to a live node.";
        return false;
    }
    if (!remove_component<AssemblyMembershipComponent>(module)) {
        error = "Module is not attached to an assembly.";
        return false;
    }
    error = {};
    return true;
}

bool NodeRegistry::contains(NodeId node) const noexcept {
    return node.index < slots_.size() && slots_[node.index].alive &&
           slots_[node.index].generation == node.generation;
}

Node* NodeRegistry::get_node(NodeId node) noexcept {
    return contains(node) ? &slots_[node.index].value : nullptr;
}

const Node* NodeRegistry::get_node(NodeId node) const noexcept {
    return contains(node) ? &slots_[node.index].value : nullptr;
}

SimulationBoundaryNodes create_simulation_boundary_nodes(NodeRegistry& nodes) {
    const auto ground = nodes.create_node("GROUND");
    nodes.add_component(ground, BoundaryComponent{BoundaryKind::electrical_ground});
    nodes.add_component(ground, ElectricalPotentialComponent{0.0, true});

    const auto void_space = nodes.create_node("VOID");
    nodes.add_component(void_space, BoundaryComponent{BoundaryKind::void_space});
    nodes.add_component(void_space, FluidPressureBoundaryComponent{0.0});

    return {ground, void_space};
}

} // namespace space_command
