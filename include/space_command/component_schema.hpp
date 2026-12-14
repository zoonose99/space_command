#pragma once

#include "space_command/branch_registry.hpp"

#include <span>
#include <string>
#include <string_view>

namespace space_command {

/**
 * @brief Display category used by the component inspector for a field value.
 *
 * This describes how a value should be presented, not its gameplay meaning or
 * validation rules.
 */
enum class ComponentFieldType {
    text,            ///< Formatted text.
    integer,         ///< Integral numeric value.
    real,            ///< Floating-point numeric value.
    boolean,         ///< True/false value.
    enumeration,     ///< Named enum value.
    entity_reference ///< NodeId or BranchId reference.
};

/**
 * @brief Read-only display metadata for one component field.
 *
 * The schema provides a display name, presentation category, optional unit,
 * and a callback that formats the current value. It contains no prose
 * description of the field's gameplay intent, lore, or effects. Doxygen
 * comments can document that meaning for readers and appear in Doxygen's own
 * XML output, but they are not injected into the runtime inspector; an
 * inspector or wiki consumer must read Doxygen XML or use additional
 * description metadata.
 */
struct ComponentFieldSchema {
    std::string_view name; ///< Label shown for the field.
    ComponentFieldType type; ///< Presentation category for the formatted value.
    std::string_view unit; ///< Optional unit suffix shown after the value.
    /**
     * Formats the field as text.
     *
     * The argument must point to the component type associated with this
     * descriptor. The erased pointer is not runtime type-checked.
     */
    std::string (*read_value)(const void* component);
};

/**
 * @brief Read-only inspector metadata for one node component type.
 *
 * @p get_component returns a borrowed pointer to the component or nullptr when
 * the node does not carry it. @p fields is a read-only view over the
 * component's field descriptors. The runtime inspector displays these
 * descriptors; it does not use this table to control simulation behavior.
 */
struct NodeComponentSchema {
    std::string_view name; ///< Component name displayed by the inspector.
    /**
     * Retrieves the component as an erased pointer.
     * The node and returned pointer follow NodeRegistry's handle and lifetime
     * rules.
     */
    const void* (*get_component)(const NodeRegistry& nodes, NodeId node);
    std::span<const ComponentFieldSchema> fields; ///< Fields exposed for inspection.
};

/**
 * @brief Read-only inspector metadata for one branch component type.
 *
 * @p get_component returns a borrowed pointer to the component or nullptr when
 * the branch does not carry it. @p fields is a read-only view over the
 * component's field descriptors; these descriptors do not drive simulation
 * behavior.
 */
struct BranchComponentSchema {
    std::string_view name; ///< Component name displayed by the inspector.
    /**
     * Retrieves the component as an erased pointer.
     * The branch and returned pointer follow BranchRegistry's handle and
     * lifetime rules.
     */
    const void* (*get_component)(const BranchRegistry& branches, BranchId branch);
    std::span<const ComponentFieldSchema> fields; ///< Fields exposed for inspection.
};

/**
 * @brief Returns the registered node-component inspector schemas.
 * @return Read-only span backed by static descriptor tables; valid for the
 * lifetime of the program.
 */
[[nodiscard]] std::span<const NodeComponentSchema>
node_component_schemas() noexcept;

/**
 * @brief Returns the registered branch-component inspector schemas.
 * @return Read-only span backed by static descriptor tables; valid for the
 * lifetime of the program.
 */
[[nodiscard]] std::span<const BranchComponentSchema>
branch_component_schemas() noexcept;

} // namespace space_command
