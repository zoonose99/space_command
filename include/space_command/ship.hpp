#pragma once

#include "space_command/propulsion_engine.hpp"
#include "space_command/simulation_pipeline.hpp"
#include "space_command/simulation_time.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace space_command {

enum class SystemId : std::uint8_t {
    engines,
    shields,
    weapons,
    count
};

inline constexpr std::size_t system_count = static_cast<std::size_t>(SystemId::count);
struct SystemDefinition {
    SystemId id;
    std::string_view name;
    int minimum_power;
    int maximum_power;
    int initial_power;
};

struct SystemState {
    SystemId id;
    int power;
};

/** Secondary services use integer megawatts rather than primary percentages. */
enum class SecondarySystemId : std::uint8_t {
    life_support,
    sensors,
    count
};

inline constexpr std::size_t secondary_system_count =
    static_cast<std::size_t>(SecondarySystemId::count);

struct SecondarySystemDefinition {
    SecondarySystemId id;
    std::string_view name;
    int minimum_power_megawatts;
    int maximum_power_megawatts;
    int initial_power_megawatts;
};

struct SecondarySystemState {
    SecondarySystemId id;
    int power_megawatts;
};

struct SystemPowerComponent {
    int allocation_percent;
};

/** A secondary-system allotment is an integer number of megawatts. */
struct SecondarySystemPowerComponent {
    int allocation_megawatts{0};
};

struct ShieldChargeComponent {
    double charge_percent;
};

struct WeaponBatteryComponent {
    double charge_percent{0.0};
};

/**
 * Tracks survivable environment quality and crew condition.
 *
 * A fully served life-support load restores environment quality by one point
 * per simulation second; an unpowered load loses one point per second. Crew
 * condition degrades below 50% environment quality.
 */
struct LifeSupportComponent {
    double environment_quality_percent{100.0};
    double crew_health_percent{100.0};
};

/** Sensors provide target contacts only while sufficiently powered. */
struct SensorArrayComponent {
    bool operational{false};
    std::size_t detected_target_count{0};
};

/** Hull integrity is a percentage; damage remaining after shields reduces it. */
struct HullIntegrityComponent {
    double integrity_percent{100.0};
};

/** One repair part restores one hull-integrity point through manual repair. */
struct RepairMaterialsComponent {
    int units{100};
};

/**
 * Simplified hostile ship state used for target practice and basic combat.
 *
 * Living targets fire for damage_per_attack every attack_interval_seconds,
 * regardless of whether the player's sensors detect them. These entities do
 * not simulate propulsion or an independent power network.
 */
struct CombatTargetComponent {
    std::string address;
    double hull_integrity_percent{100.0};
    double shield_charge_percent{100.0};
    double damage_per_attack{10.0};
    std::uint64_t attack_interval_seconds{10};
    std::uint64_t seconds_until_attack{10};
    bool detected{false};
};

struct CombatTargetTelemetry {
    std::string address;
    double hull_integrity_percent{0.0};
    double shield_charge_percent{0.0};
    bool detected{false};
};

struct SimulationClockComponent {
    std::uint64_t elapsed_seconds;
};

using ShipTelemetry = SimulationStepReport;

[[nodiscard]] const std::array<SystemDefinition, system_count>&
system_definitions() noexcept;
[[nodiscard]] const std::array<SecondarySystemDefinition, secondary_system_count>&
secondary_system_definitions() noexcept;

class Ship {
public:
    /** Reactor capacity shared by primary and secondary allocations, in MW. */
    static constexpr int reactor_capacity = 300;
    /** Each primary allocation percentage point requests one megawatt. */
    static constexpr double watts_per_power_percent = 1.0e6;
    /** Each secondary allocation unit is one megawatt. */
    static constexpr double watts_per_secondary_megawatt = 1.0e6;
    static constexpr int weapon_damage_per_shot = 25;

    Ship();

    [[nodiscard]] const NodeRegistry& entities() const noexcept;
    [[nodiscard]] const BranchRegistry& branches() const noexcept;
    [[nodiscard]] bool attach_module(
        NodeId module,
        NodeId parent,
        std::string slot,
        std::string_view& error);
    [[nodiscard]] bool detach_module(NodeId module, std::string_view& error);
    [[nodiscard]] std::array<SystemState, system_count> systems() const;
    [[nodiscard]] std::array<SecondarySystemState, secondary_system_count>
    secondary_systems() const;
    /** Sum of primary percentage-point allocations (each point requests 1 MW). */
    [[nodiscard]] int allocated_power() const;
    [[nodiscard]] int allocated_secondary_power_megawatts() const;
    [[nodiscard]] int total_allocated_power_megawatts() const;
    [[nodiscard]] std::uint64_t elapsed_seconds() const;
    [[nodiscard]] double shield_charge() const;
    [[nodiscard]] ShipTelemetry telemetry() const;
    [[nodiscard]] std::vector<CombatTargetTelemetry> combat_targets() const;
    [[nodiscard]] bool create_combat_target(
        std::string_view id,
        std::string_view& error);
    /** Fires one fully charged 25-point shot at a currently detected target. */
    [[nodiscard]] bool fire_weapon(
        std::string_view target_address,
        std::string_view& error);
    /** Repairs hull immediately at a cost of one repair part per point. */
    [[nodiscard]] bool repair_hull(
        int integrity_points,
        std::string_view& error);
    [[nodiscard]] bool request_engine_start(
        std::string_view address,
        std::string_view& error);
    [[nodiscard]] bool request_engine_stop(
        std::string_view address,
        std::string_view& error);
    [[nodiscard]] bool set_engine_throttle(
        std::string_view address,
        int throttle_percent,
        std::string_view& error);
    [[nodiscard]] bool engine_telemetry(
        std::string_view address,
        PropulsionEngineTelemetry& telemetry,
        std::string_view& error) const;

    [[nodiscard]] bool set_power(SystemId id, int power, std::string_view& error);
    [[nodiscard]] bool set_secondary_power(
        SecondarySystemId id,
        int power_megawatts,
        std::string_view& error);
    [[nodiscard]] bool set_radiator_deployed(bool deployed, std::string_view& error);
    [[nodiscard]] bool advance(std::uint64_t steps, std::string_view& error);

private:
    [[nodiscard]] bool resolve_engine_address(
        std::string_view address,
        NodeId& engine_node,
        std::string_view& error) const;
    [[nodiscard]] bool resolve_target_address(
        std::string_view address,
        NodeId& target_node,
        std::string_view& error) const;
    void advance_gameplay_state();

    NodeRegistry nodes_;
    BranchRegistry branches_;
    SimulationPipeline simulation_pipeline_;

    SimulationBoundaryNodes boundaries_{};
    NodeId ship_node_{};
    NodeId systems_assembly_node_{};
    NodeId combat_targets_assembly_node_{};
    NodeId power_plant_node_{};
    NodeId propulsion_assembly_node_{};
    NodeId clock_node_{};
    NodeId electrical_bus_node_{};
    NodeId fuel_node_{};
    NodeId thermal_node_{};
    NodeId radiator_node_{};
    NodeId propulsion_engine_node_{};
    NodeId propellant_node_{};
    NodeId propulsion_thermal_node_{};
    BranchId generator_branch_{};
    BranchId radiator_path_branch_{};
    BranchId propulsion_thermal_path_branch_{};
    std::array<NodeId, system_count> system_nodes_{};
    std::array<BranchId, system_count> load_branches_{};
    std::array<NodeId, secondary_system_count> secondary_system_nodes_{};
    std::array<BranchId, secondary_system_count> secondary_load_branches_{};
    SimulationStepReport last_step_report_{};
};

[[nodiscard]] bool parse_system_id(std::string_view name, SystemId& id) noexcept;
[[nodiscard]] bool parse_secondary_system_id(
    std::string_view name,
    SecondarySystemId& id) noexcept;

} // namespace space_command
