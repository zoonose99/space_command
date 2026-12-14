#include "space_command/command_processor.hpp"
#include "space_command/component_schema.hpp"
#include "space_command/console.hpp"
#include "space_command/branch_registry.hpp"
#include "space_command/electrical_rules.hpp"
#include "space_command/electrical_network_solver.hpp"
#include "space_command/fission_solver.hpp"
#include "space_command/node_registry.hpp"
#include "space_command/simulation_pipeline.hpp"
#include "space_command/ship.hpp"
#include "space_command/thermal_network_solver.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

class TestContext {
public:
    void check(bool passed, std::string_view expression, int line) {
        ++checks_;
        if (passed) {
            return;
        }

        ++failures_;
        std::cerr << "Failure at line " << line << ": " << expression << '\n';
    }

    int result() const {
        if (failures_ != 0) {
            std::cerr << failures_ << " of " << checks_ << " checks failed.\n";
            return EXIT_FAILURE;
        }

        std::cout << checks_ << " checks passed.\n";
        return EXIT_SUCCESS;
    }

private:
    int checks_{0};
    int failures_{0};
};

#define CHECK(tests, expression) \
    (tests).check(static_cast<bool>(expression), #expression, __LINE__)

bool approximately_equal(double actual, double expected) {
    const double scale = std::max(1.0, std::abs(expected));
    return std::abs(actual - expected) <= scale * 1.0e-9;
}

void check_command_output(
    TestContext& tests,
    space_command::CommandProcessor& commands,
    std::string_view input,
    std::string_view expected_output,
    bool should_continue = true) {
    std::ostringstream output;
    const bool keep_running = commands.execute(input, output);

    CHECK(tests, keep_running == should_continue);
    CHECK(tests, output.str() == std::string{expected_output});
}

void test_system_catalog(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    CommandProcessor commands{ship};
    const auto& definitions = system_definitions();
    const auto systems = ship.systems();
    std::ostringstream help_output;
    std::ostringstream status_output;

    CHECK(tests, commands.execute("help", help_output));
    CHECK(tests, commands.execute("status", status_output));
    CHECK(tests, commands.simulation_running());
    CHECK(tests, definitions.size() == systems.size());

    const auto help = help_output.str();
    const auto status = status_output.str();
    CHECK(tests, help.find("set <system> <power>") != std::string::npos);
    CHECK(tests, help.find("thermal") != std::string::npos);
    CHECK(tests, help.find("radiator <deploy|stow>") != std::string::npos);
    CHECK(tests, help.find("start <engine-address>") != std::string::npos);
    CHECK(tests, help.find("inspect <engine-address>") != std::string::npos);
    CHECK(tests, help.find("pause") != std::string::npos);
    CHECK(tests, help.find("resume") != std::string::npos);
    CHECK(tests, help.find("clear") != std::string::npos);
    CHECK(tests, help.find("secondary <system> <MW>") != std::string::npos);
    CHECK(tests, help.find("life_support (0-100 MW)") != std::string::npos);
    CHECK(tests, help.find("sensors (0-100 MW)") != std::string::npos);
    CHECK(tests, help.find("1-second steps (max 3600)") != std::string::npos);
    for (std::size_t i = 0; i < definitions.size(); ++i) {
        const auto& definition = definitions[i];
        const auto& state = systems[i];

        CHECK(tests, static_cast<std::size_t>(definition.id) == i);
        CHECK(tests, state.id == definition.id);
        CHECK(tests, !definition.name.empty());
        CHECK(tests, definition.minimum_power <= definition.maximum_power);
        CHECK(tests, definition.initial_power >= definition.minimum_power);
        CHECK(tests, definition.initial_power <= definition.maximum_power);
        CHECK(tests, state.power == definition.initial_power);
        const auto help_entry = std::string{definition.name} + " (" +
                                std::to_string(definition.minimum_power) + '-' +
                                std::to_string(definition.maximum_power) + "%)";
        CHECK(tests, help.find(help_entry) != std::string::npos);
        const auto status_entry = "  " + std::string{definition.name} + ": " +
                                  std::to_string(definition.initial_power) + "%\n";
        CHECK(tests, status.find(status_entry) != std::string::npos);

        SystemId parsed_id{};
        CHECK(tests, parse_system_id(definition.name, parsed_id));
        CHECK(tests, parsed_id == definition.id);

        for (std::size_t other = i + 1; other < definitions.size(); ++other) {
            CHECK(tests, definition.name != definitions[other].name);
        }
    }

    const auto& secondary_definitions = secondary_system_definitions();
    const auto secondary_systems = ship.secondary_systems();
    CHECK(tests, secondary_definitions.size() == secondary_systems.size());
    CHECK(tests, secondary_systems[0].power_megawatts == 5);
    CHECK(tests, secondary_systems[1].power_megawatts == 0);
    CHECK(tests, ship.total_allocated_power_megawatts() == 75);
    for (std::size_t i = 0; i < secondary_definitions.size(); ++i) {
        CHECK(tests, static_cast<std::size_t>(secondary_definitions[i].id) == i);
        CHECK(tests, secondary_systems[i].id == secondary_definitions[i].id);
        CHECK(tests, secondary_definitions[i].minimum_power_megawatts == 0);
        CHECK(tests, secondary_systems[i].power_megawatts ==
                        secondary_definitions[i].initial_power_megawatts);
    }

    SystemId unchanged_id = SystemId::shields;
    CHECK(tests, !parse_system_id("unknown", unchanged_id));
    CHECK(tests, unchanged_id == SystemId::shields);
}

struct TestDomainComponent {
    int value;
};

void test_node_registry_boundaries(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;
    const auto boundaries = create_simulation_boundary_nodes(nodes);

    CHECK(tests, nodes.contains(boundaries.ground));
    CHECK(tests, nodes.contains(boundaries.void_space));
    CHECK(tests, boundaries.ground != boundaries.void_space);
    const auto* ground_node = nodes.get_node(boundaries.ground);
    const auto* void_node = nodes.get_node(boundaries.void_space);
    CHECK(tests, ground_node != nullptr && ground_node->name == "GROUND");
    CHECK(tests, void_node != nullptr && void_node->name == "VOID");

    const auto* ground_boundary = nodes.get_component<BoundaryComponent>(boundaries.ground);
    const auto* ground_potential =
        nodes.get_component<ElectricalPotentialComponent>(boundaries.ground);
    CHECK(tests, ground_boundary != nullptr);
    CHECK(tests, ground_boundary != nullptr &&
                     ground_boundary->kind == BoundaryKind::electrical_ground);
    CHECK(tests, ground_potential != nullptr);
    CHECK(tests, ground_potential != nullptr && ground_potential->voltage_volts == 0.0);
    CHECK(tests, ground_potential != nullptr && ground_potential->fixed);
    CHECK(tests, nodes.get_component<FluidPressureBoundaryComponent>(boundaries.ground) == nullptr);

    const auto* void_boundary = nodes.get_component<BoundaryComponent>(boundaries.void_space);
    const auto* void_pressure =
        nodes.get_component<FluidPressureBoundaryComponent>(boundaries.void_space);
    CHECK(tests, void_boundary != nullptr);
    CHECK(tests, void_boundary != nullptr && void_boundary->kind == BoundaryKind::void_space);
    CHECK(tests, void_pressure != nullptr);
    CHECK(tests, void_pressure != nullptr && void_pressure->pressure_pascals == 0.0);
    CHECK(tests, nodes.get_component<ElectricalPotentialComponent>(boundaries.void_space) == nullptr);

    nodes.add_component(boundaries.void_space, TestDomainComponent{42});
    const auto* added_component = nodes.get_component<TestDomainComponent>(boundaries.void_space);
    CHECK(tests, added_component != nullptr);
    CHECK(tests, added_component != nullptr && added_component->value == 42);

    const auto stale_id = nodes.create_node("TEMPORARY");
    nodes.add_component(stale_id, TestDomainComponent{7});
    CHECK(tests, nodes.destroy_node(stale_id));
    CHECK(tests, !nodes.contains(stale_id));
    const auto replacement_id = nodes.create_node("REPLACEMENT");
    CHECK(tests, replacement_id.index == stale_id.index);
    CHECK(tests, replacement_id.generation != stale_id.generation);
    CHECK(tests, nodes.get_component<TestDomainComponent>(replacement_id) == nullptr);
    CHECK(tests, !nodes.destroy_node(stale_id));
}

void test_module_assembly_relationships(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;
    const auto root = nodes.create_node("ROOT");
    const auto child = nodes.create_node("CHILD");
    const auto other_child = nodes.create_node("OTHER_CHILD");
    std::string_view error;

    CHECK(tests, nodes.attach_module(child, root, "engine", error));
    CHECK(tests, error.empty());
    CHECK(tests, !nodes.attach_module(other_child, root, "engine", error));
    CHECK(tests, error == "Module slot is already occupied.");
    CHECK(tests, !nodes.attach_module(root, child, "cycle", error));
    CHECK(tests, error == "Module attachment would create a cycle.");
    CHECK(tests, !nodes.destroy_node(root));
    CHECK(tests, nodes.detach_module(child, error));
    CHECK(tests, nodes.destroy_node(root));
    CHECK(tests, !nodes.detach_module(child, error));
    CHECK(tests, error == "Module is not attached to an assembly.");
}

void test_generation_components(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;

    const auto bus_node = nodes.create_node("EPS_MAIN");
    nodes.add_component(bus_node, ElectricalBusComponent{100000.0, 100000.0});
    const auto* bus = nodes.get_component<ElectricalBusComponent>(bus_node);
    CHECK(tests, bus != nullptr);
    CHECK(tests, bus != nullptr && bus->nominal_voltage_volts == 100000.0);
    CHECK(tests, bus != nullptr && bus->solved_voltage_volts == 100000.0);

    const auto fuel_node = nodes.create_node("FISSION_FUEL");
    nodes.add_component(fuel_node, FuelInventoryComponent{2.0, 10.0, 8.2e13});
    const auto* fuel = nodes.get_component<FuelInventoryComponent>(fuel_node);
    CHECK(tests, fuel != nullptr);
    CHECK(tests, fuel != nullptr && fuel->mass_kg == 2.0);
    CHECK(tests, fuel != nullptr && fuel->capacity_kg == 10.0);
    CHECK(tests, fuel != nullptr && fuel->specific_energy_j_per_kg == 8.2e13);

    const auto reactor_node = nodes.create_node("REACTOR_CORE");
    nodes.add_component(
        reactor_node, ThermalStorageComponent{1.2e9, 1.0e6, 300.0});
    const auto* thermal = nodes.get_component<ThermalStorageComponent>(reactor_node);
    CHECK(tests, thermal != nullptr);
    CHECK(tests, thermal != nullptr && thermal->sensible_energy_j == 1.2e9);
    CHECK(tests, thermal != nullptr && thermal->heat_capacity_j_per_kelvin == 1.0e6);
    CHECK(tests, thermal != nullptr && thermal->reference_temperature_kelvin == 300.0);
}

void test_electrical_generator_and_load_branches(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;
    const auto boundaries = create_simulation_boundary_nodes(nodes);
    const auto bus = nodes.create_node("EPS_MAIN");
    nodes.add_component(bus, ElectricalBusComponent{100000.0, 0.0});

    BranchRegistry branches;
    const auto generator = branches.create_generator_branch(
        nodes,
        "GEN_FISSION_A",
        bus,
        boundaries.ground,
        ElectricalGeneratorBranchComponent{50.0e6, 50.0e6, 150.0e6, 0.0});
    const auto load = branches.create_load_branch(
        nodes,
        "LOAD_THRUSTERS",
        bus,
        boundaries.ground,
        ElectricalLoadBranchComponent{2.2e6, 0.0, true});

    const auto* generator_endpoints =
        branches.get_component<BranchEndpointsComponent>(generator);
    const auto* generator_data =
        branches.get_component<ElectricalGeneratorBranchComponent>(generator);
    const auto* load_endpoints = branches.get_component<BranchEndpointsComponent>(load);
    const auto* load_data = branches.get_component<ElectricalLoadBranchComponent>(load);

    CHECK(tests, branches.contains(generator));
    CHECK(tests, branches.contains(load));
    CHECK(tests, generator != load);
    CHECK(tests, generator_endpoints != nullptr);
    CHECK(tests, generator_endpoints != nullptr &&
                     generator_endpoints->port_a == boundaries.ground);
    CHECK(tests, generator_endpoints != nullptr &&
                     generator_endpoints->port_b == bus);
    CHECK(tests, generator_data != nullptr);
    CHECK(tests, generator_data != nullptr &&
                     generator_data->setpoint_power_w == 50.0e6);
    CHECK(tests, generator_data != nullptr &&
                     is_valid_electrical_generator(*generator_data));
    CHECK(tests, generator_data != nullptr &&
                     generator_data->ramp_rate_w_per_second == 150.0e6);
    CHECK(tests, load_endpoints != nullptr);
    CHECK(tests, load_endpoints != nullptr && load_endpoints->port_a == bus);
    CHECK(tests, load_endpoints != nullptr &&
                     load_endpoints->port_b == boundaries.ground);
    CHECK(tests, load_data != nullptr && load_data->requested_power_w == 2.2e6);
    CHECK(tests, branches.connections_are_live(nodes));

    bool rejected_wrong_ground = false;
    try {
        (void)branches.create_load_branch(
            nodes,
            "LOAD_BAD_GROUND",
            bus,
            boundaries.void_space,
            ElectricalLoadBranchComponent{1.0, 0.0, true});
    } catch (const std::invalid_argument&) {
        rejected_wrong_ground = true;
    }
    CHECK(tests, rejected_wrong_ground);

    bool rejected_invalid_power = false;
    try {
        (void)branches.create_generator_branch(
            nodes,
            "GEN_BAD_RATING",
            bus,
            boundaries.ground,
            ElectricalGeneratorBranchComponent{60.0e6, 50.0e6, 1.0e6, 0.0});
    } catch (const std::invalid_argument&) {
        rejected_invalid_power = true;
    }
    CHECK(tests, rejected_invalid_power);

    auto invalid_generator =
        ElectricalGeneratorBranchComponent{10.0, 10.0, 1.0, 0.0};
    invalid_generator.current_a = -1.0;
    CHECK(tests, !is_valid_electrical_generator(invalid_generator));
    bool rejected_invalid_current = false;
    try {
        (void)branches.create_generator_branch(
            nodes, "GEN_BAD_CURRENT", bus, boundaries.ground, invalid_generator);
    } catch (const std::invalid_argument&) {
        rejected_invalid_current = true;
    }
    CHECK(tests, rejected_invalid_current);

    bool rejected_stale_endpoint = false;
    try {
        (void)branches.create_branch(
            nodes,
            "BRANCH_STALE_ENDPOINT",
            NodeId{bus.index, bus.generation + 1},
            boundaries.ground);
    } catch (const std::invalid_argument&) {
        rejected_stale_endpoint = true;
    }
    CHECK(tests, rejected_stale_endpoint);

    CHECK(tests, branches.destroy_branch(generator));
    CHECK(tests, !branches.contains(generator));
    const auto replacement = branches.create_branch(
        nodes, "REPLACEMENT_BRANCH", bus, boundaries.ground);
    CHECK(tests, replacement.index == generator.index);
    CHECK(tests, replacement.generation != generator.generation);
    CHECK(tests, branches.get_component<ElectricalGeneratorBranchComponent>(replacement) ==
                     nullptr);
    CHECK(tests, !branches.destroy_branch(generator));

    CHECK(tests, nodes.destroy_node(bus));
    CHECK(tests, !branches.connections_are_live(nodes));
}

void test_electrical_network_solver(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;
    const auto boundaries = create_simulation_boundary_nodes(nodes);
    const auto bus_a = nodes.create_node("EPS_A");
    const auto bus_b = nodes.create_node("EPS_B");
    const auto isolated_bus = nodes.create_node("EPS_ISOLATED");
    nodes.add_component(bus_a, ElectricalBusComponent{100.0, 0.0});
    nodes.add_component(bus_b, ElectricalBusComponent{100.0, 0.0});
    nodes.add_component(isolated_bus, ElectricalBusComponent{100.0, 0.0});

    BranchRegistry branches;
    const auto generator = branches.create_generator_branch(
        nodes,
        "GENERATOR",
        bus_a,
        boundaries.ground,
        ElectricalGeneratorBranchComponent{200.0, 200.0, 200.0, 0.0});
    const auto load_a = branches.create_load_branch(
        nodes,
        "LOAD_A",
        bus_a,
        boundaries.ground,
        ElectricalLoadBranchComponent{100.0, 0.0, true});
    const auto load_b = branches.create_load_branch(
        nodes,
        "LOAD_B",
        bus_b,
        boundaries.ground,
        ElectricalLoadBranchComponent{100.0, 0.0, true});
    const auto tie = branches.create_resistor_branch(
        nodes,
        "CROSS_TIE",
        bus_a,
        bus_b,
        ElectricalResistorBranchComponent{1.0, 10.0});
    auto* load_a_state =
        branches.get_component<ElectricalLoadBranchComponent>(load_a);
    auto* load_b_state =
        branches.get_component<ElectricalLoadBranchComponent>(load_b);
    auto* tie_state =
        branches.get_component<ElectricalResistorBranchComponent>(tie);
    auto* generator_state =
        branches.get_component<ElectricalGeneratorBranchComponent>(generator);
    generator_state->available_power_w = 200.0;

    ElectricalNetworkSolver solver;
    ElectricalNetworkSolveResult result{};
    std::string_view error;
    CHECK(tests, solver.solve(nodes, branches, result, error));
    CHECK(tests, error.empty());
    CHECK(tests, nodes.get_component<ElectricalBusComponent>(bus_a)->solved_voltage_volts >
                     nodes.get_component<ElectricalBusComponent>(bus_b)->solved_voltage_volts);
    CHECK(tests, nodes.get_component<ElectricalBusComponent>(bus_a)->solved_voltage_volts > 0.0);
    CHECK(tests, tie_state->current_a > 0.0);
    CHECK(tests, approximately_equal(
                     generator_state->current_a,
                     load_a_state->current_a + tie_state->current_a));
    CHECK(tests, approximately_equal(tie_state->current_a, load_b_state->current_a));
    CHECK(tests, approximately_equal(
                     result.generated_power_w,
                     result.consumed_power_w + result.resistive_loss_power_w));
    CHECK(tests, approximately_equal(result.power_balance_error_w, 0.0));
    CHECK(tests, result.maximum_kcl_residual_a < 1.0e-8);
    CHECK(tests, result.disconnected_bus_count == 1);
    CHECK(tests, result.unmet_load_power_w >= 0.0);

    generator_state->available_power_w = 50.0;
    CHECK(tests, solver.solve(nodes, branches, result, error));
    CHECK(tests, generator_state->current_limited);
    CHECK(tests, generator_state->overloaded);
    CHECK(tests, result.unmet_load_power_w > 0.0);
    CHECK(tests, result.undervoltage_bus_count == 3);
    CHECK(tests, generator_state->current_a <= 0.5);
    CHECK(tests, result.maximum_kcl_residual_a < 1.0e-8);
    CHECK(tests, std::abs(result.power_balance_error_w) <
                     result.generated_power_w * 1.0e-8);

    NodeRegistry floating_nodes;
    const auto floating_boundaries =
        create_simulation_boundary_nodes(floating_nodes);
    const auto floating_a = floating_nodes.create_node("FLOAT_A");
    const auto floating_b = floating_nodes.create_node("FLOAT_B");
    floating_nodes.add_component(floating_a, ElectricalBusComponent{100.0, 0.0});
    floating_nodes.add_component(floating_b, ElectricalBusComponent{100.0, 0.0});
    BranchRegistry floating_branches;
    const auto floating_tie = floating_branches.create_resistor_branch(
        floating_nodes,
        "FLOATING_TIE",
        floating_a,
        floating_b,
        ElectricalResistorBranchComponent{1.0, 0.0});
    CHECK(tests, !solver.solve(floating_nodes, floating_branches, result, error));
    CHECK(tests, error.find("floating or has a singular") != std::string_view::npos);
    CHECK(tests, floating_branches.get_component<ElectricalResistorBranchComponent>(
                     floating_tie)->current_a == 0.0);
    CHECK(tests, floating_nodes.get_component<ElectricalBusComponent>(floating_a)
                     ->solved_voltage_volts == 0.0);
    CHECK(tests, floating_nodes.contains(floating_boundaries.ground));
}

void test_thermal_network_solver(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;
    const auto reactor = nodes.create_node("THERMAL_REACTOR");
    nodes.add_component(
        reactor, ThermalStorageComponent{10000.0, 100.0, 300.0, 350.0, 0.1});
    nodes.add_component(
        reactor, RadiatorComponent{10000.0, 1.0, true, 0.0, 300.0, 10.0, 350.0, 0.1});

    BranchRegistry branches;
    ThermalNetworkSolver solver;
    ThermalNetworkStepResult result{};
    std::string_view error;

    CHECK(tests, solver.step(nodes, branches, reactor, 0.0, result, error));
    auto* thermal = nodes.get_component<ThermalStorageComponent>(reactor);
    auto* radiator = nodes.get_component<RadiatorComponent>(reactor);
    CHECK(tests, error.empty());
    CHECK(tests, approximately_equal(result.rejected_heat_energy_j, 1000.0));
    CHECK(tests, approximately_equal(result.stored_heat_change_j, -1000.0));
    CHECK(tests, result.energy_balance_error_j == 0.0);
    CHECK(tests, thermal->over_temperature);
    CHECK(tests, radiator->over_temperature);
    CHECK(tests, thermal->integrity < 1.0);
    CHECK(tests, radiator->integrity < 1.0);
    CHECK(tests, result.over_temperature_component_count == 2);
    CHECK(tests, result.damaged_component_count == 2);

    radiator->deployed = false;
    const double energy_before_stowed_step = thermal->sensible_energy_j;
    const double rejected_before_stowed_step =
        radiator->cumulative_rejected_energy_j;
    CHECK(tests, solver.step(nodes, branches, reactor, 0.0, result, error));
    CHECK(tests, result.rejected_heat_energy_j == 0.0);
    CHECK(tests, thermal->sensible_energy_j == energy_before_stowed_step);
    CHECK(tests, radiator->cumulative_rejected_energy_j ==
                     rejected_before_stowed_step);

    radiator->deployed = true;
    radiator->integrity = 0.5;
    CHECK(tests, solver.step(nodes, branches, reactor, 0.0, result, error));
    CHECK(tests, approximately_equal(result.rejected_heat_energy_j, 450.0));
    CHECK(tests, radiator->rejection_rate_w < 500.0);

    NodeRegistry ambient_nodes;
    const auto ambient_radiator = ambient_nodes.create_node("AMBIENT_RADIATOR");
    ambient_nodes.add_component(
        ambient_radiator, ThermalStorageComponent{0.0, 100.0, 300.0});
    ambient_nodes.add_component(
        ambient_radiator,
        RadiatorComponent{10000.0, 1.0, true, 0.0, 300.0, 10000.0});
    BranchRegistry ambient_branches;
    CHECK(tests, solver.step(
                     ambient_nodes, ambient_branches, ambient_radiator, 0.0,
                     result, error));
    auto* ambient_storage =
        ambient_nodes.get_component<ThermalStorageComponent>(ambient_radiator);
    CHECK(tests, result.rejected_heat_energy_j == 0.0);
    CHECK(tests, ambient_storage != nullptr);
    CHECK(tests, ambient_storage != nullptr &&
                     ambient_storage->sensible_energy_j == 0.0);
    ambient_storage->sensible_energy_j = 100.0;
    CHECK(tests, solver.step(
                     ambient_nodes, ambient_branches, ambient_radiator, 0.0,
                     result, error));
    CHECK(tests, approximately_equal(result.rejected_heat_energy_j, 100.0));
    CHECK(tests, ambient_storage->sensible_energy_j == 0.0);
}

void test_fission_energy_flows(TestContext& tests) {
    using namespace space_command;

    NodeRegistry nodes;
    const auto boundaries = create_simulation_boundary_nodes(nodes);
    const auto bus = nodes.create_node("EPS_FISSION");
    nodes.add_component(bus, ElectricalBusComponent{100000.0, 0.0});
    const auto fuel_node = nodes.create_node("FISSION_FUEL");
    nodes.add_component(fuel_node, FuelInventoryComponent{0.01, 0.02, 8.2e13});
    const auto reactor_node = nodes.create_node("REACTOR_THERMAL");
    nodes.add_component(reactor_node, ThermalStorageComponent{0.0, 1.0e6, 300.0});
    const auto radiator_node = nodes.create_node("RADIATOR_THERMAL");
    nodes.add_component(radiator_node, ThermalStorageComponent{0.0, 1.0e6, 300.0});

    BranchRegistry branches;
    const auto generator = branches.create_generator_branch(
        nodes,
        "GEN_FISSION",
        bus,
        boundaries.ground,
        ElectricalGeneratorBranchComponent{100.0e6, 100.0e6, 50.0e6, 0.0});
    branches.add_component(
        generator, FissionGeneratorComponent{fuel_node, reactor_node, 0.4, 200.0e6});
    const auto first_load = branches.create_load_branch(
        nodes,
        "LOAD_THRUSTERS",
        bus,
        boundaries.ground,
        ElectricalLoadBranchComponent{60.0e6, 0.0, true});
    const auto second_load = branches.create_load_branch(
        nodes,
        "LOAD_LIFE_SUPPORT",
        bus,
        boundaries.ground,
        ElectricalLoadBranchComponent{50.0e6, 0.0, true});

    SimulationPipeline solver;
    SimulationStepReport result{};
    std::string_view error = "stale error";
    auto* fuel = nodes.get_component<FuelInventoryComponent>(fuel_node);
    auto* thermal = nodes.get_component<ThermalStorageComponent>(reactor_node);
    auto* generator_state =
        branches.get_component<ElectricalGeneratorBranchComponent>(generator);
    auto* first_load_state =
        branches.get_component<ElectricalLoadBranchComponent>(first_load);
    auto* second_load_state =
        branches.get_component<ElectricalLoadBranchComponent>(second_load);
    const double initial_fuel_mass = fuel->mass_kg;

    CHECK(tests, solver.step(nodes, branches, generator, result, error));
    CHECK(tests, error.empty());
    CHECK(tests, result.generator_output_power_w > 0.0);
    CHECK(tests, result.generator_output_power_w < 50.0e6);
    CHECK(tests, approximately_equal(
                     result.generator_output_power_w,
                     result.load_consumed_power_w));
    CHECK(tests, result.unmet_load_power_w > 0.0);
    CHECK(tests, result.undervoltage_bus_count == 1);
    CHECK(tests, result.maximum_kcl_residual_a < 1.0e-8);
    CHECK(tests, std::abs(result.electrical_power_balance_error_w) <
                     result.generator_output_power_w * 1.0e-8);
    CHECK(tests, std::abs(result.thermal_energy_balance_error_j) <
                     result.waste_heat_energy_j * 1.0e-8);
    CHECK(tests, approximately_equal(
                     first_load_state->consumed_power_w +
                         second_load_state->consumed_power_w,
                     result.load_consumed_power_w));
    CHECK(tests, approximately_equal(
                     result.fission_energy_j,
                     result.electrical_energy_j / 0.4));
    CHECK(tests, approximately_equal(
                     result.waste_heat_energy_j,
                     result.fission_energy_j - result.electrical_energy_j));
    CHECK(tests, result.rejected_heat_energy_j == 0.0);
    CHECK(tests, approximately_equal(
                     result.thermal_storage_change_j, result.waste_heat_energy_j));
    CHECK(tests, approximately_equal(
                     result.fission_energy_j,
                     result.electrical_energy_j + result.waste_heat_energy_j));
    CHECK(tests, approximately_equal(
                     (initial_fuel_mass - fuel->mass_kg) *
                         fuel->specific_energy_j_per_kg,
                     result.fission_energy_j));
    CHECK(tests, approximately_equal(
                     thermal->sensible_energy_j, result.waste_heat_energy_j));
    CHECK(tests, approximately_equal(
                     generator_state->output_power_w,
                     result.generator_output_power_w));

    const double valid_generator_current_a = generator_state->current_a;
    generator_state->current_a = -1.0;
    SimulationStepReport invalid_step_result{};
    std::string_view invalid_generator_error;
    CHECK(tests, !solver.step(
                     nodes,
                     branches,
                     generator,
                     invalid_step_result,
                     invalid_generator_error));
    CHECK(tests, invalid_generator_error ==
                     "Electrical generator power state is invalid.");
    generator_state->current_a = valid_generator_current_a;

    const double previous_output_power_w = generator_state->output_power_w;
    CHECK(tests, solver.step(nodes, branches, generator, result, error));
    CHECK(tests, result.generator_output_power_w > previous_output_power_w);
    CHECK(tests, result.generator_output_power_w <= previous_output_power_w + 50.0e6);
    CHECK(tests, approximately_equal(
                     result.waste_heat_energy_j,
                     result.fission_energy_j - result.electrical_energy_j));

    first_load_state->enabled = false;
    second_load_state->enabled = false;
    const double thermal_before_idle_step = thermal->sensible_energy_j;
    const double fuel_before_idle_step = fuel->mass_kg;
    CHECK(tests, solver.step(nodes, branches, generator, result, error));
    CHECK(tests, result.generator_output_power_w == 0.0);
    CHECK(tests, result.fission_energy_j == 0.0);
    CHECK(tests, first_load_state->consumed_power_w == 0.0);
    CHECK(tests, second_load_state->consumed_power_w == 0.0);
    CHECK(tests, thermal->sensible_energy_j == thermal_before_idle_step);
    CHECK(tests, fuel->mass_kg == fuel_before_idle_step);

    first_load_state->enabled = true;
    second_load_state->enabled = true;
    first_load_state->requested_power_w = 20.0e6;
    second_load_state->requested_power_w = 12.8e6;
    fuel->mass_kg = 1.0e-6;
    CHECK(tests, solver.step(nodes, branches, generator, result, error));
    CHECK(tests, approximately_equal(result.generator_output_power_w, 32.8e6));
    CHECK(tests, approximately_equal(result.fuel_consumed_kg, 1.0e-6));
    CHECK(tests, approximately_equal(fuel->mass_kg, 0.0));
    CHECK(tests, approximately_equal(
                     result.fission_energy_j,
                     result.electrical_energy_j + result.waste_heat_energy_j));

    nodes.add_component(
        radiator_node, RadiatorComponent{20.0e6, 0.5, true, 0.0});
    const auto radiator_path = branches.create_thermal_path_branch(
        nodes,
        "REACTOR_TO_RADIATOR",
        reactor_node,
        radiator_node,
        ThermalPathComponent{10.0e6, 100.0e6});
    auto* radiator = nodes.get_component<RadiatorComponent>(radiator_node);
    auto* radiator_thermal =
        nodes.get_component<ThermalStorageComponent>(radiator_node);
    fuel->mass_kg = 0.01;
    generator_state->output_power_w = 0.0;
    first_load_state->requested_power_w = 60.0e6;
    second_load_state->requested_power_w = 50.0e6;
    const double thermal_before_radiator_step =
        thermal->sensible_energy_j + radiator_thermal->sensible_energy_j;
    CHECK(tests, solver.step(nodes, branches, generator, result, error));
    CHECK(tests, result.generator_output_power_w > 0.0);
    CHECK(tests, approximately_equal(
                     result.waste_heat_energy_j,
                     result.fission_energy_j - result.electrical_energy_j));
    CHECK(tests, approximately_equal(result.rejected_heat_energy_j, 10.0e6));
    CHECK(tests, approximately_equal(
                     result.thermal_storage_change_j,
                     result.waste_heat_energy_j -
                         result.rejected_heat_energy_j));
    CHECK(tests, approximately_equal(
                     thermal->sensible_energy_j + radiator_thermal->sensible_energy_j -
                         thermal_before_radiator_step,
                     result.thermal_storage_change_j));
    CHECK(tests, approximately_equal(
                     result.fission_energy_j + thermal_before_radiator_step,
                     result.electrical_energy_j + result.rejected_heat_energy_j +
                         thermal->sensible_energy_j +
                         radiator_thermal->sensible_energy_j));
    CHECK(tests, approximately_equal(
                     radiator->cumulative_rejected_energy_j, 10.0e6));
    CHECK(tests, branches.get_component<ThermalPathComponent>(radiator_path)
                     ->heat_transfer_rate_w > 0.0);

    radiator->deployed = false;
    CHECK(tests, solver.step(nodes, branches, generator, result, error));
    CHECK(tests, result.rejected_heat_energy_j == 0.0);
    CHECK(tests, approximately_equal(
                     result.thermal_storage_change_j, result.waste_heat_energy_j));
    CHECK(tests, approximately_equal(
                     radiator->cumulative_rejected_energy_j, 10.0e6));
}

void test_power_constraints(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    std::string_view error = "stale error";

    CHECK(tests, ship.allocated_power() == 70);
    CHECK(tests, ship.total_allocated_power_megawatts() == 75);
    CHECK(tests, ship.set_secondary_power(SecondarySystemId::life_support, 0, error));
    CHECK(tests, ship.set_power(SystemId::engines, 100, error));
    CHECK(tests, ship.set_power(SystemId::shields, 100, error));
    CHECK(tests, ship.set_power(SystemId::weapons, 100, error));
    CHECK(tests, ship.allocated_power() == Ship::reactor_capacity);
    CHECK(tests, ship.total_allocated_power_megawatts() == Ship::reactor_capacity);

    CHECK(tests, !ship.set_power(SystemId::weapons, -1, error));
    CHECK(tests, error == "Power is outside the allowed range for this system.");
    CHECK(tests, !ship.set_power(SystemId::weapons, 101, error));
    CHECK(tests, error == "Power is outside the allowed range for this system.");
    CHECK(tests, ship.systems()[static_cast<std::size_t>(SystemId::weapons)].power == 100);

    CHECK(tests, ship.set_power(SystemId::weapons, 0, error));
    CHECK(tests, error.empty());
    CHECK(tests, ship.allocated_power() == 200);
    CHECK(tests, ship.set_secondary_power(SecondarySystemId::life_support, 100, error));
    CHECK(tests, ship.total_allocated_power_megawatts() == Ship::reactor_capacity);
    CHECK(tests, !ship.set_secondary_power(SecondarySystemId::sensors, 1, error));
    CHECK(tests, error == "Requested power exceeds reactor capacity.");
    CHECK(tests, ship.secondary_systems()[1].power_megawatts == 0);
}

void test_invalid_system_id(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    std::string_view error;
    const auto shields_index = static_cast<std::size_t>(SystemId::shields);

    CHECK(tests, !ship.set_power(static_cast<SystemId>(255), 50, error));
    CHECK(tests, error == "Unknown system.");
    CHECK(tests, ship.systems()[shields_index].power == 30);
    CHECK(tests, ship.allocated_power() == 70);
}

void test_shield_recharge(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    std::string_view error;

    CHECK(tests, ship.set_power(SystemId::shields, 50, error));
    CHECK(tests, ship.advance(10, error));
    CHECK(tests, ship.shield_charge() == 5.0);
    CHECK(tests, ship.elapsed_seconds() == 10);

    CHECK(tests, ship.set_power(SystemId::shields, 0, error));
    CHECK(tests, ship.advance(25, error));
    CHECK(tests, ship.shield_charge() == 5.0);

    CHECK(tests, ship.set_power(SystemId::shields, 100, error));
    CHECK(tests, ship.advance(10, error));
    CHECK(tests, ship.shield_charge() == 15.0);
    CHECK(tests, ship.advance(1000, error));
    CHECK(tests, ship.shield_charge() == 100.0);
}

void test_secondary_systems_and_combat(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    std::string_view error;
    CHECK(tests, ship.set_power(SystemId::shields, 0, error));
    CHECK(tests, ship.set_secondary_power(SecondarySystemId::life_support, 0, error));
    CHECK(tests, ship.advance(10, error));
    CHECK(tests, ship.telemetry().life_support_environment_percent == 90.0);
    CHECK(tests, ship.telemetry().crew_health_percent == 100.0);
    CHECK(tests, ship.telemetry().hull_integrity_percent == 100.0);

    CHECK(tests, ship.create_combat_target("raider", error));
    CHECK(tests, error.empty());
    CHECK(tests, ship.combat_targets().size() == 1);
    CHECK(tests, ship.combat_targets()[0].address == "ship.raider");
    CHECK(tests, ship.set_secondary_power(SecondarySystemId::life_support, 5, error));
    CHECK(tests, ship.set_secondary_power(SecondarySystemId::sensors, 1, error));
    CHECK(tests, ship.advance(1, error));
    CHECK(tests, ship.telemetry().sensors_operational);
    CHECK(tests, ship.telemetry().detected_target_count == 1);
    CHECK(tests, ship.combat_targets()[0].detected);
    CHECK(tests, ship.telemetry().life_support_environment_percent == 91.0);
    CHECK(tests, !ship.fire_weapon("ship.raider", error));
    CHECK(tests, error == "Weapon battery is not fully charged.");

    CHECK(tests, ship.set_power(SystemId::weapons, 100, error));
    CHECK(tests, ship.advance(9, error));
    CHECK(tests, ship.telemetry().weapon_charge_percent == 90.0);
    CHECK(tests, ship.telemetry().hull_integrity_percent == 90.0);
    CHECK(tests, ship.advance(1, error));
    CHECK(tests, ship.telemetry().weapon_charge_percent == 100.0);
    CHECK(tests, ship.telemetry().life_support_environment_percent == 100.0);

    CHECK(tests, ship.fire_weapon("ship.raider", error));
    CHECK(tests, error.empty());
    const auto target_after_hit = ship.combat_targets()[0];
    CHECK(tests, target_after_hit.shield_charge_percent == 75.0);
    CHECK(tests, target_after_hit.hull_integrity_percent == 100.0);
    CHECK(tests, ship.telemetry().weapon_charge_percent == 0.0);

    CHECK(tests, ship.repair_hull(5, error));
    CHECK(tests, ship.telemetry().hull_integrity_percent == 95.0);
    CHECK(tests, ship.telemetry().repair_material_units == 95);
    CHECK(tests, !ship.repair_hull(6, error));
    CHECK(tests, error == "Repair amount exceeds missing hull integrity.");
    CHECK(tests, !ship.repair_hull(0, error));

    CHECK(tests, ship.set_secondary_power(SecondarySystemId::sensors, 0, error));
    CHECK(tests, !ship.telemetry().sensors_operational);
    CHECK(tests, !ship.combat_targets()[0].detected);
    CHECK(tests, !ship.fire_weapon("ship.raider", error));
    CHECK(tests, ship.advance(1, error));
    CHECK(tests, !ship.combat_targets()[0].detected);
    CHECK(tests, !ship.fire_weapon("ship.raider", error));
    CHECK(tests, error ==
                     "Target is not detected; power the sensors and advance the simulation.");
}

void test_shield_absorption(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    std::string_view error;
    CHECK(tests, ship.create_combat_target("attacker", error));
    CHECK(tests, ship.set_power(SystemId::shields, 100, error));
    CHECK(tests, ship.set_secondary_power(SecondarySystemId::sensors, 1, error));
    CHECK(tests, ship.advance(10, error));
    CHECK(tests, ship.shield_charge() == 0.0);
    CHECK(tests, ship.telemetry().hull_integrity_percent == 100.0);

    CHECK(tests, ship.set_power(SystemId::shields, 0, error));
    CHECK(tests, ship.advance(10, error));
    CHECK(tests, ship.telemetry().hull_integrity_percent == 90.0);
}

void test_simulation_time_limits(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    std::string_view error;
    CHECK(tests, simulation_step_seconds == 1);
    CHECK(tests, max_simulation_steps_per_advance == 3600);

    CHECK(tests, !ship.advance(0, error));
    CHECK(tests, error == "Tick duration must be greater than zero.");
    CHECK(tests, ship.elapsed_seconds() == 0);

    CHECK(tests, !ship.advance(max_simulation_steps_per_advance + 1, error));
    CHECK(tests, error == "A tick may advance at most 3600 seconds.");
    CHECK(tests, ship.elapsed_seconds() == 0);

    CHECK(tests, ship.advance(max_simulation_steps_per_advance, error));
    CHECK(tests, ship.elapsed_seconds() == max_simulation_steps_per_advance);
    CHECK(tests, ship.shield_charge() == 100.0);
}

void test_ecs_ship_tick_integration(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    const auto initial = ship.telemetry();
    CHECK(tests, initial.generator_output_power_w == 0.0);
    CHECK(tests, initial.load_consumed_power_w == 0.0);
    CHECK(tests, initial.fuel_mass_kg == 1.0);
    CHECK(tests, initial.thermal_energy_j == 0.0);
    CHECK(tests, initial.radiator_rejected_energy_j == 0.0);

    std::string_view error;
    CHECK(tests, ship.request_engine_start("engine.main", error));
    CHECK(tests, error.empty());
    CHECK(tests, ship.advance(2, error));
    CHECK(tests, error.empty());
    const auto advanced = ship.telemetry();
    CHECK(tests, ship.elapsed_seconds() == 2);
    CHECK(tests, advanced.generator_output_power_w > 70.0e6);
    CHECK(tests, advanced.generator_output_power_w < 150.0e6);
    CHECK(tests, advanced.load_consumed_power_w > 80.0e6);
    CHECK(tests, advanced.load_consumed_power_w < 81.0e6);
    CHECK(tests, advanced.fuel_mass_kg < initial.fuel_mass_kg);
    CHECK(tests, advanced.thermal_energy_j >= 0.0);
    CHECK(tests, advanced.thermal_energy_j < 130.0e6);
    CHECK(tests, advanced.radiator_rejected_energy_j > 0.0);
    CHECK(tests, advanced.radiator_rejected_energy_j < 150.0e6);
    CHECK(tests, approximately_equal(
                     advanced.fission_energy_j,
                     advanced.electrical_energy_j +
                         advanced.waste_heat_energy_j));
    CHECK(tests, approximately_equal(
                     advanced.thermal_injected_heat_energy_j,
                     advanced.rejected_heat_energy_j +
                         advanced.thermal_storage_change_j));
    CHECK(tests, approximately_equal(
                     advanced.thermal_injected_heat_energy_j,
                     advanced.waste_heat_energy_j +
                         advanced.propulsion_heat_energy_j));
    CHECK(tests, advanced.engine_state == PropulsionEngineState::running);
    CHECK(tests, advanced.engine_throttle_percent == 50);
    CHECK(tests, advanced.propulsion_thrust_newtons > 0.0);
    CHECK(tests, advanced.propellant_consumed_kg > 0.0);
    CHECK(tests, advanced.propellant_mass_kg < 100.0);
    CHECK(tests, advanced.propulsion_thermal_energy_j > 0.0);
    CHECK(tests, std::abs(advanced.electrical_power_balance_error_w) <
                     advanced.generator_output_power_w * 1.0e-8);
    CHECK(tests, std::abs(advanced.thermal_energy_balance_error_j) <
                     advanced.thermal_injected_heat_energy_j * 1.0e-8);
    CHECK(tests, advanced.reactor_temperature_kelvin > 300.0);
    CHECK(tests, advanced.radiator_temperature_kelvin >= 300.0);
    CHECK(tests, advanced.radiator_integrity == 1.0);
    CHECK(tests, advanced.generator_current_a > 0.0);
    CHECK(tests, advanced.bus_voltage_volts > 100000.0);
    CHECK(tests, advanced.bus_voltage_volts < 105000.0);
    CHECK(tests, approximately_equal(advanced.unmet_load_power_w, 0.0));
    CHECK(tests, advanced.overloaded_branch_count > 0);

    CommandProcessor commands{ship};
    std::ostringstream status;
    CHECK(tests, commands.execute("status", status));
    CHECK(tests, status.str().find("ECS generator output:") != std::string::npos);
    CHECK(tests, status.str().find("EPS bus voltage:") != std::string::npos);
    CHECK(tests, status.str().find("Unmet electrical load:") != std::string::npos);
    CHECK(tests, status.str().find("ECS load consumption:") != std::string::npos);
    CHECK(tests, status.str().find("Fission fuel:") != std::string::npos);
    CHECK(tests, status.str().find("Thermal storage total:") != std::string::npos);
    CHECK(tests, status.str().find("Radiator rejected (cumulative):") != std::string::npos);

    std::ostringstream thermal_status;
    CHECK(tests, commands.execute("thermal", thermal_status));
    CHECK(tests, thermal_status.str().find("Reactor-to-radiator heat flow:") !=
                     std::string::npos);
    CHECK(tests, thermal_status.str().find("Radiator rejection rate:") !=
                     std::string::npos);
    CHECK(tests, thermal_status.str().find("Reactor:") != std::string::npos);
    CHECK(tests, thermal_status.str().find("Radiator integrity:") !=
                     std::string::npos);
    CHECK(tests, thermal_status.str().find("Radiator over-temperature:") !=
                     std::string::npos);

    std::ostringstream radiator_control;
    CHECK(tests, commands.execute("radiator stow", radiator_control));
    CHECK(tests, radiator_control.str() == "Radiator stowed.\n");
    CHECK(tests, !ship.telemetry().radiator_deployed);
    radiator_control.str("");
    radiator_control.clear();
    CHECK(tests, commands.execute("radiator deploy", radiator_control));
    CHECK(tests, radiator_control.str() == "Radiator deployed.\n");
    CHECK(tests, ship.telemetry().radiator_deployed);
}

void test_propulsion_engine_terminal_controls(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    CommandProcessor commands{ship};
    std::ostringstream output;
    std::string_view error;

    CHECK(tests, commands.execute("inspect engine.main", output));
    CHECK(tests, output.str().find("State: off") != std::string::npos);
    CHECK(tests, output.str().find("Propellant remaining: 100 kg") !=
                     std::string::npos);

    check_command_output(
        tests,
        commands,
        "inspect engine.unknown",
        "Unknown engine address. Use engine.main.\n");
    check_command_output(
        tests,
        commands,
        "throttle engine.main 101",
        "Engine throttle must be between 0 and 100 percent.\n");
    check_command_output(
        tests,
        commands,
        "throttle engine.main 50",
        "Engine throttle set to 50%.\n");
    check_command_output(
        tests,
        commands,
        "start engine.main",
        "Start requested for engine.main.\n");

    output.str("");
    output.clear();
    CHECK(tests, commands.execute("inspect engine.main", output));
    CHECK(tests, output.str().find("Requested: running") != std::string::npos);
    CHECK(tests, output.str().find("State: off") != std::string::npos);

    check_command_output(tests, commands, "tick 1", "Advanced 1 seconds.\n");
    PropulsionEngineTelemetry engine{};
    CHECK(tests, ship.engine_telemetry("engine.main", engine, error));
    CHECK(tests, error.empty());
    CHECK(tests, engine.requested_state == EngineRequestedState::running);
    CHECK(tests, engine.state == PropulsionEngineState::running);
    CHECK(tests, engine.throttle_percent == 50);
    CHECK(tests, engine.thrust_newtons > 0.0);
    CHECK(tests, engine.thrust_newtons <= 250.0e3);
    CHECK(tests, engine.condition == 1.0);
    CHECK(tests, engine.propellant_mass_kg < 100.0);
    CHECK(tests, engine.propellant_consumed_kg > 0.0);
    CHECK(tests, engine.heat_energy_j > 0.0);
    CHECK(tests, engine.thermal_energy_j > 0.0);
    CHECK(tests, engine.temperature_kelvin > 300.0);

    const double propellant_after_run = engine.propellant_mass_kg;
    const double last_thermal_input =
        ship.telemetry().thermal_injected_heat_energy_j;
    check_command_output(
        tests,
        commands,
        "stop engine.main",
        "Stop requested for engine.main.\n");
    CHECK(tests, approximately_equal(
                     ship.telemetry().thermal_injected_heat_energy_j,
                     last_thermal_input));
    check_command_output(tests, commands, "tick 1", "Advanced 1 seconds.\n");
    CHECK(tests, ship.engine_telemetry("engine.main", engine, error));
    CHECK(tests, engine.state == PropulsionEngineState::off);
    CHECK(tests, engine.thrust_newtons == 0.0);
    CHECK(tests, engine.propellant_consumed_kg == 0.0);
    CHECK(tests, approximately_equal(
                     engine.propellant_mass_kg, propellant_after_run));

    Ship unpowered_ship;
    CommandProcessor unpowered_commands{unpowered_ship};
    std::ostringstream unpowered_output;
    CHECK(tests, unpowered_commands.execute("set engines 0", unpowered_output));
    CHECK(tests, unpowered_commands.execute("start engine.main", unpowered_output));
    CHECK(tests, unpowered_ship.advance(1, error));
    CHECK(tests, unpowered_ship.engine_telemetry("engine.main", engine, error));
    CHECK(tests, engine.state == PropulsionEngineState::starting);
    CHECK(tests, engine.thrust_newtons == 0.0);
    CHECK(tests, engine.propellant_consumed_kg == 0.0);
}

void test_batched_tick_matches_single_steps(TestContext& tests) {
    using namespace space_command;

    Ship batched_ship;
    Ship stepped_ship;
    std::string_view error;
    CHECK(tests, batched_ship.advance(4, error));
    CHECK(tests, error.empty());
    for (int step = 0; step < 4; ++step) {
        CHECK(tests, stepped_ship.advance(1, error));
        CHECK(tests, error.empty());
    }

    const auto batched = batched_ship.telemetry();
    const auto stepped = stepped_ship.telemetry();
    CHECK(tests, batched_ship.elapsed_seconds() == stepped_ship.elapsed_seconds());
    CHECK(tests, approximately_equal(
                     batched_ship.shield_charge(), stepped_ship.shield_charge()));
    CHECK(tests, approximately_equal(
                     batched.generator_output_power_w,
                     stepped.generator_output_power_w));
    CHECK(tests, approximately_equal(
                     batched.load_consumed_power_w,
                     stepped.load_consumed_power_w));
    CHECK(tests, approximately_equal(batched.fuel_mass_kg, stepped.fuel_mass_kg));
    CHECK(tests, approximately_equal(
                     batched.thermal_energy_j, stepped.thermal_energy_j));
    CHECK(tests, approximately_equal(
                     batched.radiator_rejected_energy_j,
                     stepped.radiator_rejected_energy_j));
    CHECK(tests, approximately_equal(
                     batched.fission_energy_j, stepped.fission_energy_j));
    CHECK(tests, approximately_equal(
                     batched.thermal_storage_change_j,
                     stepped.thermal_storage_change_j));
    CHECK(tests, approximately_equal(
                     batched.reactor_temperature_kelvin,
                     stepped.reactor_temperature_kelvin));
    CHECK(tests, approximately_equal(
                     batched.radiator_temperature_kelvin,
                     stepped.radiator_temperature_kelvin));
    CHECK(tests, batched.overloaded_branch_count == stepped.overloaded_branch_count);
    CHECK(tests, batched.undervoltage_bus_count == stepped.undervoltage_bus_count);
    CHECK(tests, batched.over_temperature_component_count ==
                     stepped.over_temperature_component_count);
    CHECK(tests, batched.radiator_deployed == stepped.radiator_deployed);
}

void test_malformed_commands(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    CommandProcessor commands{ship};

    check_command_output(tests, commands, "", "");
    check_command_output(tests, commands, "   ", "");
    check_command_output(tests, commands, "help extra", "Usage: help\n");
    check_command_output(tests, commands, "status extra", "Usage: status\n");
    check_command_output(tests, commands, "clear extra", "Usage: clear\n");
    check_command_output(tests, commands, "quit extra", "Usage: quit\n");
    check_command_output(tests, commands, "set", "Usage: set <system> <power>\n");
    check_command_output(tests, commands, "set shields", "Usage: set <system> <power>\n");
    check_command_output(
        tests, commands, "set shields 30 extra", "Usage: set <system> <power>\n");
    check_command_output(tests, commands, "set unknown 30", "Unknown system: unknown\n");
    check_command_output(
        tests, commands, "set life_support 10", "Unknown system: life_support\n");
    check_command_output(
        tests, commands, "set sensors 10", "Unknown system: sensors\n");
    check_command_output(tests, commands, "set shields 3.5", "Power must be a whole number.\n");
    check_command_output(
        tests, commands, "set shields -1", "Power is outside the allowed range for this system.\n");
    check_command_output(
        tests, commands, "set shields 101", "Power is outside the allowed range for this system.\n");
    check_command_output(
        tests, commands, "secondary", "Usage: secondary <system> <MW>\n");
    check_command_output(
        tests, commands, "secondary sensors", "Usage: secondary <system> <MW>\n");
    check_command_output(
        tests,
        commands,
        "secondary unknown 1",
        "Unknown secondary system: unknown\n");
    check_command_output(
        tests,
        commands,
        "secondary sensors 1.5",
        "Secondary power must be a whole number of megawatts.\n");
    check_command_output(
        tests,
        commands,
        "secondary sensors -1",
        "Power is outside the allowed range for this secondary system.\n");

    check_command_output(tests, commands, "tick", "Usage: tick <seconds>\n");
    check_command_output(tests, commands, "tick 1 extra", "Usage: tick <seconds>\n");
    check_command_output(
        tests, commands, "tick 0", "Tick duration must be greater than zero.\n");
    check_command_output(
        tests, commands, "tick -1", "Tick duration must be a positive whole number.\n");
    check_command_output(
        tests, commands, "tick 1.5", "Tick duration must be a positive whole number.\n");
    check_command_output(tests, commands, "thermal extra", "Usage: thermal\n");
    check_command_output(tests, commands, "pause extra", "Usage: pause\n");
    check_command_output(tests, commands, "resume extra", "Usage: resume\n");
    check_command_output(tests, commands, "start", "Usage: start <engine-address>\n");
    check_command_output(
        tests,
        commands,
        "stop engine.main extra",
        "Usage: stop <engine-address>\n");
    check_command_output(
        tests,
        commands,
        "throttle engine.main",
        "Usage: throttle <engine-address> <percent>\n");
    check_command_output(
        tests,
        commands,
        "throttle engine.main half",
        "Throttle must be a whole-number percentage.\n");
    check_command_output(
        tests,
        commands,
        "inspect",
        "Usage: inspect <engine-address>\n");
    check_command_output(tests, commands, "scan extra", "Usage: scan\n");
    check_command_output(
        tests, commands, "fire", "Usage: fire <ship-address>\n");
    check_command_output(
        tests, commands, "repair", "Usage: repair <hull-points>\n");
    check_command_output(
        tests,
        commands,
        "repair half",
        "Repair amount must be a whole number of hull points.\n");
    check_command_output(
        tests, commands, "radiator", "Usage: radiator <deploy|stow>\n");
    check_command_output(
        tests, commands, "radiator deploy extra", "Usage: radiator <deploy|stow>\n");
    check_command_output(
        tests, commands, "radiator unknown", "Usage: radiator <deploy|stow>\n");
    check_command_output(tests, commands, "clear", "\x1b[2J\x1b[H");
    check_command_output(tests, commands, "pause", "Simulation paused.\n");
    CHECK(tests, !commands.simulation_running());
    check_command_output(
        tests, commands, "pause", "Simulation is already paused.\n");
    check_command_output(tests, commands, "resume", "Simulation resumed.\n");
    CHECK(tests, commands.simulation_running());
    check_command_output(
        tests, commands, "resume", "Simulation is already running.\n");
    check_command_output(
        tests, commands, "tick 3601", "A tick may advance at most 3600 seconds.\n");
    check_command_output(
        tests, commands, "warp", "Unknown command: warp. Type 'help' for commands.\n");
    check_command_output(tests, commands, "quit", "", false);

    CHECK(tests, ship.allocated_power() == 70);
    CHECK(tests, ship.elapsed_seconds() == 0);
    CHECK(tests, ship.systems()[static_cast<std::size_t>(SystemId::shields)].power == 30);
}

void test_command_primary_system_power(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    CommandProcessor commands{ship};

    check_command_output(
        tests, commands, "secondary life_support 0",
        "life_support power set to 0 MW.\n");
    check_command_output(tests, commands, "set engines 100", "engines power set to 100%.\n");
    check_command_output(tests, commands, "set shields 100", "shields power set to 100%.\n");
    check_command_output(tests, commands, "set weapons 100", "weapons power set to 100%.\n");
    CHECK(tests, ship.allocated_power() == Ship::reactor_capacity);
    CHECK(tests, ship.total_allocated_power_megawatts() == Ship::reactor_capacity);

    check_command_output(
        tests, commands, "set weapons 101",
        "Power is outside the allowed range for this system.\n");
    CHECK(tests, ship.allocated_power() == Ship::reactor_capacity);
    CHECK(tests, ship.total_allocated_power_megawatts() == Ship::reactor_capacity);
    CHECK(tests, ship.systems()[static_cast<std::size_t>(SystemId::weapons)].power == 100);
}

void test_combat_console_commands(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    ConsoleRouter console{ship};
    std::ostringstream output;

    CHECK(tests, console.execute("admin target add raider", output));
    CHECK(tests, output.str() == "Created target ship.raider.\n");
    output.str({});
    output.clear();

    CHECK(tests, console.execute("admin target add raider", output));
    CHECK(tests, output.str() == "A target already exists at that ship address.\n");
    output.str({});
    output.clear();

    CHECK(tests, console.execute("admin target add bad/id", output));
    CHECK(tests, output.str() ==
                     "Target ID must use letters, numbers, underscores, or hyphens.\n");
    output.str({});
    output.clear();

    CHECK(tests, console.execute("ship secondary sensors 1", output));
    CHECK(tests, output.str() == "sensors power set to 1 MW.\n");
    output.str({});
    output.clear();
    CHECK(tests, console.execute("ship set shields 0", output));
    CHECK(tests, output.str() == "shields power set to 0%.\n");
    output.str({});
    output.clear();
    CHECK(tests, console.execute("ship set weapons 100", output));
    CHECK(tests, output.str() == "weapons power set to 100%.\n");
    output.str({});
    output.clear();

    CHECK(tests, console.execute("ship tick 10", output));
    CHECK(tests, output.str() == "Advanced 10 seconds.\n");
    output.str({});
    output.clear();
    CHECK(tests, console.execute("ship scan", output));
    CHECK(tests, output.str() ==
                     "ship.raider: hull 100%, shields 100%\n");
    output.str({});
    output.clear();
    CHECK(tests, console.execute("ship fire ship.raider", output));
    CHECK(tests, output.str() == "Weapons fired at ship.raider.\n");
    output.str({});
    output.clear();
    CHECK(tests, console.execute("ship repair 5", output));
    CHECK(tests, output.str() ==
                     "Repaired hull by 5% using 5 repair parts.\n");
    CHECK(tests, ship.telemetry().hull_integrity_percent == 95.0);
    CHECK(tests, ship.telemetry().repair_material_units == 95);

    output.str({});
    output.clear();
    CHECK(tests, console.execute("admin ships", output));
    CHECK(tests, output.str().find("ship.raider (combat target)") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin inspect ship.main node SHIP_TARGET_raider", output));
    CHECK(tests, output.str().find("CombatTargetComponent") !=
                     std::string::npos);
    CHECK(tests, output.str().find("damage_per_attack: 10 hull points/attack") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin inspect ship.main node life_support", output));
    CHECK(tests, output.str().find("LifeSupportComponent") !=
                     std::string::npos);
    CHECK(tests, output.str().find("environment_quality: 100 %") !=
                     std::string::npos);
}

void test_console_tiers_and_component_inspection(TestContext& tests) {
    using namespace space_command;

    Ship ship;
    ConsoleRouter console{ship};
    std::ostringstream output;

    CHECK(tests, console.execute("help", output));
    CHECK(tests, output.str().find("ship <command>") != std::string::npos);
    CHECK(tests, output.str().find("admin <command>") != std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute("ship status", output));
    CHECK(tests, output.str().find("Simulation time: 0 s") != std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute("status", output));
    CHECK(tests, output.str().find("Unknown console command: status") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute("admin ships", output));
    CHECK(tests, output.str() == "ship.main (SHIP_MAIN)\n");

    output.str({});
    output.clear();
    CHECK(tests, console.execute("admin entities ship.main", output));
    CHECK(tests, output.str().find("[propulsion] PROPULSION_ASSEMBLY") !=
                     std::string::npos);
    CHECK(tests, output.str().find("[main_engine] ENGINE_MAIN") !=
                     std::string::npos);
    CHECK(tests, output.str().find("[thermal_storage] ENGINE_THERMAL") !=
                     std::string::npos);
    CHECK(tests, output.str().find("GEN_FISSION") != std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin inspect ship.main node ENGINE_MAIN", output));
    CHECK(tests, output.str().find("PropulsionEngineComponent") !=
                     std::string::npos);
    CHECK(tests, output.str().find("maximum_thrust: 500000 N") !=
                     std::string::npos);
    CHECK(tests, output.str().find("slot: main_engine") != std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin inspect ship.main branch LOAD_engines", output));
    CHECK(tests, output.str().find("ElectricalLoadBranchComponent") !=
                     std::string::npos);
    CHECK(tests, output.str().find("requested_power: 40000000 W") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin attach ship.main ENGINE_MAIN SHIP_MAIN electrical_bus",
                     output));
    CHECK(tests, output.str().find("Module slot is already occupied.") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin attach ship.main SHIP_MAIN ENGINE_MAIN cycle",
                     output));
    CHECK(tests, output.str().find("Module attachment would create a cycle.") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute(
                     "admin attach ship.main ENGINE_MAIN SHIP_MAIN test_slot",
                     output));
    CHECK(tests, output.str() ==
                     "Attached ENGINE_MAIN to SHIP_MAIN in slot test_slot.\n");

    output.str({});
    output.clear();
    CHECK(tests, console.execute("admin entities ship.main", output));
    CHECK(tests, output.str().find("[test_slot] ENGINE_MAIN") !=
                     std::string::npos);

    output.str({});
    output.clear();
    CHECK(tests, console.execute("admin detach ship.main ENGINE_MAIN", output));
    CHECK(tests, output.str() == "Detached ENGINE_MAIN.\n");

    output.str({});
    output.clear();
    CHECK(tests, console.execute("admin inspect unknown node ENGINE_MAIN", output));
    CHECK(tests, output.str().find("Unknown ship address: unknown") !=
                     std::string::npos);
}

} // namespace

int main() {
    TestContext tests;

    test_system_catalog(tests);
    test_node_registry_boundaries(tests);
    test_module_assembly_relationships(tests);
    test_generation_components(tests);
    test_electrical_generator_and_load_branches(tests);
    test_electrical_network_solver(tests);
    test_thermal_network_solver(tests);
    test_fission_energy_flows(tests);
    test_power_constraints(tests);
    test_invalid_system_id(tests);
    test_shield_recharge(tests);
    test_secondary_systems_and_combat(tests);
    test_shield_absorption(tests);
    test_simulation_time_limits(tests);
    test_ecs_ship_tick_integration(tests);
    test_propulsion_engine_terminal_controls(tests);
    test_batched_tick_matches_single_steps(tests);
    test_malformed_commands(tests);
    test_command_primary_system_power(tests);
    test_combat_console_commands(tests);
    test_console_tiers_and_component_inspection(tests);

    return tests.result();
}
