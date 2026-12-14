#include "space_command/command_processor.hpp"

#include "space_command/command_line.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <iomanip>
#include <ostream>
#include <span>
#include <string_view>
#include <system_error>

namespace space_command {
namespace {

using Arguments = std::span<const std::string_view>;
using CommandHandler = bool (*)(Ship&, bool&, Arguments, std::ostream&);

struct CommandDefinition {
    std::string_view name;
    std::string_view usage;
    std::string_view description;
    std::size_t minimum_arguments;
    std::size_t maximum_arguments;
    CommandHandler handler;
};

template <typename Integer>
bool parse_integer(std::string_view text, Integer& value) noexcept {
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
}

bool handle_help(Ship&, bool&, Arguments, std::ostream&);
bool handle_status(Ship&, bool&, Arguments, std::ostream&);
bool handle_thermal(Ship&, bool&, Arguments, std::ostream&);
bool handle_radiator(Ship&, bool&, Arguments, std::ostream&);
bool handle_set(Ship&, bool&, Arguments, std::ostream&);
bool handle_secondary(Ship&, bool&, Arguments, std::ostream&);
bool handle_tick(Ship&, bool&, Arguments, std::ostream&);
bool handle_start(Ship&, bool&, Arguments, std::ostream&);
bool handle_stop(Ship&, bool&, Arguments, std::ostream&);
bool handle_throttle(Ship&, bool&, Arguments, std::ostream&);
bool handle_inspect(Ship&, bool&, Arguments, std::ostream&);
bool handle_scan(Ship&, bool&, Arguments, std::ostream&);
bool handle_fire(Ship&, bool&, Arguments, std::ostream&);
bool handle_repair(Ship&, bool&, Arguments, std::ostream&);
bool handle_pause(Ship&, bool&, Arguments, std::ostream&);
bool handle_resume(Ship&, bool&, Arguments, std::ostream&);
bool handle_clear(Ship&, bool&, Arguments, std::ostream&);
bool handle_quit(Ship&, bool&, Arguments, std::ostream&);

const std::array<CommandDefinition, 18>& command_definitions() {
    static constexpr std::array<CommandDefinition, 18> definitions{{
        {"help", "help", "Show available commands", 0, 0, handle_help},
        {"status", "status", "Show ship and system summary", 0, 0, handle_status},
        {"thermal", "thermal", "Inspect thermal storage and radiator", 0, 0, handle_thermal},
        {"radiator", "radiator <deploy|stow>", "Control radiator deployment", 1, 1, handle_radiator},
        {"set", "set <system> <power>", "Set system power allocation", 2, 2, handle_set},
        {"secondary", "secondary <system> <MW>", "Set a discrete secondary-system allocation", 2, 2, handle_secondary},
        {"tick", "tick <seconds>", "Advance in 1-second steps (max 3600)", 1, 1, handle_tick},
        {"pause", "pause", "Pause automatic simulation steps", 0, 0, handle_pause},
        {"resume", "resume", "Resume automatic simulation steps", 0, 0, handle_resume},
        {"start", "start <engine-address>", "Request engine startup", 1, 1, handle_start},
        {"stop", "stop <engine-address>", "Request engine shutdown", 1, 1, handle_stop},
        {"throttle", "throttle <engine-address> <percent>", "Set propulsion throttle", 2, 2, handle_throttle},
        {"inspect", "inspect <engine-address>", "Inspect an addressed engine", 1, 1, handle_inspect},
        {"scan", "scan", "List targets detected by powered sensors", 0, 0, handle_scan},
        {"fire", "fire <ship-address>", "Fire a charged weapon battery at a detected ship", 1, 1, handle_fire},
        {"repair", "repair <hull-points>", "Spend repair materials to restore hull integrity", 1, 1, handle_repair},
        {"clear", "clear", "Clear the terminal screen", 0, 0, handle_clear},
        {"quit", "quit", "Exit the terminal", 0, 0, handle_quit},
    }};
    return definitions;
}

void print_help(std::ostream& output) {
    output << "Commands:\n";
    for (const auto& command : command_definitions()) {
        output << "  " << std::left << std::setw(27) << command.usage
               << command.description << '\n';
    }
    output << "Primary systems (percentage allocation, 1 point = 1 MW):\n";
    for (const auto& definition : system_definitions()) {
        output << "  " << definition.name << " (" << definition.minimum_power << '-'
               << definition.maximum_power << "%)\n";
    }
    output << "Secondary systems (discrete MW):\n";
    for (const auto& definition : secondary_system_definitions()) {
        output << "  " << definition.name << " ("
               << definition.minimum_power_megawatts << '-'
               << definition.maximum_power_megawatts << " MW)\n";
    }
}

void print_status(const Ship& ship, std::ostream& output) {
    const auto telemetry = ship.telemetry();
    output << "Simulation time: " << ship.elapsed_seconds() << " s\n"
           << "Reactor allocation: " << ship.total_allocated_power_megawatts()
           << '/' << Ship::reactor_capacity << " MW\n"
           << "Shield charge: " << ship.shield_charge() << "%\n"
           << "Weapon charge: " << telemetry.weapon_charge_percent << "%\n"
           << "Hull integrity: " << telemetry.hull_integrity_percent << "%\n"
           << "Repair materials: " << telemetry.repair_material_units << " parts\n"
           << "Life support environment/crew: "
           << telemetry.life_support_environment_percent << "%/"
           << telemetry.crew_health_percent << "%\n"
           << "Sensors: " << (telemetry.sensors_operational ? "online" : "offline")
           << " (" << telemetry.detected_target_count << " contacts)\n"
           << "ECS generator output: " << telemetry.generator_output_power_w << " W\n"
           << "EPS bus voltage: " << telemetry.bus_voltage_volts << " V\n"
           << "Generator current: " << telemetry.generator_current_a << " A\n"
           << "ECS load consumption: " << telemetry.load_consumed_power_w << " W\n"
           << "Unmet electrical load: " << telemetry.unmet_load_power_w << " W\n"
           << "Electrical overloads: " << telemetry.overloaded_branch_count << '\n'
           << "Undervoltage/overvoltage buses: "
           << telemetry.undervoltage_bus_count << '/'
           << telemetry.overvoltage_bus_count << '\n'
           << "Fission fuel: " << telemetry.fuel_mass_kg << " kg\n"
           << "Thermal storage total: " << telemetry.thermal_energy_j << " J\n"
           << "Radiator rejected (cumulative): "
           << telemetry.radiator_rejected_energy_j << " J\n"
           << "System power:\n";
    const auto& definitions = system_definitions();
    const auto& systems = ship.systems();
    for (std::size_t i = 0; i < systems.size(); ++i) {
        output << "  " << definitions[i].name << ": " << systems[i].power << "%\n";
    }
    output << "Secondary system power:\n";
    const auto& secondary_definitions = secondary_system_definitions();
    const auto& secondary_systems = ship.secondary_systems();
    for (std::size_t i = 0; i < secondary_systems.size(); ++i) {
        output << "  " << secondary_definitions[i].name << ": "
               << secondary_systems[i].power_megawatts << " MW\n";
    }
}

void print_thermal(const Ship& ship, std::ostream& output) {
    const auto telemetry = ship.telemetry();
    output << "Thermal network:\n"
           << "  Total stored heat: " << telemetry.thermal_energy_j << " J\n"
           << "  Reactor: " << telemetry.reactor_temperature_kelvin << " K, "
           << telemetry.reactor_thermal_energy_j << " J, over-temperature "
           << (telemetry.reactor_over_temperature ? "yes" : "no") << '\n'
           << "  Reactor-to-radiator heat flow: "
           << telemetry.reactor_to_radiator_heat_rate_w << " W\n"
           << "  Radiator: "
           << (telemetry.radiator_deployed ? "deployed" : "stowed") << ", "
           << telemetry.radiator_temperature_kelvin << " K, "
           << telemetry.radiator_thermal_energy_j << " J\n"
           << "  Radiator rejection rate: "
           << telemetry.radiator_rejection_rate_w << " W\n"
           << "  Radiator integrity: " << telemetry.radiator_integrity << '\n'
           << "  Radiator over-temperature: "
           << (telemetry.radiator_over_temperature ? "yes" : "no") << '\n'
           << "  Radiator rejected (cumulative): "
           << telemetry.radiator_rejected_energy_j << " J\n";
}

std::string_view engine_state_name(PropulsionEngineState state) {
    switch (state) {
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

bool handle_help(Ship&, bool&, Arguments, std::ostream& output) {
    print_help(output);
    return true;
}

bool handle_status(Ship& ship, bool&, Arguments, std::ostream& output) {
    print_status(ship, output);
    return true;
}

bool handle_thermal(Ship& ship, bool&, Arguments, std::ostream& output) {
    print_thermal(ship, output);
    return true;
}

bool handle_radiator(
    Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    const bool deploy = arguments[0] == "deploy";
    if (!deploy && arguments[0] != "stow") {
        output << "Usage: radiator <deploy|stow>\n";
        return true;
    }

    std::string_view error;
    if (!ship.set_radiator_deployed(deploy, error)) {
        output << error << '\n';
        return true;
    }
    output << "Radiator " << (deploy ? "deployed" : "stowed") << ".\n";
    return true;
}

bool handle_set(Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    const std::string_view system_name = arguments[0];
    SystemId id{};
    if (!parse_system_id(system_name, id)) {
        output << "Unknown system: " << system_name << '\n';
        return true;
    }

    int power = 0;
    if (!parse_integer(arguments[1], power)) {
        output << "Power must be a whole number.\n";
        return true;
    }

    std::string_view error;
    if (!ship.set_power(id, power, error)) {
        output << error << '\n';
        return true;
    }
    output << system_definitions()[static_cast<std::size_t>(id)].name
           << " power set to " << power << "%.\n";
    return true;
}

bool handle_secondary(
    Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    const std::string_view system_name = arguments[0];
    SecondarySystemId id{};
    if (!parse_secondary_system_id(system_name, id)) {
        output << "Unknown secondary system: " << system_name << '\n';
        return true;
    }

    int power_megawatts = 0;
    if (!parse_integer(arguments[1], power_megawatts)) {
        output << "Secondary power must be a whole number of megawatts.\n";
        return true;
    }

    std::string_view error;
    if (!ship.set_secondary_power(id, power_megawatts, error)) {
        output << error << '\n';
        return true;
    }
    output << secondary_system_definitions()[static_cast<std::size_t>(id)].name
           << " power set to " << power_megawatts << " MW.\n";
    return true;
}

bool handle_tick(Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    std::uint64_t seconds = 0;
    if (!parse_integer(arguments[0], seconds)) {
        output << "Tick duration must be a positive whole number.\n";
        return true;
    }

    std::string_view error;
    if (!ship.advance(seconds, error)) {
        output << error << '\n';
        return true;
    }
    output << "Advanced " << seconds << " seconds.\n";
    return true;
}

bool handle_start(Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    std::string_view error;
    if (!ship.request_engine_start(arguments[0], error)) {
        output << error << '\n';
        return true;
    }
    output << "Start requested for " << arguments[0] << ".\n";
    return true;
}

bool handle_stop(Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    std::string_view error;
    if (!ship.request_engine_stop(arguments[0], error)) {
        output << error << '\n';
        return true;
    }
    output << "Stop requested for " << arguments[0] << ".\n";
    return true;
}

bool handle_throttle(Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    int throttle_percent = 0;
    if (!parse_integer(arguments[1], throttle_percent)) {
        output << "Throttle must be a whole-number percentage.\n";
        return true;
    }

    std::string_view error;
    if (!ship.set_engine_throttle(
            arguments[0], throttle_percent, error)) {
        output << error << '\n';
        return true;
    }
    output << "Engine throttle set to " << throttle_percent << "%.\n";
    return true;
}

bool handle_inspect(Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    PropulsionEngineTelemetry telemetry{};
    std::string_view error;
    if (!ship.engine_telemetry(arguments[0], telemetry, error)) {
        output << error << '\n';
        return true;
    }

    output << "Engine " << arguments[0] << ":\n"
           << "  Requested: "
           << (telemetry.requested_state == EngineRequestedState::running
                   ? "running"
                   : "stopped")
           << '\n'
           << "  State: " << engine_state_name(telemetry.state) << '\n'
           << "  Throttle: " << telemetry.throttle_percent << "%\n"
           << "  Thrust: " << telemetry.thrust_newtons << " N\n"
           << "  Condition: " << telemetry.condition * 100.0 << "%\n"
           << "  Propellant remaining: " << telemetry.propellant_mass_kg
           << " kg\n"
           << "  Propellant used last step: "
           << telemetry.propellant_consumed_kg << " kg\n"
           << "  Heat produced last step: " << telemetry.heat_energy_j
           << " J\n"
           << "  Thermal storage: " << telemetry.thermal_energy_j << " J at "
           << telemetry.temperature_kelvin << " K\n";
    return true;
}

bool handle_scan(Ship& ship, bool&, Arguments, std::ostream& output) {
    const auto telemetry = ship.telemetry();
    if (!telemetry.sensors_operational) {
        output << "Sensors are offline. Allocate secondary sensor power and advance the simulation.\n";
        return true;
    }

    const auto targets = ship.combat_targets();
    bool found_target = false;
    for (const auto& target : targets) {
        if (!target.detected || target.hull_integrity_percent <= 0.0) {
            continue;
        }
        found_target = true;
        output << target.address << ": hull "
               << target.hull_integrity_percent << "%, shields "
               << target.shield_charge_percent << "%\n";
    }
    if (!found_target) {
        output << "No target ships detected.\n";
    }
    return true;
}

bool handle_fire(
    Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    std::string_view error;
    if (!ship.fire_weapon(arguments[0], error)) {
        output << error << '\n';
        return true;
    }
    output << "Weapons fired at " << arguments[0] << ".\n";
    return true;
}

bool handle_repair(
    Ship& ship, bool&, Arguments arguments, std::ostream& output) {
    int integrity_points = 0;
    if (!parse_integer(arguments[0], integrity_points)) {
        output << "Repair amount must be a whole number of hull points.\n";
        return true;
    }

    std::string_view error;
    if (!ship.repair_hull(integrity_points, error)) {
        output << error << '\n';
        return true;
    }
    output << "Repaired hull by " << integrity_points
           << "% using " << integrity_points << " repair parts.\n";
    return true;
}

bool handle_pause(Ship&, bool& simulation_running, Arguments, std::ostream& output) {
    if (!simulation_running) {
        output << "Simulation is already paused.\n";
        return true;
    }
    simulation_running = false;
    output << "Simulation paused.\n";
    return true;
}

bool handle_resume(Ship&, bool& simulation_running, Arguments, std::ostream& output) {
    if (simulation_running) {
        output << "Simulation is already running.\n";
        return true;
    }
    simulation_running = true;
    output << "Simulation resumed.\n";
    return true;
}

bool handle_clear(Ship&, bool&, Arguments, std::ostream& output) {
    output << "\x1b[2J\x1b[H";
    return true;
}

bool handle_quit(Ship&, bool&, Arguments, std::ostream&) {
    return false;
}

} // namespace

CommandProcessor::CommandProcessor(Ship& ship) noexcept : ship_(ship) {}

bool CommandProcessor::simulation_running() const noexcept {
    return simulation_running_;
}

void CommandProcessor::pause_simulation() noexcept {
    simulation_running_ = false;
}

bool CommandProcessor::execute(std::string_view input, std::ostream& output) {
    const auto tokens = split_command_line(input);
    if (tokens.empty()) {
        return true;
    }

    const auto command = std::find_if(
        command_definitions().begin(),
        command_definitions().end(),
        [&tokens](const CommandDefinition& definition) {
            return definition.name == tokens.front();
        });
    if (command == command_definitions().end()) {
        output << "Unknown command: " << tokens.front()
               << ". Type 'help' for commands.\n";
        return true;
    }

    const std::size_t argument_count = tokens.size() - 1;
    if (argument_count < command->minimum_arguments ||
        argument_count > command->maximum_arguments) {
        output << "Usage: " << command->usage << '\n';
        return true;
    }

    const Arguments arguments{tokens.data() + 1, argument_count};
    return command->handler(ship_, simulation_running_, arguments, output);
}

} // namespace space_command
