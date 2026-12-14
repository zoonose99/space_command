#include "space_command/electrical_network_solver.hpp"

#include "space_command/electrical_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace space_command {
namespace {

enum class GeneratorMode {
    off,
    thevenin,
    current_limited
};

struct BusEntry {
    NodeId id;
    ElectricalBusComponent* component;
};

struct GeneratorEntry {
    BranchId id;
    ElectricalGeneratorBranchComponent* component;
    std::size_t bus_index;
    double nominal_voltage_volts;
    double source_voltage_volts;
    double internal_resistance_ohms;
    double current_limit_a;
    GeneratorMode mode;
    double current_a{0.0};
    double output_power_w{0.0};
    bool overloaded{false};
};

struct LoadEntry {
    ElectricalLoadBranchComponent* component;
    std::size_t bus_index;
    double conductance_siemens;
    double current_a{0.0};
    double power_w{0.0};
    double unmet_power_w{0.0};
    bool overloaded{false};
};

struct ResistorEntry {
    ElectricalResistorBranchComponent* component;
    std::size_t port_a_index;
    std::size_t port_b_index;
    double conductance_siemens;
    double current_a{0.0};
    double dissipated_power_w{0.0};
    bool overloaded{false};
};

bool solve_linear_system(
    std::vector<std::vector<double>>& matrix,
    std::vector<double>& right_hand_side,
    std::vector<double>& solution) {
    const std::size_t size = matrix.size();
    double matrix_scale = 0.0;
    for (const auto& row : matrix) {
        for (const double value : row) {
            matrix_scale = std::max(matrix_scale, std::abs(value));
        }
    }

    if (matrix_scale == 0.0) {
        return false;
    }

    const double pivot_tolerance =
        matrix_scale * std::numeric_limits<double>::epsilon() *
        static_cast<double>(size) * 16.0;
    for (std::size_t column = 0; column < size; ++column) {
        std::size_t pivot_row = column;
        double pivot_size = std::abs(matrix[column][column]);
        for (std::size_t row = column + 1; row < size; ++row) {
            const double candidate = std::abs(matrix[row][column]);
            if (candidate > pivot_size) {
                pivot_size = candidate;
                pivot_row = row;
            }
        }
        if (pivot_size <= pivot_tolerance) {
            return false;
        }

        if (pivot_row != column) {
            std::swap(matrix[pivot_row], matrix[column]);
            std::swap(right_hand_side[pivot_row], right_hand_side[column]);
        }

        const double pivot = matrix[column][column];
        for (std::size_t row = column + 1; row < size; ++row) {
            const double factor = matrix[row][column] / pivot;
            matrix[row][column] = 0.0;
            for (std::size_t entry = column + 1; entry < size; ++entry) {
                matrix[row][entry] -= factor * matrix[column][entry];
            }
            right_hand_side[row] -= factor * right_hand_side[column];
        }
    }

    solution.assign(size, 0.0);
    for (std::size_t reverse = 0; reverse < size; ++reverse) {
        const std::size_t row = size - reverse - 1;
        double value = right_hand_side[row];
        for (std::size_t column = row + 1; column < size; ++column) {
            value -= matrix[row][column] * solution[column];
        }
        solution[row] = value / matrix[row][row];
        if (!std::isfinite(solution[row])) {
            return false;
        }
    }
    return true;
}

} // namespace

bool ElectricalNetworkSolver::solve(
    NodeRegistry& nodes,
    BranchRegistry& branches,
    ElectricalNetworkSolveResult& result,
    std::string_view& error) const {
    if (!branches.connections_are_live(nodes)) {
        error = "Electrical network has a missing or stale branch endpoint.";
        return false;
    }

    NodeId ground{};
    bool found_ground = false;
    bool valid_network = true;
    std::vector<BusEntry> buses;
    nodes.for_each_node([&](NodeId node) {
        const auto* boundary = nodes.get_component<BoundaryComponent>(node);
        if (boundary != nullptr &&
            boundary->kind == BoundaryKind::electrical_ground) {
            if (found_ground || !is_fixed_electrical_ground(nodes, node)) {
                valid_network = false;
                return;
            }
            ground = node;
            found_ground = true;
        }

        auto* bus = nodes.get_component<ElectricalBusComponent>(node);
        if (bus != nullptr) {
            if (!is_valid_electrical_bus(*bus) ||
                !std::isfinite(bus->solved_voltage_volts) ||
                !std::isfinite(bus->voltage_tolerance_fraction) ||
                bus->voltage_tolerance_fraction < 0.0 ||
                bus->voltage_tolerance_fraction >= 1.0) {
                valid_network = false;
                return;
            }
            buses.push_back({node, bus});
        }
    });
    if (!valid_network) {
        error = "Electrical ground or bus component is invalid.";
        return false;
    }
    if (!found_ground) {
        error = "Electrical network has no fixed 0 V ground reference.";
        return false;
    }
    if (buses.empty()) {
        result = {};
        error = {};
        return true;
    }

    const auto bus_index = [&buses](NodeId node) {
        for (std::size_t index = 0; index < buses.size(); ++index) {
            if (buses[index].id == node) {
                return index;
            }
        }
        return buses.size();
    };

    std::vector<GeneratorEntry> generators;
    std::vector<LoadEntry> loads;
    std::vector<ResistorEntry> resistors;
    branches.for_each_branch([&](BranchId branch) {
        if (!valid_network) {
            return;
        }

        const auto* endpoints =
            branches.get_component<BranchEndpointsComponent>(branch);
        auto* generator =
            branches.get_component<ElectricalGeneratorBranchComponent>(branch);
        auto* load = branches.get_component<ElectricalLoadBranchComponent>(branch);
        auto* resistor =
            branches.get_component<ElectricalResistorBranchComponent>(branch);
        const unsigned int component_count =
            static_cast<unsigned int>(generator != nullptr) +
            static_cast<unsigned int>(load != nullptr) +
            static_cast<unsigned int>(resistor != nullptr);
        if (component_count == 0) {
            return;
        }
        if (component_count != 1 || endpoints == nullptr) {
            valid_network = false;
            return;
        }

        if (generator != nullptr) {
            const std::size_t connected_bus = bus_index(endpoints->port_b);
            if (endpoints->port_a != ground || connected_bus == buses.size() ||
                !is_valid_electrical_generator(*generator)) {
                valid_network = false;
                return;
            }

            const double nominal_voltage =
                buses[connected_bus].component->nominal_voltage_volts;
            const double available_power = generator->available_power_w;
            const double source_voltage =
                nominal_voltage * (1.0 + generator->voltage_droop_fraction);
            const double internal_resistance =
                available_power > 0.0
                    ? generator->voltage_droop_fraction * nominal_voltage *
                          nominal_voltage / available_power
                    : 0.0;
            const double current_limit = available_power / nominal_voltage;
            if (available_power > 0.0 &&
                (!std::isfinite(source_voltage) ||
                 !std::isfinite(internal_resistance) ||
                 internal_resistance <= 0.0 || !std::isfinite(current_limit))) {
                valid_network = false;
                return;
            }

            generators.push_back({
                branch,
                generator,
                connected_bus,
                nominal_voltage,
                source_voltage,
                internal_resistance,
                current_limit,
                available_power > 0.0 ? GeneratorMode::thevenin : GeneratorMode::off});
            return;
        }

        if (load != nullptr) {
            const std::size_t connected_bus = bus_index(endpoints->port_a);
            if (endpoints->port_b != ground || connected_bus == buses.size() ||
                !std::isfinite(load->requested_power_w) ||
                !std::isfinite(load->consumed_power_w) ||
                !std::isfinite(load->current_a) ||
                !std::isfinite(load->voltage_volts) ||
                !std::isfinite(load->unmet_power_w) ||
                load->requested_power_w < 0.0 ||
                load->consumed_power_w < 0.0 ||
                load->unmet_power_w < 0.0) {
                valid_network = false;
                return;
            }

            const double nominal_voltage =
                buses[connected_bus].component->nominal_voltage_volts;
            const double conductance =
                load->enabled && load->requested_power_w > 0.0
                    ? load->requested_power_w /
                          (nominal_voltage * nominal_voltage)
                    : 0.0;
            if (!std::isfinite(conductance)) {
                valid_network = false;
                return;
            }
            loads.push_back({load, connected_bus, conductance});
            return;
        }

        const std::size_t port_a_index =
            endpoints->port_a == ground ? buses.size() : bus_index(endpoints->port_a);
        const std::size_t port_b_index =
            endpoints->port_b == ground ? buses.size() : bus_index(endpoints->port_b);
        if ((port_a_index == buses.size() && endpoints->port_a != ground) ||
            (port_b_index == buses.size() && endpoints->port_b != ground) ||
            (port_a_index == buses.size() && port_b_index == buses.size()) ||
            !std::isfinite(resistor->conductance_siemens) ||
            !std::isfinite(resistor->maximum_current_a) ||
            !std::isfinite(resistor->current_a) ||
            !std::isfinite(resistor->dissipated_power_w) ||
            resistor->conductance_siemens < 0.0 ||
            resistor->maximum_current_a < 0.0 ||
            resistor->dissipated_power_w < 0.0) {
            valid_network = false;
            return;
        }
        resistors.push_back({
            resistor,
            port_a_index,
            port_b_index,
            resistor->conductance_siemens});
    });
    if (!valid_network) {
        error = "Electrical branch component or endpoint is invalid.";
        return false;
    }

    std::vector<double> voltages(buses.size(), 0.0);
    std::size_t disconnected_bus_count = 0;
    const std::size_t maximum_iterations = generators.size() * 2 + 1;
    bool solved = false;
    for (std::size_t iteration = 0; iteration < maximum_iterations; ++iteration) {
        std::vector<std::vector<double>> matrix(
            buses.size(), std::vector<double>(buses.size(), 0.0));
        std::vector<double> right_hand_side(buses.size(), 0.0);

        for (const auto& load : loads) {
            matrix[load.bus_index][load.bus_index] += load.conductance_siemens;
        }
        for (const auto& resistor : resistors) {
            const double conductance = resistor.conductance_siemens;
            if (resistor.port_a_index != buses.size()) {
                matrix[resistor.port_a_index][resistor.port_a_index] += conductance;
            }
            if (resistor.port_b_index != buses.size()) {
                matrix[resistor.port_b_index][resistor.port_b_index] += conductance;
            }
            if (resistor.port_a_index != buses.size() &&
                resistor.port_b_index != buses.size()) {
                matrix[resistor.port_a_index][resistor.port_b_index] -= conductance;
                matrix[resistor.port_b_index][resistor.port_a_index] -= conductance;
            }
        }
        for (const auto& generator : generators) {
            if (generator.mode == GeneratorMode::thevenin) {
                const double conductance = 1.0 / generator.internal_resistance_ohms;
                matrix[generator.bus_index][generator.bus_index] += conductance;
                right_hand_side[generator.bus_index] +=
                    conductance * generator.source_voltage_volts;
            } else if (generator.mode == GeneratorMode::current_limited) {
                right_hand_side[generator.bus_index] += generator.current_limit_a;
            }
        }

        disconnected_bus_count = 0;
        for (std::size_t index = 0; index < buses.size(); ++index) {
            bool isolated = right_hand_side[index] == 0.0;
            for (std::size_t column = 0; column < buses.size() && isolated; ++column) {
                isolated = matrix[index][column] == 0.0;
            }
            if (isolated) {
                matrix[index][index] = 1.0;
                ++disconnected_bus_count;
            }
        }

        if (!solve_linear_system(matrix, right_hand_side, voltages)) {
            error = "Electrical network is floating or has a singular nodal matrix.";
            return false;
        }

        bool changed_mode = false;
        for (auto& generator : generators) {
            if (generator.mode == GeneratorMode::thevenin) {
                const double current =
                    (generator.source_voltage_volts -
                     voltages[generator.bus_index]) /
                    generator.internal_resistance_ohms;
                const double tolerance =
                    generator.current_limit_a * 1.0e-10 + 1.0e-12;
                if (current > generator.current_limit_a + tolerance) {
                    generator.mode = GeneratorMode::current_limited;
                    changed_mode = true;
                } else if (current < -tolerance) {
                    generator.mode = GeneratorMode::off;
                    changed_mode = true;
                }
            } else if (generator.mode == GeneratorMode::current_limited &&
                       voltages[generator.bus_index] >
                           generator.nominal_voltage_volts * (1.0 + 1.0e-10)) {
                generator.mode = GeneratorMode::off;
                changed_mode = true;
            }
        }
        if (!changed_mode) {
            solved = true;
            break;
        }
    }
    if (!solved) {
        error = "Electrical generator current limits did not converge.";
        return false;
    }

    ElectricalNetworkSolveResult staged_result{};
    staged_result.disconnected_bus_count = disconnected_bus_count;
    std::vector<double> kcl_residual_a(buses.size(), 0.0);
    double current_scale_a = 1.0;
    for (auto& generator : generators) {
        const double voltage = voltages[generator.bus_index];
        if (generator.mode == GeneratorMode::thevenin) {
            generator.current_a = std::max(
                0.0,
                (generator.source_voltage_volts - voltage) /
                    generator.internal_resistance_ohms);
        } else if (generator.mode == GeneratorMode::current_limited) {
            generator.current_a = generator.current_limit_a;
        } else {
            generator.current_a = 0.0;
        }
        generator.output_power_w = std::max(0.0, voltage * generator.current_a);
        generator.overloaded =
            generator.mode == GeneratorMode::current_limited ||
            generator.output_power_w >
                generator.component->available_power_w * (1.0 + 1.0e-9);
        staged_result.generated_power_w += generator.output_power_w;
        current_scale_a =
            std::max(current_scale_a, std::abs(generator.current_a));
        if (generator.overloaded) {
            ++staged_result.overloaded_branch_count;
        }
        kcl_residual_a[generator.bus_index] -= generator.current_a;
    }

    for (auto& load : loads) {
        const double voltage = voltages[load.bus_index];
        load.current_a = load.conductance_siemens * voltage;
        load.power_w = voltage * load.current_a;
        load.unmet_power_w =
            std::max(0.0, load.component->requested_power_w - load.power_w);
        load.overloaded =
            load.power_w >
            load.component->requested_power_w * (1.0 + 1.0e-9);
        staged_result.consumed_power_w += load.power_w;
        staged_result.unmet_load_power_w += load.unmet_power_w;
        current_scale_a = std::max(current_scale_a, std::abs(load.current_a));
        if (load.overloaded) {
            ++staged_result.overloaded_branch_count;
        }
        kcl_residual_a[load.bus_index] += load.current_a;
    }

    for (auto& resistor : resistors) {
        const double voltage_a =
            resistor.port_a_index == buses.size()
                ? 0.0
                : voltages[resistor.port_a_index];
        const double voltage_b =
            resistor.port_b_index == buses.size()
                ? 0.0
                : voltages[resistor.port_b_index];
        const double voltage_drop = voltage_a - voltage_b;
        resistor.current_a = resistor.conductance_siemens * voltage_drop;
        resistor.dissipated_power_w =
            resistor.conductance_siemens * voltage_drop * voltage_drop;
        resistor.overloaded =
            resistor.component->maximum_current_a > 0.0 &&
            std::abs(resistor.current_a) >
                resistor.component->maximum_current_a * (1.0 + 1.0e-9);
        staged_result.resistive_loss_power_w += resistor.dissipated_power_w;
        current_scale_a =
            std::max(current_scale_a, std::abs(resistor.current_a));
        if (resistor.overloaded) {
            ++staged_result.overloaded_branch_count;
        }
        if (resistor.port_a_index != buses.size()) {
            kcl_residual_a[resistor.port_a_index] += resistor.current_a;
        }
        if (resistor.port_b_index != buses.size()) {
            kcl_residual_a[resistor.port_b_index] -= resistor.current_a;
        }
    }

    staged_result.power_balance_error_w =
        staged_result.generated_power_w - staged_result.consumed_power_w -
        staged_result.resistive_loss_power_w;
    for (std::size_t index = 0; index < buses.size(); ++index) {
        const double voltage = voltages[index];
        const double nominal = buses[index].component->nominal_voltage_volts;
        const double tolerance = buses[index].component->voltage_tolerance_fraction;
        if (voltage < nominal * (1.0 - tolerance)) {
            ++staged_result.undervoltage_bus_count;
        }
        if (voltage > nominal * (1.0 + tolerance)) {
            ++staged_result.overvoltage_bus_count;
        }
        if (!std::isfinite(voltage) || !std::isfinite(kcl_residual_a[index])) {
            error = "Electrical solve produced a non-finite voltage or current.";
            return false;
        }
        staged_result.maximum_kcl_residual_a =
            std::max(staged_result.maximum_kcl_residual_a,
                     std::abs(kcl_residual_a[index]));
    }
    if (!std::isfinite(staged_result.generated_power_w) ||
        !std::isfinite(staged_result.consumed_power_w) ||
        !std::isfinite(staged_result.resistive_loss_power_w) ||
        !std::isfinite(staged_result.unmet_load_power_w) ||
        !std::isfinite(staged_result.power_balance_error_w) ||
        !std::isfinite(staged_result.maximum_kcl_residual_a)) {
        error = "Electrical solve produced a non-finite power result.";
        return false;
    }
    if (staged_result.maximum_kcl_residual_a >
            current_scale_a * 1.0e-8 ||
        std::abs(staged_result.power_balance_error_w) >
            std::max({1.0, staged_result.generated_power_w,
                      staged_result.consumed_power_w +
                          staged_result.resistive_loss_power_w}) *
                1.0e-8) {
        error = "Electrical network failed its KCL or power-balance tolerance.";
        return false;
    }

    for (std::size_t index = 0; index < buses.size(); ++index) {
        auto& bus = *buses[index].component;
        bus.solved_voltage_volts = voltages[index];
        const double nominal = bus.nominal_voltage_volts;
        const double tolerance = bus.voltage_tolerance_fraction;
        bus.undervoltage = voltages[index] < nominal * (1.0 - tolerance);
        bus.overvoltage = voltages[index] > nominal * (1.0 + tolerance);
    }
    for (auto& generator : generators) {
        generator.component->current_a = generator.current_a;
        generator.component->output_power_w = generator.output_power_w;
        generator.component->current_limited =
            generator.mode == GeneratorMode::current_limited;
        generator.component->overloaded = generator.overloaded;
    }
    for (auto& load : loads) {
        load.component->current_a = load.current_a;
        load.component->voltage_volts = voltages[load.bus_index];
        load.component->consumed_power_w = load.power_w;
        load.component->unmet_power_w = load.unmet_power_w;
        load.component->overloaded = load.overloaded;
    }
    for (auto& resistor : resistors) {
        resistor.component->current_a = resistor.current_a;
        resistor.component->dissipated_power_w = resistor.dissipated_power_w;
        resistor.component->overloaded = resistor.overloaded;
    }

    result = staged_result;
    error = {};
    return true;
}

} // namespace space_command
