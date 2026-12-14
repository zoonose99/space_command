#include "space_command/console.hpp"

#include "space_command/command_line.hpp"
#include "space_command/component_schema.hpp"

#include <algorithm>
#include <ostream>
#include <string>
#include <vector>

namespace space_command {
namespace {

std::string_view remaining_input(
    std::string_view input,
    std::string_view first_token) {
    const auto position = input.find(first_token);
    if (position == std::string_view::npos) {
        return {};
    }
    std::size_t next = position + first_token.size();
    while (next < input.size() &&
           (input[next] == ' ' || input[next] == '\t' ||
            input[next] == '\r' || input[next] == '\n')) {
        ++next;
    }
    return input.substr(next);
}

void print_console_help(std::ostream& output) {
    output << "Console tiers:\n"
           << "  ship <command>   Ship operations for ship.main; try 'ship help'.\n"
           << "  admin <command>  Developer tools and target setup; try 'admin help'.\n"
           << "  help             Show this help.\n"
           << "  quit             Exit the terminal.\n";
}

void print_admin_help(std::ostream& output) {
    output << "Admin commands:\n"
           << "  admin ships\n"
           << "  admin entities <ship-id>\n"
           << "  admin inspect <ship-id> <node|branch> <canonical-name>\n"
           << "  admin attach <ship-id> <module> <parent> <slot>\n"
           << "  admin detach <ship-id> <module>\n"
           << "  admin target add <id>\n";
}

bool resolve_ship(
    std::string_view address,
    std::ostream& output) {
    if (address == "ship.main") {
        return true;
    }
    output << "Unknown ship address: " << address << ". Known ship: ship.main\n";
    return false;
}

bool find_node(
    const NodeRegistry& nodes,
    std::string_view name,
    NodeId& result,
    std::ostream& output) {
    bool found = false;
    bool ambiguous = false;
    nodes.for_each_node([&nodes, name, &result, &found, &ambiguous](NodeId node) {
        const auto* value = nodes.get_node(node);
        if (value != nullptr && value->name == name) {
            if (found) {
                ambiguous = true;
            } else {
                found = true;
                result = node;
            }
        }
    });
    if (ambiguous) {
        output << "Entity name is ambiguous: " << name << '\n';
        return false;
    }
    if (!found) {
        output << "Unknown node: " << name << '\n';
        return false;
    }
    return true;
}

bool find_branch(
    const BranchRegistry& branches,
    std::string_view name,
    BranchId& result,
    std::ostream& output) {
    bool found = false;
    bool ambiguous = false;
    branches.for_each_branch(
        [&branches, name, &result, &found, &ambiguous](BranchId branch) {
            const auto* value = branches.get_branch(branch);
            if (value != nullptr && value->name == name) {
                if (found) {
                    ambiguous = true;
                } else {
                    found = true;
                    result = branch;
                }
            }
        });
    if (ambiguous) {
        output << "Branch name is ambiguous: " << name << '\n';
        return false;
    }
    if (!found) {
        output << "Unknown branch: " << name << '\n';
        return false;
    }
    return true;
}

void print_component_fields(
    std::ostream& output,
    std::string_view component_name,
    const void* component,
    std::span<const ComponentFieldSchema> fields) {
    output << "  " << component_name << ":\n";
    for (const auto& field : fields) {
        output << "    " << field.name << ": "
               << field.read_value(component);
        if (!field.unit.empty()) {
            output << ' ' << field.unit;
        }
        output << '\n';
    }
}

void print_node_inspection(
    const NodeRegistry& nodes,
    NodeId node,
    std::ostream& output) {
    const auto* value = nodes.get_node(node);
    if (value == nullptr) {
        output << "Node no longer exists.\n";
        return;
    }

    output << value->name << " (node#" << node.index << ':' << node.generation
           << ")\n";
    std::size_t component_count = 0;
    for (const auto& schema : node_component_schemas()) {
        const auto* component = schema.get_component(nodes, node);
        if (component == nullptr) {
            continue;
        }
        print_component_fields(
            output, schema.name, component, schema.fields);
        ++component_count;
    }
    if (component_count == 0) {
        output << "  No described components.\n";
    }
}

void print_branch_inspection(
    const BranchRegistry& branches,
    BranchId branch,
    std::ostream& output) {
    const auto* value = branches.get_branch(branch);
    if (value == nullptr) {
        output << "Branch no longer exists.\n";
        return;
    }

    output << value->name << " (branch#" << branch.index << ':'
           << branch.generation << ")\n";
    std::size_t component_count = 0;
    for (const auto& schema : branch_component_schemas()) {
        const auto* component = schema.get_component(branches, branch);
        if (component == nullptr) {
            continue;
        }
        print_component_fields(
            output, schema.name, component, schema.fields);
        ++component_count;
    }
    if (component_count == 0) {
        output << "  No described components.\n";
    }
}

void print_node_tree(
    const NodeRegistry& nodes,
    NodeId node,
    std::size_t depth,
    std::vector<NodeId>& visited,
    std::ostream& output) {
    if (std::find(visited.begin(), visited.end(), node) != visited.end()) {
        output << std::string(depth * 2, ' ') << "<cycle>\n";
        return;
    }
    visited.push_back(node);

    const auto* value = nodes.get_node(node);
    if (value == nullptr) {
        return;
    }
    const auto* membership =
        nodes.get_component<AssemblyMembershipComponent>(node);
    output << std::string(depth * 2, ' ');
    if (membership != nullptr) {
        output << '[' << membership->slot << "] ";
    }
    output << value->name << '\n';

    nodes.for_each_node(
        [&nodes, node, depth, &visited, &output](NodeId candidate) {
            const auto* child =
                nodes.get_component<AssemblyMembershipComponent>(candidate);
            if (child != nullptr && child->parent == node) {
                print_node_tree(nodes, candidate, depth + 1, visited, output);
            }
        });
}

void print_entity_tree(
    const Ship& ship,
    std::ostream& output) {
    const auto& nodes = ship.entities();
    NodeId root{};
    if (!find_node(nodes, "SHIP_MAIN", root, output)) {
        return;
    }
    std::vector<NodeId> visited;
    output << "ship.main\n";
    print_node_tree(nodes, root, 1, visited, output);

    nodes.for_each_node([&nodes, &visited, &output](NodeId node) {
        if (std::find(visited.begin(), visited.end(), node) != visited.end()) {
            return;
        }
        const auto* value = nodes.get_node(node);
        if (value == nullptr) {
            return;
        }
        output << "Unattached node:\n";
        print_node_tree(nodes, node, 1, visited, output);
    });

    output << "Branches:\n";
    ship.branches().for_each_branch(
        [&ship, &output](BranchId branch) {
            const auto* value = ship.branches().get_branch(branch);
            if (value != nullptr) {
                output << "  " << value->name << '\n';
            }
        });
}

} // namespace

ConsoleRouter::ConsoleRouter(Ship& ship) noexcept
    : ship_(ship), ship_commands_(ship) {}

bool ConsoleRouter::simulation_running() const noexcept {
    return ship_commands_.simulation_running();
}

void ConsoleRouter::pause_simulation() noexcept {
    ship_commands_.pause_simulation();
}

bool ConsoleRouter::execute(std::string_view input, std::ostream& output) {
    const auto tokens = split_command_line(input);
    if (tokens.empty()) {
        return true;
    }
    if (tokens.front() == "help" && tokens.size() == 1) {
        print_console_help(output);
        return true;
    }
    if (tokens.front() == "quit" && tokens.size() == 1) {
        return false;
    }
    if (tokens.front() == "ship") {
        const auto command = remaining_input(input, tokens.front());
        if (command.empty()) {
            output << "Usage: ship <command>. Type 'ship help' for commands.\n";
            return true;
        }
        return ship_commands_.execute(command, output);
    }
    if (tokens.front() == "admin") {
        return execute_admin(remaining_input(input, tokens.front()), output);
    }

    output << "Unknown console command: " << tokens.front()
           << ". Type 'help' for console tiers.\n";
    return true;
}

bool ConsoleRouter::execute_admin(
    std::string_view input,
    std::ostream& output) {
    const auto tokens = split_command_line(input);
    if (tokens.empty() || tokens.front() == "help") {
        print_admin_help(output);
        return true;
    }
    if (tokens.front() == "ships" && tokens.size() == 1) {
        output << "ship.main (SHIP_MAIN)\n";
        for (const auto& target : ship_.combat_targets()) {
            output << target.address << " (combat target)\n";
        }
        return true;
    }
    if (tokens.front() == "target" && tokens.size() == 3 &&
        tokens[1] == "add") {
        std::string_view error;
        if (!ship_.create_combat_target(tokens[2], error)) {
            output << error << '\n';
            return true;
        }
        output << "Created target " << "ship." << tokens[2] << ".\n";
        return true;
    }
    if (tokens.front() == "entities" && tokens.size() == 2) {
        if (resolve_ship(tokens[1], output)) {
            print_entity_tree(ship_, output);
        }
        return true;
    }
    if (tokens.front() == "inspect" && tokens.size() == 4) {
        if (!resolve_ship(tokens[1], output)) {
            return true;
        }
        if (tokens[2] == "node") {
            NodeId node{};
            if (find_node(ship_.entities(), tokens[3], node, output)) {
                print_node_inspection(ship_.entities(), node, output);
            }
            return true;
        }
        if (tokens[2] == "branch") {
            BranchId branch{};
            if (find_branch(ship_.branches(), tokens[3], branch, output)) {
                print_branch_inspection(ship_.branches(), branch, output);
            }
            return true;
        }
        output << "Entity kind must be 'node' or 'branch'.\n";
        return true;
    }
    if (tokens.front() == "attach" && tokens.size() == 5) {
        if (!resolve_ship(tokens[1], output)) {
            return true;
        }
        NodeId module{};
        NodeId parent{};
        if (!find_node(ship_.entities(), tokens[2], module, output) ||
            !find_node(ship_.entities(), tokens[3], parent, output)) {
            return true;
        }
        std::string_view error;
        if (!ship_.attach_module(module, parent, std::string{tokens[4]}, error)) {
            output << error << '\n';
            return true;
        }
        output << "Attached " << tokens[2] << " to " << tokens[3]
               << " in slot " << tokens[4] << ".\n";
        return true;
    }
    if (tokens.front() == "detach" && tokens.size() == 3) {
        if (!resolve_ship(tokens[1], output)) {
            return true;
        }
        NodeId module{};
        if (!find_node(ship_.entities(), tokens[2], module, output)) {
            return true;
        }
        std::string_view error;
        if (!ship_.detach_module(module, error)) {
            output << error << '\n';
            return true;
        }
        output << "Detached " << tokens[2] << ".\n";
        return true;
    }

    output << "Usage error. Type 'admin help' for admin commands.\n";
    return true;
}

} // namespace space_command
