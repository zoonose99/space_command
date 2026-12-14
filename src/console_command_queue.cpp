#include "space_command/console_command_queue.hpp"

#include <utility>

namespace space_command {

void PendingConsoleCommands::enqueue(std::string command) {
    commands_.push_back(std::move(command));
}

std::vector<std::string> PendingConsoleCommands::take_ready(
    bool simulation_running,
    bool tick_due) {
    if (simulation_running && !tick_due) {
        return {};
    }

    std::vector<std::string> ready;
    ready.swap(commands_);
    return ready;
}

std::size_t PendingConsoleCommands::size() const noexcept {
    return commands_.size();
}

void PendingConsoleCommands::clear() noexcept {
    commands_.clear();
}

} // namespace space_command
