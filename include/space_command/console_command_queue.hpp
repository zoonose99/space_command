#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace space_command {

/**
 * @brief Holds submitted console lines until their dispatch point.
 *
 * While the simulation is running, queued commands are ready only at an
 * automatic tick boundary. While paused, they are ready immediately.
 */
class PendingConsoleCommands {
public:
    void enqueue(std::string command);

    /**
     * @brief Removes and returns ready commands in submission order.
     * @param simulation_running Whether automatic simulation is active.
     * @param tick_due Whether the next automatic tick boundary has arrived.
     */
    [[nodiscard]] std::vector<std::string> take_ready(
        bool simulation_running,
        bool tick_due);

    [[nodiscard]] std::size_t size() const noexcept;
    void clear() noexcept;

private:
    std::vector<std::string> commands_;
};

} // namespace space_command
