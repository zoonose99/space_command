#pragma once

#include "space_command/command_processor.hpp"

#include <iosfwd>
#include <string_view>

namespace space_command {

/**
 * @brief Routes terminal input to ship commands or developer/admin commands.
 *
 * Top-level syntax is `help`, `quit`, `ship <command>`, or `admin <command>`.
 * The fully simulated player ship is `ship.main`. Simplified combat target
 * entities receive `ship.<id>` addresses for scanning and firing, not general
 * ship-console or admin operations.
 * `admin` is a command namespace, not an authorization boundary: this class
 * performs no authentication or permission checks.
 *
 * Invalid commands, bad usage, and operation failures are reported through
 * the output stream and normally return true so the terminal continues. The
 * return value is a continue/quit signal, not command success; `quit` returns
 * false (including when routed as `ship quit`).
 *
 * The Ship is borrowed and must outlive this router.
 */
class ConsoleRouter {
public:
    /**
     * @brief Creates a router borrowing @p ship.
     * @param ship Ship served by both command namespaces; it must outlive this
     * router.
     */
    explicit ConsoleRouter(Ship& ship) noexcept;

    /**
     * @brief Routes and executes one whitespace-delimited console line.
     * @param input Full line, including its `ship` or `admin` prefix when
     * applicable.
     * @param output Receives command results and diagnostics.
     * @return true to continue the terminal, including after errors; false
     * when `quit` is requested.
     */
    [[nodiscard]] bool execute(std::string_view input, std::ostream& output);

    /** @return Whether the ship command processor has simulation running. */
    [[nodiscard]] bool simulation_running() const noexcept;

    /** Disables automatic simulation stepping through the ship processor. */
    void pause_simulation() noexcept;

private:
    [[nodiscard]] bool execute_admin(
        std::string_view input,
        std::ostream& output);

    Ship& ship_;
    CommandProcessor ship_commands_;
};

} // namespace space_command
