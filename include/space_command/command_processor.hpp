#pragma once

#include "space_command/ship.hpp"

#include <iosfwd>
#include <string_view>

namespace space_command {

/**
 * @brief Executes the ship command vocabulary against a referenced Ship.
 *
 * Input is tokenized on whitespace; it is a command body, not a routed
 * `ship`/`admin` line. Usage errors and command failures are written to the
 * output stream and do not stop the console. The return value indicates
 * whether the console should continue, not whether the command succeeded:
 * it is false only for `quit`.
 *
 * The Ship is borrowed and must outlive this processor. Automatic simulation
 * is considered running initially; pause/resume commands and
 * pause_simulation() change that state.
 */
class CommandProcessor {
public:
    /**
     * @brief Creates a processor borrowing @p ship.
     * @param ship Ship whose state is read or changed by commands; it must
     * outlive this processor.
     */
    explicit CommandProcessor(Ship& ship) noexcept;

    /**
     * @brief Executes one whitespace-delimited ship command.
     * @param input Command body, such as `status` or `set shields 50`.
     * @param output Receives command output, including usage and operation
     * errors.
     * @return true to continue the console, including after command errors;
     * false only when the command is `quit`.
     */
    [[nodiscard]] bool execute(std::string_view input, std::ostream& output);

    /** @return Whether automatic simulation stepping is enabled. */
    [[nodiscard]] bool simulation_running() const noexcept;

    /** Disables automatic simulation stepping. */
    void pause_simulation() noexcept;

private:
    Ship& ship_;
    bool simulation_running_{true};
};

} // namespace space_command
