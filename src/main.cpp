#include "space_command/console.hpp"
#include "space_command/command_line.hpp"
#include "space_command/console_command_queue.hpp"
#include "space_command/ship.hpp"

#include <chrono>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace {

struct ConsoleInput {
    std::mutex mutex;
    std::condition_variable changed;
    std::string line;
    bool line_ready{false};
    bool input_closed{false};
    bool stop{false};
};

void read_console_input(ConsoleInput& input) {
    std::string line;
    while (std::getline(std::cin, line)) {
        std::unique_lock lock(input.mutex);
        input.changed.wait(lock, [&input] {
            return !input.line_ready || input.stop;
        });
        if (input.stop) {
            return;
        }
        input.line = std::move(line);
        input.line_ready = true;
        input.changed.notify_all();
        input.changed.wait(lock, [&input] {
            return !input.line_ready || input.stop;
        });
        if (input.stop) {
            return;
        }
    }

    {
        std::lock_guard lock(input.mutex);
        input.input_closed = true;
    }
    input.changed.notify_all();
}

bool is_quit_command(std::string_view input) {
    const auto tokens = space_command::split_command_line(input);
    return (tokens.size() == 1 && tokens.front() == "quit") ||
           (tokens.size() == 2 && tokens[0] == "ship" &&
            tokens[1] == "quit");
}

void print_live_telemetry(const space_command::Ship& ship) {
    const auto telemetry = ship.telemetry();
    const auto previous_flags = std::cout.flags();
    const auto previous_precision = std::cout.precision();
    std::cout << "\n[t=" << ship.elapsed_seconds() << "s] "
              << "shield=" << ship.shield_charge() << "% | "
              << "hull=" << telemetry.hull_integrity_percent << "% | "
              << "life_support="
              << telemetry.life_support_environment_percent << "% | "
              << "contacts=" << telemetry.detected_target_count << " | "
              << "weapons=" << telemetry.weapon_charge_percent << "% | "
              << "generation=" << telemetry.generator_output_power_w / 1.0e6
              << " MW | bus=" << telemetry.bus_voltage_volts << " V | "
              << "fuel=" << telemetry.fuel_mass_kg << " kg | "
              << "thermal=" << telemetry.thermal_energy_j << " J\n";
    std::cout.flags(previous_flags);
    std::cout.precision(previous_precision);
}

} // namespace

int main() {
    using Clock = std::chrono::steady_clock;
    constexpr auto step_interval = std::chrono::seconds{1};

    space_command::Ship ship;
    ConsoleInput input;
    space_command::PendingConsoleCommands pending_commands;

    std::cout << "SPACE COMMAND - Starship systems terminal\n"
              << "Simulation runs automatically; use 'ship pause' and 'ship resume' to control it.\n"
              << "Commands queue in order for the next tick; paused commands run immediately.\n"
              << "Live telemetry updates every simulated second. Type 'help' for console tiers.\n"
              << "> " << std::flush;

    std::thread input_thread(read_console_input, std::ref(input));
    space_command::ConsoleRouter console{ship};
    auto next_step = Clock::now() + step_interval;
    bool keep_running = true;

    while (keep_running) {
        std::unique_lock lock(input.mutex);
        if (input.line_ready) {
            std::string command_line = std::move(input.line);
            if (is_quit_command(command_line)) {
                const std::size_t cancelled_count = pending_commands.size();
                pending_commands.clear();
                input.line_ready = false;
                input.stop = true;
                lock.unlock();
                input.changed.notify_all();
                if (cancelled_count > 0) {
                    std::cout << "Cancelled " << cancelled_count
                              << " queued command(s) on exit.\n";
                }
                keep_running = console.execute(command_line, std::cout);
                break;
            }

            pending_commands.enqueue(std::move(command_line));
            input.line_ready = false;
            const bool simulation_running = console.simulation_running();
            const std::size_t queued_count = pending_commands.size();
            lock.unlock();
            input.changed.notify_all();
            if (simulation_running) {
                std::cout << "Queued for next tick (" << queued_count
                          << (queued_count == 1 ? " command).\n" : " commands).\n")
                          << "> " << std::flush;
            }
            continue;
        }

        if (input.input_closed && pending_commands.size() == 0) {
            break;
        }

        const bool simulation_running = console.simulation_running();
        if (simulation_running) {
            input.changed.wait_until(lock, next_step, [&input] {
                return input.line_ready || input.stop;
            });
        } else if (pending_commands.size() == 0) {
            input.changed.wait(lock, [&input] {
                return input.line_ready || input.input_closed || input.stop;
            });
        }

        if (input.stop) {
            break;
        }
        if (input.line_ready) {
            lock.unlock();
            continue;
        }
        if (input.input_closed && pending_commands.size() == 0) {
            break;
        }

        const bool tick_due =
            simulation_running && Clock::now() >= next_step;
        auto ready_commands =
            pending_commands.take_ready(simulation_running, tick_due);
        lock.unlock();

        bool simulation_state_changed = false;
        for (const auto& command_line : ready_commands) {
            const bool was_running = console.simulation_running();
            keep_running = console.execute(command_line, std::cout);
            const bool is_running = console.simulation_running();
            if (was_running != is_running) {
                next_step = Clock::now() + step_interval;
                simulation_state_changed = true;
            }
            if (!keep_running) {
                break;
            }
        }
        if (!keep_running) {
            break;
        }

        if (tick_due && console.simulation_running() &&
            !simulation_state_changed) {
            std::string_view error;
            if (!ship.advance(1, error)) {
                console.pause_simulation();
                std::cout << "\nSimulation paused: " << error << '\n';
            } else {
                print_live_telemetry(ship);
            }
            next_step = Clock::now() + step_interval;
        }
        if (!ready_commands.empty() || tick_due) {
            std::cout << "> " << std::flush;
        }
    }

    {
        std::lock_guard lock(input.mutex);
        input.stop = true;
    }
    input.changed.notify_all();
    input_thread.join();

    return 0;
}
