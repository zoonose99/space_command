#include "space_command/console.hpp"
#include "space_command/ship.hpp"

#include <chrono>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <string>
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

    std::cout << "SPACE COMMAND - Starship systems terminal\n"
              << "Simulation runs automatically; use 'ship pause' and 'ship resume' to control it.\n"
              << "Live telemetry updates every simulated second. Type 'help' for console tiers.\n"
              << "> " << std::flush;

    std::thread input_thread(read_console_input, std::ref(input));
    space_command::ConsoleRouter console{ship};
    auto next_step = Clock::now() + step_interval;
    bool keep_running = true;

    while (keep_running) {
        std::unique_lock lock(input.mutex);
        if (console.simulation_running()) {
            input.changed.wait_until(lock, next_step, [&input] {
                return input.line_ready || input.input_closed;
            });
        } else {
            input.changed.wait(lock, [&input] {
                return input.line_ready || input.input_closed;
            });
        }

        if (input.line_ready) {
            const std::string command_line = input.line;
            lock.unlock();
            const bool was_running = console.simulation_running();
            keep_running = console.execute(command_line, std::cout);
            const bool is_running = console.simulation_running();
            lock.lock();
            input.line_ready = false;
            if (!keep_running) {
                input.stop = true;
            }
            if (was_running != is_running) {
                next_step = Clock::now() + step_interval;
            }
            if (keep_running) {
                std::cout << "> " << std::flush;
            }
            input.changed.notify_all();
            continue;
        }

        if (input.input_closed) {
            break;
        }

        if (console.simulation_running()) {
            lock.unlock();
            std::string_view error;
            if (!ship.advance(1, error)) {
                console.pause_simulation();
                std::cout << "\nSimulation paused: " << error << '\n';
            } else {
                print_live_telemetry(ship);
            }
            std::cout << "> " << std::flush;
            next_step = Clock::now() + step_interval;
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
