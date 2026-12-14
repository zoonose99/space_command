# Space Command

Space Command is a C++20 starter project for a starship-systems simulation controlled through a terminal.

## Build

Requires CMake 3.20 or newer and a C++20 compiler.

```powershell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

The test checks remain active in Debug and Release builds.

Run the terminal with `.\build\space_command.exe` on Windows or `./build/space_command` on other platforms.

## API documentation

With Doxygen and Graphviz (`dot`) available on `PATH`, configure the optional documentation target and build it:

```powershell
cmake -S . -B build -DSPACE_COMMAND_BUILD_DOCS=ON
cmake --build build --target space_command_docs
```

HTML is written to `docs/generated/html`; XML for wiki/help tooling is written to `docs/generated/xml`. A normal build does not require Doxygen or Graphviz.
Documented C++ comments can use `\help_id{...}`, `\wiki_category`, `\usage`, and `\lore` to annotate in-game help and wiki content. A normal build does not require Doxygen or Graphviz.

## Commands

- `help` lists the `ship` and `admin` console tiers.
- `ship help` lists ship-scoped commands such as `ship status`, `ship thermal`, `ship set <system> <power>`, `ship secondary <system> <MW>`, `ship scan`, `ship fire <ship-address>`, `ship repair <hull-points>`, `ship start <engine-address>`, `ship throttle <engine-address> <percent>`, and `ship inspect <engine-address>`.
- `ship thermal` reports reactor/radiator temperatures, thermal-path flow, storage, rejection, and condition.
- `ship radiator <deploy|stow>` controls radiator deployment.
- `ship set <system> <power>` changes a system's power allocation, subject to its listed range and reactor capacity.
- `ship secondary <system> <MW>` changes the discrete, whole-megawatt allocation for life support or sensors. Primary percentage allocations and secondary MW allocations share the 300 MW reactor budget.
- `ship scan` lists living targets detected by powered sensors. `ship fire <ship-address>` fires a fully charged weapon battery at a detected target.
- `ship repair <hull-points>` manually restores hull integrity, spending one repair part per point restored. The ship starts with 100 repair parts; repairs cannot exceed missing hull integrity or available parts.
- `ship start <engine-address>` and `ship stop <engine-address>` request propulsion-engine startup or shutdown.
- `ship throttle <engine-address> <percent>` sets engine throttle from 0 to 100.
- `ship inspect <engine-address>` displays addressed engine state, thrust, condition, propellant, and heat.
- `ship pause` and `ship resume` control automatic simulation stepping. The simulation advances once per second; use `ship status` and `ship thermal` to request telemetry without periodic output interrupting command entry.
- While the simulation is running, submitted commands are queued in order and execute before the next automatic tick. While paused, commands execute immediately. `quit` exits immediately and cancels any queued commands.
- `ship tick <seconds>` advances additional simulation time in fixed 1-second steps (1-3600 per command).
- `admin help` lists developer commands. `admin ships` lists known ship addresses; `admin target add <id>` adds a simplified hostile target ship such as `ship.raider`; `admin entities ship.main` displays the entity hierarchy and branches.
- `admin inspect ship.main <node|branch> <canonical-name>` displays described components and their fields without changing them.
- `admin attach ship.main <module> <parent> <slot>` and `admin detach ship.main <module>` edit assembly membership for testing.
- `quit` exits the terminal.

Primary percentage-based allocation covers engines, shields, and weapons, initially allocating 40% to engines and 30% to shields. Life support starts at 5 MW and sensors at 0 MW; both are secondary systems with direct whole-MW allotments, not percentages. All allocations count against the same 300 MW reactor capacity. Fully served life support restores environmental quality by one point per second; half-served life support holds quality steady, and lower service degrades it. Crew health begins declining below 50% environmental quality. A sufficiently served sensor array detects all target ships in this simplified scenario; an offline array loses contact.

The weapon battery charges at up to 10% per second at 100% weapon allocation and fires one 25-point shot when full. Target shields absorb damage before hull integrity; hostile targets return fire for 10 points every 10 seconds, whether or not the player's sensors have acquired them. The player's shields recharge at their existing allocation-based rate and absorb incoming damage before the hull. Target ships are ECS combat entities with simplified hull, shields, and deterministic return fire, not full independently simulated ships with propulsion or power networks. Manual repair costs one repair part per hull-integrity point.

The ship console is bound to `ship.main`; engine addresses are ship-relative, and the initial mock engine is `engine.main`. Simplified combat targets receive `ship.<id>` addresses for scanning and firing only; they are not independently simulated ship consoles. Engine commands resolve `engine.main` to its ECS node. `ship start` and `ship stop` update the requested state; the pipeline-owned engine controller applies the transition during a tick. The mock engine has separate control, runtime, propellant-inventory, and thermal-storage components. Throttle and served engine-system power scale thrust and propellant flow; consumed propellant injects a configured fraction of its energy into the engine's thermal node, which is connected to the radiator through a thermal path. A stopped engine does not draw its engine-system electrical load. Propulsion propellant is separate from fission fuel.

The terminal uses an ECS-backed `Ship` world as the source of truth: primary and secondary allocations, life-support condition, sensor status, shield and weapon charge, hull integrity, repair materials, and simulation time are components on nodes, while electrical loads and the fission source are branch entities. Each successful one-second pipeline step produces a `SimulationStepReport` containing electrical, thermal, fuel, energy-balance, and post-step state data; `Ship::telemetry()` adds the current ship gameplay state. `ship status` reports these gameplay values alongside generator output, served load, fuel inventory, thermal storage, and cumulative radiator rejection. Each primary allocation percentage point requests 1 MW; secondary allocations are direct integer MW values, and the combined reactor allocation cap is 300 MW.

The admin inspector uses typed component descriptors for field names, value kinds, units, and read-only rendering. Entity containment is represented separately from electrical and thermal graph connections. General ship and admin operations currently support the single full ship address `ship.main`; combat targets are limited to the simplified scan/fire interface. Sector and global-world admin settings are not implemented yet.

The graph foundation provides shared component pools, a fixed 0 V electrical ground, a VOID boundary with a 0 Pa fluid-pressure component, and typed components for electrical buses, fuel inventories, thermal storage, and radiators. Electrical generator, load, and resistor branches are ECS entities with generational `BranchId` handles and node endpoints. Generators connect from ground to a bus, loads connect from a bus to ground, and resistor branches connect buses (or a bus to ground). Nodes can also be arranged into nested assemblies through parent/slot relationships; this structural hierarchy is separate from electrical and thermal graph connections.

The DC electrical network solver uses SI units: volts, amps, watts, ohms, and siemens. Loads are constant-impedance branches, with conductance derived from requested watts at the bus's nominal voltage; their actual consumption therefore varies with solved voltage. Resistor branches use `I = G * (Va - Vb)` and report dissipated power. Generators use a Thevenin source with a configurable `voltage_droop_fraction` (default 0.05): its source voltage is `(1 + droop) * nominal_voltage`, and its internal resistance is `droop * nominal_voltage² / available_power`, with output current capped at `available_power / nominal_voltage`. The nodal solve references the fixed 0 V ground, checks KCL and power balance to a relative tolerance of `1e-8`, and reports unmet load, voltage violations, overloaded branches, and buses with no active electrical connections. Floating or singular networks fail explicitly. Bus voltage violation thresholds are configurable with `voltage_tolerance_fraction` (default 0.1).

Attach `FissionGeneratorComponent` to an electrical generator branch and reference nodes carrying `FuelInventoryComponent` and `ThermalStorageComponent`. Each `SimulationPipeline::step` owns one fixed 1-second simulation step and sequences fission availability, propulsion-load preparation, electrical network solving, fission and propulsion accounting, and thermal network solving. `FissionSolver` and `PropulsionEngineController` calculate their domain results without invoking other solvers. Generation is limited by setpoint, rated power, ramp-up, maximum fission power, and fuel inventory; actual source output determines fuel consumption and waste heat. Fuel energy is converted according to the configured efficiency, and fission waste heat is injected into the reactor's thermal-storage node. Engine waste heat is injected into its own thermal-storage node in the same thermal solve, and the unified thermal balance includes both sources.

Thermal storage nodes are connected by explicit `ThermalPathComponent` branches. Heat flows from hotter to colder nodes at `conductance_w_per_kelvin * temperature_difference`, capped by the path's maximum transfer rate. Path and endpoint storage integrity proportionally reduce path conductance and capacity. A `RadiatorComponent` rejects heat only when deployed, at the lesser of its maximum rate and `thermal_conductance_w_per_kelvin * max(0, node_temperature - ambient_temperature)`, scaled by integrity. Radiated energy is removed from storage; incoming heat can reach a radiator only through a thermal path. The current ship model uses a 300 K radiator ambient to match its thermal-storage reference; modeling the vacuum baseline separately is deferred. Over-temperature limits default to 1200 K for storage and radiators. Above its limit, a component's integrity decreases each second by `damage_rate_per_second * (temperature / limit - 1)`, clamped at zero; radiator capacity is reduced proportionally to its integrity. Damaged thermal storage also reduces connected path performance, which can further limit cooling. The solver limits heat removal so storage cannot fall below 0 K and verifies the step balance `injected_heat = rejected_heat + change_in_total_stored_heat`. Ship status reports reactor/radiator temperatures, radiator condition, and over-temperature flags. Fission stepping currently supports one active energy source.
