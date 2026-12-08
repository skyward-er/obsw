<div align="center">
	<img src="https://avatars2.githubusercontent.com/u/8077370?s=200&v=4" alt="Skyward Experimental Rocketry" width="200"></a>
<h1>Skyward On-Board Software</h1>
<a href="https://git.skywarder.eu/avn/swd/obsw/-/pipelines"><img src="https://git.skywarder.eu/avn/swd/obsw/badges/main/pipeline.svg"></a>
</div>

This repository contains the **On-Board Software (OBSW)** for every board designed by Skyward Experimental Rocketry: the rocket's flight computers, the engine controller, the ground rig that runs fueling and static fires, the control panel used by the operators, and the ground stations.

The OBSW is built on top of [Skyward Boardcore](https://git.skywarder.eu/avn/swd/skyward-boardcore), included as a git submodule. Boardcore provides the build system (SBS), the [Miosix](https://miosix.org/) kernel, drivers, sensors, algorithms (ADA, NAS, MEA, ...), the event system, the logger and the other shared utilities. **This repository only contains code that is specific to a board or a mission.** Anything generic belongs in Boardcore.

- [Boards and targets](#boards-and-targets)
- [Repository layout](#repository-layout)
  - [`src/common/`](#srccommon)
- [Getting started](#getting-started)
  - [Dependencies](#dependencies)
  - [Cloning](#cloning)
  - [Building, flashing and running](#building-flashing-and-running)
  - [VSCode](#vscode)
- [Architecture](#architecture)
  - [Anatomy of a board](#anatomy-of-a-board)
  - [Modules and dependency injection](#modules-and-dependency-injection)
  - [Scheduling](#scheduling)
  - [Events, topics and state machines](#events-topics-and-state-machines)
  - [Configuration](#configuration)
  - [Communication](#communication)
  - [Logging](#logging)
  - [HIL (Hardware-In-the-Loop)](#hil-hardware-in-the-loop)
  - [Adding a module to a board](#adding-a-module-to-a-board)
  - [Adding an event](#adding-an-event)
  - [Adding a target](#adding-a-target)
  - [Updating Boardcore](#updating-boardcore)
  - [Git workflow](#git-workflow)
- [Linting, formatting and CI](#linting-formatting-and-ci)
- [Tools](#tools)
- [Documentation and further reading](#documentation-and-further-reading)

## Boards and targets

Each board has its own folder under `src/`. A board can have more than one **target** (a separate `main()` that SBS can build and flash), for example the flight software and a hardware test. Targets are declared in [`CMakeLists.txt`](CMakeLists.txt), and their source lists are in [`cmake/dependencies.cmake`](cmake/dependencies.cmake).

| Folder                     | Board                                     | Target(s)                                                   | BSP (Miosix board)           |
| -------------------------- | ----------------------------------------- | ----------------------------------------------------------- | ---------------------------- |
| `src/Main/`                | Main flight computer                      | `main-entry`, `main-entry-roccaraso`, `main-entry-euroc`    | `stm32f767zi_hydra_biscotto` |
|                            |                                           | `main-airbrakes-demo` (airbrakes demo)                      | `stm32f767zi_orion_biscotto` |
| `src/Motor/`               | Engine controller                         | `motor-entry`, `motor-valve-check-entry`                    | `stm32f767zi_hydra_engine`   |
| `src/Pitot/`               | Pitot tube board                          | `pitot-entry`                                               | `stm32f767zi_pitot`          |
| `src/RIGv3/`               | Ground rig (fueling, venting, ignition)   | `rig-v3-entry`, `rig-v3-adc-test`                           | `stm32f767zi_rig_v3`         |
| `src/ConRIGv2/`            | Control panel for the ground rig          | `conrig-v2-entry`                                           | `stm32f767zi_conrig_v2`      |
| `src/Groundstation/Rovie/` | Ground station (Rovie)                    | `rovie-groundstation-entry`                                 | `stm32f767zi_gemini_gs`      |
| `src/Groundstation/Nokia/` | Ground station (Nokia)                    | `nokia-groundstation-entry`                                 | `stm32f429zi_nokia`          |
| `src/Groundstation/LyraGS/`| Lyra ground station + antenna tracker     | `lyra-gs-entry`                                             | `stm32f767zi_lyra_gs`        |

Notes:

- `main-entry-roccaraso` and `main-entry-euroc` are the same code as `main-entry`, built with the `ROCCARASO` or `EUROC` define. These defines select launch-site specific parameters in the config headers (`#ifdef ROCCARASO ... #endif`).
- `src/Groundstation/Common/` holds code shared by all ground stations. `src/Groundstation/Automated/` is the antenna tracker (ARP) logic, built into `lyra-gs-entry`.

Run `./sbs list targets` and `./sbs list boards` to get the up-to-date lists.

## Repository layout

| Path                 | Content                                                                               |
| -------------------- | ------------------------------------------------------------------------------------- |
| `src/<Board>/`       | One folder per board (see above). Each contains its entrypoint(s) and its modules.    |
| `src/common/`        | Code shared by several boards: events, topics, CAN protocol, MAVLink helpers, filters |
| `skyward-boardcore/` | Boardcore submodule: SBS, Miosix, drivers, algorithms, libraries                      |
| `cmake/`             | `dependencies.cmake`: the list of source files compiled into each board               |
| `scripts/`           | Code generators and small tools (see [Tools](#tools))                                 |
| `doc/`               | Doxygen configuration and theme                                                       |
| `data/`              | Diagrams and other non-code material                                                  |
| `.vscode/`           | VSCode configuration (CMake kits, build tasks, debug launch configurations)           |
| `build/`             | Build output, generated by SBS (not versioned)                                        |

### `src/common/`

| File                                    | Content                                                                                  |
| --------------------------------------- | ---------------------------------------------------------------------------------------- |
| `Events.h`                              | Every event used by every board, plus `getEventString()` to turn an event id into a name |
| `Topics.h`                              | Every topic of the `EventBroker`                                                         |
| `CanConfig.h`                           | CAN bus protocol: bit timing, board ids, message types, sensor/event/command ids         |
| `canbus/MotorStatus.*`                  | Status of the motor board as seen from the others over CAN                               |
| `Mavlink<Rocket>.h`                     | Includes the MAVLink dialect of a rocket and maps MAVLink commands to events              |
| `Radio.h`                               | SX1278 radio configurations shared by the boards and the ground stations                |
| `MeanFilter.h`, `MedianFilter.h`, ...   | Small reusable helpers                                                                   |

## Getting started

### Dependencies

The requirements are the same as Boardcore's. See the [Boardcore README](skyward-boardcore/README.md) for the exact versions:

- `CMake` 3.25 and `Git`
- the Miosix toolchain (`arm-none-eabi-gcc`)
- `Python3`, `Cppcheck` and `ClangFormat` for linting and formatting
- `st-flash` (stlink) or `OpenOCD` to flash the boards

`Ccache`, `Ninja` and `pre-commit` are recommended.

Alternatively, the CI Docker image `registry.skywarder.eu/avn/swd/docker/miosix:v4` contains the full toolchain.

### Cloning

Clone the repository together with its submodules:

```sh
git clone --recursive git@git.skywarder.eu:avn/swd/obsw.git
cd obsw
```

If you already cloned without `--recursive`, or after you switch to a branch that points Boardcore to another commit:

```sh
git submodule update --init --recursive
```

### Building, flashing and running

The `./sbs` script in the repository root forwards to Boardcore's SBS:

```sh
./sbs list targets           # list all the available targets
./sbs build                  # build every target
./sbs build main-entry       # build a single target
./sbs build main-entry -d    # debug build
./sbs flash main-entry       # build and flash to the connected board
./sbs run main-entry         # build, flash and open the serial console
./sbs clean                  # delete the build directory
```

`./sbs help` lists every command and option, including `--reset` (connect under reset), `--device` and `--baudrate`. On Windows use `sbs.bat`.

Each target prints its boot sequence on the serial console: which modules started, the status of every sensor and the result of the initialization. Read this output first when something does not work.

If the flashing fails, try flashing under reset: `./sbs flash <target> -r`. If it still fails, try power-cycling the board and check that the USB cable is not a charge-only one. 

### VSCode

`.vscode/` contains the CMake kits, build tasks and debug configurations. Open the repository root as the workspace folder.

## Architecture

All boards are built the same way. Once you understand one (`src/Main/` is the most complete), you can find your way in the others.

### Anatomy of a board

```
src/Main/
├── main-entry.cpp          # entrypoint: creates and starts every module
├── Buses.h                 # SPI/I2C/UART/CAN peripherals of the board
├── BoardScheduler.h        # task schedulers, one per priority level
├── Configs/                # every tunable parameter, one header per module
├── Sensors/                # sensor drivers, sampling and calibration
├── Actuators/              # servos, valves, buzzer, ...
├── Radio/                  # MAVLink telemetry and telecommands
├── CanHandler/             # CAN bus communication with the other boards
├── PinHandler/             # digital inputs (detach pins, ramp pin, ...)
├── StateMachines/          # flight logic and algorithm controllers 
├── HIL/                    # Hardware-In-the-Loop simulation interface
├── PersistentVars/         # variables that survive a reboot
└── StatsRecorder/          # flight statistics
```

Not every board has every folder, and some boards have extra ones (for example `Registry/` for runtime configuration on Motor and RIGv3, `HeatingPadController/` on Pitot). The roles stay the same.

### Modules and dependency injection

Every component of a board is a **module**: a class that derives from Boardcore's `Injectable`, or from `InjectableWithDeps<...>` when it needs other modules. Modules do not create each other and do not use singletons. Each module declares what it depends on, and the `DependencyManager` connects them at startup:

```cpp
class ADAController
    : public Boardcore::InjectableWithDeps<BoardScheduler, Sensors,
                                           StatsRecorder, AlgoReference>,
      public Boardcore::FSM<ADAController>
{
    ...
    // inside the module:
    auto sensors = getModule<Sensors>();
};
```

The entrypoint (`main-entry.cpp`) always follows the same sequence:

1. **Create** every module with `new`.
2. **Insert** each module into the `DependencyManager` (`manager.insert<T>(ptr)`), then call `manager.inject()`. Injection fails if a dependency is missing.
3. **Start** the SD logger, the `EventBroker`, and then each module with its `start()` method. Each failure is printed on the console and lights an error LED.
4. Post `FMM_INIT_OK` or `FMM_INIT_ERROR` to the Flight Mode Manager, which then takes over.

To swap an implementation, insert another object under the same type. This is how HIL works: `HILSensors` is inserted as `Sensors` when the board boots in HIL mode.

### Scheduling

`BoardScheduler.h` creates several Boardcore `TaskScheduler`s, each running at its own thread priority (the priorities are in `Configs/SchedulerConfig.h`). In their `start()`, modules register their periodic tasks (sensor sampling, algorithm steps, telemetry) on the scheduler that matches their priority. Do not create threads for periodic work: add a task to the right scheduler.

### Events, topics and state machines

Modules communicate asynchronously through Boardcore's `EventBroker`, a publish/subscribe bus:

- **Events** (`src/common/Events.h`) are `uint8_t` ids such as `ADA_APOGEE_DETECTED` or `TMTC_ARM`.
- **Topics** (`src/common/Topics.h`) group the events, for example `TOPIC_ADA`, `TOPIC_FMM` or `TOPIC_TMTC`.
- A module subscribes to topics (`EventBroker::getInstance().subscribe(this, TOPIC_ADA)`) and posts events (`broker.post(ADA_APOGEE_DETECTED, TOPIC_ADA)`).

The logic of each board is written as state machines that react to these events:

- `Boardcore::FSM<T>`: flat finite state machine, one method per state (`state_init`, `state_ready`, ...).
- `Boardcore::HSM<T>`: hierarchical state machine, used for the mission managers (`FlightModeManager`, `GroundModeManager`, `FiringSequenceHSM`).

Every board has a **mode manager** at the top of its logic: the `FlightModeManager` on Main and Payload, the `GroundModeManager` on RIGv3. It handles the board's lifecycle (init, calibration, disarmed, armed, flight phases, landed) and coordinates the other state machines by posting events. Commands from the ground arrive as MAVLink messages, the `Radio` module turns them into `TMTC_*` events (`mavCmdToEvent()` in `src/common/Mavlink*.h`) and posts them on `TOPIC_TMTC`.

Events and topics are shared by all boards. This keeps the ids identical across CAN and the logs.


### Configuration

Every tunable value goes in `src/<Board>/Configs/<Module>Config.h`, as `constexpr` in the `<Board>::Config::<Module>` namespace: sampling rates, thresholds, timeouts, priorities, pin mappings. Do not hard-code values in `.cpp` files.

Mission-specific values are selected at compile time with defines (`ROCCARASO`, `EUROC`, `DUAL_LSM6`, ...), which are passed with `DEFS` in `sbs_declare_target`.

Values that have to change without reflashing (for example ereg gains or valve timings on Motor and RIGv3) go through the **Registry** (`Registry/`). The Registry is a Boardcore `RegistryFrontend` that stores configuration entries and lets the ground update them.

### Communication

- **Radio (MAVLink)**: telemetry and telecommands between the boards and the ground stations. The message definitions are in Boardcore's `mavlink-skyward-lib`, with one dialect per rocket (`MavlinkHydra.h`, `MavlinkOrion.h`, ...).
- **CAN bus**: communication between the boards of the same rocket or rig. The protocol (board ids, priorities, message types, sensor and command ids) is in `src/common/CanConfig.h`. Each board's `CanHandler` sends its sensor data, status and events, and turns the messages it receives into events or into module state (for example `MotorStatus`).

### Logging

- **SD logger** (`Boardcore::Logger`): binary log of anything that has a `reflect()` description. Modules log their samples, states and statistics with `sdLogger.log(data)`. An `EventSniffer` in the entrypoint logs every event posted on the broker. The log files are self-describing, so Boardcore's [`logdecoder`](skyward-boardcore/scripts/logdecoder) can convert them to CSV without a list of known types.
- **Console logger** (`Boardcore::PrintLogger`, the `LOG_INFO`/`LOG_ERR` macros): human-readable messages on the serial port. The verbosity is set with `DEFAULT_STDOUT_LOG_LEVEL`.

### HIL (Hardware-In-the-Loop)

Main, Motor and Payload can run against a simulator connected over serial:

- The HIL mode is stored in a `PRESERVE` variable (`PersistentVars`) that survives a software reboot.
- The `TMTC_ENTER_HIL_MODE` command makes the board set the flag, forward the command over CAN and reboot. At boot the entrypoint reads the flag, inserts the HIL module and `HILSensors` in place of the real sensors, and waits for the simulation to start.
- The data exchanged with the simulator is described in `HIL/HILData.h` and `Configs/HILSimulationConfig.h`.

### Adding a module to a board

1. Create `src/<Board>/<Module>/<Module>.h/.cpp` (and `<Module>Data.h` for logged structs). Derive from `Injectable` or `InjectableWithDeps<...>`, and add a `[[nodiscard]] bool start()`.
2. Put its parameters in `src/<Board>/Configs/<Module>Config.h`.
3. Add the `.cpp` to the board's source list in `cmake/dependencies.cmake` (for example `MAIN_COMPUTER`).
4. In the entrypoint: create it, `manager.insert<Module>(...)`, and call `start()` with the same error handling as the other modules.
5. If it is a state machine, subscribe to its topics in the constructor and, if needed, add events and topics to `src/common/`.
6. To log data, give your structs a `reflect()` method (see any `*Data.h` file, such as `Sensors/SensorsData.h`) and log them with `Logger::getInstance().log(...)`.

### Adding an event

Add it to the `Events` enum in `src/common/Events.h`, and add its name to the string table in the same file so that `getEventString()` and the logs show it. Because the ids are positional and shared by all boards, **flash every board that exchanges events over CAN** after you change the enum. Otherwise the ids no longer match.

### Adding a target

Declare it in `CMakeLists.txt` with the same pattern as the others:

```cmake
sbs_declare_target(my-target stm32f767zi_hydra_biscotto
    src/Main/my-target.cpp
    ${MAIN_COMPUTER}
    DEFS MY_DEFINE)
if(TARGET my-target)
    target_include_directories(my-target PRIVATE ${OBSW_INCLUDE_DIRS})
endif()
```

The second argument is the Miosix board (BSP). `./sbs list boards` lists all of them.

### Updating Boardcore

The submodule points to a specific Boardcore commit. To move it:

```sh
cd skyward-boardcore
git fetch && git switch <commit-or-branch>
cd ..
```

### Git workflow

- `main` is the reference branch. Create a branch from `main` (or from another branch if instucted differently) for each feature or fix, and open a merge request.
- Commit messages start with the module, feature or component in brackets, for example `[CanHandler] add periodic logging for driver statistics`.
- Before you open a merge request, make sure `./sbs build` and the linter pass (see below), and test the change on hardware or in HIL when it touches flight logic.

See Boardcore's [Git Workflow](https://git.skywarder.eu/avn/swd/skyward-boardcore/wikis/Git-Workflow) page for the complete rules.

## Linting, formatting and CI

The code follows Boardcore's style (`.clang-format`) and is checked by Boardcore's linter. Make sure you're using clang foramt 18. Earlier or later versions **will** not be compatible with the current format file. 

```sh
./sbs format                                            # apply clang-format to src/
./skyward-boardcore/scripts/linter.py --format src      # check formatting
./skyward-boardcore/scripts/linter.py --cppcheck src    # static analysis
./skyward-boardcore/scripts/linter.py --copyright src   # copyright headers
./skyward-boardcore/scripts/linter.py --find src        # forbidden patterns
```

Each new file needs the MIT copyright header, with your name in the `Author` field (copy it from any existing file). Code that intentionally breaks a rule of the `--find` check can be marked with `/* linter off */`, as the config headers do with `using namespace`.

Install the pre-commit hooks to run these checks before each commit:

```sh
pre-commit install
```

The GitLab CI ([`.gitlab-ci.yml`](.gitlab-ci.yml)) runs on every push:

1. `build-release`: `./sbs build`
2. `build-debug`: `./sbs build --debug (-d)`
3. `lint`: cppcheck, format, copyright and find
4. `pages` (only on `main`): generates the Doxygen documentation

## Tools

| Tool                                      | Purpose                                                                                  |
| ----------------------------------------- | ---------------------------------------------------------------------------------------- |
| `skyward-boardcore/scripts/logdecoder/`   | Converts the binary SD logs to CSV (`make`, then `./logdecoder <files or dirs>`)          |
| `scripts/EventDumper/`                    | Prints the table of event names and ids from `src/common/Events.h` as CSV                 |
| `scripts/eventgen.sh`, `scripts/fsmgen.sh`| Wrappers around Boardcore's generators for events and FSM skeletons                      |
| `scripts/AbkCodegen/References.py`        | Generates the airbrakes reference trajectories (`src/Main/Data/ABKTrajectorySet`) from CSV |
| `skyward-boardcore/scripts/mavlink_client`| MAVLink client to talk to a board or a ground station from a PC                          |

## Documentation and further reading

- The code is documented with Doxygen, published at [avn.pages.skywarder.eu/swd/obsw](https://avn.pages.skywarder.eu/swd/obsw). To generate it locally: `doxygen doc/Doxyfile`.
- [Boardcore README](skyward-boardcore/README.md) and [Boardcore Wiki](https://git.skywarder.eu/avn/swd/skyward-boardcore/wikis/home): setup guides, IDE configuration, code guidelines and best practices.
- [Boardcore Doxygen](http://avn.pages.skywarder.eu/swd/skyward-boardcore): reference for the drivers, algorithms, `EventBroker`, `FSM`/`HSM`, `DependencyManager` and `Logger` used here.
- [Skyward's Miosix fork](https://git.skywarder.eu/avn/swd/miosix-kernel): the operating system and the board support packages.
