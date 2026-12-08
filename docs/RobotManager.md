# Robot manager (`uri manager`)

`uri manager` is the process that runs mc_rtc. At startup it reads a standard
`mc_rtc.yaml` extended with a `Robots:` section and sets up one manager-side
proxy per part of every robot (a robot without `parts:` has one part). It then
handshakes with every part's interface process (`uri interface`).
Finally, it runs the real-time loop that moves state into mc_rtc and commands
out of it.

```bash
uri manager -c /path/to/mc_rtc.yaml
```

| Option / variable | Meaning |
|---|---|
| `-c, --config <file>` | mc_rtc configuration, **required** |
| `MC_RT_FREQ=<ms>` | Period of the `SCHED_DEADLINE` reservation for the main thread, in **milliseconds** (default 1) |

## Code map

| Class | File | Role |
|---|---|---|
| `robot_manager::RobotManager` | `robot_manager/src/robot_manager/RobotManager.cpp` | Config processing, autostart, init handshake, main loop |
| `robot_manager::readRobots`, `robot_manager::RobotParts` | `robot_manager/src/robot_interface/RobotParts.cpp` | Reads `Robots:` into robots and parts; maps each part's joints onto its robot, merges the parts' states and splits the robot's command |
| `robot_manager::RobotInterfaceBase` | `robot_manager/include/robot_interface/RobotInterfaceBase.h` | Abstract manager-side proxy of one part (`updateSensors`, `updateControl`) |
| `robot_manager::FMInterfaceTemplate` | `robot_manager/src/robot_interface/FMInterfaceTemplate.cpp` | Default proxy: forwards `State` to mc_rtc and mc_rtc's output as `Command` |
| `robot_manager::RobotInterfaceFactory` | `robot_manager/src/robot_interface/RobotInterfaceFactory.cpp` | Picks the proxy implementation from the part's `interface:` key |
| `robot_controller::Controller` | `robot_controller/include/robot_controller/Controller.h` | Abstract controller backend; `ControllerMcRtc` wraps `MCGlobalController` |

## Configuration reference

`uri` takes a normal mc_rtc configuration: `MainRobot`, `Enabled`,
`Timestep`, observers and so on still mean what they do in mc_rtc. On top of
that, it reads the keys below.

```yaml
MainRobot: UR5e
Enabled: Posture
Timestep: 0.005              # mc_rtc period, shared by all robots

Controller: mc_rtc           # [optional] controller backend, default mc_rtc
ZenohRouter:                 # [optional] router started when a robot uses Zenoh
  configuration: /path/to/router.json5   # default: the zenoh_router.json5 installed with uri
DriverPaths: [/opt/drivers]  # [optional] driver directories for autostarted interfaces

Robots:
  ur5e:                                  # robot name = topic prefix
    module: UR5e                         # mc_rtc RobotModule name
    interface: interface_template        # [optional] manager-side proxy
    base: other_robot                    # [optional] inherit another entry
    controller:
      mode: position                     # position | velocity | torque
      time_step: 0.001                   # [optional] robot interface period [s], default Timestep
    network_interface:                   # see Communication
      protocol: zenoh
    robot_interface:                     # forwarded to the uri interface
      driver: RobotDriverRTDE            # plugin class name
      ip: 192.168.1.6
      port: 0
      config_path: /path/to/driver.yaml  # [optional] driver-specific file
      autostart: false                   # [optional] spawn uri interface locally
```

A robot made of several machines lists them under `parts:` (see
[Robots with several parts](#robots-with-several-parts)):

```yaml
MainRobot: CallM
Robots:
  callm:                                 # robot name in the controller
    module: CallM                        # the whole robot's RobotModule
    parts:
      triorb:                            # part name = its uri interface's -n and topic prefix
        module: triorb                   # the part's own RobotModule
        prefix: ""                       # the robot is built on this part: names unprefixed
        controller: { mode: velocity }
        robot_interface: { driver: RobotDriverTriOrb, ip: /dev/ttyACM0, port: 0, autostart: true }
      ur5e:                              # prefix defaults to ur5e_
        module: UR5e
        controller: { mode: position, time_step: 0.002 }
        robot_interface: { driver: RobotDriverRTDE, ip: 192.168.1.6, port: 0 }
```

### `Robots.<name>` keys

These are the keys of a flat entry, and of each part under `parts:`.

| Key | Required | Default | Meaning |
|---|---|---|---|
| `module` | **yes** | none | mc_rtc RobotModule. It also provides the gripper list sent to the driver. |
| `interface` | no | `interface_template` | Manager-side proxy implementation (`RobotInterfaceFactory`) |
| `base` | no | none | Copy another robot's entry, then apply this entry's keys on top. Flat entries only. |
| `prefix` | no | `<part>_` | Parts only: prepended to the names of the part's module to get their names in the robot. See [the prefix rule](#robots-with-several-parts). |
| `controller.mode` | no | `position` | Command type sent to the part |
| `controller.time_step` | no | `Timestep` | Robot interface control period in seconds. Can differ between parts. |
| `network_interface.protocol` | no | `zenoh/shm` | See [Communication](docCommunication.html) |
| `network_interface.connection_timeout_ms` | no | `100` | See [Connection loss](#connection-loss) |
| `robot_interface.driver` | **yes** | none | Driver plugin class, e.g. `RobotDriverRTDE` |
| `robot_interface.ip` | **yes** | none | Passed to the driver's `create()`. Required even for drivers that ignore it. |
| `robot_interface.port` | **yes** | none | Same as `ip` |
| `robot_interface.config_path` | no | `""` | Passed to the driver's `create()` for driver-specific settings |
| `robot_interface.autostart` | no | `false` | `uri manager` spawns and stops the part's `uri interface` itself |

### Robots with several parts

A robot with `parts:` is one robot in the controller (its key under
`Robots:`), loaded from its own `module`, typically a RobotModule built with
`RobotModule::connect` by a robot module package (for example `mc_callm`). Each
part is one `uri interface` with its own driver, feeding the robot's joints
that come from the part's own `module`. A flat entry is a robot with one part,
named after the robot, with the robot's module and an empty prefix.

| Key | Required | Meaning |
|---|---|---|
| `module` | **yes** | The robot's RobotModule, as the controller loads it |
| `parts.<part>` | **yes** | One part: the keys of the table above, except `base` |

- **Per-part settings.** `module`, `controller`, `robot_interface`,
  `network_interface`, `grippers` and `interface` belong to a part, with the
  defaults and required keys above. Each part gets its own init handshake,
  its own `autostart`, its own period (the [timing rules](#timing-rules)
  apply to every part), and the init query delivers it its own settings only.
- **Part names** are the interfaces' names and Zenoh keys: start a remote
  part with `uri interface -n <part>`.
- **Prefix rule.** The joint `j` of a part's module is the robot's joint
  `prefix + j`. `prefix` defaults to `<part>_`; set `prefix: ""` on the part
  the robot is built on, and use the same prefixes as the robot module
  package. Force sensor and IMU names reported by the part's driver get the
  same prefix.
- **State and command.** The robot is initialized once every part has sent a
  first state, from the merged positions. Velocities (and torques) are passed
  to the controller only when every part reports them. Each part receives the
  robot's command for its own joints, in its module's joint order, in its own
  `controller.mode`. Drivers are unaware of the other parts.

### Startup checks

`uri manager` refuses to start, with an error naming the robot and, where it
applies, the part, the joint or the key, when `Robots:` does not describe the
controller's robots correctly:

| Check | Done by |
|---|---|
| A required key (`module`, `robot_interface.driver`, `ip`, `port`) is missing | `readRobots` |
| `base:` is used on a robot with `parts:`, or inside a part | `readRobots` |
| Two parts of the fleet share a name. A flat entry's part is named after its robot, so a part may not be named like a flat robot either. | `readRobots` |
| A robot under `Robots:` is not a robot of the controller | `RobotParts` |
| A joint of a part's module, once prefixed, is not a joint of the robot | `RobotParts` |
| A joint of the robot belongs to no part | `RobotParts` |
| A joint of the robot belongs to two parts (the error names both) | `RobotParts` |

`base:` keeps working on flat entries. The joint checks apply to flat entries
too: their only part must cover the robot's joints exactly.

### Top-level keys

| Key | Required | Default | Meaning |
|---|---|---|---|
| `Controller` | no | `mc_rtc` | Controller backend |
| `ZenohRouter.configuration` | no | `<prefix>/share/unified_robot_interface/zenoh_router.json5` | Zenoh config file of the router that `uri manager` starts when a robot uses Zenoh. The default file, from `robot_manager/etc/`, listens on `tcp/127.0.0.1:9562` |
| `DriverPaths` | no | none | List of extra directories to search for driver plugins. Only interfaces started with `autostart: true` get it, as `driver_paths` in their config file. It is never sent in the init query, so remote interfaces use their own settings. See [Plugin lookup](docRobotInterface.html#plugin-lookup). Must be a list of strings. |

### Timing rules

For every part, `uri` checks the timing at startup and refuses to start if a
rule is broken, with an error naming the part and its robot:

- `Timestep` ≥ `controller.time_step`: mc_rtc cannot run faster than the
  part.
- `Timestep` is an exact multiple of `controller.time_step`.

The main loop ticks at the part period and calls mc_rtc's `run()` every
`Timestep / time_step` ticks. For example, `Timestep: 0.005` with
`time_step: 0.001` gives a 1 kHz loop and mc_rtc at 200 Hz. Between mc_rtc
runs, the last command is sent again.

> The main loop period is taken from the **first** part. With several parts,
> give them the same `time_step`.

## Startup sequence

![Init handshake and control loop](images/init_sequence.svg)

1. **Config processing** (`readManagerConfig`, `readRobots`) reads robots and
   their parts, fills in the few defaults per part, resolves `base:`,
   validates required keys, part names and `DriverPaths`, and picks the protocol.
2. **Controller**: `ControllerLoader` loads the backend named by `Controller:`
   from `<libdir>/robot_controller/librobot_controller_<backend>.so`.
3. **Per robot, then per part** (`init`):
   - Start a local Zenoh router if any robot uses Zenoh, from
     `ZenohRouter.configuration` (default: the installed `zenoh_router.json5`).
   - Map each part's module joints onto the robot (`RobotParts`), from the
     controller's joint names and the prefix rule, and run the joint
     [startup checks](#startup-checks).
   - Read the grippers from the part's RobotModule and add them to the part's
     config as `grippers: {name: [joints]}`.
   - With `autostart: true`, write `/tmp/robot_manager_<part>_interface.yaml`
     (including the top-level `DriverPaths` as `driver_paths`)
     and `posix_spawn` `uri interface -c <that file> -n <part>`, using the same
     `uri` executable as the manager (`/proc/self/exe`), or `uri` on `PATH` as a
     fallback. The exact command is printed, so it can be rerun by hand with
     `autostart: false`.
   - Create the proxy (`FMInterfaceTemplate`) with a `robot_comm` server. A
     part whose `interface:` type `RobotInterfaceFactory` does not know is a
     failed part, like one failing its init handshake.
4. **Init handshake**: for each part, send the part's settings on
   `{name}/init` and wait up to 60 s per attempt, retrying up to 5 times.
   A part that times out or replies `ERROR: ...` fails. A failed part fails
   its whole robot: the robot is **dropped** with all its parts, with an error
   message, the interfaces `uri manager` spawned for them are stopped, and the
   other robots continue. Half a robot is never run. If no robot is left,
   `uri` stops.
5. **Timing checks** (above), then `initializeRobots()` and `start()` on the
   controller.
6. **Main loop** (`mainThread`), every part period:
   1. `updateSensors()` on every proxy writes its part's `State` into its
      robot; then each robot passes its merged state to the controller. Once
      every part of a robot has sent a first `State`, the robot is initialized
      in the controller at its real joint positions.
   2. If a proxy reports a lost connection, stop (see
      [Connection loss](#connection-loss)).
   3. Once every robot has been initialized, call `controller.run()` every
      `step_size` ticks. Until then, no command is computed, so the robot
      never jumps toward a default posture.
   4. `updateControl()` on every proxy publishes a `Command` with its part's
      joints, in the part's `controller.mode`.

On `Ctrl+C`, the controller stops, the threads are joined and spawned
`uri interface` processes receive `SIGTERM`, then `SIGKILL` after 5 s.

## Connection loss

Both sides watch the connection with two checks:

- **Liveliness**: each side holds a Zenoh liveliness token and watches the
  other's (see [Communication](docCommunication.html)). A crashed or killed
  process, or a network drop, is noticed at once.

- **Watchdog**: a process is alive but stalled (for example a
  driver `sync()` blocked because the robot dropped off) is noticed when no
  new message arrives for `network_interface.connection_timeout_ms` (default
  100 ms). This guard applies to all communication protocols using by URI.
  Even future implimentation of other communication protocols does not include "Liveliness" checks, a crashed or killed peer still caught.

What each side does:

| Side | Lost when | Reaction |
|---|---|---|
| `uri manager` | the interface's token is lost, or no new `State` for the timeout once the robot is initialized, or no first `State` within 10 s | Logs `Lost connection to part '<part>' of robot '<robot>': <reason>` (`robot '<robot>'` for a robot with one part) and stops the controller; `uri manager` then shuts down as on `Ctrl+C` |
| `uri interface` | the manager's token is lost, or no new `Command` for the timeout once commands started | Logs `lost the manager (<reason>), holding the robot` and sends a hold command: the current position in `position` mode, zeros in `velocity` mode. It resumes when commands arrive again, for example from a restarted manager. In `torque` mode, it instead logs `lost the manager (<reason>), stopping the robot`, stops the robot through its driver and exits with code 2: restart it along with the manager. |

The `uri interface` row only applies to interfaces that `uri manager` did not
spawn: parts on another PC, or local parts started manually. An interface
started with `autostart: true` is a child of the manager and does not outlive
it:

- When `uri manager` shuts down, whether on `Ctrl+C` or after losing another
  part, it sends `SIGTERM` to every spawned interface. Each one ends its
  control loop and destroys its driver (see
  [Robot interface](docRobotInterface.html), step 6), so the robot is
  stopped by the driver, not held. For example, the RTDE driver calls
  `stopControl()`: the UR arm comes to rest and its program ends.
- If `uri manager` crashes or is killed with `SIGKILL`, it sends nothing. The
  spawned interfaces keep running, lose the manager's token and react as in
  the table above.

So when one part is lost, the whole fleet goes down: the manager stops, its
autostarted interfaces stop, and only the remote or hand-started interfaces hold.
To make a local part hold instead, set `autostart: false` and run its
`uri interface` yourself.

A custom proxy reports a lost connection by overriding
`RobotInterfaceBase::connectionError()`.

## Controller backend

`uri` talks to mc_rtc only through `robot_controller::Controller`, loaded as a
plugin, so another control framework could be plugged in. A backend is a
shared library named `librobot_controller_<name>.so`, installed in
`<libdir>/robot_controller/`. It exports three C symbols:

```cpp
extern "C" {
const char * robot_controller_backend_name();                   // must return "<name>"
robot_controller::Controller * robot_controller_create(const char * config_yaml);
void robot_controller_destroy(robot_controller::Controller *);
}
```

Select it with `Controller: <name>` in `mc_rtc.yaml`. See
`robot_controller/src/mc_rtc/ControllerMcRtc.cpp` for the reference
implementation.

The backend only sees whole robots, named as under `Robots:`. Joint vectors
follow each robot's reference joint order. The manager merges the states of
a robot's parts before handing them over, and splits each robot's command
between its parts afterwards (see
[ADR 0005](https://github.com/isri-aist/unified_robot_interface/blob/main/docs/adr/0005-the-manager-maps-parts-onto-robots.md)).
The manager relies on these methods of `Controller`:

| Method | When the manager calls it |
|---|---|
| `robotJointNames(robot)` | At startup, once per robot: the robot's joint names in reference joint order |
| `moduleJointNames(module)` | At startup, once per part: the joint names of the part's RobotModule, unprefixed, in the order its driver uses |
| `timeStep()` | At startup, to check it against each part's control period |
| `initializeRobots()`, `start()` | At startup, once, before the control threads start |
| `setEncoderValues`, `setEncoderVelocities`, `setJointTorques`, `setBodySensor`, `setForceSensor` | Every tick, with the merged state of each robot, once every part of the robot has sent a state |
| `initializeRobot(robot, q)` | Once per robot, right after its first merged state |
| `isRunning()`, `run()` | Every tick; `run()` every `Timestep / RobotTimeStep` ticks |
| `command(robot, mode)` | Every tick, once per part, in the part's `controller.mode`; the manager keeps that part's joints |
| `stop()` | At shutdown |

With `robotJointNames` and `moduleJointNames` the manager maps each part's joints onto
its robot's joints, the part's joints being prefixed with its `prefix`
(`<part>_` by default). It then checks that every joint of the robot has
exactly one part, and stops with an error otherwise. Both throw when they do
not know the robot or module; the manager reports this as a startup error.

## Custom manager-side proxy

`FMInterfaceTemplate` covers the standard case: joint state and sensors in,
one command type out. If a part needs different manager-side behavior, such
as a different data mapping or extra logic before commands are sent,
subclass `robot_manager::RobotInterfaceBase`:

```cpp
class MyInterface : public robot_manager::RobotInterfaceBase
{
public:
  MyInterface(const std::string & name, const mc_rtc::Configuration & config, uint8_t buffer_size)
  : RobotInterfaceBase(name, config, buffer_size)
  {
    auto comm = robot_comm::CommunicationFactory::makeCommunication(name, config("network_interface"));
    comm->setupServer();
    setCommunication(std::move(comm));
  }

  void init() override {}
  void reset() override {}
  void stop() override {}

  // Receive the part's State, then robot().setState(name(), state).
  void updateSensors(robot_controller::Controller & gc) override {}
  // Once robot().isInitialized(): send robot().command(name(), mode, gc) as a Command.
  void updateControl(robot_controller::Controller & gc) override {}
  std::string connectionError() const override { /* empty while connected, see Connection loss */ }
};
```

`isInitialized()` follows the robot by default: the controller does not run
until every part of the robot has sent a state. An override should still
require `robot().isInitialized()`.

Then register it under a new name in `RobotInterfaceFactory::makeInterface`,
and select it with `interface: <name>` on the part.

## Troubleshooting

### Segmentation fault on Ctrl-C with CycloneDDS

Symptom: `uri manager` shuts down normally, then crashes:

```text
^C[warning] Caught signal 2
RobotManager shutdown complete.
[info] [ZenohTransport] Stopped
segmentation fault (core dumped)  uri manager --config ...
```

The crash does not happen under gdb. It goes away when `RMW_IMPLEMENTATION`
is unset.

Cause: mc_rtc's ROS support loads the ROS middleware named by
`RMW_IMPLEMENTATION`. ROS Humble's `rmw_cyclonedds_cpp` is built against the
CycloneDDS shipped with ROS (0.10.5, in `/opt/ros/humble/lib/x86_64-linux-gnu`).
If another CycloneDDS is installed system-wide (for example 0.10.2 in
`/usr/local/lib`, installed by the Unitree SDK), `uri` may load that one
instead. The two versions are not ABI compatible, and the process crashes when
DDS is torn down at exit.

`LD_LIBRARY_PATH` does not help. `uri` has the `cap_sys_nice` file capability
(see [Getting started](docGettingStarted.html)), so the dynamic loader ignores
`LD_LIBRARY_PATH` and takes libraries from `ld.so.cache`, where `/usr/local/lib`
comes first. gdb drops the capability, so under gdb the library path is
resolved differently. That is why the crash does not show up there.

To check which CycloneDDS is loaded, look at the maps of a running manager:

```sh
grep ddsc /proc/$(pgrep -f "uri manager")/maps
```

Fixes, from simplest to cleanest:

1. Use Fast DDS for the manager: unset `RMW_IMPLEMENTATION`, or set it to
   `rmw_fastrtps_cpp`.
2. Take the other CycloneDDS out of the system-wide path. For example, move
   `/usr/local/lib/libddsc*` and `/usr/local/lib/libddscxx*` to a private
   prefix, run `sudo ldconfig`, and point the software that needs them there
   with RPATH or `LD_LIBRARY_PATH`. `ldconfig -p | grep libddsc` lists every
   copy the loader can find.

## Known limitations

- The robot proxy's `controlThread()` is currently a no-op. All robots are
  served by the single main loop.
- Init waits a fixed 500 ms after spawning before querying. The retry loop
  covers slower starts.

---

[![CNRS-AIST JRL (Joint Robotics Laboratory)](images/jrl-logo.png)](https://unit.aist.go.jp/isri/isri-jrl/en/)[![CNRS](images/cnrs-logo.png)](https://www.cnrs.fr/)[![AIST](images/aist-logo.png)](https://www.aist.go.jp/index_en.html)

Copyright © CNRS-AIST JRL 2026
