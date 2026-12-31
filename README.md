# bskforge

Forge and run [Basilisk](https://github.com/AVSLab/basilisk) spacecraft
simulations from declarative scenario files.

A `bskforge` scenario file (TOML) captures a complete Basilisk simulation —
world, environment, one or more space vehicles, their sensors, effectors and
flight-software stack, logging and visualization — and `bskforge` builds and
launches the corresponding Basilisk simulation graph.

```bash
pip install "bskforge[dev]"        # or: pip install -e ".[dev]"
bskforge run examples/single_sat_leo.toml
bskforge mc examples/monte_carlo.toml    # [monte_carlo] dispersion campaign
bskforge validate scenario.toml
bskforge schema                    # dump the JSON schema of the scenario format
bskforge reference                 # field-by-field format reference (generated)
bskforge graph scenario.toml       # emit the Basilisk message-connection graph
```

Every field, type and default of the scenario format is documented in
[`REFERENCE.md`](REFERENCE.md), generated straight from the validating
pydantic schema (`bskforge reference > REFERENCE.md`) — the docs cannot
drift from the code. `bskforge reference --toml` prints a commented TOML
skeleton of the whole format to start a new scenario from.

## Scenario format (v2)

```toml
[simulation]
name = "LEO detumble"
duration = 600.0
dt = { dynamics = 0.1, fsw = 1.0 }

[world]
central_body = "earth"

[[spacecraft]]
name = "sc1"

[spacecraft.hub]
mass = 750.0
inertia = [900, 0, 0, 0, 800, 0, 0, 0, 600]   # kg*m^2, row-major

[spacecraft.orbit]
type = "elements"
[spacecraft.orbit.elements]
a = 1.0e7
e = 0.01
i = 33.3

[[spacecraft.effectors]]
type = "reactionWheels"
inertia = 0.01
[[spacecraft.effectors.wheels]]
direction_B = [1, 0, 0]

[[spacecraft.fsw.control]]
type = "mrpFeedback"
k = 3.5
p = 30.0

[spacecraft.logging]
state = { enabled = true, sample_time = 0.5 }
```

Multiple vehicles are declared with additional `[[spacecraft]]` tables; global
`[world]` / `[environment]` defaults can be overridden per vehicle. Scenario
files can inherit from another file with `extends = "base.toml"`.

An orbit can also come from an Orbit Mean-Elements Message, as CelesTrak serves
them (XML, JSON, CSV or KVN). The record is a state at its own epoch, so
`[world].epoch` must match it to a second; the error names the epoch to set.

```toml
[spacecraft.orbit]
type = "omm"
file = "iss.json"
norad_id = "25544"   # or object_name; a file with one record needs neither
```

A scenario with anything that reads the Sun (sun sensors, solar radiation
pressure, eclipse, power, thermal, a module reading `"ephemeris.sun"`) places
it: `[world.spice] enabled = true` with an `epoch` and `"sun"` in
`[[world.gravities]]`, or a fixed `[world.sun] position` set on purpose.
Without either, the build is refused.

## Ground stations

Ground stations are declared once in the top-level `[[ground_station]]` table
and referenced by name from each vehicle's `ground_stations` list; an unknown
name is a load error. Each referenced station becomes one Basilisk
`groundLocation` that publishes an access message per referencing vehicle
(elevation above `min_elevation`). Without `[world.spice]`, a sidereal planet
rotation still moves the ground track. `[world.spice]` is required for any
`[[world.gravities]]` body that is not the central body. See
[`examples/ground_access.toml`](examples/ground_access.toml).

```toml
[[ground_station]]
name = "equator"
lat = 0.0
long = 0.0
min_elevation = 5.0

[[spacecraft]]
name = "overhead"
ground_stations = ["equator"]
```

A station reference alone computes access and adds no radio. An RF link is a
second declaration on the vehicle: a `[[spacecraft.link]]` names the station
and carries the vehicle's antenna and the carrier-to-noise ratio it needs.

```toml
[ground_station.antenna]        # the station antenna, shared by all links
directivity_db = 40.0
tx_power = 20.0

[[spacecraft]]
name = "overhead"
ground_stations = ["equator"]   # stations with computed access

[[spacecraft.link]]             # an RF link to that station
station = "equator"
min_cnr_db = 3.0

[spacecraft.link.antenna]
directivity_db = 20.0
tx_power = 100.0
```

`min_elevation` is the only horizon; the link budget models gain, power,
bandwidth and noise temperature, so two vehicles at one station share access
but lose signal at different times. `LinkBudget` is built per antenna pair,
while one `GroundLocation` serves every vehicle that references the station.

`[ground_station.optical]` adds `gs_<station>.<vehicle>.optical` for each of
those vehicles (`groundOpticalVisibility`): 1 while the station is dark, the
vehicle is sunlit and the line of sight clears the Sun. It ignores the horizon,
which access covers. `[ground_station.telescope]` mounts a telescope that slews
to one of them and follows it while both hold (`groundTelescope`), recorded as
`gs_<station>.telescope_azimuth` and `gs_<station>.telescope_elevation`. See
[`examples/ground_telescope.toml`](examples/ground_telescope.toml).

Basilisk reports the carrier-to-noise ratio; bskforge does not compare it.
`min_cnr_db` is passed through for consumers, and so is `rate_steps`, a list
of `{ min_margin_db, bit_rate }` naming the downlink data rate a consumer
applies at each margin over `min_cnr_db`. **CNR is linear** (losses are
in dB), and **`0` is a sentinel** for an invalid link or a non-receiving end,
so the vehicle's own `CNR1` on a downlink is always 0. The antenna model has no
omni pattern: directivity at or below 9 dB is refused, so `pointing_loss` and
`atmos_att` default to off.

A `[[downlinks]]` entry follows station access, not CNR. `DownlinkHandling`
reads only a link budget, which ignores Earth blockage, so the builder holds
its `bitRateRequest` at zero while the station's `hasAccess` is false. This
hold is a Basilisk event, and events run only inside `ExecuteSimulation()`:
`ScenarioRunner.run()` calls it, and code that steps the simulation itself must
use `bskforge.step_processes(sim)` instead of `TotalSim.SingleStepProcesses()`,
or the downlink never transmits.

## Power: `[spacecraft.power]`

A declared power section adds one body-mounted solar array (output depends
on sun angle and eclipse), one battery, and two loads: a constant housekeeping
demand and, when the vehicle has reaction wheels, each wheel's electrical draw
(baseline plus torque times speed through one efficiency, with regeneration on
spin-down).

```toml
[[spacecraft]]
name = "budget"

[spacecraft.power]                    # all three blocks carry defaults
[spacecraft.power.battery]
capacity_ws = 36000.0                 # joules; W-h math belongs in your TOML
initial_fraction = 0.8

[spacecraft.power.array]
nHat_B = [0.0, 0.0, 1.0]              # the build normalizes it
area_m2 = 4.0
efficiency = 0.28

[spacecraft.power.loads]
housekeeping_w = 12.0
wheels = true                         # each RW gains a power node
modules = ["scanner"]                 # [[spacecraft.modules]] that draw power
```

`modules` lists the vehicle's own modules that are Basilisk power nodes: each needs a
`PowerNodeUsageMsg` `nodePowerOutMsg`, negative while it draws. One that reads
`nodeStatusInMsg` can be switched off by whatever writes that message.

Without `[spacecraft.power]` no power modules are built. The power models only
observe: nothing caps torque, disables a sensor or stops the simulation when
the battery is empty. A power section on a world with no `[environment.eclipse]`
still gets the shared eclipse module, since the array needs shadowing.

## Articulated bodies

`[[spacecraft.bodies]]` attaches Basilisk state effectors that move relative to the
bus, each named by its class in `type`:

| `type` | Basilisk effector | stages |
| --- | --- | --- |
| `spinningBodyOneDOF` | `spinningBodyOneDOFStateEffector` | `axis` |
| `spinningBodyTwoDOF` | `spinningBodyTwoDOFStateEffector` | `axes` (2) |
| `spinningBodyNDOF` | `spinningBodyNDOFStateEffector` | `axes` |
| `linearTranslationOneDOF` | `linearTranslationOneDOFStateEffector` | `axis` |
| `linearTranslationNDOF` | `linearTranslationNDOFStateEffector` | `axes` |
| `dualHingedRigidBody` | `dualHingedRigidBodyStateEffector` | `panels` (2) |
| `nHingedRigidBody` | `nHingedRigidBodyStateEffector` | `panels` |
| `prescribedMotion` | `prescribedMotionStateEffector` | `rotation`, `translation` |

- A stage with `angle_ref_deg` or `offset_ref_m` has its spring pull toward that
  reference; `locked = true` holds it at its initial state.
- `[spacecraft.hinge.motor]` and a one-axis spinning body's `motor` drive the joint
  to `angle_deg`, along a `profile` ramp (`hingedBodyLinearProfiler`), or to face
  the Sun with `track_sun = { normal_B = [...] }` (`solarArrayReference`, about
  the joint's own axis), through `hingedRigidBodyMotor`; `ki_Nm_per_rad_s`
  selects `hingedRigidBodyPIDMotor`. A motor's `sensor` table
  (`hingedRigidBodyMotorSensor`) adds noise, bias and resolution to the angle
  and rate it acts on, recorded as `<stream>_sensed`.
- A `prescribedMotion` body follows `prescribedRotation1DOF` (or `prescribedRot2DOF`
  with `type = "rotation2DOF"`) and `prescribedLinearTranslation` profiles, or
  turns in whole steps with `type = "stepper"` (`stepperMotor`): each of its
  `commands` takes the body to `angle_deg` from `at` in `step_angle_deg` steps
  of `step_time_s`, recorded as `body_<name>_stepper`.
- Streams are `<vehicle>.body_<name>`, `body_<name>_<n>` for stage *n* of a chain,
  `body_<name>_rotation`/`_translation` for a prescribed body, and `_motor` for a
  motor's torque. Modules are tagged `<vehicle>_<name>` with `_motor`, `_profile`,
  `_rotation` or `_translation` for the parts that drive them.

- A hinge, a stage or a panel with a `viz` table is sent to the renderer as a
  child of its spacecraft, at the part's center of mass in its stage frame's
  attitude, and drawn with
  `model` (an obj path, a renderer model name, or `CUBE`, `CYLINDER`, `SPHERE`)
  placed by `offset`, `rotation_deg` and `scale`, in `color`. A part without
  `viz` is not drawn.

See [`examples/articulated_bodies.toml`](examples/articulated_bodies.toml).

## Propellant and mass

- Reaction wheels count toward the vehicle's mass properties through the hub.
  With `own_mass = true` on the set the hub leaves them out and each wheel brings
  its own `mass` at `position_B`. Wheels with `jitter_model = "speedDependent"`
  always do.
- `fuel_tank.slosh` adds sloshing propellant to a thruster set's tank: a `spring`
  mass along one axis (`linearSpringMassDamper`) or a `pendulum` about the tank
  center (`sphericalPendulum`). Each mass adds to `fuel_mass`; modules are
  tagged `<vehicle>_slosh<n>`.
- A thruster set flies on `thrusterStateEffector`, which averages thrust over each
  dynamics step, so every pulse delivers its whole impulse and burns the fuel for
  it, however short. With `dynamics = "firstOrder"` thrust rises and decays at each
  device's `cutoff_frequency` [rad/s]. A device with `thrBlowDownCoeff` or
  `ispBlowDownCoeff` in its `params` puts the set on `thrusterDynamicEffector`,
  which samples thrust within the step: pulses there should last whole steps.
- A thruster with `mount = "<body>"` rides the second stage of that
  `spinningBodyTwoDOF` body; its `position_B` and `direction_B` are in the
  stage's frame, and so is its entry in the set's FSW configuration.
- `[spacecraft.fsw.thruster_platform]` aims a mounted `thruster` through the
  centre of mass by setting the reference angles of its `body`'s two axes
  (`thrusterPlatformReference`, within `max_angles_deg`), which each axis
  tracks with its own stiffness and damping; `fire = true` (the default) keeps
  the thruster on. `k` and `ki` offset the thrust from the centre of mass to
  unload the reaction wheels. `sigma_MB`, `r_BM_M` and `r_FM_F` place the
  mount. The centre of mass comes from `mass_properties = "live"` or from
  `cm_estimation` (`thrustCMEstimation` on `mrpFeedback`'s integral torque,
  with `ki > 0`). Streams are `<vehicle>.platform_reference_1`/`_2`,
  `platform_heading`, `platform_torque`, `platform_thruster` (the thruster in
  the body frame) and `cm_estimate`. With `motors` (`kp`, `kd`, `ki`) a
  `hingedRigidBodyPIDMotor` drives each axis in place of its spring, and
  `torqueScheduler` picks which axes move: `schedule = "both"`, or `"first"`
  then the second at `switch_s` (`"second"` the reverse), the waiting axis
  locked. The combined torque streams on `<vehicle>.platform_motor_torque`.
- The `thrusterTorque` allocation's `firing = "remainder"`
  (`thrFiringRemainder`) carries the part of each on-time below
  `min_fire_time` to the next step. With `carry_force = true`
  (`forceTorqueThrForceMapping`) the same thrusters also deliver the
  translation law's force, in the body frame of the attitude estimate, and the
  ideal force effector takes none of it.
- `momentum_management = { type = "mtbMomentumManagement" }` sits between the
  `rwMotorTorque` allocation and the wheels: the torque bars drive each wheel
  toward `target_speeds_rpm` (0 when unset) at `gain`, and the wheel torques
  gain the part that cancels the bars' torque on the body.
  `mtbMomentumManagementSimple` takes `feedforward = true` (`mtbFeedforward`)
  to take the bars' torque out of the wheels' command. `type = "thrustRWDesat"`
  fires the thruster that best opposes the wheel momentum once it passes
  `threshold`, a pulse of at most `max_firing_s` each `firing_period_s`.
- `[spacecraft.fsw] mass_properties = "live"` feeds the flight software the
  whole vehicle's mass, center of mass and inertia through `simpleMassProps`,
  in place of the hub's configured values. Modules that read the vehicle
  configuration every step (`thrForceMapping`, `inertialUKF`) follow the
  draining propellant; most control laws read it once at reset.
- A `type = "cmgs"` effector is a set of variable-speed control moment gyros
  (`vscmgStateEffector`), each a wheel on a gimbal. `allocation = { type =
  "cmgSteering" }` steers them to the commanded torque through
  `vscmgVelocitySteering` and `vscmgGimbalRateServo`. Streams are
  `<vehicle>.cmg_states` (wheel speeds, gimbal angles and rates) and
  `<vehicle>.cmg_cmds`.
- `[[constraints]]` joins two spacecraft at a port each
  (`constraintDynamicEffector`), holding their separation and relative
  attitude as a docked stack. A joint that starts `docked` places the
  `child`, which declares no orbit or initial attitude; the joined vehicles
  integrate together with RKF45.
- The `<name>_switch` module opens and closes the joint. It lets go at
  `release_at_s`; a `DeviceStatusMsg` on its `statusInMsg` releases the joint
  and disarms capture on a change to `0`, and arms capture on a change to `1`.
  An open, armed joint with a `[constraints.capture]` table closes once the
  ports are within its distance, angle, speed and rate tolerances. The
  `<name>.status` stream reads `1` while the joint holds.
- `<name>.load` records the joint's force on the child (`Fc_N`, inertial, N)
  and its torques on the parent (`L1_B1`) and child (`L2_B2`), each in that
  vehicle's body frame (N m), at the end of a step. `<name>.peak_load` holds
  the greatest of each since the joint last closed, counting the instant of
  capture, which decays too fast for `<name>.load` to show. Both are the loads
  of the joint's spring and damper, so a capture peak follows `alpha`, `beta`
  and the gap left at capture; it is not a contact force. The switch carries
  them as `loadOutMsg` and `peakLoadOutMsg`.

## Docking

A `[spacecraft.fsw.translation]` of `type = "dock"` flies a joint's child to
the parent's port: it holds `standoff_m` out along `approach_axis_B`, closes
at `closing_speed` from `approach_at_s`, and the joint captures it.
`hillFrameRelativeControl` follows the moving point in the parent's Hill
frame with an ideal force (`<vehicle>.dock_force`), so the scenario needs a
`[[formations]]` entry relative to the parent and an estimator. The approach
stops while the joint holds; after a release the child backs out to the
standoff and waits until capture is re-armed. `guidance = { type =
"dockAlign" }` holds the docked attitude: the parent's, turned by the
joint's `sigma_child_parent`.

The ideal force follows a straight line whatever it costs. `authority =
"pulses"` flies the approach the way a vehicle does: every `period` seconds it
fires the declared thrusters for the velocity change that reaches the next aim
point, from the Clohessy-Wiltshire equations, and coasts on its orbit until the
next pulse. It goes to the standoff in one coast at `transfer_speed`, corrected
on the way, stops, stays within `hold_m`, and closes at `closing_speed` with the
thrusters quiet over the last stretch. A chaser that passes the port uncaptured
backs out and tries again. Pulses need thrusters with `max_thrust` and
`min_on_time` that push along every body axis, wheels or another torque source
for attitude, and drain the set's `fuel_tank` if it has one; the on-times are
recorded as `<vehicle>.dock_pulses`.

By default the approach knows both vehicles' states exactly. `sensor` names a
`relativeNav` sensor of the chaser to steer on instead: a ranging sensor on the
station with range and bearing noise, a field of view and a longest range, and a
Kalman filter on the Clohessy-Wiltshire equations that gives position and velocity
in the station's Hill frame. The chaser waits for a settled estimate before its
first pulse. The filter carries an outage of `max_coast_s`; a longer one sends the
chaser back to its standoff, where it waits for the sensor. The estimate is
recorded under the sensor's name.

`sensor` also takes the name of one of the chaser's `[[spacecraft.modules]]`, so a
sensor from outside bskforge steers the approach. It needs two messages: `relOutMsg`, a
`HillRelStateMsg` with the chaser in the station's Hill frame, all zero while it has no
estimate, and `statusOutMsg`, a `DeviceStatusMsg` that is on while the estimate is fit to
steer on.

`sensor_attitude = true` takes the station's attitude from that module too, for the
approach axis and for `dockAlign` on the same joint. It needs `attOutMsg`, a `NavAttMsg`
with the station's attitude and body rate, and `attStatusOutMsg`. Until the first usable
attitude the chaser points by `planned_sigma_PH`, the attitude the station is meant to hold
in its Hill frame. One that is lost turns on at its last rate, and the chaser backs out.
The station's orbit, which gives the Hill frame, is the true one unless the chaser's own
navigation has errors.

`[spacecraft.fsw.estimator.errors]` puts errors on the chaser's own navigation, and flight
software then reads that in place of the chaser's true state: attitude control, the direction
of the pulses, a `relativeNav` sensor and a module wired to `<vehicle>_nav`. With a `sensor`,
the station's orbit comes from the chaser's own orbit and the sensor's estimate; without one,
the approach steers on the chaser's navigated position. The joint captures on the true
positions. The navigation is recorded as `<vehicle>.nav_att` and `<vehicle>.nav_trans`.

```toml
[spacecraft.fsw.estimator]
type = "simpleNav"

[spacecraft.fsw.estimator.errors]
attitude_offset_deg = [0.1, 0.1, -0.1]
attitude_drift_deg = 0.05    # sigma per axis, over drift_time_s
attitude_jitter_deg = 0.02   # sigma per axis, new each step
position_drift_m = 15.0
velocity_drift_mps = 0.01
```

A sensor and its target seen through the same wrong attitude are turned alike, so a constant
offset mostly cancels when the station's attitude also comes from the sensor. Errors that
change from step to step reach the estimate as motion the target does not have.

See [`examples/docking.toml`](examples/docking.toml).

See [`examples/propellant_and_mass.toml`](examples/propellant_and_mass.toml).

## Collisions

`[spacecraft.hull]` bounds a vehicle with `spheres` (`radius`, `position_B`).
Every pair of vehicles that both declare a hull is checked each dynamics step,
along the straight-line motion since the last step, and recorded as
`collision.<a>.<b>`: `clearance_m` (negative while the hulls overlap),
`closing_speed`, `in_contact` and `contacts` begun so far. Basilisk has no
contact model between spacecraft, so contact is reported and the vehicles pass
through each other. Docked vehicles touch at their ports, so their hulls stop
short of them; see the hulls in [`examples/docking.toml`](examples/docking.toml).

## World and environment

- A `type = "custom"` gravity body takes a `polyhedral` shape (a support-data key
  such as `"eros007790"`, or a `.tab`/`.obj` path), an `orbit` (heliocentric
  classical elements) and a `rotation` (pole, starting angle and period).
  `planetEphemeris` flies orbits and spins without SPICE. When the central body
  has an orbit, every body is reported relative to it and the Sun's state is its
  heliocentric state reversed.
- `[environment.atmosphere]` adds `type = "tabular"`: a support-data `table`
  (`USStandardAtmosphere1976`, `EarthGRAMNominal`, `NRLMSISE00Nominal`, and the
  Mars, Venus, Jupiter, Uranus and Titan GRAM tables) or an inline `altitude_m`,
  `density` and `temperature_K` profile. MSIS reads a CelesTrak
  `space_weather_file` by date in place of fixed `ap` and `f107`.
  `wind = "corotating"` gives drag the velocity of air turning with the planet.
  `midpoint = true` gives drag the density and wind halfway through each
  dynamics step, which cuts its step error at steps up to about 2 s; the
  position is advanced in a straight line, so at 5 s and more it does worse than
  the default. `oblate = true` measures altitude from the ellipsoid (Earth and
  Mars). MSIS also takes `solar_time = "apparent"`, and `ap_history = true` to
  read the 3-hourly Ap of its `space_weather_file`.
- `[environment.solar_flux]` and `[environment.earth_radiation]` record the
  sunlight, and the Earth's reflected light and infrared, at each vehicle
  (`<vehicle>.solar_flux`, `<vehicle>.earth_radiation`).
- `[environment.albedo]` adds the planet's reflected light to every coarse sun
  sensor of a vehicle, from one average albedo or a support-data map. From low
  orbit use a 1x1 map: coarser maps can have no cell centre in view.

See [`examples/asteroid_proximity.toml`](examples/asteroid_proximity.toml).

## Onboard data

`[spacecraft.data]` is one storage unit (`capacity_bits`, optional
`initial_bits`), partitioned when `partitions` is set. Into it write
`[[spacecraft.data.instrument]]` entries: `simple` at `rate_bps` under
`data_name`, or `mapping`, which writes for each `[spacecraft.ground_mapping]`
point in view. `[[spacecraft.data.transmitter]]` entries drain it at `rate_bps`
in `packet_bits` packets: always, or with `stations` only while one of them
has access.

Each instrument and transmitter is on from the start (`on`) or during
`windows`, and `power_w` makes it a load on `[spacecraft.power]` while on. A
caller can switch a device mid-run through
`ctx.bundles[vehicle].data.switches[name].set(on)`. Streams: `<vehicle>.storage`
(level, net rate, and data per partition or data name) and
`<vehicle>.<device>`.

`[spacecraft.data.instrument.pointing]` runs a simple instrument only while it
points at `target`, one of the vehicle's `ground_stations`: the station has
access and the attitude error the controller sees (including under guidance
modes) is within `max_error_deg`, and optionally the rate error within
`max_rate_deg_s`. `mode = "scan"` (`scanningInstrumentController`) keeps it on
while that holds; `mode = "capture"` (`simpleInstrumentController`) turns it on
for one FSW step, once, after `hold_s` and within `tolerance_s` of `at`. `on`
and `windows` enable the gate, the power load follows it, and
`<vehicle>.<instrument>.gate` records it. See
[`examples/ground_pointing.toml`](examples/ground_pointing.toml).

`[spacecraft.power.loads] antennas = true` adds an `antennaPower` load per
vehicle antenna: `antenna_base_w` plus its transmit power while it transmits.
See [`examples/onboard_data.toml`](examples/onboard_data.toml).

## Integrators and random drag

`[simulation].integrator` picks each vehicle's state integrator: `euler`,
`rk2`, `rk4` (Basilisk's default), `rkf45` or `rkf78`. Vehicles joined by
`[[constraints]]` integrate together with RKF45, so the two are not combined.

A cannonball drag disturbance takes `density_noise`, a random correction to the
density in stationary form (`std`, `time_constant`):

- `meanReverting` adds an Ornstein-Uhlenbeck correction (`meanRevertingNoiseStateEffector`),
  integrated by SOSRA.
- `igbm` scales the density by a factor that stays positive and reverts to
  `mean` (`igbmNoiseStateEffector`), integrated by SRIW1.

`[simulation].seed` repeats a noisy run; each vehicle adds its index to it.

## Coverage

- `[[strip]]` is an imaging strip: `stripLocation` sweeps a target point from
  `start` to `end` along a great circle at `speed` [m/s], beginning `lead_time`
  seconds early so the vehicle can slew. Vehicles list it in `strips` and get
  `strip_<name>.<vehicle>.access`; `strip_<name>.state` records the target.
  `locationPointing` with `target_strip` follows it, with `scan_axis_B` turned
  across the strip.
- `[spacecraft.ground_mapping]` reports which ground `points` and `grid` cells
  an instrument cone sees (`groundMapping`), as `<vehicle>.mapping.<index>`:
  listed points first, then the grid row by row from its southwest corner.
- `[[spacecraft.vehicle_access]]` reports line of sight to other vehicles past
  the central body (`spacecraftLocation`), optionally inside a sensor cone,
  within a range, and lit, as `<vehicle>.<name>.<other>`. With `boresight_B` as a
  surface normal, `max_view_angle_deg` limits how obliquely the surface is seen
  and `avoid_glare` refuses the Sun's mirror reflection.

See [`examples/coverage.toml`](examples/coverage.toml).

## Attitude flight software

- `[spacecraft.fsw.estimator]` takes a CSS sun-line filter on a cluster:
  `sunlineSuKF`, `sunlineUKF`, `sunlineEKF`, `sunlineSEKF` or `okeefeEKF`, with
  `measurement_noise`, `process_noise`, `sensor_threshold`, `ekf_switch` and
  `initial_sunline_B`. The estimate is recorded on `<vehicle>.nav_state`.
  These estimators and `cssWlsEst` give the Sun direction and no attitude, so a
  controller follows them only through `sunSafePoint` guidance; the body rates
  it reads come from a truth `simpleNav`. Under active slews the filters track
  more closely with a larger `process_noise` than their defaults.
- `guidance = { type = "solarArrayPoint" }` (`oneAxisSolarArrayPoint`) points
  `heading_B` along `heading_N` or at `target_body`, and turns about it so
  `array_axis_B` is square to the Sun; `array_normal_B` picks between the two
  attitudes that fit, and `priority = "array"` favours the arrays over the
  heading. The Sun direction comes from `simpleNav`.
- `guidance = { type = "constrainedSlew" }` (`constrainedAttitudeManeuver`)
  plans a slew at `at` from the current attitude to `sigma_BN_goal` at
  `avg_rate_deg_s`. Each `keep_out` boresight stays `fov_deg` away from the
  zone's `body` (the Sun or another body with an ephemeris), and one
  `keep_in` boresight stays within its zone. The planner checks the zones at
  its `grid` points only; a finer grid lowers the chance the spline between
  them cuts a corner.
- `[spacecraft.fsw.reference_rotation]` turns the guidance's reference by an
  MRP and rate (`mrpRotation`) or by 3-2-1 Euler angles and rates
  (`eulerRotation`); `reference_offset_B` (`attRefCorrection`) points a
  different body frame at it. An `eulerRotation` `raster` (`rasterManager`)
  restarts the angles and rates at each leg for `duration_s` and cycles
  through the legs.
- `rateServo` steers with `steering = "mrp"` (`mrpSteering`) or `"prv"`
  (`prvSteering`).
- `[spacecraft.fsw.torque_filter]` passes the commanded torque through a
  second-order low-pass filter (`lowPassFilterTorqueCommand`, `cutoff_hz`),
  recorded as `<vehicle>.filtered_torque`.
- A reaction-wheel set's `voltage` table drives its motors through a voltage:
  `rwMotorVoltage` asks `max_v` for each wheel's `max_torque`, adds `min_v`
  to any non-zero command, and with `speed_gain` corrects each command by the
  wheel's measured spin-up; `motorVoltageInterface` turns the voltage back into
  torque with per-wheel `scale_factors` and `biases_Nm`. Voltages are recorded
  as `<vehicle>.rw_voltages`. Every wheel needs a `max_torque`.
- A set's `encoder` (`clicks_per_rotation`) gives the flight software wheel
  speeds counted in whole clicks over each dynamics step, recorded as
  `<vehicle>.rw_speeds_sensed`; `<vehicle>.rw_speeds` holds the true speeds.

See [`examples/attitude_fsw.toml`](examples/attitude_fsw.toml).

## Orbit maneuvers

`[[spacecraft.maneuvers]]` lists burns, each applied to the hub's velocity as
an impulse at its time and recorded as `<vehicle>.<name>.burn`:

- `type = "lambert"` reaches `target_N` at `arrive` with a burn at `at`.
  `lambertPlanner`, `lambertSolver` and `lambertValidator` re-solve the
  transfer every FSW step until the burn, and the last command that passes the
  validator (`max_miss_m`, `min_radius_m`, navigation and burn uncertainty) is
  the one flown; `<vehicle>.<name>.validation` records the checks. The plan uses
  the central body's point-mass gravity, with that body at the inertial origin.
  `arrival_velocity_N` adds a second burn at `arrive` from `lambertSecondDV`,
  recorded as `<vehicle>.<name>_arrival.burn`. `arrival_velocity_S` sets that
  burn's velocity relative to the central body's turning surface, east, north
  and up at `target_N` (`lambertSurfaceRelativeVelocity`); the central body
  needs an ephemeris. `direction = "retrograde"` flies the other way round.
- `type = "impulse"` applies `dv` at `at`, in the `inertial` frame, the `hill`
  frame (radial, along-track, orbit normal) or the `body` frame.
- `execution = "thrusters"` flies a maneuver's burns on the vehicle's thruster
  set instead of as impulses: `dvGuidance` turns the named `thrusters` (all
  when empty) along the burn from `slew_s` before it, through the vehicle's
  guidance and controller, and they fire from the burn time until
  `dvExecuteGuidance` sees the velocity change delivered
  (`<vehicle>.<name>.execution`). The set must be one nothing else commands.

`[spacecraft.fsw.translation]` with `type = "meanOEFeedback"` holds a
mean-element difference (`target_difference`, classic or equinoctial) from
another vehicle with an ideal force, recorded as `<vehicle>.formation_force`.

See [`examples/orbit_maneuvers.toml`](examples/orbit_maneuvers.toml).

## Formation control

Each names another vehicle:

- guidance `type = "spacecraftPointing"` turns `alignment_B` onto the line to
  `target`;
- guidance `type = "hillToAttRef"` leans the attitude from `sigma_R0N` by
  `gain` (3x6) times the vehicle's Hill-frame state relative to `chief`, each
  component within `mrp_limit`; the state is recorded as `<vehicle>.hill_state`;
- translation `type = "inertialCartFeedback"` holds `offset_N` from `target`
  with an ideal inertial force (gains `k`, `p`), or flies an `approach` around
  it: an arc, a straight line in and a hold (`arcLineHoldRef`), recorded as
  `<vehicle>.approach`;
- translation `type = "etSphericalControl"` holds a charged servicer
  `distance_m` from a charged `debris` at Basilisk's `theta_deg` and `phi_deg`,
  with an ideal inertial force that accounts for the electrostatic force; both
  vehicles need `[spacecraft.charging]`;
- translation `type = "spacecraftReconfig"` plans up to three burns over an
  orbit that reach `target_difference` (classic elements, `a` divided by the
  chief's) from `chief`, turns the vehicle `slew_s` before each and fires its
  thrusters, passing the vehicle's single guidance through between burns. It
  needs a thruster set nothing else commands and a controller.

The ideal forces are recorded as `<vehicle>.formation_force`. See
[`examples/formation_control.toml`](examples/formation_control.toml).

## Small bodies

Near a gravity body with an ephemeris, such as a custom body with an `orbit`:

- `[spacecraft.fsw.small_body_nav]` runs `smallBodyNavEKF` (position and
  velocity in the body's Hill frame, the body's attitude and rate) or
  `smallBodyNavUKF` (position, velocity and non-Keplerian acceleration in the
  body-fixed frame), recorded as `<vehicle>.small_body_nav`. Each starts from
  its first measurement: a `simpleNav` with `position_sigma_m` and
  `velocity_sigma` and, for the EKF, a `planetNav` with `attitude_sigma_deg`
  and `rate_sigma_dps`. Each noise wanders within its sigma.
- `[spacecraft.fsw.translation]` with `type = "smallBodyWaypoint"`
  (`smallBodyWaypointFeedback`) flies between `waypoints`, each a
  `position_O` and `velocity_O` in the body's Hill frame (first axis from the
  Sun to the body, third along its orbit normal) taken up at its `at`, with an
  ideal body-frame force recorded as `<vehicle>.waypoint_force`. With an EKF
  it flies on the estimate.

These modules take the Sun to be at the inertial origin; bskforge hands them
states less the Sun's, so the central body can be the small body itself. See
[`examples/asteroid_proximity.toml`](examples/asteroid_proximity.toml).

## Charging

`[spacecraft.charging]` gives a vehicle a multi-sphere charge model (`spheres`,
each a `radius` and a body-frame `position_B`) and a potential: a fixed
`voltage`, or `potential = "equilibrium"`. `msmForceTorque` applies the
electrostatic force and torque between the charged vehicles, of which there are
two or more. Each records `<vehicle>.potential`, `<vehicle>.electrostatic_force`
and `<vehicle>.electrostatic_torque`. An `estimate` table
(`simpleVoltEstimator`) adds `<vehicle>.potential_estimate`, a measured
potential whose error wanders by `sigma_v` within `bound_v`.

`[plasma]` sets the GEO plasma from Denton's mean flux tables (`kp`, `data`,
`energies`), recorded as `plasma.flux`. An equilibrium potential is solved
against it by `spacecraftChargingEquilibrium`, which takes exactly two charged
vehicles; `yields` sets the surfaces' secondary-emission and backscatter curves.
See [`examples/charged_pair.toml`](examples/charged_pair.toml).

`potential = "dynamic"` integrates the potentials of exactly two charged
vehicles from their currents (`spacecraftChargingDynamics`), starting from
`voltage`, with `capacitance_F` each. The plasma is `[plasma.thermal]`: electron
and ion temperatures and densities, the ion bulk speed and the photoelectron
temperature and flux. A vehicle's exposed areas are `surface_area` and
`sunlit_area`, or come from its `[spacecraft.surface]` when both are unset.
A `beam` (`energy_eV`, `current_A`, `alpha`) fires electrons from one vehicle
onto the other. The currents stream as `<vehicle>.photoelectric_current`,
`plasma_electron_current`, `plasma_ion_current` and `beam_current`.

## Surfaces

`[spacecraft.surface]` lists the vehicle's flat `facets`, each an `area`,
`normal_B`, `location_B`, `diffuse_coeff` and `specular_coeff`; a facet with
`body` and `axis_B` turns with that `spinningBodyOneDOF` body about `hinge_B`.
`facetedSpacecraftModel` places them in the body frame and
`facetedSpacecraftProjectedArea` gives the area facing the Sun, streamed as
`<vehicle>.surface_area` and `sunlit_area`. A `potential = "dynamic"` charge
reads these areas, and a `solarRadiationPressure` disturbance with
`model = "surface"` applies `facetedSRPEffector` to the facets as they turn.

## Derived streams

- `[[spacecraft.boresights]]` (`boreAngCalc`) streams the angle from a
  body-frame `boresight_B` to a `body` or an inertial `heading_N`, with its
  azimuth, as `<vehicle>.boresight_<name>`.
- `[spacecraft] elements = true` (`orbElemConvert`) streams the osculating
  elements about the central body as `<vehicle>.elements`.
- `[[merged_states]]` (`stateMerge`) streams one vehicle's `attitude` on
  another's `translation` as `<name>.state`.
- `[spacecraft.fsw.dv_accumulation]` (`dvAccumulation`) integrates the body-frame
  accelerations of the named `imu` into `<vehicle>.accumulated_dv`.

## Ephemerides

- `[spacecraft] headings = ["sun", ...]` streams each body's direction in the
  body frame as `<vehicle>.heading_<body>` (`planetHeading`).
- `[[world.ephemeris_errors]]` puts `planetNav` errors on the ephemeris of one
  `body` that the flight software reads (guidance targets, the central body):
  random walks of `position_sigma_m` and `velocity_sigma_mps` steps within
  `position_bound_m` and `velocity_bound_mps`. The ephemeris the flight
  software sees streams as `<body>.ephemeris_estimate`.
- `[spacecraft.fsw.ephemeris_nav]` gives the flight software its position from
  an uploaded ephemeris instead of a navigation sensor. bskforge predicts the
  orbit about the central body on two-body motion and fits it over `span_s`
  (the run's duration when unset) in `records` pieces of `coefficients` each:
  `model = "chebyshev"` (`chebyPosEphem`) fits the position, `"elements"`
  (`oeStateEphem`) the orbit elements. `ephemNavConverter` turns the fit into
  the translation estimate every guidance and translation law reads, streamed
  as `<vehicle>.ephemeris_nav`. The fit parts from the truth as perturbations
  act, and holds its end values past `span_s`.

## Optical navigation

- `[[camera]] synthetic_body = "earth"` draws the camera's frames itself: the
  body as a lit disc on black through the camera's pinhole, written for the
  Basilisk `camera` module to read. No renderer is needed, and such a camera
  stores no frames.
- `[spacecraft.fsw.opnav]` finds the central body (`earth`, `mars` or
  `jupiter`) in the frames of the vehicle's `camera` and measures the
  vehicle's position from it, streamed as `<vehicle>.opnav`. `processing`
  picks how: `houghCircles` or `centerRadiusCNN` (with the path to an ONNX
  `network`, such as Basilisk's `CAD.onnx`) find a circle for
  `pixelLineConverter`; `limbFinding` finds limb points for `horizonOpNav`.
  The circles or limb points stream as `<vehicle>.opnav_circles_primary` or
  `<vehicle>.opnav_limb_primary`.
- `fault_detection` adds a second `processing` and checks one measurement
  against the other (`faultDetection`): `mode = "merge"` uses either and
  merges the two, `"check"` uses the first and the second only to check it,
  `"strict"` uses the first only when the second confirms it.
- `filter` runs `relativeODuKF` on the measurements. Its estimate, streamed as
  `<vehicle>.opnav_filter`, is the translation estimate every guidance and
  translation law reads.
- `[spacecraft.fsw.guidance] type = "opNavPoint"` turns the camera's
  `align_axis_C` onto the body the camera sees, and searches at
  `search_rate_deg_s` after `timeout_s` without a sighting.
- The modules run after the rest of the flight software, which reads them a
  step late.

## MuJoCo scenes

`[[mujoco]]` flies a multi-body model on Basilisk's MuJoCo dynamics
(`MJScene`). `model` is an MJCF file, relative to the scenario file; its
bodies, joints, sites, actuators and equalities are named there, and the
tables below refer to them by name. Every body falls under the scenario's
gravity bodies (`NBodyGravity`), and SPICE, when the scenario has it, also
runs in the scene's dynamics task.

- `bodies` set free bodies on an `orbit` with `sigma_BN` and `omega_BN_B`;
  `joints` set hinge and slide joints, streamed as `<scene>.<joint>`.
- `actuators` feed the model's actuators an input over time, interpolated
  between `points`, limited to `min` and `max` (`saturationSingleActuator`)
  and passed through an optional second-order `lag` (`SingleActuatorLTI`),
  streamed as `<scene>.<actuator>`.
- `joint_profiles` drive a joint along `points`: `control = "pid"` adds a
  motor on the joint driven by `JointPIDController`; `"prescribed"` holds
  the joint to the profile as a constraint.
- `equalities` switch the model's equality constraints at `switches`, such
  as a weld for docking. Equalities and prescribed joints are stiff and need
  `integrator = "rkf45"`.
- `drag` puts `cannonballDrag` on a body, with density from
  `[environment.atmosphere]` streamed as `<scene>.<body>_density`. Noise on
  the density (`density_noise = "additive"` for `StochasticAtmDensity`,
  `"igbm"` for `IgbmAtmDensity`) or on the drag coefficient
  (`StochasticDragCoeff`) needs `integrator = "sosra"` or `"sriw1"`; igbm
  needs `"sriw1"`.
- `dampers` damp a two-hinge gimbal (`twoHingeDamper`).
- `attitude_control` holds a body to `sigma_R0N` with its `wheels`:
  `simpleNav`, `inertial3D`, `attTrackingError`, `mrpFeedback` and
  `rwMotorTorque` in the flight software, with wheel speeds from
  `scalarJointStatesToRWSpeed` and commands split by
  `arrayMotorTorqueToSingleActuators`. Streams `<scene>.attitude_error` and
  `<scene>.<joint>_torque`.
- `orbit_control` drives a body's elements to a `target`, or to those of
  `relative_to` plus `offsets` (`orbElemOffset`), with
  `OrbitalElementControl` and a force at the body's centre of mass
  (`CmdForceInertialToForceAtSite`), through an optional `lag`
  (`ForceAtSiteLTI`). Its Gauss equations are singular for a circular orbit.
  Streams `<scene>.<body>_elements`, `<scene>.<body>_control_force` and
  `<scene>.<body>_applied_force`.
- `joint_array` moves every hinge of the model to timed `moves`: a
  `reference` profile (`jointArrayRefProfiler`: `"linear"`, `"cubic"`,
  `"quintic"`, `"low_pass"`, or `"step"` for none) feeds
  `hingedJointArrayMotor`, which sets motor torques from the mass matrix
  with the hub free to translate and held in rotation, and `hub_torques` let `jointMotionCompensator` cancel the reaction
  on each hub. Every kinematic tree must be a free body with hinges only, and
  `joints` lists every hinge in model order. Streams
  `<scene>.joint_reference` and `<scene>.<joint>_torque`.
- `thruster_arms` holds a hub at a point that follows `relative_to` plus
  `offset_N`, with one thruster on each jointed arm. Every `period_s`,
  `mrpFeedback` and `inertialCartFeedback` ask for a torque and force,
  `jointThrAllocation` picks joint angles and thrusts and `thrFiringRound`
  rounds the thrusts to on-times. The arms then move under
  `hingedJointArrayMotor` while `jointMotionCompensator` holds the hub, and
  when they settle the thrusters fire (`thrOnTimeToForce`) while
  `thrJointCompensation` holds the joints. The hub then coasts. Each arm gives
  its hinges' kinematics, its body masses and its thruster as
  `jointThrAllocation`'s `THRArmConfigMsgPayload` takes them. The allocation
  solves with SciPy: install `bskforge[arms]`. Streams `<scene>.arms_vehicle`,
  `<scene>.arms_attitude_error`, `<scene>.arms_force_command`,
  `<scene>.arms_joint_targets`, `<scene>.arms_on_times`, `<scene>.arms_mode`
  and `<scene>.<actuator>` for every joint, thruster and hub torque.
- `sites` stream site states as `<scene>.<site>`; the scene's centre of mass
  streams as `<scene>.com` (`MJSystemCoM`), and `reaction_forces` and
  `mass_matrix` add `<scene>.reaction_forces` and `<scene>.mass_matrix`.
- With `[visualization]` on, every body is sent to the renderer by its own name
  through `vizSupport`: free bodies as vehicles, jointed bodies as children of
  their parent, each drawn from its box, sphere, cylinder, capsule and ellipsoid
  geoms (mesh geoms are not drawn). Body names cannot repeat a spacecraft's or a
  drawn part's. `[[camera]] parent = "<scene>.<body>"` mounts a camera on a
  body; such a camera renders and streams, and stores no frames.

## Modules by class

Any importable Basilisk module class runs from TOML, including your own external
modules (`Basilisk.ExternalModules.<name>.<Class>`), with no change to bskforge.
A module belongs to the world (`[[modules]]`) or to one spacecraft
(`[[spacecraft.modules]]`, tagged `<spacecraft>_<name>`):

```toml
[[spacecraft.modules]]
module = "Basilisk.fswAlgorithms.lowPassFilterTorqueCommand.lowPassFilterTorqueCommand"
name = "torqueFilter"
task = "fsw"                     # or "dynamics" (the default)
settings = { wc = 0.5 }
inputs = { cmdTorqueInMsg = "sc1_mrpFeedback.cmdTorqueOutMsg" }
outputs = { cmdTorqueOutMsg = ["sc1_rwMotorTorque.vehControlInMsg"] }
record = ["cmdTorqueOutMsg"]     # stream sc1.torqueFilter.cmdTorqueOutMsg
```

- `inputs` subscribes the module's input messages; `outputs` makes existing
  readers read the module instead of their current source.
- Messages are `"tag.messageName"`: a spacecraft's hub is tagged with its name.
- Classes, settings and message names are checked before anything is built, with
  did-you-mean errors; modules are built after every other block, so they can read
  or replace any message.

See [`examples/module_by_class.toml`](examples/module_by_class.toml).

## Pointing modes

A vehicle may declare named modes instead of one `[spacecraft.fsw.guidance]`.
Every mode's guidance module is built at start, and one tracking-error,
control and allocation chain follows the active mode:

```toml
[spacecraft.fsw]
default_mode = "sun_safe"

[[spacecraft.fsw.modes]]
name = "sun_safe"
guidance = { type = "sunSafePoint" }

[[spacecraft.fsw.modes]]
name = "inertial_hold"
guidance = { type = "inertial3D", sigma_R0N = [0.0, 0.0, 0.0] }
```

Between simulation steps, `built.modes("sc1").select("inertial_hold",
sigma_R0N=[0.1, 0.0, 0.0])` switches the mode and `set_parameters` changes a
mode's runtime parameters without switching:

| guidance | runtime parameters |
| --- | --- |
| `inertial3D` | `sigma_R0N` |
| `locationPointing` with `target_latlon` | `lat`, `lon` [deg], `alt` [m] |
| `locationPointing` with `target_position_N` | `target_position_N` |
| `vehiclePoint` | `target` (another vehicle's name) |
| others | none |

Unknown modes, parameters and out-of-range values raise `ModeError` with a
did-you-mean, and change nothing. `guidance_msg` is the error the controller
reads in the active mode; `reference_msg` is the active reference, or `None`
for `sunSafePoint`, which emits its error directly.

## Sections owned by another tool

A tool that keeps its own top-level sections in the scenario file lists them in
`external_sections`. bskforge skips exactly those (`config.external` holds them
unvalidated); any other unknown section is still an error:

```toml
external_sections = ["events", "objectives"]
```

## Raw parameters

Every Basilisk object created by the domain builders accepts a free-form
`params = { ... }` table; names are checked against the *installed* Basilisk
module at build time (with did-you-mean errors), so new upstream parameters
need no bskforge changes.

## Examples

Every example is executed by the test suite:

| file | shows |
| --- | --- |
| `single_sat_leo.toml` | minimal orbit + reaction-wheel attitude control |
| `single_sat_with_sensors.toml` | CSS constellation, star tracker, IMU logging |
| `earth_environment.toml` | SPICE world, WMM/MSIS/eclipse, drag/SRP/gravity-gradient |
| `estimation_and_opnav.toml` | CSS-cluster WLS + inertial UKF estimation, landmark camera |
| `momentum_management.toml` | thruster and MTB momentum dumping, RW null-space |
| `guidance_laws.toml` | `velocityPoint`/`hillPoint` guidance with rateServo/mrpPD |
| `ground_pointing.toml` | `locationPointing` over a ground site (SPICE planet), a camera gated by pointing |
| `ground_access.toml` | `[[ground_station]]` registry, per-vehicle access |
| `ground_telescope.toml` | a dark site sees two sunlit vehicles and its telescope follows one |
| `comm_links.toml` | station link + crosslink RF link budgets |
| `relay_chain.toml` | crosslink → station-link relay chain with formation states |
| `formation_flying.toml` | barycenter + Hill-frame relative states |
| `articulated_bodies.toml` | hinge motor deployment, two-axis gimbal, spring boom, prescribed antenna |
| `propellant_and_mass.toml` | propellant slosh, ramping thrust, live mass properties, CMG steering, a docked module released mid-run |
| `docking.toml` | a chaser flies to a station's port, aligns, closes and is captured, with collision hulls |
| `onboard_data.toml` | an imager filling partitioned storage, drained by a transmitter over a station pass |
| `coverage.toml` | strip imaging with `target_strip` pointing, ground mapping, and a relay in sight |
| `attitude_fsw.toml` | solar-array pointing with a sun-tracking wing, a spinning reference behind a torque filter, and a sun-line EKF |
| `orbit_maneuvers.toml` | a Lambert transfer with an arrival burn, a Hill-frame impulse, and mean-element formation keeping |
| `charged_pair.toml` | a servicer at -500 V beside GEO debris charged by the plasma |
| `asteroid_proximity.toml` | a probe near a spinning polyhedral Eros on its own heliocentric orbit, a surveyor flying waypoints on an EKF |
| `mutual_pointing.toml` | `vehiclePoint`: two spacecraft point at each other |
| `formation_control.toml` | `spacecraftPointing`, `inertialCartFeedback` and `hillToAttRef` around one chief |
| `pointing_modes.toml` | named pointing modes and an external section |
| `formation_hold.toml` | `hillFrameRelative` station-keeping against SRP |
| `multi_sat_formation.toml` | two-vehicle chase scenario |
| `module_by_class.toml` | a Basilisk module named by class, filtering the control torque |
| `monte_carlo.toml` | dispersed initial states (`bskforge mc`) |

## Status

Implemented: TOML loading with `extends` inheritance and friendly errors,
SPICE-driven worlds (presets, custom point masses, spherical harmonics,
third-body perturbations, sun-centered frames), polyhedral bodies and
element-defined orbits and spins (`planetEphemeris`), hub + orbit/attitude initial
state, reaction-wheel effectors, CSS / star tracker / IMU / magnetometer /
GNSS-receiver / pinhole landmark-camera sensors, CSS constellations, magnetic field (dipole,
WMM), atmosphere (exponential, MSIS with fixed or file space weather,
tabular), co-rotating wind, penumbra eclipse, solar flux, Earth radiation,
albedo on sun sensors, onboard data storage, instruments and transmitters, antenna power, imaging
strips, ground mapping, vehicle-to-vehicle
access, GEO plasma, spacecraft charging and electrostatic
forces, gravity-gradient /
drag / SRP disturbances (cannonball, faceted and turning surfaces with
`facetedSRPEffector`), boresight angles (`boreAngCalc`), osculating elements
(`orbElemConvert`), merged states (`stateMerge`), IMU Δv (`dvAccumulation`),
`inertial3D` →
`simpleNav`/`cssWlsEst`/`inertialUKF` and the sun-line filters
(`sunlineSuKF`, `sunlineUKF`, `sunlineEKF`, `sunlineSEKF`, `okeefeEKF`) →
`attTrackingError` → `mrpFeedback`/`mrpPD`/`mrpPDRust`/`rateServo` (MRP or PRV
steering) → `rwMotorTorque` FSW stacks with an optional torque filter, fourteen
guidance modes (`inertial3D`, `inertial3DSpin`, `velocityPoint`, `hillPoint`, `sunSafePoint`,
`locationPointing`, `celestialTwoBodyPoint`, `waypointReference`,
`vehiclePoint`, `dockAlign`, `solarArrayPoint`, `constrainedSlew`,
`spacecraftPointing`, `hillToAttRef`), reference
rotation, rasters and offset (`mrpRotation`, `eulerRotation`, `rasterManager`,
`attRefCorrection`), translation control that holds a point in another vehicle's Hill frame
(`hillFrameRelative`, under ideal force or pulsed authority) or a mean-element
offset from it (`meanOEFeedback`), formation control (`inertialCartFeedback`,
`etSphericalControl`, `spacecraftReconfig`), Lambert transfers with arrival burns and
scheduled impulses flown as impulses or on thrusters (`dvGuidance`,
`dvExecuteGuidance`), small-body navigation (`smallBodyNavEKF`,
`smallBodyNavUKF`) and waypoints (`smallBodyWaypointFeedback`), instruments
gated by pointing (`simpleInstrumentController`,
`scanningInstrumentController`), thruster
sets with force-mapping (`thrForceMapping`, `forceTorqueThrForceMapping`) and
Schmitt/round/remainder firing, first-order thrust and
propellant slosh, gimballed thruster platforms aimed through a measured or
estimated centre of mass (`thrusterPlatformReference`,
`thrusterPlatformState`, `thrustCMEstimation`), wheel motors on voltage with
encoders (`rwMotorVoltage`, `motorVoltageInterface`, `encoder`), joint motor
sensors and stepper motors (`hingedRigidBodyMotorSensor`, `stepperMotor`),
measured potentials (`simpleVoltEstimator`), integrated potentials on faceted
surfaces with electron beams (`spacecraftChargingDynamics`,
`facetedSpacecraftModel`, `facetedSpacecraftProjectedArea`), body headings
(`planetHeading`), ephemeris errors (`planetNav`), uploaded ephemerides
(`chebyPosEphem`, `oeStateEphem`, `ephemNavConverter`), optical navigation on
synthetic or rendered frames (`houghCircles`, `limbFinding`, `centerRadiusCNN`,
`pixelLineConverter`, `horizonOpNav`, `faultDetection`, `relativeODuKF`,
`opNavPoint`), multi-body MuJoCo scenes (`MJScene`, `NBodyGravity`,
`cannonballDrag`, joint control, welds, actuator lags, hinge arrays,
thrusters on jointed arms, wheel attitude and orbit-element
control), control moment gyros with steering, joints between
spacecraft with release and capture, docking approach and alignment, live FSW
mass properties, magnetic torque bars,
reaction-wheel momentum management (`thrMomentumDumping`, `thrustRWDesat`,
`mtbMomentumManagementSimple`, `mtbMomentumManagement`, `mtbFeedforward`) and
null-space desaturation, platform motors scheduled by `torqueScheduler`,
multi-spacecraft scenarios, RF comm links (spacecraft/ground antennas
with a full `linkBudget` chain), optical ground visibility and telescopes
(`groundOpticalVisibility`, `groundTelescope`), orbits from OMM files
(`ommHandling`) and formation flying (mass-weighted
barycenter of states or elements plus Hill-frame relative states), message recorders with
CSV/parquet/npz export, scene-stream visualization hooks including
renderer-fed camera instruments (`[[camera]]`, images arrive on
`opnavImageOutMsg`), Monte Carlo
dispersion campaigns (`bskforge mc`), and modules named by class.

Every documented block fails loudly (never silently) when it references
spacecraft, links or modules that do not exist.

Recorder timing: dynamics recorders run last in each dynamics step, so a
sample stamped `t` holds the state at `t`. The dynamics task runs before the
flight software in each step, so a flight-software message recorded at the
dynamics rate holds the latest output written before `t`; at `t = 0` nothing
has written it yet, and Basilisk logs a "not properly initialized" warning once
for that stream.

## Development

```bash
python -m venv .venv && .venv/bin/pip install -e ".[dev]"
.venv/bin/pytest              # unit + integration tests (skips if Basilisk missing)
.venv/bin/ruff check src tests
.venv/bin/ruff format --check src tests
.venv/bin/ty check
```

Definition of done for any change: tests pass, `ruff check`/`ruff format`
clean, `ty check` clean.

## Upgrading Basilisk

bskforge is built so that most upstream changes need no bskforge code:

1. **New parameters on existing modules are free.** Every domain object
   accepts a `params = { ... }` table validated at build time against the
   *installed* Basilisk module by introspection, so new upstream knobs
   work from TOML immediately (with did-you-mean errors for typos).
2. **New modules are usable at once** as `[[modules]]` or
   `[[spacecraft.modules]]` entries; one becomes a first-class TOML section
   (schema class + builder + tests + example) when promoted.
3. **Removed/renamed modules and changed messages are the only tier that
   forces work** — the flow below catches them.

Workflow for a Basilisk version bump:

1. Install the new wheel in the project venv and update the version pin
   in `pyproject.toml`.
2. Run the full sweep: `.venv/bin/pytest`. The tests build and fly real
   Basilisk graphs — including the example matrix — so removals fail at
   build (`ImportError`/`BuildError`), message-payload changes fail as
   missing recorder columns (`KeyError` in export/tests), and behavioral
   drift fails the physics asserts (attitude convergence, Hill
   separations, momentum budgets) — not just "did it run".
3. Triage each failure to its builder in `src/bskforge/build/*.py`
   (`BSK_ERROR` and `BuildError` messages name the module). Change the
   pydantic schema only if the *TOML format* itself must move: bump the
   schema version and note the migration in this README.
4. Regenerate the docs — `bskforge reference > REFERENCE.md` — since the
   field reference and `bskforge schema` are derived from the schema.
5. Re-run the definition-of-done checks, then record the validated Basilisk
   version in the release notes.

### Workarounds for the installed Basilisk

Each workaround has a test that fails once a new Basilisk makes it
unnecessary, or once a new Basilisk is installed when the behavior cannot be
probed; the failure message says what to change.

| Workaround | Basilisk behavior | Guard test |
| --- | --- | --- |
| `surface_msgs` (`build/surface.py`) writes each facet's body-frame geometry at its zero angle before the run | 2.13.0's `FacetedSpacecraftModel` writes its facets only when it updates, while `FacetedSpacecraftProjectedArea` and `FacetedSRPEffector` refuse at reset a facet not yet written | `test_basilisk_still_leaves_the_body_frame_facets_unwritten_at_reset` |
| `_PlanetLabel` (`build/opnav.py`) relabels each circle or limb finding with the target body | 2.13.0's `houghCircles`, `limbFinding` and `centerRadiusCNN` label every finding as Mars, and the measurement modules take the body's radius from that label | `test_basilisk_still_labels_every_circle_as_mars` |

### Modules not exposed

`sunSafeACS` and `dvAttEffect` take their thruster map in a `ThrustGroupData`
that 2.13.0 does not wrap for Python, so no map can be set and no group output
subscribed; `test_basilisk_still_hides_the_thrust_group_data` fails once it is
wrapped. `ephemDifference` and `navAggregate` reshape messages bskforge already
wires directly.

`headingSuKF` diverges after its first measurement and ends in NaN in 2.13.0;
`test_basilisk_still_diverges_the_heading_filter` fails once it tracks.
`pixelLineBiasUKF` predicts the circle centre mirrored from where
`pixelLineConverter` places it, so its bias soaks up twice the centre offset;
`test_basilisk_still_mirrors_the_pixel_line_filter_prediction` fails once the
two agree.

## License

MIT — Stephen Ritter. See [`LICENSE`](LICENSE).
