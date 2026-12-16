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

## Ground stations

A ground station is a place on the central body, not a part of a craft: declare
it once in the top-level `[[ground_station]]` registry and let vehicles
REFERENCE it by name. Two vehicles naming one site share it; naming a station
that does not exist is a load error. Each referenced site becomes one Basilisk
`groundLocation` computing an access verdict per referencing vehicle (union of
elevations above `min_elevation`). Without `[world.spice]` a sidereal planet
feed gives the analytic world a real spin, so ground tracks move — a station
needs no ephemerides of its own. (`[world.spice]` is still mandatory for any
`[[world.gravities]]` body that is not the centre: a third body without
ephemerides is a NaN that every vehicle it pulls inherits.) See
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

A reference alone is a complete statement: the horizon is computed and no radio
enters the graph. Talking to a site is a second declaration, and it belongs on
the craft — a `[[spacecraft.link]]` **tie** names the site and carries this
craft's antenna and the carrier-to-noise ratio its receiver needs.

```toml
[ground_station.antenna]        # the site's one RF end
directivity_db = 40.0
tx_power = 20.0

[[spacecraft]]
name = "overhead"
ground_stations = ["equator"]   # which horizons the world computes for it

[[spacecraft.link]]             # which radio path this craft has
station = "equator"
min_cnr_db = 3.0

[spacecraft.link.antenna]
directivity_db = 20.0
tx_power = 100.0
```

The split is the physics, not a style choice: `min_elevation` is the only
horizon because a horizon is a fact about the terrain at the site, while the
fade is a fact about gain, power, bandwidth and noise temperature — so two craft
at one site share the horizon and go quiet at different moments, without anyone
typing a second horizon. `LinkBudget` is instantiated per antenna pair, which is
why the tie hangs off the craft and one `GroundLocation` serves every craft that
references it.

Basilisk reports the ratio; bskforge never compares it. `min_cnr_db` is carried
so a consumer that gates a link can decide with the number the world computed.
Two readings to know before you gate anything: **CNR is linear** (losses are
dB), and **`0` is a sentinel** — the module returns it for an invalid link and
for an end that is not a receiver, so the craft's own `CNR1` on a downlink is
permanently 0 and is not a measurement of a quiet link. There is also no omni
antenna in this model: directivity at or below 9 dB is refused, which puts the
widest beam the module can describe near 68°, so a body-mounted antenna that is
not aimed loses an enormous amount on paper. `pointing_loss` is therefore off by
default, and `atmos_att` too — the fade near the horizon is priced once by the
site's floor, not twice.

A `[[downlinks]]` drain is a consumer of the horizon, not of CNR.
`DownlinkHandling` reads only a link budget, and a link budget prices the
distance between two antennas and not the planet standing between them, so the
builder watches the site's `hasAccess` verdict and holds the drain's
`bitRateRequest` at zero while the site sits below its `min_elevation` — the
module's own idle, which reports `linkActive = 0` and removes nothing. The gate
is on the drain because that is the module Basilisk gives no visibility input
to; the budget keeps publishing the path it was given, so a quiet ledger next to
a strong CNR reads as what it is: a site that cannot hear the craft. The gate is
a Basilisk event, and Basilisk checks events only inside `ExecuteSimulation()` —
`ScenarioRunner.run()` calls it, and a harness that drives the plant itself uses
`bskforge.step_processes(sim)` instead of `TotalSim.SingleStepProcesses()`, which
is the same scan with the event pass added. Hand-stepped without it, the drain
never opens and the ledger is silent for a reason that has nothing to do with the
horizon.

## Power: `[spacecraft.power]`

A declared power section turns the craft into a budget: one body-mounted
array earns watts when the sun lights its normal and the planet does not
shadow it, one battery stores joules and reports its level, and two loads
spend — a constant housekeeping demand and, when the craft has reaction
wheels, the wheels' own electrical cost (baseline draw plus torque against
speed through one efficiency, regen paying back on spin-down).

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
```

Two laws govern the section. **Absence:** no `[spacecraft.power]`, no
power modules at all — not a module that does nothing, nothing — so a
scenario that never speaks of watts keeps the graph and the trajectory
digests it had before power existed. **Read-only:** the budget *watches*
the mission. Nothing here caps a torque, dims a sensor or stalls a tick;
a dead battery is a loud recorded fact, and enforcement (load shedding,
brownout) would arrive as new schema, never smuggled in as a side effect.
A power craft on a sun-always-up world with no eclipse section still gets
its shadow: the array needs to know when it is dark, and the world builds
the same shared penumbra module every other shadow consumer would share.

## The `[custom]` escape hatch

Anything the domain sections do not model yet is still expressible: the
`[custom]` section exposes Basilisk's native graph primitives directly —
arbitrary module classes by import path, tasks/processes, message
connections (`"tag.outMsgName"` → `"tag.inMsgName"`), and events (time
conditions or `pkg.module:function` hooks). Every Basilisk scenario script
is a composition of those primitives, so the format can express everything
the installed Basilisk build can do. See
[`examples/custom_escape_hatch.toml`](examples/custom_escape_hatch.toml).

Every Basilisk object created by the domain builders also accepts a free-form
`params = { ... }` table; names are checked against the *installed* Basilisk
module at build time (with did-you-mean errors), so new upstream parameters
need no bskforge changes.

## Loading a scenario you intend to audit

The hatch is a builder's feature. A *consumer* that grades a scenario — a
flight-software build, a ground-identity generator, an acceptance harness — can
only grade what the schema names: hardware wired in through `[custom]` or a
`params` table has no declared type, so nothing downstream can say what it is or
check what it produces. Its readings exist and nothing judges them, which fails
quietly rather than loudly.

Consumers can ask for that explicitly, without the library taking capability
away from anybody else:

```python
from bskforge.loader import load_scenario

config = load_scenario("mission.toml", profile="audited")
```

- `profile="standard"` (the default) is exactly the behaviour above: the escape
  surface is available, and `examples/custom_escape_hatch.toml` still loads.
- `profile="audited"` refuses a document that leaves the declared schema —
  `[custom]` at the root, or a `params` table anywhere — listing **every** use in
  one message with its document path (`spacecraft[0].sensors[0].params`), and
  naming the route rather than only the prohibition: prototype the device with
  the hatch, upstream the type with tests, then declare it here.
- Inheritance is not a loophole: the audit runs on the merged document, after
  `extends` is resolved.
- A misspelled profile is an error. A typo that quietly loaded permissively
  would be the one way this feature could mislead the very check it exists for.

Building is unchanged in both profiles. The profile constrains what may be
*loaded*, which is the only place this distinction can be enforced while the
hatch stays available where it is genuinely useful.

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
| `ground_pointing.toml` | `locationPointing` over a ground site (SPICE planet) |
| `ground_access.toml` | `[[ground_station]]` registry, per-vehicle access verdicts |
| `comm_links.toml` | station tie + crosslink RF link budgets |
| `relay_chain.toml` | crosslink → station-tie relay chain with formation states |
| `formation_flying.toml` | barycenter + Hill-frame relative states |
| `mutual_pointing.toml` | `vehiclePoint`: two birds stare at each other |
| `formation_hold.toml` | `hillFrameRelative` station-keeping against SRP |
| `multi_sat_formation.toml` | two-vehicle chase scenario |
| `monte_carlo.toml` | dispersed initial states (`bskforge mc`) |
| `custom_escape_hatch.toml` | native Basilisk module wired in from TOML |

## Status (Phases 1–7: core + environment + sensors/estimation + effectors + FSW + fleets + docs)

Implemented: TOML loading with `extends` inheritance and friendly errors,
SPICE-driven worlds (presets, custom point masses, spherical harmonics,
third-body perturbations, sun-centered frames), hub + orbit/attitude initial
state, reaction-wheel effectors, CSS / star tracker / IMU / magnetometer /
GNSS-receiver / pinhole landmark-camera sensors, CSS constellations, magnetic field (dipole,
WMM), atmosphere (exponential, MSIS), penumbra eclipse, gravity-gradient /
drag / SRP disturbances (cannonball and faceted), `inertial3D` →
`simpleNav`/`cssWlsEst`/`inertialUKF`/`sunlineSuKF` → `attTrackingError` →
`mrpFeedback`/`mrpPD`/`rateServo` → `rwMotorTorque` FSW stacks, eight
guidance laws (`inertial3D`, `velocityPoint`, `hillPoint`, `sunSafePoint`,
`locationPointing`, `celestialTwoBodyPoint`, `waypointReference`,
`vehiclePoint`), a translation law that holds a point in a sister's Hill frame
(`hillFrameRelative`, under ideal force or pulsed authority), thruster
sets with force-mapping and Schmitt/round firing, magnetic torque bars,
reaction-wheel momentum management (`thrMomentumDumping`,
`mtbMomentumManagementSimple`) and null-space desaturation,
multi-spacecraft scenarios, RF comm links (spacecraft/ground antennas
with a full `linkBudget` chain) and formation flying (mass-weighted
barycenter plus Hill-frame relative states), message recorders with
CSV/parquet/npz export, scene-stream visualization hooks including
renderer-fed camera instruments (`[[camera]]`, images arrive on
`opnavImageOutMsg`), Monte Carlo
dispersion campaigns (`bskforge mc`), and the `[custom]` escape hatch.

Every documented block fails loudly (never silently) when it references
spacecraft, links or modules that do not exist.

Known Basilisk behavior: recorder samples taken at `t = 0` capture messages
before their writer modules first execute (Basilisk logs them as
"not properly initialized" warnings once per stream); all later samples are
full-rate data.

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
2. **New modules are free via `[custom]`.** Any class reachable by import
   path can be added as a `[custom.modules]` entry with
   `[custom.connections]` wiring — a new Basilisk feature is usable from
   day one. It becomes a first-class TOML section (schema class +
   builder + tests + example) only when deliberately promoted.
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
   field reference and `bskforge schema` are derived from the schema,
   they re-derive automatically after the fix.
5. Re-run the definition-of-done gates, then record the validated Basilisk
   version in the release notes: an upgrade adds a new dated validation
   line rather than rewriting history.

## License

ISC — Autonomous Vehicle Systems Lab, University of Colorado Boulder. See
[`LICENSE`](LICENSE).
