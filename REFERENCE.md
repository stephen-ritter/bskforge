# `bskforge` scenario format reference

Generated from the pydantic schema (v2) — every field, type and default that `bskforge validate` accepts. Regenerate with `bskforge reference > REFERENCE.md`.

Top-level tables: `[simulation]`, `[world]`, `[environment]`, `[plasma]`, `[spacecraft]`, `[ground_station]`, `[strip]`, `[comm_links]`, `[formations]`, `[constraints]`, `[logging]`, `[visualization]`, `[camera]`, `[store]`, `[downlinks]`, `[monte_carlo]`, `[modules]`, `[merged_states]`, `[mujoco]` (`[[spacecraft]]`, `[[ground_station]]`, `[[strip]]`, `[[comm_links]]`, `[[formations]]`, `[[constraints]]`, `[[camera]]`, `[[store]]`, `[[downlinks]]`, `[[modules]]`, `[[merged_states]]` and `[[mujoco]]` are repeatable).

| table | type | description |
| --- | --- | --- |
| `[simulation]` | `SimulationSection` |  |
| `[world]` | `WorldSection` |  |
| `[environment]` | `EnvironmentSection` / `null` |  |
| `[plasma]` | `PlasmaSection` / `null` |  |
| `[spacecraft]` | array[table] |  |
| `[ground_station]` | array[table] |  |
| `[strip]` | array[table] |  |
| `[comm_links]` | array[`type` ∈ {`crosslink`}] |  |
| `[formations]` | array[table] |  |
| `[constraints]` | array[table] |  |
| `[logging]` | `LoggingSection` |  |
| `[visualization]` | `VisualizationSection` |  |
| `[camera]` | array[table] |  |
| `[store]` | array[table] |  |
| `[downlinks]` | array[table] |  |
| `[monte_carlo]` | `MonteCarloSection` / `null` |  |
| `[modules]` | array[table] |  |
| `[merged_states]` | array[table] |  |
| `[mujoco]` | array[table] |  |

Top-level keys:

| key | type | default | description |
| --- | --- | --- | --- |
| `external_sections` | array[str] |  | Top-level sections another tool owns; bskforge skips them |

## `[simulation]`
[simulation]: global run parameters.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str | `'bskforge_scenario'` |  |  |
| `duration` | float | `600.0` |  | Simulated duration [s] |
| `dt` | `DtConfig` |  |  |  |
| `integrator` | `euler` / `rk2` / `rk4` / `rkf45` / `rkf78` / `null` | `None` |  |  |
| `seed` | int / `null` | `None` |  |  |

### `[simulation.dt]`
Task rates for the simulation processes.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `dynamics` | float | `0.1` |  | Dynamics task rate [s] |
| `fsw` | float | `1.0` |  | FSW task rate [s] |

## `[world]`
[world]: gravitational environment shared by all vehicles.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `central_body` | str | `'earth'` |  |  |
| `gravities` | array[table] |  |  |  |
| `epoch` | str / `null` | `None` |  |  |
| `spice` | `SpiceConfig` |  |  |  |
| `sun` | `SunConfig` / `null` | `None` |  |  |
| `ephemeris_errors` | array[table] |  |  |  |

### `[[world.gravities]]`
A gravitating body: [[world.gravities]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `type` | `planet` / `custom` | `'planet'` |  |  |
| `central` | bool | `False` |  |  |
| `mu` | float / `null` | `None` |  | Gravitational parameter [m^3/s^2] (custom) |
| `radius` | float / `null` | `None` |  | Equatorial radius [m] (custom) |
| `model_dictionary_key` | str / `null` | `None` |  |  |
| `grav_order` | int / `null` | `None` |  | Spherical-harmonics order [-] |
| `grav_file` | str / `null` | `None` |  | LocalGravData support-file key |
| `polyhedral` | str / `null` | `None` |  | Shape file key or path |
| `orbit` | `BodyOrbit` / `null` | `None` |  |  |
| `rotation` | `BodyRotation` / `null` | `None` |  |  |

### `[world.gravities.orbit]`
Heliocentric classical elements of a body: [world.gravities.orbit].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `a` | float |  | ✅ | Semi-major axis [m] |
| `e` | float | `0.0` |  | Eccentricity [-] |
| `i_deg` | float | `0.0` |  |  |
| `raan_deg` | float | `0.0` |  |  |
| `argp_deg` | float | `0.0` |  |  |
| `f_deg` | float | `0.0` |  |  |

### `[world.gravities.rotation]`
Spin of a body: [world.gravities.rotation].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `ra_deg` | float | `0.0` |  |  |
| `dec_deg` | float | `90.0` |  |  |
| `lst0_deg` | float | `0.0` |  |  |
| `period_s` | float |  | ✅ | Rotation period [s] |

### `[world.spice]`
SPICE ephemerides: [world.spice].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `False` |  |  |
| `kernels` | array[str] |  |  |  |
| `zero_base` | str / `null` | `None` |  | Origin body name |

### `[world.sun]`
A fixed inertial Sun position [m], for a scenario without SPICE ephemerides.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `position` | array[float] |  | ✅ |  |

### `[[world.ephemeris_errors]]`
Errors on the flight software's ephemeris of one body (planetNav).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `position_sigma_m` | float |  | ✅ |  |
| `velocity_sigma_mps` | float | `0.0` |  |  |
| `position_bound_m` | float |  | ✅ |  |
| `velocity_bound_mps` | float | `0.001` |  |  |

## `[environment]`
[environment]: environment models applied to every vehicle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `magnetic_field` | `MagneticFieldConfig` / `null` | `None` |  |  |
| `atmosphere` | `AtmosphereConfig` / `null` | `None` |  |  |
| `eclipse` | `EclipseConfig` / `null` | `None` |  |  |
| `solar_flux` | `SolarFluxConfig` / `null` | `None` |  |  |
| `earth_radiation` | `EarthRadiationConfig` / `null` | `None` |  |  |
| `albedo` | `AlbedoConfig` / `null` | `None` |  |  |

### `[environment.magnetic_field]`
Planetary magnetic field: [environment.magnetic_field].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `centered_dipole` / `wmm` | `'centered_dipole'` |  |  |

### `[environment.atmosphere]`
Planetary atmosphere: [environment.atmosphere].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `exponential` / `msis` / `tabular` | `'exponential'` |  |  |
| `ap` | float | `4.0` |  | Ap index, every MSIS Ap input |
| `f107` | float | `150.0` |  | F10.7 flux, mean and previous day (MSIS) |
| `space_weather_file` | str / `null` | `None` |  |  |
| `table` | str / `null` | `None` |  |  |
| `altitude_m` | array[float] / `null` | `None` |  |  |
| `density` | array[float] / `null` | `None` |  |  |
| `temperature_K` | array[float] / `null` | `None` |  |  |
| `wind` | `none` / `corotating` | `'none'` |  |  |
| `midpoint` | bool | `False` |  |  |
| `oblate` | bool | `False` |  |  |
| `solar_time` | `mean` / `apparent` | `'mean'` |  |  |
| `ap_history` | bool | `False` |  |  |

### `[environment.eclipse]`
Planet shadow model: [environment.eclipse].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'penumbra'` |  |  |

### `[environment.earth_radiation]`
Earth albedo and infrared at the vehicle: [environment.earth_radiation].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `albedo` | float / `null` | `None` |  |  |
| `ir_flux` | float / `null` | `None` |  |  |

### `[environment.albedo]`
Planet albedo seen by the coarse sun sensors: [environment.albedo].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `average` / `map` | `'average'` |  |  |
| `average` | float / `null` | `None` |  |  |
| `map` | str / `null` | `None` |  |  |

## `[plasma]`
GEO plasma: [plasma].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `kp` | str | `'2+'` |  |  |
| `data` | `all` / `low` / `mid` / `high` | `'all'` |  |  |
| `energies` | int | `30` |  |  |
| `yields` | `PlasmaYields` / `null` | `None` |  |  |
| `thermal` | `ThermalPlasma` |  |  |  |

### `[plasma.yields]`
Emission yields of the vehicles' surfaces, one per plasma energy bin.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `see_electron` | array[float] |  | ✅ |  |
| `see_ion` | array[float] |  | ✅ |  |
| `backscattered` | array[float] |  | ✅ |  |

### `[plasma.thermal]`
Maxwellian plasma and photoemission for potential = "dynamic" vehicles.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `electron_temperature_eV` | float | `2.0` |  |  |
| `electron_density` | float | `950000.0` |  |  |
| `ion_temperature_eV` | float | `2.0` |  |  |
| `ion_density` | float | `950000.0` |  |  |
| `ion_bulk_velocity` | float | `400000.0` |  |  |
| `photoelectron_temperature_eV` | float | `2.0` |  |  |
| `photoelectron_flux` | float | `1e-06` |  |  |

## `[[spacecraft]]`
[[spacecraft]]: one complete space vehicle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `hub` | `HubConfig` |  |  |  |
| `orbit` | `type` ∈ {`elements`, `omm`, `rv`} | `None` |  |  |
| `attitude` | `AttitudeConfig` / `null` | `None` |  |  |
| `sensors` | array[`type` ∈ {`camera`, `coarseSunSensor`, `gpsReceiver`, `imuSensor`, `magnetometer`, `relativeNav`, `starTracker`}] |  |  |  |
| `css_constellations` | array[table] |  |  |  |
| `effectors` | array[`type` ∈ {`cmgs`, `mtb`, `reactionWheels`, `thrusters`}] |  |  |  |
| `hinge` | array[table] |  |  |  |
| `bodies` | array[`type` ∈ {`dualHingedRigidBody`, `linearTranslationNDOF`, `linearTranslationOneDOF`, `nHingedRigidBody`, `prescribedMotion`, `spinningBodyNDOF`, `spinningBodyOneDOF`, `spinningBodyTwoDOF`}] |  |  |  |
| `disturbances` | array[`type` ∈ {`drag`, `externalTorque`, `gravityGradient`, `solarRadiationPressure`, `torquePulse`}] |  |  |  |
| `fsw` | `FswSection` / `null` | `None` |  |  |
| `environment` | `EnvironmentSection` / `null` | `None` |  |  |
| `charging` | `ChargingConfig` / `null` | `None` |  |  |
| `surface` | `SurfaceConfig` / `null` | `None` |  |  |
| `elements` | bool | `False` |  | Stream the osculating elements as <vehicle>.elements |
| `boresights` | array[table] |  |  |  |
| `headings` | array[str] |  |  | Bodies whose direction streams on <vehicle>.heading_<body> |
| `hull` | `HullConfig` / `null` | `None` |  |  |
| `data` | `DataSection` / `null` | `None` |  |  |
| `maneuvers` | array[`type` ∈ {`impulse`, `lambert`}] |  |  |  |
| `power` | `PowerSection` / `null` | `None` |  |  |
| `thermal` | `ThermalSection` / `null` | `None` |  |  |
| `logging` | `SpacecraftLogging` |  |  |  |
| `viz` | `SpacecraftViz` |  |  |  |
| `ground_stations` | array[str] |  |  |  |
| `strips` | array[str] |  |  |  |
| `ground_mapping` | `GroundMappingConfig` / `null` | `None` |  |  |
| `vehicle_access` | array[table] |  |  |  |
| `link` | array[table] |  |  |  |
| `modules` | array[table] |  |  |  |

### `[spacecraft.hub]`
Rigid-body hub properties: [spacecraft.hub].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `mass` | float | `1.0` |  | mHub [kg] |
| `inertia` | table |  |  | IHubPntBc_B [kg*m^2] |
| `r_BcB_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[spacecraft.attitude]`
[spacecraft.attitude]: rotational initial conditions.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `initial` | `AttitudeInitial` / `null` | `None` |  |  |

### `[spacecraft.attitude.initial]`
Initial attitude and rate state.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `sigma_BN` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `omega_BN_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[[spacecraft.sensors]]` — `coarseSunSensor`
Coarse sun sensor: type = "coarseSunSensor".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'coarseSunSensor'` |  |  |
| `name` | str | `'css'` |  |  |
| `boresight_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `fov_deg` | float | `30.0` |  | Half-angle FOV [deg] |
| `noise_sigma` | float / `null` | `None` |  | Output noise sigma [-] |
| `correlation_time_s` | float / `null` | `None` |  | Error correlation time [s] |
| `bias` | float / `null` | `None` |  | Output bias [-] |
| `scale` | float / `null` | `None` |  | scaleFactor [1] |
| `max_output` | float / `null` | `None` |  | maxOutput [-] |
| `fault_state` | `nominal` / `off` / `stuck_current` / `stuck_max` / `stuck_random` / `random` | `'nominal'` |  |  |
| `fault_noise_sigma` | float / `null` | `None` |  |  |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors]]` — `starTracker`
Star tracker: type = "starTracker".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'starTracker'` |  |  |
| `name` | str | `'st'` |  |  |
| `sigma_SB` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `noise_sigma` | float / `null` | `None` |  | Random-walk sigma [rad] |
| `white_noise` | float / `null` | `None` |  | Stationary error sigma [rad] |
| `correlation_time_s` | float / `null` | `None` |  | Error correlation time [s] |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors]]` — `imuSensor`
Inertial measurement unit: type = "imuSensor".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'imuSensor'` |  |  |
| `name` | str | `'imu'` |  |  |
| `sigma_PB` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `gyro_bias` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `accel_bias` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `gyro_walk` | array[float] / `null` | `None` |  | Gyro random walk |
| `accel_walk` | array[float] / `null` | `None` |  | Accel random walk |
| `gyro_noise_sigma` | float / `null` | `None` |  | Stationary gyro error sigma [rad/s] |
| `accel_noise_sigma` | float / `null` | `None` |  | Stationary accel error sigma [m/s^2] |
| `gyro_correlation_time_s` | float / `null` | `None` |  | Gyro correlation time [s] |
| `accel_correlation_time_s` | float / `null` | `None` |  | Accel correlation time [s] |
| `gyro_scale` | array[float] / `null` | `None` |  | gyroScale [1] |
| `accel_scale` | array[float] / `null` | `None` |  | accelScale [1] |
| `gyro_limit` | float / `null` | `None` |  | senRotMax [rad/s] |
| `accel_limit` | float / `null` | `None` |  | senTransMax [m/s^2] |
| `rng_seed` | int / `null` | `None` |  | Error-process RNG seed |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors]]` — `magnetometer`
Magnetometer: type = "magnetometer".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'magnetometer'` |  |  |
| `name` | str | `'magnetometer'` |  |  |
| `sigma_SB` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `noise_sigma` | float / `null` | `None` |  | Noise sigma [T] |
| `correlation_time_s` | float / `null` | `None` |  | Error correlation time [s] |
| `bias` | array[float] / `null` | `None` |  | Sensor bias [T] |
| `scale` | float / `null` | `None` |  | scaleFactor [1] |
| `output_limit` | float / `null` | `None` |  | +/- clamp [T] |
| `fault_state` | `nominal` / `stuck_current` / `stuck_value` / `spiking` | `'nominal'` |  |  |
| `stuck_value` | array[float] / `null` | `None` |  | stuckValue [T] |
| `spike_probability` | float / `null` | `None` |  |  |
| `spike_amount` | float / `null` | `None` |  | spikeAmount [1] |
| `axis` | int / `null` | `None` |  | Sensor axis the fault is applied to |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors]]` — `gpsReceiver`
GNSS receiver: type = "gpsReceiver".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'gpsReceiver'` |  |  |
| `name` | str | `'gnss'` |  |  |
| `pos_sigma_m` | float | `15.0` |  | Position error sigma [m] |
| `vel_sigma_m_s` | float | `0.01` |  | Velocity error sigma [m/s] |
| `rng_seed` | int | `4673619` |  | Error-process RNG seed |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors]]` — `relativeNav`
Ranging sensor on another vehicle, with its filter: type = "relativeNav".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'relativeNav'` |  |  |
| `name` | str | `'relnav'` |  |  |
| `target` | str |  | ✅ |  |
| `boresight_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `fov_deg` | float | `25.0` |  | Half-angle FOV [deg] |
| `max_range_m` | float | `5000.0` |  | Longest range [m] |
| `range_sigma_m` | float | `0.02` |  | Range noise sigma [m] |
| `range_sigma_ratio` | float | `0.0005` |  | Range noise per m |
| `bearing_sigma_deg` | float | `0.02` |  | Bearing noise [deg] |
| `max_coast_s` | float | `30.0` |  | Longest outage carried [s] |
| `rng_seed` | int | `5391692` |  | Noise RNG seed |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors]]` — `camera`
Pinhole landmark camera: type = "camera".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'camera'` |  |  |
| `name` | str | `'camera'` |  |  |
| `sigma_CB` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `focal_length` | float | `0.025` |  | Focal length f [m] |
| `pixel_size` | float | `1.1e-05` |  | Pixel pitch [m] |
| `resolution` | array[int] |  |  |  |
| `target` | str / `null` | `None` |  | Target body name |
| `landmarks` | array[table] |  |  |  |
| `sun_mask_angle` | float / `null` | `None` |  | maskSun [rad] |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.sensors.landmarks]]`
A fixed landmark on the camera's target body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `position` | array[float] |  | ✅ |  |
| `normal` | array[float] | `[1.0, 0.0, 0.0]` |  |  |

### `[[spacecraft.sensors]].recorder` — used by `coarseSunSensor`, `starTracker`, `imuSensor`, `magnetometer`, `gpsReceiver`, `relativeNav`, `camera`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[[spacecraft.css_constellations]]`
Aggregates several CSS sensors into one sunline measurement.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str | `'css'` |  |  |
| `members` | array[str] |  | ✅ |  |

### `[[spacecraft.effectors]]` — `reactionWheels`
Reaction-wheel set: type = "reactionWheels".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'reactionWheels'` |  |  |
| `wheels` | array[table] |  |  |  |
| `inertia` | float | `0.01` |  | Spin inertia Js [kg*m^2] |
| `voltage` | `WheelVoltageConfig` / `null` | `None` |  |  |
| `encoder` | `WheelEncoderConfig` / `null` | `None` |  |  |
| `own_mass` | bool | `False` |  |  |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.effectors.wheels]]`
A single reaction wheel device.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str / `null` | `None` |  |  |
| `direction_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `max_speed` | float | `5500.0` |  | Max speed [rad/s] |
| `max_torque` | float / `null` | `None` |  | Motor torque limit [Nm] |
| `jitter_model` | `none` / `constant` / `speedDependent` | `'none'` |  |  |
| `initial_speed` | float | `0.0` |  | Initial wheel speed [rpm] |
| `mass` | float / `null` | `None` |  | Wheel mass [kg] |
| `position_B` | array[float] / `null` | `None` |  |  |

### `[spacecraft.effectors.voltage]`
Wheel motors driven through a voltage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `max_v` | float |  | ✅ |  |
| `min_v` | float | `0.0` |  |  |
| `speed_gain` | float | `0.0` |  |  |
| `scale_factors` | array[float] / `null` | `None` |  |  |
| `biases_Nm` | array[float] / `null` | `None` |  |  |

### `[spacecraft.effectors.encoder]`
encoder: wheel speeds counted in clicks over each step.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `clicks_per_rotation` | int |  | ✅ |  |

### `[[spacecraft.effectors]]` — `thrusters`
Thruster set: type = "thrusters".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'thrusters'` |  |  |
| `thrusters` | array[table] |  |  |  |
| `fuel_tank` | `FuelTankConfig` / `null` | `None` |  |  |
| `dynamics` | `instant` / `firstOrder` | `'instant'` |  |  |

### `[[spacecraft.effectors.thrusters]]`
A single thruster device.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str / `null` | `None` |  |  |
| `mount` | str / `null` | `None` |  |  |
| `direction_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `position_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `max_thrust` | float / `null` | `None` |  | Peak force [N] |
| `min_on_time` | float / `null` | `None` |  | Smallest firing [s]; required for a hillFrameRelative hold under pulses authority |
| `model` | str | `'Blank_Thruster'` |  |  |
| `cutoff_frequency` | float / `null` | `None` |  | Thrust rise and decay rate [rad/s]; firstOrder sets only |

### `[spacecraft.effectors.fuel_tank]`
Optional propellant tank feeding the thruster set.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `fuel_mass` | float |  | ✅ | Propellant load [kg] |
| `radius_m` | float | `0.1` |  | Tank radius [m] |
| `position_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `slosh` | array[`type` ∈ {`pendulum`, `spring`}] |  |  |  |

### `[[spacecraft.effectors.fuel_tank.slosh]]` — `spring`
Slosh mass on a spring along one axis: type = "spring".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'spring'` |  |  |
| `mass` | float |  | ✅ | Slosh mass [kg] |
| `k` | float |  | ✅ | Spring stiffness [N/m] |
| `c` | float | `0.0` |  | Damping [N*s/m] |
| `position_B` | array[float] / `null` | `None` |  |  |
| `direction_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `rho_init` | float | `0.0` |  | Initial displacement [m] |
| `rho_dot_init` | float | `0.0` |  | Initial rate [m/s] |

### `[[spacecraft.effectors.fuel_tank.slosh]]` — `pendulum`
Slosh mass on a spherical pendulum about the tank center: type = "pendulum".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'pendulum'` |  |  |
| `mass` | float |  | ✅ | Slosh mass [kg] |
| `length` | float |  | ✅ | Pendulum length [m] |
| `damping` | float | `0.0` |  | Damping [N*s/m] |
| `phi_dot_init` | float | `0.0` |  | Initial swing rate [rad/s] |
| `theta_dot_init` | float | `0.0` |  | Initial swing rate [rad/s] |

### `[[spacecraft.effectors]]` — `mtb`
Magnetic torque-bar set: type = "mtb".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'mtb'` |  |  |
| `bars` | array[table] |  |  |  |

### `[[spacecraft.effectors.bars]]`
A single magnetic torque bar.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str / `null` | `None` |  |  |
| `direction_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `max_dipole` | float | `0.12` |  | Peak dipole [A*m^2] |

### `[[spacecraft.effectors]]` — `cmgs`
Control moment gyro set: type = "cmgs".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'cmgs'` |  |  |
| `devices` | array[table] |  |  |  |
| `recorder` | `RecorderConfig` |  |  |  |

### `[[spacecraft.effectors.devices]]`
One variable-speed control moment gyro: a spinning wheel on a gimbal.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str / `null` | `None` |  |  |
| `gimbal_axis_B` | array[float] |  | ✅ |  |
| `spin_axis_B` | array[float] |  | ✅ |  |
| `position_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `wheel_speed_rpm` | float | `2000.0` |  | Initial wheel speed [rpm] |
| `gimbal_angle_deg` | float | `0.0` |  | Initial gimbal angle [deg] |
| `max_wheel_speed_rpm` | float | `6000.0` |  | Wheel speed limit [rpm] |
| `max_wheel_torque` | float / `null` | `None` |  | Wheel torque limit [N*m] |
| `max_gimbal_torque` | float / `null` | `None` |  | Gimbal torque limit [N*m] |
| `wheel_inertia` | array[float] | `[0.1, 0.05, 0.05]` |  | Wheel inertia, spin/transverse/gimbal [kg*m^2] |
| `gimbal_inertia` | array[float] | `[0.1, 0.2, 0.3]` |  | Gimbal inertia, spin/transverse/gimbal [kg*m^2] |
| `wheel_mass` | float | `6.0` |  | Wheel mass [kg] |
| `gimbal_mass` | float | `6.0` |  | Gimbal mass [kg] |

### `[[spacecraft.effectors]].recorder` — used by `reactionWheels`, `cmgs`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[[spacecraft.hinge]]`
One hinged appendage: [[spacecraft.hinge]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `mass_kg` | float |  | ✅ | mass of the hinged body [kg] |
| `hinge_location_B` | array[float] |  |  | r_HB_B [m] |
| `sigma_HB` | array[float] |  |  | MRP hinge/body [-] |
| `com_distance_m` | float | `0.0` |  | hinge-to-CoM [m] along -s1 |
| `inertia_kg_m2` | array[float] |  |  | diagonal of IPntS_S [kg m^2] |
| `stiffness_Nm_per_rad` | float | `0.0` |  | hinge k [N m/rad] |
| `damping_Nm_s_per_rad` | float | `0.0` |  | hinge c [N m s/rad] |
| `angle_init_deg` | float | `0.0` |  | thetaInit [deg] |
| `angle_rate_init_dps` | float | `0.0` |  | thetaDotInit [deg/s] |
| `angle_ref_deg` | float | `0.0` |  | thetaRef [deg] |
| `motor` | `MotorConfig` / `null` | `None` |  |  |
| `viz` | `PartViz` / `null` | `None` |  |  |
| `recorder` | `RecorderConfig` |  |  |  |

### `[spacecraft.hinge.motor]`
A motor that holds a hinge or a one-axis spinning body at a target angle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `kp_Nm_per_rad` | float |  | ✅ | K [N m/rad] |
| `kd_Nm_s_per_rad` | float | `0.0` |  | P [N m s/rad] |
| `ki_Nm_per_rad_s` | float / `null` | `None` |  | I [N m/(rad s)]; set to use hingedRigidBodyPIDMotor |
| `max_torque_Nm` | float / `null` | `None` |  | uMax [N m] |
| `angle_deg` | float / `null` | `None` |  | fixed target angle [deg] |
| `profile` | `LinearProfile` / `null` | `None` |  |  |
| `track_sun` | `SunTracking` / `null` | `None` |  |  |
| `sensor` | `MotorSensorConfig` / `null` | `None` |  |  |
| `recorder` | `RecorderConfig` |  |  |  |

### `[spacecraft.hinge.motor.profile]`
A ramp from one angle to another: Basilisk's hingedBodyLinearProfiler.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `start_s` | float |  | ✅ | startTime [s] |
| `end_s` | float |  | ✅ | endTime [s] |
| `start_deg` | float |  | ✅ | startTheta [deg] |
| `end_deg` | float |  | ✅ | endTheta [deg] |

### `[spacecraft.hinge.motor.track_sun]`
Turn a solar array about its drive axis to face the Sun.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `normal_B` | array[float] |  | ✅ |  |

### `[spacecraft.hinge.motor.sensor]`
hingedRigidBodyMotorSensor: what the motor measures of its joint.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `angle_noise_deg` | float | `0.0` |  |  |
| `rate_noise_dps` | float | `0.0` |  |  |
| `angle_bias_deg` | float | `0.0` |  |  |
| `rate_bias_dps` | float | `0.0` |  |  |
| `angle_lsb_deg` | float | `0.0` |  |  |
| `rate_lsb_dps` | float | `0.0` |  |  |

### `[spacecraft.hinge.motor.recorder]`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[spacecraft.hinge.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[spacecraft.hinge.recorder]`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[[spacecraft.bodies]]` — `spinningBodyOneDOF`
spinningBodyOneDOFStateEffector: one rotating stage, maybe on a motor.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `axis` | `SpinningAxis` |  | ✅ |  |
| `motor` | `MotorConfig` / `null` | `None` |  |  |

### `[spacecraft.bodies.axis]`
One rotating stage of a spinning body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `inertia_kg_m2` | array[float] |  | ✅ | ISPntSc_S about the stage CoM [kg m^2] |
| `location` | array[float] |  |  | [m] |
| `com_S` | array[float] |  |  | r_ScS_S [m] |
| `axis_S` | array[float] |  |  | sHat_S |
| `sigma_S0P` | array[float] |  |  | MRP |
| `stiffness_Nm_per_rad` | float | `0.0` |  | k [N m/rad] |
| `damping_Nm_s_per_rad` | float | `0.0` |  | c [N m s/rad] |
| `angle_init_deg` | float | `0.0` |  | thetaInit [deg] |
| `angle_rate_init_dps` | float | `0.0` |  | thetaDotInit [deg/s] |
| `angle_ref_deg` | float / `null` | `None` |  | reference angle the spring pulls toward [deg] |
| `locked` | bool | `False` |  | hold the stage fixed (motorLockInMsg) |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.axis.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[spacecraft.bodies.motor]`
A motor that holds a hinge or a one-axis spinning body at a target angle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `kp_Nm_per_rad` | float |  | ✅ | K [N m/rad] |
| `kd_Nm_s_per_rad` | float | `0.0` |  | P [N m s/rad] |
| `ki_Nm_per_rad_s` | float / `null` | `None` |  | I [N m/(rad s)]; set to use hingedRigidBodyPIDMotor |
| `max_torque_Nm` | float / `null` | `None` |  | uMax [N m] |
| `angle_deg` | float / `null` | `None` |  | fixed target angle [deg] |
| `profile` | `LinearProfile` / `null` | `None` |  |  |
| `track_sun` | `SunTracking` / `null` | `None` |  |  |
| `sensor` | `MotorSensorConfig` / `null` | `None` |  |  |
| `recorder` | `RecorderConfig` |  |  |  |

### `[spacecraft.bodies.motor.profile]`
A ramp from one angle to another: Basilisk's hingedBodyLinearProfiler.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `start_s` | float |  | ✅ | startTime [s] |
| `end_s` | float |  | ✅ | endTime [s] |
| `start_deg` | float |  | ✅ | startTheta [deg] |
| `end_deg` | float |  | ✅ | endTheta [deg] |

### `[spacecraft.bodies.motor.track_sun]`
Turn a solar array about its drive axis to face the Sun.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `normal_B` | array[float] |  | ✅ |  |

### `[spacecraft.bodies.motor.sensor]`
hingedRigidBodyMotorSensor: what the motor measures of its joint.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `angle_noise_deg` | float | `0.0` |  |  |
| `rate_noise_dps` | float | `0.0` |  |  |
| `angle_bias_deg` | float | `0.0` |  |  |
| `rate_bias_dps` | float | `0.0` |  |  |
| `angle_lsb_deg` | float | `0.0` |  |  |
| `rate_lsb_dps` | float | `0.0` |  |  |

### `[spacecraft.bodies.motor.recorder]`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[[spacecraft.bodies]]` — `spinningBodyTwoDOF`
spinningBodyTwoDOFStateEffector: two stages, the second on the first.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `axes` | array[table] |  | ✅ |  |

### `[[spacecraft.bodies.axes]]`
One rotating stage of a spinning body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `inertia_kg_m2` | array[float] |  | ✅ | ISPntSc_S about the stage CoM [kg m^2] |
| `location` | array[float] |  |  | [m] |
| `com_S` | array[float] |  |  | r_ScS_S [m] |
| `axis_S` | array[float] |  |  | sHat_S |
| `sigma_S0P` | array[float] |  |  | MRP |
| `stiffness_Nm_per_rad` | float | `0.0` |  | k [N m/rad] |
| `damping_Nm_s_per_rad` | float | `0.0` |  | c [N m s/rad] |
| `angle_init_deg` | float | `0.0` |  | thetaInit [deg] |
| `angle_rate_init_dps` | float | `0.0` |  | thetaDotInit [deg/s] |
| `angle_ref_deg` | float / `null` | `None` |  | reference angle the spring pulls toward [deg] |
| `locked` | bool | `False` |  | hold the stage fixed (motorLockInMsg) |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.axes.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]]` — `spinningBodyNDOF`
spinningBodyNDOFStateEffector: a chain of rotating stages.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `axes` | array[table] |  | ✅ |  |

### `[[spacecraft.bodies.axes]]`
One rotating stage of a spinning body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `inertia_kg_m2` | array[float] |  | ✅ | ISPntSc_S about the stage CoM [kg m^2] |
| `location` | array[float] |  |  | [m] |
| `com_S` | array[float] |  |  | r_ScS_S [m] |
| `axis_S` | array[float] |  |  | sHat_S |
| `sigma_S0P` | array[float] |  |  | MRP |
| `stiffness_Nm_per_rad` | float | `0.0` |  | k [N m/rad] |
| `damping_Nm_s_per_rad` | float | `0.0` |  | c [N m s/rad] |
| `angle_init_deg` | float | `0.0` |  | thetaInit [deg] |
| `angle_rate_init_dps` | float | `0.0` |  | thetaDotInit [deg/s] |
| `angle_ref_deg` | float / `null` | `None` |  | reference angle the spring pulls toward [deg] |
| `locked` | bool | `False` |  | hold the stage fixed (motorLockInMsg) |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.axes.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]]` — `linearTranslationOneDOF`
linearTranslationOneDOFStateEffector: one body sliding along an axis.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `axis` | `TranslatingAxis` |  | ✅ |  |

### `[spacecraft.bodies.axis]`
One sliding stage of a translating body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `inertia_kg_m2` | array[float] |  | ✅ | IPntFc_F about the stage CoM [kg m^2] |
| `location` | array[float] |  |  | [m] |
| `com_F` | array[float] |  |  | r_FcF_F [m] |
| `axis_P` | array[float] |  |  | fHat |
| `sigma_FP` | array[float] |  |  | MRP |
| `stiffness_N_per_m` | float | `0.0` |  | k [N/m] |
| `damping_N_s_per_m` | float | `0.0` |  | c [N s/m] |
| `offset_init_m` | float | `0.0` |  | rhoInit [m] |
| `rate_init_m_s` | float | `0.0` |  | rhoDotInit [m/s] |
| `offset_ref_m` | float / `null` | `None` |  | reference offset the spring pulls toward [m] |
| `locked` | bool | `False` |  | hold the stage fixed (motorLockInMsg) |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.axis.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]]` — `linearTranslationNDOF`
linearTranslationNDOFStateEffector: a chain of sliding stages.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `axes` | array[table] |  | ✅ |  |

### `[[spacecraft.bodies.axes]]`
One sliding stage of a translating body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `inertia_kg_m2` | array[float] |  | ✅ | IPntFc_F about the stage CoM [kg m^2] |
| `location` | array[float] |  |  | [m] |
| `com_F` | array[float] |  |  | r_FcF_F [m] |
| `axis_P` | array[float] |  |  | fHat |
| `sigma_FP` | array[float] |  |  | MRP |
| `stiffness_N_per_m` | float | `0.0` |  | k [N/m] |
| `damping_N_s_per_m` | float | `0.0` |  | c [N s/m] |
| `offset_init_m` | float | `0.0` |  | rhoInit [m] |
| `rate_init_m_s` | float | `0.0` |  | rhoDotInit [m/s] |
| `offset_ref_m` | float / `null` | `None` |  | reference offset the spring pulls toward [m] |
| `locked` | bool | `False` |  | hold the stage fixed (motorLockInMsg) |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.axes.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]]` — `dualHingedRigidBody`
dualHingedRigidBodyStateEffector: a panel on the bus, one on that panel.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `hinge_location_B` | array[float] |  |  | r_H1B_B [m] |
| `sigma_HB` | array[float] |  |  | MRP |
| `hinge_spacing_m` | float |  | ✅ | l1: first hinge to second [m] |
| `second_hinge_offset_deg` | float | `0.0` |  | thetaH2S1 [deg] |
| `panels` | array[table] |  | ✅ |  |

### `[[spacecraft.bodies.panels]]`
One panel of a hinged chain: mass, CoM distance from its hinge, spring.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `com_distance_m` | float |  | ✅ | d: hinge to panel CoM [m] |
| `inertia_kg_m2` | array[float] |  | ✅ | IPntS_S about the panel CoM [kg m^2] |
| `stiffness_Nm_per_rad` | float | `0.0` |  | k [N m/rad] |
| `damping_Nm_s_per_rad` | float | `0.0` |  | c [N m s/rad] |
| `angle_init_deg` | float | `0.0` |  | thetaInit [deg] |
| `angle_rate_init_dps` | float | `0.0` |  | thetaDotInit [deg/s] |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.panels.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]]` — `nHingedRigidBody`
nHingedRigidBodyStateEffector: panels end to end on parallel hinges.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `hinge_location_B` | array[float] |  |  | r_HB_B [m] |
| `sigma_HB` | array[float] |  |  | MRP |
| `panels` | array[table] |  | ✅ |  |

### `[[spacecraft.bodies.panels]]`
One panel of a hinged chain: mass, CoM distance from its hinge, spring.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `com_distance_m` | float |  | ✅ | d: hinge to panel CoM [m] |
| `inertia_kg_m2` | array[float] |  | ✅ | IPntS_S about the panel CoM [kg m^2] |
| `stiffness_Nm_per_rad` | float | `0.0` |  | k [N m/rad] |
| `damping_Nm_s_per_rad` | float | `0.0` |  | c [N m s/rad] |
| `angle_init_deg` | float | `0.0` |  | thetaInit [deg] |
| `angle_rate_init_dps` | float | `0.0` |  | thetaDotInit [deg/s] |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.panels.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]]` — `prescribedMotion`
prescribedMotionStateEffector: a body moved along a set path on its mount.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `recorder` | `RecorderConfig` |  |  |  |
| `type` | str |  | ✅ |  |
| `mass_kg` | float |  | ✅ | mass [kg] |
| `inertia_kg_m2` | array[float] |  | ✅ | IPntPc_P about the body CoM [kg m^2] |
| `mount_location_B` | array[float] |  |  | r_MB_B [m] |
| `sigma_MB` | array[float] |  |  | MRP |
| `com_P` | array[float] |  |  | r_PcP_P [m] |
| `rotation` | `RotationProfile` / `Rotation2DOFProfile` / `StepperProfile` / `null` | `None` |  |  |
| `translation` | `TranslationProfile` / `null` | `None` |  |  |
| `viz` | `PartViz` / `null` | `None` |  |  |

### `[spacecraft.bodies.translation]`
prescribedLinearTranslation: a bang-coast-bang slide along one axis.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `axis_M` | array[float] |  |  | transHat_M |
| `offset_init_m` | float | `0.0` |  | transPosInit [m] |
| `offset_ref_m` | float |  | ✅ | target offset [m] |
| `max_accel_m_s2` | float |  | ✅ | transAccelMax [m/s^2] |
| `coast_bang_s` | float | `0.0` |  | coastOptionBangDuration [s] |
| `smoothing_s` | float | `0.0` |  | smoothingDuration [s] |

### `[spacecraft.bodies.viz]`
How the renderer draws one moving part: viz on a hinge or body stage.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | str |  | ✅ |  |
| `offset` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `rotation_deg` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `scale` | array[table] | `[1.0, 1.0, 1.0]` |  |  |
| `color` | array[table] / `null` | `None` |  |  |

### `[[spacecraft.bodies]].recorder` — used by `spinningBodyOneDOF`, `spinningBodyTwoDOF`, `spinningBodyNDOF`, `linearTranslationOneDOF`, `linearTranslationNDOF`, `dualHingedRigidBody`, `nHingedRigidBody`, `prescribedMotion`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[[spacecraft.disturbances]]` — `gravityGradient`
Gravity-gradient torque: type = "gravityGradient".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'gravityGradient'` |  |  |

### `[[spacecraft.disturbances]]` — `drag`
Atmospheric drag: type = "drag".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'drag'` |  |  |
| `model` | `cannonball` / `faceted` | `'cannonball'` |  |  |
| `area` | float | `20.0` |  | Projected area [m^2] |
| `drag_coeff` | float | `2.2` |  | Drag coeff [-] |
| `facets` | array[table] |  |  |  |
| `density_noise` | `DensityNoise` / `null` | `None` |  |  |

### `[[spacecraft.disturbances.facets]]`
One flat plate of a faceted drag geometry.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `area` | float |  | ✅ | Facet area [m^2] |
| `drag_coeff` | float | `2.2` |  | Facet drag coeff [-] |
| `normal_B` | array[float] |  | ✅ |  |
| `location_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[spacecraft.disturbances.density_noise]`
A random correction to the drag density, in stationary form.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | `meanReverting` / `igbm` | `'meanReverting'` |  |  |
| `std` | float |  | ✅ | Stationary standard deviation [-] |
| `time_constant` | float |  | ✅ | Correlation time [s] |
| `mean` | float / `null` | `None` |  | igbm factor mean [-] |

### `[[spacecraft.disturbances]]` — `solarRadiationPressure`
Solar radiation pressure: type = "solarRadiationPressure".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'solarRadiationPressure'` |  |  |
| `model` | `cannonball` / `faceted` / `surface` | `'cannonball'` |  |  |
| `area` | float | `20.0` |  | Cannonball area [m^2] |
| `reflection_coeff` | float | `1.3` |  | coefficientReflection [-] |
| `facets` | array[table] |  |  |  |

### `[[spacecraft.disturbances.facets]]`
One facet of a faceted SRP geometry.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `area` | float |  | ✅ | Facet area [m^2] |
| `nHat_B` | array[float] |  | ✅ |  |
| `location_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `diffuse_coeff` | float | `0.2` |  |  |
| `specular_coeff` | float | `0.5` |  |  |

### `[[spacecraft.disturbances]]` — `externalTorque`
Constant external torque and force: type = "externalTorque".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'externalTorque'` |  |  |
| `name` | str | `'externalTorque'` |  |  |
| `torque_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `force_B` | array[float] / `null` | `None` |  | External force [N] |

### `[[spacecraft.disturbances]]` — `torquePulse`
Torque arriving in pulses: type = "torquePulse".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'torquePulse'` |  |  |
| `name` | str | `'torquePulse'` |  |  |
| `amplitude_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `interval_s` | float | `1.0` |  | pulseInterval [s] |
| `on_ticks` | int | `1` |  | countOnPulse [ticks] |
| `off_ticks` | int | `0` |  | countOff [ticks] |

### `[spacecraft.fsw]`
[spacecraft.fsw]: the per-vehicle flight-software stack.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `guidance` | `type` ∈ {`celestialTwoBodyPoint`, `constrainedSlew`, `dockAlign`, `hillPoint`, `hillToAttRef`, `inertial3D`, `inertial3DSpin`, `locationPointing`, `opNavPoint`, `solarArrayPoint`, `spacecraftPointing`, `sunSafePoint`, `vehiclePoint`, `velocityPoint`, `waypointReference`} | `None` |  |  |
| `modes` | array[table] |  |  | Named pointing modes; the active one feeds the controller |
| `default_mode` | str / `null` | `None` |  | Mode active at start; required with modes |
| `estimator` | `type` ∈ {`cssWlsEst`, `inertialUKF`, `okeefeEKF`, `simpleNav`, `sunlineEKF`, `sunlineSEKF`, `sunlineSuKF`, `sunlineUKF`} | `None` |  |  |
| `control` | `type` ∈ {`mrpFeedback`, `mrpPD`, `mrpPDRust`, `rateServo`} | `None` |  |  |
| `deadband` | `PointingDeadbandConfig` / `null` | `None` |  |  |
| `allocation` | `type` ∈ {`cmgSteering`, `dipoleMapping`, `rwMotorTorque`, `thrusterTorque`} | `None` |  |  |
| `translation` | `type` ∈ {`dock`, `etSphericalControl`, `hillFrameRelative`, `inertialCartFeedback`, `meanOEFeedback`, `smallBodyWaypoint`, `spacecraftReconfig`} | `None` |  |  |
| `small_body_nav` | `SmallBodyNavConfig` / `null` | `None` |  |  |
| `thruster_platform` | `ThrusterPlatformConfig` / `null` | `None` |  |  |
| `momentum_management` | `type` ∈ {`mtbMomentumManagement`, `mtbMomentumManagementSimple`, `thrMomentumDumping`, `thrustRWDesat`} | `None` |  |  |
| `desaturation` | `type` ∈ {`rwNullSpace`} | `None` |  |  |
| `mass_properties` | `configured` / `live` | `'configured'` |  |  |
| `ephemeris_nav` | `EphemerisNavConfig` / `null` | `None` |  |  |
| `dv_accumulation` | `DvAccumulationConfig` / `null` | `None` |  |  |
| `opnav` | `OpNavConfig` / `null` | `None` |  |  |
| `reference_rotation` | `type` ∈ {`eulerRotation`, `mrpRotation`} | `None` |  |  |
| `reference_offset_B` | array[float] / `null` | `None` |  | MRP from the body frame to the frame that tracks the reference (attRefCorrection sigma_BcB) |
| `torque_filter` | `TorqueFilterConfig` / `null` | `None` |  |  |

### `[[spacecraft.fsw.modes]]`
[[spacecraft.fsw.modes]]: a named pointing mode and its guidance.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ | Lowercase letters, digits and _ |
| `guidance` | `type` ∈ {`celestialTwoBodyPoint`, `constrainedSlew`, `dockAlign`, `hillPoint`, `hillToAttRef`, `inertial3D`, `inertial3DSpin`, `locationPointing`, `opNavPoint`, `solarArrayPoint`, `spacecraftPointing`, `sunSafePoint`, `vehiclePoint`, `velocityPoint`, `waypointReference`} |  | ✅ | Guidance block; runtime parameters depend on its type |

### `[spacecraft.fsw.modes.guidance]` — `inertial3D`
Inertial pointing reference: type = "inertial3D".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'inertial3D'` |  |  |
| `sigma_R0N` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `inertial3DSpin`
Spin at a fixed rate from an inertial frame: type = "inertial3DSpin".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'inertial3DSpin'` |  |  |
| `sigma_R0N` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `rate_deg_s` | array[float] |  | ✅ |  |

### `[spacecraft.fsw.modes.guidance]` — `opNavPoint`
Point the camera at the optical-navigation target: type = "opNavPoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'opNavPoint'` |  |  |
| `align_axis_C` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `search_rate_deg_s` | array[float] | `[0.06, 0.0, -0.06]` |  |  |
| `timeout_s` | float | `100.0` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `velocityPoint`
Velocity (ram) pointing: type = "velocityPoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'velocityPoint'` |  |  |
| `mu` | float / `null` | `None` |  | Central-body gravitational parameter [m^3/s^2]; taken from the world's central body when unset |

### `[spacecraft.fsw.modes.guidance]` — `hillPoint`
LVLH (nadir) pointing: type = "hillPoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'hillPoint'` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `sunSafePoint`
Sun-safe pointing: type = "sunSafePoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'sunSafePoint'` |  |  |
| `sun_axis_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `spin_rate` | float | `0.0` |  | Spin about the sunline [rad/s] when the sun is not visible |

### `[spacecraft.fsw.modes.guidance]` — `locationPointing`
Ground/body/target pointing: type = "locationPointing".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'locationPointing'` |  |  |
| `target_body` | str / `null` | `None` |  |  |
| `target_latlon` | array[float] / `null` | `None` |  | [latitude, longitude, elevation] [deg, deg, m] on the central body |
| `target_position_N` | array[float] / `null` | `None` |  |  |
| `target_strip` | str / `null` | `None` |  |  |
| `point_axis_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `scan_axis_B` | array[float] | `[0.0, 1.0, 0.0]` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `vehiclePoint`
Point at another vehicle: type = "vehiclePoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'vehiclePoint'` |  |  |
| `target` | str |  | ✅ |  |
| `point_axis_B` | array[float] | `[0.0, 0.0, -1.0]` |  |  |
| `scan_axis_B` | array[float] | `[0.0, 1.0, 0.0]` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `celestialTwoBodyPoint`
Two-body constrained pointing: type = "celestialTwoBodyPoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'celestialTwoBodyPoint'` |  |  |
| `target_body` | str |  | ✅ |  |
| `constraint_body` | str | `'sun'` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `waypointReference`
File-driven attitude timeline: type = "waypointReference".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'waypointReference'` |  |  |
| `waypoint_file` | str |  | ✅ |  |
| `delimiter` | str | `','` |  |  |
| `attitude_type` | `0` / `1` / `2` | `0` |  |  |
| `reference_frame` | bool | `False` |  |  |
| `header_lines` | int | `0` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `dockAlign`
Hold the docked attitude toward a joint's parent: type = "dockAlign".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'dockAlign'` |  |  |
| `constraint` | str |  | ✅ |  |

### `[spacecraft.fsw.modes.guidance]` — `solarArrayPoint`
Point one axis and keep the arrays sunlit: type = "solarArrayPoint".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'solarArrayPoint'` |  |  |
| `heading_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `heading_N` | array[float] / `null` | `None` |  |  |
| `target_body` | str / `null` | `None` |  |  |
| `array_axis_B` | array[float] | `[0.0, 1.0, 0.0]` |  |  |
| `array_normal_B` | array[float] / `null` | `None` |  |  |
| `priority` | `heading` / `array` | `'heading'` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `constrainedSlew`
A planned slew around keep-out and keep-in zones: type = "constrainedSlew".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'constrainedSlew'` |  |  |
| `at` | float | `0.0` |  |  |
| `sigma_BN_goal` | array[float] |  | ✅ |  |
| `omega_BN_B_goal` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `avg_rate_deg_s` | float | `1.0` |  |  |
| `grid` | int | `7` |  |  |
| `cost` | `distance` / `shortest` / `effort` | `'distance'` |  |  |
| `spline` | `interpolate` / `approximate` | `'interpolate'` |  |  |
| `keep_out` | `SlewZone` / `null` | `None` |  |  |
| `keep_in` | `SlewZone` / `null` | `None` |  |  |

### `[spacecraft.fsw.modes.guidance.keep_out]`
A celestial body and the boresights its zone constrains.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `body` | str | `'sun'` |  |  |
| `boresights` | array[table] |  | ✅ |  |

### `[[spacecraft.fsw.modes.guidance.keep_out.boresights]]`
A body direction and the half-angle it keeps out of or inside a zone.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `boresight_B` | array[float] |  | ✅ |  |
| `fov_deg` | float |  | ✅ |  |

### `[spacecraft.fsw.modes.guidance.keep_in]`
A celestial body and the boresights its zone constrains.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `body` | str | `'sun'` |  |  |
| `boresights` | array[table] |  | ✅ |  |

### `[[spacecraft.fsw.modes.guidance.keep_in.boresights]]`
A body direction and the half-angle it keeps out of or inside a zone.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `boresight_B` | array[float] |  | ✅ |  |
| `fov_deg` | float |  | ✅ |  |

### `[spacecraft.fsw.modes.guidance]` — `spacecraftPointing`
Point a body axis at another vehicle: type = "spacecraftPointing".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'spacecraftPointing'` |  |  |
| `target` | str |  | ✅ |  |
| `alignment_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |

### `[spacecraft.fsw.modes.guidance]` — `hillToAttRef`
Attitude from the state relative to a chief: type = "hillToAttRef".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'hillToAttRef'` |  |  |
| `chief` | str |  | ✅ |  |
| `gain` | array[array[float]] |  | ✅ |  |
| `sigma_R0N` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `mrp_limit` | float | `0.2` |  |  |

### `[spacecraft.fsw.deadband]`
[spacecraft.fsw.deadband]: pointing deadband with hysteresis.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `inner_att_deg` | float |  | ✅ | inner attitude bound [deg] |
| `outer_att_deg` | float |  | ✅ | outer attitude bound [deg] |
| `inner_rate_dps` | float |  | ✅ | inner rate bound [deg/s] |
| `outer_rate_dps` | float |  | ✅ | outer rate bound [deg/s] |

### `[spacecraft.fsw.small_body_nav]`
Relative navigation near a small body: [spacecraft.fsw.small_body_nav].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `smallBodyNavEKF` / `smallBodyNavUKF` | `'smallBodyNavEKF'` |  |  |
| `body` | str |  | ✅ |  |
| `position_sigma_m` | float | `10.0` |  |  |
| `velocity_sigma` | float | `0.01` |  |  |
| `attitude_sigma_deg` | float | `1.0` |  |  |
| `rate_sigma_dps` | float | `0.1` |  |  |
| `process_noise` | array[float] / `null` | `None` |  |  |
| `initial_variance` | float | `0.1` |  |  |

### `[spacecraft.fsw.thruster_platform]`
[spacecraft.fsw.thruster_platform]: aim a gimballed thruster.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `thruster` | str |  | ✅ |  |
| `sigma_MB` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `r_BM_M` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `r_FM_F` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `max_angles_deg` | array[float] |  |  |  |
| `k` | float | `0.0` |  |  |
| `ki` | float | `0.0` |  |  |
| `fire` | bool | `True` |  |  |
| `cm_estimation` | `CmEstimationConfig` / `null` | `None` |  |  |
| `motors` | `PlatformMotors` / `null` | `None` |  |  |

### `[spacecraft.fsw.thruster_platform.cm_estimation]`
thrustCMEstimation for a thruster platform.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `initial_cm_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `initial_sigma_m` | float | `0.05` |  |  |
| `noise_sigma` | float | `1e-05` |  |  |
| `attitude_tolerance` | float | `1e-06` |  |  |

### `[spacecraft.fsw.thruster_platform.motors]`
PID motors that drive a thruster platform's axes, through torqueScheduler.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `kp` | float |  | ✅ |  |
| `kd` | float | `0.0` |  |  |
| `ki` | float | `0.0` |  |  |
| `schedule` | `both` / `first` / `second` | `'both'` |  |  |
| `switch_s` | float | `0.0` |  |  |

### `[spacecraft.fsw.ephemeris_nav]`
The position from an uploaded ephemeris: [spacecraft.fsw.ephemeris_nav].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model` | `chebyshev` / `elements` | `'chebyshev'` |  |  |
| `records` | int | `4` |  |  |
| `coefficients` | int | `12` |  |  |
| `span_s` | float / `null` | `None` |  |  |

### `[spacecraft.fsw.dv_accumulation]`
Integrate an IMU's accelerations into Δv: [spacecraft.fsw.dv_accumulation].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `imu` | str | `'imu'` |  |  |

### `[spacecraft.fsw.opnav]`
Optical navigation on one of the vehicle's cameras: [spacecraft.fsw.opnav].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `camera` | int |  | ✅ |  |
| `target` | str |  | ✅ |  |
| `processing` | `type` ∈ {`centerRadiusCNN`, `houghCircles`, `limbFinding`} |  |  |  |
| `fault_detection` | `FaultDetectionConfig` / `null` | `None` |  |  |
| `filter` | `OpNavFilterConfig` / `null` | `None` |  |  |

### `[spacecraft.fsw.opnav.processing]` — `houghCircles`
Find the body as a circle: type = "houghCircles" (OpenCV Hough).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'houghCircles'` |  |  |
| `canny_threshold` | int | `200` |  |  |
| `vote_threshold` | int | `25` |  |  |
| `min_radius_px` | int | `20` |  |  |
| `max_radius_px` | int | `0` |  |  |
| `min_distance_px` | int | `50` |  |  |
| `blur_px` | int | `9` |  |  |
| `noise_scale` | float | `1.0` |  |  |

### `[spacecraft.fsw.opnav.processing]` — `limbFinding`
Find the body's limb points: type = "limbFinding" (OpenCV Canny).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'limbFinding'` |  |  |
| `canny_low` | int | `50` |  |  |
| `canny_high` | int | `100` |  |  |
| `blur_px` | int | `5` |  |  |
| `min_points` | int | `0` |  |  |
| `noise_scale` | float | `1.0` |  |  |

### `[spacecraft.fsw.opnav.processing]` — `centerRadiusCNN`
Find the body's centre and radius with a network: type = "centerRadiusCNN".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'centerRadiusCNN'` |  |  |
| `network` | str |  | ✅ |  |
| `pixel_noise` | array[table] | `[5.0, 5.0, 5.0]` |  |  |

### `[spacecraft.fsw.opnav.fault_detection]`
Check one measurement against a second: faultDetection.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `processing` | `type` ∈ {`centerRadiusCNN`, `houghCircles`, `limbFinding`} |  | ✅ |  |
| `sigma` | float | `0.3` |  |  |
| `mode` | `merge` / `check` / `strict` | `'check'` |  |  |

### `[spacecraft.fsw.opnav.fault_detection.processing]` — `houghCircles`
Find the body as a circle: type = "houghCircles" (OpenCV Hough).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'houghCircles'` |  |  |
| `canny_threshold` | int | `200` |  |  |
| `vote_threshold` | int | `25` |  |  |
| `min_radius_px` | int | `20` |  |  |
| `max_radius_px` | int | `0` |  |  |
| `min_distance_px` | int | `50` |  |  |
| `blur_px` | int | `9` |  |  |
| `noise_scale` | float | `1.0` |  |  |

### `[spacecraft.fsw.opnav.fault_detection.processing]` — `limbFinding`
Find the body's limb points: type = "limbFinding" (OpenCV Canny).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'limbFinding'` |  |  |
| `canny_low` | int | `50` |  |  |
| `canny_high` | int | `100` |  |  |
| `blur_px` | int | `5` |  |  |
| `min_points` | int | `0` |  |  |
| `noise_scale` | float | `1.0` |  |  |

### `[spacecraft.fsw.opnav.fault_detection.processing]` — `centerRadiusCNN`
Find the body's centre and radius with a network: type = "centerRadiusCNN".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'centerRadiusCNN'` |  |  |
| `network` | str |  | ✅ |  |
| `pixel_noise` | array[table] | `[5.0, 5.0, 5.0]` |  |  |

### `[spacecraft.fsw.opnav.filter]`
Orbit determination from the measurements with relativeODuKF.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'relativeODuKF'` |  |  |
| `position_sigma_m` | float | `1000.0` |  |  |
| `velocity_sigma_mps` | float | `141.0` |  |  |
| `noise_scale` | float | `7.5` |  |  |
| `initial_error_m` | array[table] | `[0.0, 0.0, 0.0]` |  |  |

### `[spacecraft.fsw.torque_filter]`
Low-pass filter on the commanded torque: [spacecraft.fsw.torque_filter].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `cutoff_hz` | float |  | ✅ | cut-off frequency [Hz] |

### `[spacecraft.environment]`
[environment]: environment models applied to every vehicle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `magnetic_field` | `MagneticFieldConfig` / `null` | `None` |  |  |
| `atmosphere` | `AtmosphereConfig` / `null` | `None` |  |  |
| `eclipse` | `EclipseConfig` / `null` | `None` |  |  |
| `solar_flux` | `SolarFluxConfig` / `null` | `None` |  |  |
| `earth_radiation` | `EarthRadiationConfig` / `null` | `None` |  |  |
| `albedo` | `AlbedoConfig` / `null` | `None` |  |  |

### `[spacecraft.environment.magnetic_field]`
Planetary magnetic field: [environment.magnetic_field].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `centered_dipole` / `wmm` | `'centered_dipole'` |  |  |

### `[spacecraft.environment.atmosphere]`
Planetary atmosphere: [environment.atmosphere].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `exponential` / `msis` / `tabular` | `'exponential'` |  |  |
| `ap` | float | `4.0` |  | Ap index, every MSIS Ap input |
| `f107` | float | `150.0` |  | F10.7 flux, mean and previous day (MSIS) |
| `space_weather_file` | str / `null` | `None` |  |  |
| `table` | str / `null` | `None` |  |  |
| `altitude_m` | array[float] / `null` | `None` |  |  |
| `density` | array[float] / `null` | `None` |  |  |
| `temperature_K` | array[float] / `null` | `None` |  |  |
| `wind` | `none` / `corotating` | `'none'` |  |  |
| `midpoint` | bool | `False` |  |  |
| `oblate` | bool | `False` |  |  |
| `solar_time` | `mean` / `apparent` | `'mean'` |  |  |
| `ap_history` | bool | `False` |  |  |

### `[spacecraft.environment.eclipse]`
Planet shadow model: [environment.eclipse].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | str | `'penumbra'` |  |  |

### `[spacecraft.environment.earth_radiation]`
Earth albedo and infrared at the vehicle: [environment.earth_radiation].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `albedo` | float / `null` | `None` |  |  |
| `ir_flux` | float / `null` | `None` |  |  |

### `[spacecraft.environment.albedo]`
Planet albedo seen by the coarse sun sensors: [environment.albedo].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `type` | `average` / `map` | `'average'` |  |  |
| `average` | float / `null` | `None` |  |  |
| `map` | str / `null` | `None` |  |  |

### `[spacecraft.charging]`
Electric charge of a vehicle: [spacecraft.charging].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `spheres` | array[table] |  | ✅ |  |
| `potential` | `fixed` / `equilibrium` / `dynamic` | `'fixed'` |  |  |
| `voltage` | float / `null` | `None` |  |  |
| `sunlit_area` | float / `null` | `None` |  |  |
| `surface_area` | float / `null` | `None` |  |  |
| `capacitance_F` | float | `1e-09` |  |  |
| `beam` | `ElectronBeamConfig` / `null` | `None` |  |  |
| `estimate` | `VoltEstimateConfig` / `null` | `None` |  |  |

### `[[spacecraft.charging.spheres]]`
One sphere of a vehicle's multi-sphere charge model.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `radius` | float |  | ✅ | Sphere radius [m] |
| `position_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[spacecraft.charging.beam]`
An electron beam from this vehicle onto the other charged vehicle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `energy_eV` | float |  | ✅ |  |
| `current_A` | float |  | ✅ |  |
| `alpha` | float | `1.0` |  |  |

### `[spacecraft.charging.estimate]`
simpleVoltEstimator: a measured potential that wanders about the truth.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `sigma_v` | float |  | ✅ |  |
| `bound_v` | float |  | ✅ |  |

### `[spacecraft.surface]`
The vehicle's surface: [spacecraft.surface].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `facets` | array[table] |  | ✅ |  |

### `[[spacecraft.surface.facets]]`
One flat facet of a vehicle's surface, for its exposed areas.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `area` | float |  | ✅ |  |
| `normal_B` | array[float] |  | ✅ |  |
| `location_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `body` | str / `null` | `None` |  |  |
| `axis_B` | array[float] / `null` | `None` |  |  |
| `hinge_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `diffuse_coeff` | float | `0.2` |  |  |
| `specular_coeff` | float | `0.5` |  |  |

### `[[spacecraft.boresights]]`
Where a body-fixed axis points: [[spacecraft.boresights]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `boresight_B` | array[float] |  | ✅ |  |
| `body` | str / `null` | `None` |  |  |
| `heading_N` | array[float] / `null` | `None` |  |  |

### `[spacecraft.hull]`
The spheres a vehicle's outer shape fits inside.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `spheres` | array[table] |  | ✅ |  |

### `[[spacecraft.hull.spheres]]`
One sphere of a hull.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `radius` | float |  | ✅ | [m] |
| `position_B` | array[float] |  |  |  |

### `[spacecraft.data]`
Onboard data: [spacecraft.data].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `capacity_bits` | float |  | ✅ | storage capacity [bit] |
| `initial_bits` | float | `0.0` |  | data held at t=0 [bit] |
| `initial_name` | str | `'stored'` |  |  |
| `partitions` | array[str] |  |  |  |
| `instrument` | array[table] |  |  |  |
| `transmitter` | array[table] |  |  |  |

### `[[spacecraft.data.instrument]]`
One instrument: [[spacecraft.data.instrument]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `on` | bool | `True` |  |  |
| `windows` | array[table] |  |  |  |
| `power_w` | float / `null` | `None` |  | draw while on [W] |
| `type` | `simple` / `mapping` | `'simple'` |  |  |
| `rate_bps` | float |  | ✅ | data rate [bit/s] |
| `data_name` | str / `null` | `None` |  |  |
| `pointing` | `PointingGate` / `null` | `None` |  |  |

### `[[spacecraft.data.instrument.windows]]`
A span of the run [s].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `start` | float |  | ✅ |  |
| `stop` | float |  | ✅ |  |

### `[spacecraft.data.instrument.pointing]`
Runs a simple instrument only while it points at target.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `target` | str |  | ✅ |  |
| `max_error_deg` | float | `1.0` |  |  |
| `max_rate_deg_s` | float / `null` | `None` |  |  |
| `mode` | `scan` / `capture` | `'scan'` |  |  |
| `hold_s` | float | `0.0` |  |  |
| `at` | float / `null` | `None` |  |  |
| `tolerance_s` | float | `10.0` |  |  |

### `[[spacecraft.data.transmitter]]`
One transmitter: [[spacecraft.data.transmitter]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `on` | bool | `True` |  |  |
| `windows` | array[table] |  |  |  |
| `power_w` | float / `null` | `None` |  | draw while on [W] |
| `rate_bps` | float |  | ✅ | data rate [bit/s] |
| `packet_bits` | float | `8.0` |  | packet size [bit] |
| `buffers` | int | `1` |  |  |
| `stations` | array[str] |  |  |  |

### `[[spacecraft.data.transmitter.windows]]`
A span of the run [s].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `start` | float |  | ✅ |  |
| `stop` | float |  | ✅ |  |

### `[[spacecraft.maneuvers]]` — `lambert`
A transfer to a point by a set time: type = "lambert".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `execution` | `impulsive` / `thrusters` | `'impulsive'` |  |  |
| `thrusters` | array[str] |  |  |  |
| `slew_s` | float | `120.0` |  |  |
| `type` | str | `'lambert'` |  |  |
| `name` | str |  | ✅ |  |
| `at` | float |  | ✅ | first burn time [s] |
| `arrive` | float |  | ✅ | arrival time [s] |
| `target_N` | array[float] |  | ✅ |  |
| `revolutions` | int | `0` |  |  |
| `solver` | `izzo` / `gooding` | `'izzo'` |  |  |
| `direction` | `prograde` / `retrograde` | `'prograde'` |  |  |
| `max_miss_m` | float | `1000.0` |  |  |
| `min_radius_m` | float / `null` | `None` |  |  |
| `position_sigma_m` | float | `1.0` |  |  |
| `velocity_sigma` | float | `0.01` |  |  |
| `dv_sigma` | float | `0.01` |  |  |
| `dv_tolerance` | float | `1.0` |  |  |
| `arrival_velocity_N` | array[float] / `null` | `None` |  |  |
| `arrival_velocity_S` | array[float] / `null` | `None` |  |  |

### `[[spacecraft.maneuvers]]` — `impulse`
A set velocity change at a set time: type = "impulse".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `execution` | `impulsive` / `thrusters` | `'impulsive'` |  |  |
| `thrusters` | array[str] |  |  |  |
| `slew_s` | float | `120.0` |  |  |
| `type` | str | `'impulse'` |  |  |
| `name` | str |  | ✅ |  |
| `at` | float |  | ✅ | burn time [s] |
| `dv` | array[float] |  | ✅ |  |
| `frame` | `inertial` / `hill` / `body` | `'inertial'` |  |  |

### `[spacecraft.power]`
[spacecraft.power]: the electrical system of one vehicle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `battery` | `BatteryConfig` | `{"params": {}, "capacity_ws": 36000.0, "initial_fraction": 0.8}` |  |  |
| `array` | `ArrayConfig` | `{"params": {}, "nHat_B": [0.0, 0.0, 1.0], "area_m2": 4.0, "efficiency": 0.28}` |  |  |
| `loads` | `LoadsConfig` | `{"housekeeping_w": 12.0, "wheels": true, "wheel_base_w": 5.0, "wheel_efficiency": 0.5, "devices": [], "antennas": false, "antenna_base_w": 0.0, "modules": []}` |  |  |
| `monitor` | `PowerMonitorConfig` / `null` | `None` |  |  |

### `[spacecraft.power.battery]`
The storage side: [spacecraft.power.battery].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `capacity_ws` | float | `36000.0` |  | capacity [J] |
| `initial_fraction` | float | `0.8` |  | level at t=0 [-] |

### `[spacecraft.power.array]`
One body-mounted panel: [spacecraft.power.array].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `nHat_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `area_m2` | float | `4.0` |  | panel area [m^2] |
| `efficiency` | float | `0.28` |  | conversion efficiency [-] |

### `[spacecraft.power.loads]`
Electrical loads: [spacecraft.power.loads].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `housekeeping_w` | float | `12.0` |  | constant bus load [W] |
| `wheels` | bool | `True` |  |  |
| `wheel_base_w` | float | `5.0` |  | per-wheel baseline [W] |
| `wheel_efficiency` | float | `0.5` |  | elec<->mech [-] |
| `devices` | array[table] |  |  |  |
| `antennas` | bool | `False` |  |  |
| `antenna_base_w` | float | `0.0` |  | per-antenna base [W] |
| `modules` | array[str] |  |  | modules that draw |

### `[[spacecraft.power.loads.devices]]`
One named constant load: [[spacecraft.power.loads.devices]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `power_w` | float |  | ✅ | draw while on [W] |

### `[spacecraft.power.monitor]`
Independent energy accumulator over the bus: [spacecraft.power.monitor].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str | `'powerMonitor'` |  |  |
| `initial_charge_J` | float | `0.0` |  | storedCharge_Init [J] |

### `[spacecraft.thermal]`
[spacecraft.thermal]: thermal nodes and the gauges that read them.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `sensors` | array[table] |  |  |  |
| `motors` | array[table] |  |  |  |
| `gauges` | array[table] |  |  |  |

### `[[spacecraft.thermal.sensors]]`
A body-mounted thermal node: [[spacecraft.thermal.sensors]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `initial_temperature_C` | float | `20.0` |  | T_0 [deg C] |
| `mass_kg` | float | `0.5` |  | sensorMass [kg] |
| `specific_heat` | float | `900.0` |  | sensorSpecificHeat [J/kg/K] |
| `area_m2` | float | `0.04` |  | sensorArea [m^2] |
| `emissivity` | float | `0.9` |  | sensorEmissivity [-] |
| `absorptivity` | float | `0.4` |  | sensorAbsorptivity [-] |
| `normal_B` | array[float] | `[1.0, 0.0, 0.0]` |  |  |
| `dissipated_power_W` | float | `0.0` |  | sensorPowerDraw [W] |

### `[[spacecraft.thermal.motors]]`
One wheel's motor heat: [[spacecraft.thermal.motors]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `wheel` | str |  | ✅ |  |
| `ambient_temperature_C` | float | `20.0` |  | ambientTemperature [deg C] |
| `ambient_thermal_resistance_C_per_W` | float | `8.0` |  | ambientThermalResistance [deg C/W] |
| `heat_capacity_J_per_C` | float | `20.0` |  | motorHeatCapacity [J/deg C] |
| `efficiency` | float | `0.75` |  | efficiency [-] |
| `initial_temperature_C` | float | `20.0` |  | currentTemperature [deg C] |

### `[[spacecraft.thermal.gauges]]`
A thermometer reporting one node: [[spacecraft.thermal.gauges]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `reads` | str |  | ✅ |  |
| `noise_sigma_C` | float / `null` | `None` |  | senNoiseStd [deg C] |
| `correlation_time_s` | float / `null` | `None` |  |  |
| `bias_C` | float | `0.0` |  | senBias [deg C] |
| `walk_limit_C` | float / `null` | `None` |  | walkBounds [deg C] |
| `fault_state` | str | `'nominal'` |  |  |
| `stuck_value_C` | float / `null` | `None` |  |  |
| `spike_probability` | float / `null` | `None` |  |  |
| `spike_amount` | float / `null` | `None` |  |  |
| `rng_seed` | int / `null` | `None` |  |  |

### `[spacecraft.logging]`
Per-message recorder switches: [spacecraft.logging].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `state` | `RecorderConfig` |  |  |  |
| `control_torque` | `RecorderConfig` |  |  |  |
| `rw_speeds` | `RecorderConfig` / `null` | `None` |  |  |

### `[spacecraft.logging.state]`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[spacecraft.logging.control_torque]`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[spacecraft.logging.rw_speeds]`
Recorder settings for a single message stream.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `True` |  |  |
| `sample_time` | float / `null` | `None` |  | Recording sample period [s] (auto if unset) |

### `[spacecraft.viz]`
Per-vehicle scene appearance hints: [spacecraft.viz].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `model_key` | str / `null` | `None` |  |  |

### `[spacecraft.ground_mapping]`
Which ground points an instrument sees: [spacecraft.ground_mapping].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `points` | array[table] |  |  |  |
| `grid` | `MappingGrid` / `null` | `None` |  |  |
| `boresight_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `half_angle_deg` | float | `10.0` |  |  |
| `position_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `min_elevation` | float | `10.0` |  | Min elevation of the vehicle [deg] |
| `max_range` | float / `null` | `None` |  | Max slant range [m] |

### `[[spacecraft.ground_mapping.points]]`
A point on the central body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `lat` | float |  | ✅ | Latitude [deg] |
| `long` | float |  | ✅ | East longitude [deg] |
| `elevation` | float | `0.0` |  | Elevation [m] |

### `[spacecraft.ground_mapping.grid]`
A latitude/longitude grid of points, both ends included.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `lat` | array[float] |  | ✅ |  |
| `long` | array[float] |  | ✅ |  |
| `step_deg` | float |  | ✅ |  |

### `[[spacecraft.vehicle_access]]`
Line of sight to other vehicles: [[spacecraft.vehicle_access]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str | `'access'` |  |  |
| `vehicles` | array[str] |  | ✅ |  |
| `position_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `boresight_B` | array[float] / `null` | `None` |  |  |
| `half_angle_deg` | float / `null` | `None` |  |  |
| `max_range` | float / `null` | `None` |  | Max range [m] |
| `sun_half_angle_deg` | float / `null` | `None` |  |  |
| `min_illumination` | float / `null` | `None` |  |  |
| `max_view_angle_deg` | float / `null` | `None` |  |  |
| `avoid_glare` | bool | `False` |  |  |
| `glare_threshold` | float | `0.95` |  |  |

### `[[spacecraft.link]]`
One [[spacecraft.link]]: this spacecraft's link to a ground station.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `station` | str |  | ✅ | [[ground_station]] name |
| `min_cnr_db` | float / `null` | `None` |  | Minimum carrier-to-noise ratio [dB] |
| `rate_steps` | array[table] |  |  |  |
| `antenna` | `AntennaConfig` |  |  |  |
| `pointing_loss` | bool | `False` |  |  |
| `atmos_att` | bool | `False` |  |  |

### `[[spacecraft.link.rate_steps]]`
A downlink data rate, in force while the margin is at least min_margin_db.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `min_margin_db` | float |  | ✅ | Lowest CNR margin over min_cnr_db [dB] |
| `bit_rate` | float |  | ✅ | Downlink data rate [bit/s] |

### `[spacecraft.link.antenna]`
One RF antenna end of a link (simpleAntenna.SimpleAntenna).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `frequency` | float | `8400000000.0` |  | Center frequency [Hz] |
| `bandwidth` | float | `20000000.0` |  | Bandwidth [Hz] |
| `directivity_db` | float | `20.0` |  | Directivity [dB]; the module needs > 9 |
| `hpbw_ratio` | float | `1.0` |  | HPBW ratio k |
| `tx_power` | float | `100.0` |  | Transmit power [W] |
| `radial_efficiency` | float | `0.95` |  |  |
| `noise_temperature_K` | float | `290.0` |  | T_E [K] |
| `position_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `orientation_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `ambient_temperature_K` | float / `null` | `None` |  | T_Ambient [K] |

### `[[spacecraft.modules]]`
One Basilisk module instance.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `module` | str |  | ✅ |  |
| `name` | str |  | ✅ |  |
| `task` | `dynamics` / `fsw` | `'dynamics'` |  |  |
| `priority` | int | `-1` |  |  |
| `settings` | table |  |  |  |
| `inputs` | table |  |  |  |
| `outputs` | table |  |  |  |
| `record` | array[str] |  |  |  |

## `[[ground_station]]`
One ground station: [[ground_station]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ | Unique station name |
| `lat` | float |  | ✅ | Latitude [deg] |
| `long` | float |  | ✅ | East longitude [deg] |
| `elevation` | float | `0.0` |  | Elevation [m] |
| `min_elevation` | float | `0.0` |  | Min access elevation [deg] |
| `antenna` | `AntennaConfig` / `null` | `None` |  |  |
| `optical` | `OpticalConfig` / `null` | `None` |  |  |
| `telescope` | `TelescopeConfig` / `null` | `None` |  |  |

### `[ground_station.antenna]`
One RF antenna end of a link (simpleAntenna.SimpleAntenna).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `frequency` | float | `8400000000.0` |  | Center frequency [Hz] |
| `bandwidth` | float | `20000000.0` |  | Bandwidth [Hz] |
| `directivity_db` | float | `20.0` |  | Directivity [dB]; the module needs > 9 |
| `hpbw_ratio` | float | `1.0` |  | HPBW ratio k |
| `tx_power` | float | `100.0` |  | Transmit power [W] |
| `radial_efficiency` | float | `0.95` |  |  |
| `noise_temperature_K` | float | `290.0` |  | T_E [K] |
| `position_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `orientation_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `ambient_temperature_K` | float / `null` | `None` |  | T_Ambient [K] |

### `[ground_station.optical]`
When a station can see a vehicle in sunlight: [ground_station.optical].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `max_sun_elevation_deg` | float | `-12.0` |  |  |
| `min_sun_separation_deg` | float | `30.0` |  |  |
| `min_illumination` | float | `0.99` |  |  |

### `[ground_station.telescope]`
A mount that tracks one vehicle: [ground_station.telescope].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `target` | str |  | ✅ |  |
| `max_rate_deg_s` | array[float] | `[5.0, 5.0]` |  |  |
| `gain` | array[float] | `[0.5, 0.5]` |  |  |
| `initial_deg` | array[float] | `[0.0, 0.0]` |  |  |
| `azimuth_limits_deg` | array[float] | `[-180.0, 180.0]` |  |  |
| `elevation_limits_deg` | array[float] | `[0.0, 90.0]` |  |  |

## `[[strip]]`
An imaging strip: [[strip]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `start` | `SurfacePoint` |  | ✅ |  |
| `end` | `SurfacePoint` |  | ✅ |  |
| `speed` | float | `3000.0` |  | Target ground speed [m/s] |
| `lead_time` | float | `0.0` |  | Lead before start [s] |
| `min_elevation` | float | `10.0` |  | Min access elevation [deg] |
| `max_range` | float / `null` | `None` |  | Max slant range [m] |

### `[strip.start]`
A point on the central body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `lat` | float |  | ✅ | Latitude [deg] |
| `long` | float |  | ✅ | East longitude [deg] |
| `elevation` | float | `0.0` |  | Elevation [m] |

### `[strip.end]`
A point on the central body.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `lat` | float |  | ✅ | Latitude [deg] |
| `long` | float |  | ✅ | East longitude [deg] |
| `elevation` | float | `0.0` |  | Elevation [m] |

## `[[comm_links]]` — `crosslink`
Spacecraft-to-spacecraft RF link: type = "crosslink".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'crosslink'` |  |  |
| `name` | str |  | ✅ |  |
| `transmitter` | str |  | ✅ | Transmitting spacecraft name |
| `receiver` | str |  | ✅ | Receiving spacecraft name |
| `tx_antenna` | `AntennaConfig` |  |  |  |
| `rx_antenna` | `AntennaConfig` |  |  |  |

### `[comm_links.tx_antenna]`
One RF antenna end of a link (simpleAntenna.SimpleAntenna).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `frequency` | float | `8400000000.0` |  | Center frequency [Hz] |
| `bandwidth` | float | `20000000.0` |  | Bandwidth [Hz] |
| `directivity_db` | float | `20.0` |  | Directivity [dB]; the module needs > 9 |
| `hpbw_ratio` | float | `1.0` |  | HPBW ratio k |
| `tx_power` | float | `100.0` |  | Transmit power [W] |
| `radial_efficiency` | float | `0.95` |  |  |
| `noise_temperature_K` | float | `290.0` |  | T_E [K] |
| `position_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `orientation_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `ambient_temperature_K` | float / `null` | `None` |  | T_Ambient [K] |

### `[comm_links.rx_antenna]`
One RF antenna end of a link (simpleAntenna.SimpleAntenna).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `frequency` | float | `8400000000.0` |  | Center frequency [Hz] |
| `bandwidth` | float | `20000000.0` |  | Bandwidth [Hz] |
| `directivity_db` | float | `20.0` |  | Directivity [dB]; the module needs > 9 |
| `hpbw_ratio` | float | `1.0` |  | HPBW ratio k |
| `tx_power` | float | `100.0` |  | Transmit power [W] |
| `radial_efficiency` | float | `0.95` |  |  |
| `noise_temperature_K` | float | `290.0` |  | T_E [K] |
| `position_B` | array[float] | `[0.0, 0.0, 1.0]` |  |  |
| `orientation_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `ambient_temperature_K` | float / `null` | `None` |  | T_Ambient [K] |

## `[[formations]]`
[[formations]]: a named vehicle group with relative states.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `members` | array[str] |  | ✅ |  |
| `relative_to` | str / `null` | `None` |  |  |
| `barycenter` | bool | `True` |  |  |
| `averaging` | `cartesian` / `classical` / `equinoctial_prograde` / `equinoctial_retrograde` | `'cartesian'` |  |  |

## `[[constraints]]`
[[constraints]]: a stiff joint holding two spacecraft together.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `params` | table | `{}` |  |  |
| `name` | str |  | ✅ |  |
| `parent` | str |  | ✅ |  |
| `child` | str |  | ✅ |  |
| `parent_point_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `child_point_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `offset_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `sigma_child_parent` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `alpha` | float | `100.0` |  | Stiffness tuning [1/s] |
| `beta` | float | `1000.0` |  | Damping tuning [1/s] |
| `docked` | bool | `True` |  |  |
| `capture` | `CaptureConfig` / `null` | `None` |  |  |
| `release_at_s` | float / `null` | `None` |  | Release time [s] |
| `abs_tol` | float / `null` | `None` |  | RKF45 absolute tolerance |
| `rel_tol` | float / `null` | `None` |  | RKF45 relative tolerance |

### `[constraints.capture]`
[constraints.capture]: when an open joint closes.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `distance_m` | float | `0.05` |  | Port distance [m] |
| `angle_deg` | float | `2.0` |  | Relative attitude error [deg] |
| `speed_mps` | float | `0.05` |  | Port relative speed [m/s] |
| `rate_degps` | float | `0.5` |  | Relative rate [deg/s] |

## `[logging]`
[logging]: recording defaults and data export.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `directory` | str / `null` | `None` |  |  |
| `format` | `csv` / `parquet` / `npz` | `'csv'` |  |  |
| `default_num_points` | int | `1000` |  |  |

## `[visualization]`
[visualization]: stream the scene to a renderer, live or recorded.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `enabled` | bool | `False` |  |  |
| `live_stream` | bool | `False` |  |  |
| `broadcast_stream` | bool | `False` |  |  |
| `save_file` | str / `null` | `None` |  |  |
| `no_display` | bool | `False` |  |  |
| `startup_timeout_s` | float / `null` | `None` |  |  |
| `frame_timeout_s` | float / `null` | `None` |  |  |
| `save_camera_images` | bool | `False` |  |  |

## `[[camera]]`
[[camera]]: a camera whose images the renderer produces.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `parent` | str |  | ✅ | Spacecraft name, or scene.body for a body of a [[mujoco]] scene |
| `camera_id` | int | `1` |  |  |
| `render_rate` | float | `2.0` |  | Seconds per rendered frame |
| `sigma_CB` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `camera_pos_B` | array[table] | `[0.0, 0.0, 0.0]` |  |  |
| `resolution` | array[table] | `[512, 512]` |  |  |
| `field_of_view` | float | `0.8726646259971648` |  |  |
| `sky_box` | `black` / `ESO` / `NASA_SVS` | `'black'` |  | Background behind the scene: black, the ESO Milky Way or the NASA SVS starmap |
| `save_images` | bool | `False` |  |  |
| `save_dir` | str / `null` | `None` |  |  |
| `record_rate` | int | `0` |  | Store every Nth captured frame; 0 stores nothing |
| `record_mode` | `cadence` / `snap` | `'cadence'` |  | Frames to store: every Nth capture ('cadence') or triggered captures only ('snap') |
| `downlink` | bool | `False` |  |  |
| `synthetic_body` | str / `null` | `None` |  |  |

## `[[store]]`
[[store]]: one payload's recorder on one vehicle.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `parent` | str |  | ✅ |  |
| `payload` | str | `'cam'` |  |  |
| `capacity_bytes` | int |  | ✅ | Recorder capacity [bytes] |
| `capacity_files` | int |  | ✅ | Files the store holds before the oldest makes room |

## `[[downlinks]]`
One data downlink from a vehicle: [[downlinks]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `parent` | str |  | ✅ |  |
| `station` | str |  | ✅ |  |
| `bits_available` | float |  | ✅ | queued data at t=0 [bits] |
| `bit_rate_request` | float |  | ✅ | bitRateRequest [bit/s] |
| `packet_size_bits` | float | `256.0` |  | packetSizeBits [bit] |
| `max_retransmissions` | int | `10` |  | attempts per packet |
| `remove_on` | `attempted` / `delivered` | `'attempted'` |  |  |
| `rng_seed` | int / `null` | `None` |  |  |

## `[monte_carlo]`
[monte_carlo]: repeat the scenario with dispersed initial states.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `runs` | int |  | ✅ |  |
| `threads` | int | `1` |  |  |
| `runs_per_worker` | int | `8` |  |  |
| `archive_dir` | str / `null` | `None` |  |  |
| `dispersions` | array[`type` ∈ {`mass`, `omega_BN_B`, `orbit_elements`, `sigma_BN`}] |  |  |  |

### `[[monte_carlo.dispersions]]` — `?`
Randomize the initial orbit: quantity = "orbit_elements".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `quantity` | str | `'orbit_elements'` |  |  |
| `spacecraft` | str |  | ✅ |  |
| `elements` | table |  |  |  |

### `[[monte_carlo.dispersions]]` — `?`
Uniform random Euler-angle MRP: quantity = "sigma_BN".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `quantity` | str | `'sigma_BN'` |  |  |
| `spacecraft` | str |  | ✅ |  |

### `[[monte_carlo.dispersions]]` — `?`
Gaussian initial body rate: quantity = "omega_BN_B".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `quantity` | str | `'omega_BN_B'` |  |  |
| `spacecraft` | str |  | ✅ |  |
| `std` | array[float] |  | ✅ |  |
| `mean` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[[monte_carlo.dispersions]]` — `?`
Uniform hub mass: quantity = "mass".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `quantity` | str | `'mass'` |  |  |
| `spacecraft` | str |  | ✅ |  |
| `range` | array[float] |  | ✅ |  |

## `[[modules]]`
One Basilisk module instance.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `module` | str |  | ✅ |  |
| `name` | str |  | ✅ |  |
| `task` | `dynamics` / `fsw` | `'dynamics'` |  |  |
| `priority` | int | `-1` |  |  |
| `settings` | table |  |  |  |
| `inputs` | table |  |  |  |
| `outputs` | table |  |  |  |
| `record` | array[str] |  |  |  |

## `[[merged_states]]`
One vehicle's attitude on another's orbit: [[merged_states]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `attitude` | str |  | ✅ |  |
| `translation` | str |  | ✅ |  |

## `[[mujoco]]`
One MuJoCo scene: [[mujoco]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `model` | str |  | ✅ |  |
| `integrator` | `rk4` / `rkf45` / `sosra` / `sriw1` | `'rk4'` |  |  |
| `tolerance` | float | `1e-08` |  |  |
| `bodies` | array[table] |  |  |  |
| `joints` | array[table] |  |  |  |
| `actuators` | array[table] |  |  |  |
| `joint_profiles` | array[table] |  |  |  |
| `drag` | array[table] |  |  |  |
| `equalities` | array[table] |  |  |  |
| `dampers` | array[table] |  |  |  |
| `sites` | array[str] |  |  |  |
| `reaction_forces` | bool | `False` |  |  |
| `mass_matrix` | bool | `False` |  |  |
| `attitude_control` | `MujocoAttitudeControl` / `null` | `None` |  |  |
| `orbit_control` | array[table] |  |  |  |
| `joint_array` | `MujocoJointArray` / `null` | `None` |  |  |
| `thruster_arms` | `MujocoThrusterArms` / `null` | `None` |  |  |

### `[[mujoco.bodies]]`
Initial state of a free body: [[mujoco.bodies]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `orbit` | `type` ∈ {`elements`, `omm`, `rv`} |  | ✅ |  |
| `sigma_BN` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `omega_BN_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[mujoco.bodies.orbit]` — `elements`
Orbit given by classical elements: type = "elements".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'elements'` |  |  |
| `elements` | `ClassicalElements` |  |  |  |

### `[mujoco.bodies.orbit.elements]`
Classical Keplerian orbit elements; angles in degrees.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `a` | float | `7000000.0` |  | Semi-major axis [m] |
| `e` | float | `0.0` |  | Eccentricity [-] |
| `i` | float | `0.0` |  | Inclination [deg] |
| `raan` | float | `0.0` |  | RAAN [deg] |
| `omega` | float | `0.0` |  | Argument of perigee [deg] |
| `trueAnomaly` | float | `0.0` |  | True anomaly [deg] |

### `[mujoco.bodies.orbit]` — `rv`
Orbit given by position/velocity: type = "rv".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'rv'` |  |  |
| `rv` | `RVState` |  |  |  |

### `[mujoco.bodies.orbit.rv]`
Direct inertial position/velocity initial state.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `position` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `velocity` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[mujoco.bodies.orbit]` — `omm`
Orbit read from an Orbit Mean-Elements Message: type = "omm".

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `type` | str | `'omm'` |  |  |
| `file` | str |  | ✅ |  |
| `norad_id` | str / `null` | `None` |  |  |
| `object_name` | str / `null` | `None` |  |  |

### `[[mujoco.joints]]`
Initial state of a hinge or slide joint: [[mujoco.joints]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `name` | str |  | ✅ |  |
| `position` | float | `0.0` |  |  |
| `velocity` | float | `0.0` |  |  |
| `stream` | bool | `True` |  |  |

### `[[mujoco.actuators]]`
Input to an actuator of the model over time: [[mujoco.actuators]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `points` | array[array[table]] |  | ✅ |  |
| `min` | float / `null` | `None` |  |  |
| `max` | float / `null` | `None` |  |  |
| `lag` | `ActuatorLag` / `null` | `None` |  |  |

### `[mujoco.actuators.lag]`
Second-order lag between a command and its actuator.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `natural_frequency` | float |  | ✅ |  |
| `damping` | float | `1.0` |  |  |
| `gain` | float | `1.0` |  |  |

### `[[mujoco.joint_profiles]]`
Drive a joint along an angle profile: [[mujoco.joint_profiles]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `joint` | str |  | ✅ |  |
| `points` | array[array[table]] |  | ✅ |  |
| `control` | `pid` / `prescribed` | `'pid'` |  |  |
| `kp` | float | `1.0` |  |  |
| `kd` | float | `1.0` |  |  |
| `ki` | float | `0.0` |  |  |

### `[[mujoco.drag]]`
Cannonball drag on a body: [[mujoco.drag]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `drag_coeff` | float | `2.2` |  |  |
| `area` | float |  | ✅ |  |
| `density_noise` | `additive` / `igbm` / `null` | `None` |  |  |
| `density_sigma` | float | `0.15` |  |  |
| `density_time_constant_s` | float | `108.0` |  |  |
| `drag_coeff_sigma` | float / `null` | `None` |  |  |
| `drag_coeff_time_constant_s` | float | `108.0` |  |  |

### `[[mujoco.equalities]]`
A model equality switched on and off: [[mujoco.equalities]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `name` | str |  | ✅ |  |
| `active` | bool | `False` |  |  |
| `switches` | array[array[table]] |  |  |  |

### `[[mujoco.dampers]]`
Damp a two-hinge gimbal with twoHingeDamper: [[mujoco.dampers]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `phi_body` | str |  | ✅ |  |
| `phi_joint` | str |  | ✅ |  |
| `theta_body` | str |  | ✅ |  |
| `theta_joint` | str |  | ✅ |  |
| `damping` | float |  | ✅ |  |

### `[mujoco.attitude_control]`
Hold a body's attitude: [mujoco.attitude_control].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `inertia` | array[float] |  | ✅ |  |
| `sigma_R0N` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `k` | float | `3.5` |  |  |
| `p` | float | `30.0` |  |  |
| `ki` | float | `-1.0` |  |  |
| `wheels` | array[table] |  |  |  |
| `site` | str / `null` | `None` |  |  |
| `sigma_SB` | array[float] | `[0.0, 0.0, 0.0]` |  |  |

### `[[mujoco.attitude_control.wheels]]`
A reaction wheel of the model: a body spun by a hinge joint.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `joint` | str |  | ✅ |  |
| `axis_B` | array[float] |  | ✅ |  |
| `js` | float |  | ✅ |  |
| `max_torque` | float |  | ✅ |  |

### `[[mujoco.orbit_control]]`
Steer a body's orbit elements with a force: [[mujoco.orbit_control]].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `target` | `ClassicalElements` / `null` | `None` |  |  |
| `relative_to` | str / `null` | `None` |  |  |
| `offsets` | `ElementOffsets` |  |  |  |
| `mean_anomaly_offset` | bool | `True` |  |  |
| `kp` | array[float] |  | ✅ |  |
| `ki` | array[float] |  |  |  |
| `lag` | `ActuatorLag` / `null` | `None` |  |  |

### `[mujoco.orbit_control.target]`
Classical Keplerian orbit elements; angles in degrees.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `a` | float | `7000000.0` |  | Semi-major axis [m] |
| `e` | float | `0.0` |  | Eccentricity [-] |
| `i` | float | `0.0` |  | Inclination [deg] |
| `raan` | float | `0.0` |  | RAAN [deg] |
| `omega` | float | `0.0` |  | Argument of perigee [deg] |
| `trueAnomaly` | float | `0.0` |  | True anomaly [deg] |

### `[mujoco.orbit_control.offsets]`
Differences in classical elements; angles in degrees.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `a` | float | `0.0` |  |  |
| `e` | float | `0.0` |  |  |
| `i` | float | `0.0` |  |  |
| `raan` | float | `0.0` |  |  |
| `omega` | float | `0.0` |  |  |
| `anomaly` | float | `0.0` |  |  |

### `[mujoco.orbit_control.lag]`
Second-order lag between a command and its actuator.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `natural_frequency` | float |  | ✅ |  |
| `damping` | float | `1.0` |  |  |
| `gain` | float | `1.0` |  |  |

### `[mujoco.joint_array]`
Move every hinge of the model together: [mujoco.joint_array].

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `joints` | array[table] |  | ✅ |  |
| `moves` | array[table] |  |  |  |
| `reference` | `JointReference` |  |  |  |
| `stiffness` | float | `1.0` |  |  |
| `damping` | float | `2.0` |  |  |
| `hub_torques` | array[table] |  |  |  |
| `hub_max_torque` | float / `null` | `None` |  |  |

### `[[mujoco.joint_array.joints]]`
A hinge driven by hingedJointArrayMotor.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `joint` | str |  | ✅ |  |
| `actuator` | str / `null` | `None` |  |  |
| `max_torque` | float |  | ✅ |  |

### `[[mujoco.joint_array.moves]]`
Joint targets from a time on.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `at` | float |  | ✅ |  |
| `angles` | array[float] |  | ✅ |  |

### `[mujoco.joint_array.reference]`
How joint targets become a reference (jointArrayRefProfiler).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `profile` | `step` / `linear` / `cubic` / `quintic` / `low_pass` | `'quintic'` |  |  |
| `duration_s` | float | `10.0` |  |  |
| `cutoff_rad_s` | float | `1.0` |  |  |
| `shortest_path` | bool | `False` |  |  |

### `[[mujoco.joint_array.hub_torques]]`
Torque actuators on a free body that carries hinges.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `actuators` | array[str] |  | ✅ |  |

### `[mujoco.thruster_arms]`
Hold a hub at a point with thrusters on jointed arms.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `hub` | str |  | ✅ |  |
| `hub_mass` | float |  | ✅ |  |
| `hub_com_B` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `inertia` | array[float] |  | ✅ |  |
| `relative_to` | str |  | ✅ |  |
| `offset_N` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `sigma_R0N` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `period_s` | float | `10.0` |  |  |
| `k_position` | float |  | ✅ |  |
| `p_position` | float |  | ✅ |  |
| `k_attitude` | float |  | ✅ |  |
| `p_attitude` | float |  | ✅ |  |
| `ki_attitude` | float | `-1.0` |  |  |
| `stiffness` | float |  | ✅ |  |
| `damping` | float |  | ✅ |  |
| `control_weight` | float | `1.0` |  |  |
| `thrust_weight` | float | `1e-06` |  |  |
| `motion_weight` | float / `null` | `None` |  |  |
| `min_fire_time_s` | float / `null` | `None` |  |  |
| `settle_angle` | float | `0.001` |  |  |
| `settle_rate` | float | `0.001` |  |  |
| `reference` | `JointReference` |  |  |  |
| `hub_torques` | array[str] |  | ✅ |  |
| `hub_max_torque` | float / `null` | `None` |  |  |
| `arms` | array[table] |  | ✅ |  |

### `[mujoco.thruster_arms.reference]`
How joint targets become a reference (jointArrayRefProfiler).

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `profile` | `step` / `linear` / `cubic` / `quintic` / `low_pass` | `'quintic'` |  |  |
| `duration_s` | float | `10.0` |  |  |
| `cutoff_rad_s` | float | `1.0` |  |  |
| `shortest_path` | bool | `False` |  |  |

### `[[mujoco.thruster_arms.arms]]`
One serial arm carrying one thruster.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `joints` | array[table] |  | ✅ |  |
| `masses` | array[table] |  | ✅ |  |
| `thruster` | `ArmThruster` |  | ✅ |  |

### `[[mujoco.thruster_arms.arms.joints]]`
A hinge of a thruster arm and where it sits on its parent.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `body` | str |  | ✅ |  |
| `joint` | str |  | ✅ |  |
| `actuator` | str / `null` | `None` |  |  |
| `max_torque` | float |  | ✅ |  |
| `position_P` | array[float] | `[0.0, 0.0, 0.0]` |  |  |
| `axis_P` | array[float] |  | ✅ |  |
| `dcm_C0P` | array[table] | `[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]` |  |  |

### `[[mujoco.thruster_arms.arms.masses]]`
A body of a thruster arm.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `joint` | int |  | ✅ |  |
| `mass` | float |  | ✅ |  |
| `com_P` | array[float] |  | ✅ |  |

### `[mujoco.thruster_arms.arms.thruster]`
The thruster at the end of an arm.

| field | type | default | required | description |
| --- | --- | --- | --- | --- |
| `actuator` | str |  | ✅ |  |
| `force` | float |  | ✅ |  |
| `joint` | int / `null` | `None` |  |  |
| `position_P` | array[float] |  | ✅ |  |
| `direction_P` | array[float] |  | ✅ |  |
