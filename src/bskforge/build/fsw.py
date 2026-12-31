#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""FSW build phase: guidance, estimator, tracking error, control, allocation."""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np
from Basilisk.architecture import bskLogging, messaging, sysModel
from Basilisk.fswAlgorithms import (
    attRefCorrection,
    attTrackingError,
    celestialTwoBodyPoint,
    cssWlsEst,
    dipoleMapping,
    eulerRotation,
    forceTorqueThrForceMapping,
    hillPoint,
    hillStateConverter,
    hillToAttRef,
    inertial3D,
    inertial3DSpin,
    inertialUKF,
    locationPointing,
    lowPassFilterTorqueCommand,
    mrpFeedback,
    mrpPD,
    mrpPDRust,
    mrpRotation,
    mrpSteering,
    mtbFeedforward,
    mtbMomentumManagement,
    mtbMomentumManagementSimple,
    okeefeEKF,
    oneAxisSolarArrayPoint,
    opNavPoint,
    prvSteering,
    rasterManager,
    rateServoFullNonlinear,
    rwMotorTorque,
    rwNullSpace,
    simpleDeadband,
    spacecraftPointing,
    sunlineEKF,
    sunlineEphem,
    sunlineSEKF,
    sunlineSuKF,
    sunlineUKF,
    sunSafePoint,
    tamComm,
    thrFiringRemainder,
    thrFiringRound,
    thrFiringSchmitt,
    thrForceMapping,
    thrMomentumDumping,
    thrMomentumManagement,
    thrustRWDesat,
    torque2Dipole,
    velocityPoint,
    vscmgGimbalRateServo,
    vscmgVelocitySteering,
    waypointReference,
)
from Basilisk.simulation import magnetometer, planetNav, simpleMassProps, simpleNav
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.docking import guide_dock_align
from bskforge.build.environment import MAGNETIC_FIELD
from bskforge.build.ephemeris_nav import build_ephemeris_nav
from bskforge.build.navigation import (
    NAVIGATION_ERRORS_PRIORITY,
    NAVIGATION_PRIORITY,
    NavigatedState,
    NavigationWithErrors,
)
from bskforge.build.opnav import (
    camera_config_msg,
    opnav_measurement_msg,
    opnav_nav_msg,
)
from bskforge.build.registry import apply_params, builder_for
from bskforge.build.slew import build_constrained_slew
from bskforge.errors import BuildError
from bskforge.modes import FswModes, GuidanceMode
from bskforge.schema.fsw import (
    SUN_DIRECTION_ESTIMATORS,
    SUNLINE_FILTERS,
    AllocationConfig,
    CelestialTwoBodyPointGuidance,
    CmgSteeringAllocation,
    ConstrainedSlewGuidance,
    ControlConfig,
    CssWlsEstEstimator,
    DesaturationConfig,
    FswSection,
    HillPointGuidance,
    HillToAttRefGuidance,
    Inertial3DGuidance,
    Inertial3DSpinGuidance,
    InertialUkfEstimator,
    LocationPointingGuidance,
    MomentumManagementConfig,
    MrpRotationReference,
    MtbMomentumManagementMM,
    NavigationErrors,
    OpNavPointGuidance,
    PointingDeadbandConfig,
    RasterLeg,
    SolarArrayPointGuidance,
    SpacecraftPointingGuidance,
    SunlineFilterEstimator,
    SunSafePointGuidance,
    ThrusterTorqueAllocation,
    ThrustRWDesat,
    TorqueFilterConfig,
    VehiclePointGuidance,
    VelocityPointGuidance,
    WaypointReferenceGuidance,
)
from bskforge.schema.world import EphemerisErrors


def build_fsw(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """Assemble the vehicle's flight-software stack and message graph."""
    cfg = bundle.config.fsw
    if cfg is None:
        return
    if cfg.mass_properties == "live":
        _build_live_mass_properties(ctx, bundle)

    needs_nav = any(
        guid.type
        in {"sunSafePoint", "locationPointing", "vehiclePoint", "solarArrayPoint"}
        for guid in cfg.guidances()
    )
    nav_msg = _build_estimator(ctx, bundle, cfg, needs_nav)
    if cfg.estimator is not None and cfg.estimator.type in SUN_DIRECTION_ESTIMATORS:
        # A sun-line estimate has no attitude: it feeds sunSafePoint, and the
        # rates the control chain reads come from a truth simpleNav.
        bundle.fsw["sun_direction"] = nav_msg
        nav = simpleNav.SimpleNav()
        nav.ModelTag = f"{bundle.config.name}_rateNav"
        nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        ctx.add_fsw(nav)
        ctx.register_tag(nav.ModelTag, nav)
        bundle.fsw["estimator"] = nav
        nav_msg = nav.attOutMsg
    modes: list[GuidanceMode] = []
    tracking_error = None
    err_msg = None
    management = cfg.momentum_management
    feeds_forward = (
        management is not None
        and management.type == "mtbMomentumManagementSimple"
        and management.feedforward
        and cfg.control is not None
        and cfg.allocation is not None
    )
    if cfg.modes:
        modes, tracking_error, err_msg = _build_modes(ctx, bundle, cfg, nav_msg)
    else:
        ref_msg, ref_kind = _build_guidance(ctx, bundle, cfg, nav_msg)
        if ref_kind == "guid":
            # guidance modules that emit a tracking error directly
            err_msg = ref_msg
        elif cfg.control is not None:
            ref_msg = _adjust_reference(ctx, bundle, cfg, ref_msg)
            err_msg = _build_tracking_error(ctx, bundle, nav_msg, ref_msg)

    if err_msg is not None:
        bundle.fsw["error_msg"] = err_msg
    if cfg.control is not None:
        if cfg.deadband is not None:
            err_msg = _build_deadband(ctx, bundle, cfg.deadband, err_msg)
        ctrl = _build_control(ctx, bundle, cfg.control, err_msg)
        bundle.fsw["control"] = ctrl
        if cfg.torque_filter is not None:
            # Allocation or the hub takes the filtered torque.
            ctrl = _build_torque_filter(ctx, bundle, cfg.torque_filter, ctrl)
        bundle.fsw["allocated_torque"] = ctrl.cmdTorqueOutMsg
        if cfg.allocation is None:
            # without an allocation the commanded torque acts on the hub directly
            bundle.ext_ft.cmdTorqueInMsg.subscribeTo(ctrl.cmdTorqueOutMsg)
        else:
            if feeds_forward:
                # The feedforward runs ahead of the allocation that reads it.
                _build_momentum_management(ctx, bundle, management)
            _build_allocation(ctx, bundle, cfg.allocation, ctrl, nav_msg, err_msg)
            if feeds_forward:
                _wheel_allocation(bundle, "mtbFeedforward").vehControlInMsg.subscribeTo(
                    bundle.fsw["mtb_feedforward"].vehControlOutMsg
                )
    if modes:
        assert cfg.default_mode is not None  # the schema requires it with modes
        bundle.modes = FswModes(
            bundle.config.name,
            modes,
            cfg.default_mode,
            tracking_error,
            _error_inputs(bundle),
            _vehicle_targets(ctx, bundle, modes),
        )
    if management is not None and not feeds_forward:
        _build_momentum_management(ctx, bundle, management)
    if cfg.desaturation is not None:
        _build_desaturation(ctx, bundle, cfg.desaturation)


def _build_modes(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: FswSection, nav_msg: Any
) -> tuple[list[GuidanceMode], Any, Any]:
    """Build every mode's guidance and the shared tracking error.

    Returns the modes, the tracking-error module (``None`` when no mode emits
    a reference) and the default mode's error message.
    """
    built: list[GuidanceMode] = []
    for mode in cfg.modes:
        handles: dict[str, Any] = {}
        builder = builder_for(_GUIDANCE_BUILDERS, mode.guidance.type, "guidance")
        prefix = f"{bundle.config.name}_{mode.name}"
        module, out_msg, kind = builder(
            ctx, bundle, mode.guidance, nav_msg, prefix, handles
        )
        apply_params(module, mode.guidance.params, f"guidance {module.ModelTag!r}")
        ctx.add_fsw(module)
        ctx.register_tag(module.ModelTag, module)
        built.append(
            GuidanceMode(mode.name, mode.guidance, module, out_msg, kind, handles)
        )
    default = next(mode for mode in built if mode.name == cfg.default_mode)
    first_ref = next((mode for mode in built if mode.kind == "ref"), None)
    tracking_error = None
    err_msg = default.out_msg
    if first_ref is not None:
        start = default if default.kind == "ref" else first_ref
        tracking_msg = _build_tracking_error(ctx, bundle, nav_msg, start.out_msg)
        tracking_error = bundle.fsw["tracking_error"]
        if default.kind == "ref":
            err_msg = tracking_msg
    bundle.fsw["guidance"] = default.module
    return built, tracking_error, err_msg


def _error_inputs(bundle: SpacecraftBundle) -> list[Any]:
    """Return the readers of the tracking error: the deadband or the control law."""
    deadband = bundle.fsw.get("deadband")
    if deadband is not None:
        return [deadband.guidInMsg]
    readers = [bundle.fsw["control"].guidInMsg]
    steering = bundle.fsw.get("steering")
    if steering is not None:
        readers.append(steering.guidInMsg)
    return readers


def _vehicle_targets(
    ctx: SimContext, bundle: SpacecraftBundle, modes: list[GuidanceMode]
) -> dict[str, Any]:
    """Return every other vehicle's translation message when a mode points at one."""
    if not any(mode.config.type == "vehiclePoint" for mode in modes):
        return {}
    return {
        name: ensure_trans_msg(ctx, other)
        for name, other in ctx.bundles.items()
        if name != bundle.config.name
    }


def _build_estimator(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: FswSection, needs_nav: bool = False
) -> Any:
    """Build the navigation/estimator module and return its attitude msg."""
    if cfg.estimator is None:
        if not needs_nav and cfg.control is None:
            return bundle.sc.scStateOutMsg
        # the control chain needs a NavAttMsg; insert a noiseless truth nav
        nav = simpleNav.SimpleNav()
        nav.ModelTag = f"{bundle.config.name}_nav"
        nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        ctx.add_fsw(nav)
        ctx.register_tag(nav.ModelTag, nav)
        bundle.fsw["estimator"] = nav
        return nav.attOutMsg
    est = cfg.estimator
    if est.type == "simpleNav":
        nav = simpleNav.SimpleNav()
        nav.ModelTag = f"{bundle.config.name}_nav"
        nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        apply_params(nav, est.params, f"estimator {nav.ModelTag!r}")
        if est.errors is not None:
            return _build_navigation_errors(ctx, bundle, nav, est.errors)
        ctx.add_fsw(nav)
        ctx.register_tag(nav.ModelTag, nav)
        bundle.fsw["estimator"] = nav
        return nav.attOutMsg
    if est.type == "inertialUKF":
        return _build_inertial_ukf(ctx, bundle, est)
    if est.type == "cssWlsEst":
        return _build_css_estimator(ctx, bundle, est, cssWlsEst.cssWlsEst())
    if isinstance(est, SunlineFilterEstimator):
        module = _SUNLINE_FILTERS[est.type]()
        _configure_sunline_filter(module, est)
        return _build_css_estimator(ctx, bundle, est, module)
    raise BuildError(f"unsupported estimator type {est.type!r}")


def _build_navigation_errors(
    ctx: SimContext, bundle: SpacecraftBundle, nav: Any, errors: NavigationErrors
) -> Any:
    """Put ``errors`` on ``nav``, under its name, and return the attitude message."""
    name = bundle.config.name
    navigation = NavigationWithErrors(nav, errors)
    navigation.ModelTag = nav.ModelTag
    nav.ModelTag = f"{name}_navTruth"
    ctx.add_fsw(nav, priority=NAVIGATION_PRIORITY)
    ctx.add_fsw(navigation, priority=NAVIGATION_ERRORS_PRIORITY)
    for module in (nav, navigation):
        ctx.register_tag(module.ModelTag, module)
    bundle.fsw["estimator"] = navigation
    for sensor in bundle.config.sensors:
        if sensor.type == "relativeNav":
            tag = f"{name}_{sensor.name}"
            ctx.modules_by_tag[tag].navigation = NavigatedState(navigation)
    ctx.add_scenario_recorder(f"{name}.nav_att", navigation.attOutMsg, task=FSW_TASK)
    ctx.add_scenario_recorder(
        f"{name}.nav_trans", navigation.transOutMsg, task=FSW_TASK
    )
    return navigation.attOutMsg


def _build_inertial_ukf(
    ctx: SimContext, bundle: SpacecraftBundle, est: InertialUkfEstimator
) -> Any:
    """Wire the inertial UKF to the vehicle's star trackers and mass props."""
    st_names = est.st_sensors or [
        sensor.name for sensor in bundle.config.sensors if sensor.type == "starTracker"
    ]
    if not st_names:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: inertialUKF needs at least one "
            "starTracker sensor (or list names in st_sensors)"
        )
    ukf = inertialUKF.inertialUKF()
    ukf.ModelTag = f"{bundle.config.name}_ukf"
    bridge = _StSensorToAttBridge()
    bridge.ModelTag = f"{bundle.config.name}_stAtt"
    st_structs = []
    for name in st_names:
        entry = bundle.sensor_msgs.get(name)
        if entry is None:
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: inertialUKF references "
                f"unknown sensor {name!r}"
            )
        att_msg = messaging.STAttMsg()
        bridge.pairs.append((entry[0], att_msg, _sensor_mount(ctx, bundle, name)))
        st_msg = inertialUKF.STMessage()
        st_msg.stInMsg.subscribeTo(att_msg)
        var = est.measurement_noise**2
        st_msg.noise = [
            var if row == col else 0.0 for row in range(3) for col in range(3)
        ]
        st_structs.append(st_msg)
    bridge.att_msgs = [att for _, att, _ in bridge.pairs]
    ukf.STDatasStruct.STMessages = st_structs
    ukf.STDatasStruct.numST = len(st_structs)
    ukf.massPropsInMsg.subscribeTo(bundle.veh_config_msg)
    if bundle.rw is not None:
        ukf.rwParamsInMsg.subscribeTo(bundle.rw.cfg_msg)
        ukf.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
    dummies: list[Any] = [messaging.AccDataMsg()]  # gyro buffer: connected, silent
    dummies[0].write(messaging.AccDataMsgPayload())
    if bundle.rw is not None:
        ukf.rwParamsInMsg.subscribeTo(bundle.rw.cfg_msg)
        ukf.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
    else:
        # the module requires every port connected; zero messages disable them
        dummies += [messaging.RWArrayConfigMsg(), messaging.RWSpeedMsg()]
        dummies[1].write(messaging.RWArrayConfigMsgPayload())
        dummies[2].write(messaging.RWSpeedMsgPayload())
        ukf.rwParamsInMsg.subscribeTo(dummies[1])
        ukf.rwSpeedsInMsg.subscribeTo(dummies[2])
    ukf.gyrBuffInMsg.subscribeTo(dummies[0])
    bundle.fsw["ukf_dummy_msgs"] = dummies
    att_var = est.process_noise_att**2
    rate_var = est.process_noise_rate**2
    ukf.qNoise = _diag_flat_36(att_var, att_var, att_var, rate_var, rate_var, rate_var)
    ukf.covarInit = _diag_flat_36(
        est.covar_init_att,
        est.covar_init_att,
        est.covar_init_att,
        est.covar_init_rate,
        est.covar_init_rate,
        est.covar_init_rate,
    )
    ukf.switchMag = est.switch_mag
    ukf.alpha = est.alpha
    ukf.beta = est.beta
    ukf.kappa = est.kappa
    ukf.stateInit = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    apply_params(ukf, est.params, f"estimator {ukf.ModelTag!r}")
    # the bridge is added before the UKF so it converts first in the FSW task
    ctx.add_fsw(bridge)
    ctx.add_fsw(ukf)
    ctx.register_tag(ukf.ModelTag, ukf)
    bundle.fsw["estimator"] = ukf
    bundle.fsw["st_bridge"] = bridge  # keep the Python model alive
    bundle.estimator_msg = ukf.navStateOutMsg
    return ukf.navStateOutMsg


def _build_css_estimator(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    est: CssWlsEstEstimator | SunlineFilterEstimator,
    module: Any,
) -> Any:
    """Wire a CSS sunline filter (WLS or square-root UKF) to its cluster."""
    cluster = bundle.css_clusters.get(est.cluster)
    if cluster is None:
        known = ", ".join(sorted(bundle.css_clusters)) or "none configured"
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: estimator {est.type!r} needs "
            f"css_constellation {est.cluster!r}; available clusters: {known}"
        )
    constellation, const_msg = cluster
    module.ModelTag = f"{bundle.config.name}_{est.type}"
    module.cssDataInMsg.subscribeTo(constellation.constellationOutMsg)
    module.cssConfigInMsg.subscribeTo(const_msg)
    if isinstance(est, CssWlsEstEstimator) and est.use_weights is not None:
        module.useWeights = est.use_weights
    apply_params(module, est.params, f"estimator {module.ModelTag!r}")
    ctx.add_fsw(module)
    ctx.register_tag(module.ModelTag, module)
    bundle.fsw["estimator"] = module
    bundle.estimator_msg = module.navStateOutMsg
    return module.navStateOutMsg


_SUNLINE_FILTERS = {
    "sunlineSuKF": sunlineSuKF.sunlineSuKF,
    "sunlineUKF": sunlineUKF.sunlineUKF,
    "sunlineEKF": sunlineEKF.sunlineEKF,
    "sunlineSEKF": sunlineSEKF.sunlineSEKF,
    "okeefeEKF": okeefeEKF.okeefeEKF,
}

#: Process sigma of each filter when the scenario sets none.
_SUNLINE_PROCESS_NOISE = {
    "sunlineSuKF": 0.001,
    "sunlineUKF": 0.017,
    "sunlineEKF": 0.001,
    "sunlineSEKF": 0.001,
    "okeefeEKF": 0.1,
}


def _configure_sunline_filter(module: Any, est: SunlineFilterEstimator) -> None:
    """Initial state, covariance and noise of a sun-line filter.

    Sun-direction states start with unit variance and rate-like states with
    small variance; the unscented filters take a diagonal process matrix.
    """
    size = SUNLINE_FILTERS[est.type]
    sigma = est.process_noise or _SUNLINE_PROCESS_NOISE[est.type]
    state = [*est.initial_sunline_B, *[0.0] * (size - 3)]
    rate_var = 0.01 if est.type in {"sunlineSuKF", "sunlineSEKF"} else 0.02
    covar_diag = [1.0, 1.0, 1.0, *[rate_var] * (size - 3)]
    module.qObsVal = est.measurement_noise**2
    module.sensorUseThresh = (
        est.sensor_threshold
        if est.sensor_threshold is not None
        else 5.0 * est.measurement_noise
    )
    if est.type == "sunlineSuKF":
        # The sixth state is the CSS scale factor, starting at one.
        state[5] = 1.0
        covar_diag[5] = 1e-4
        module.stateInit = state
        module.covarInit = _diag_flat(covar_diag)
        module.qNoise = _diag_flat([sigma**2] * 3 + [(sigma / 10) ** 2] * 2 + [1e-12])
    elif est.type == "sunlineUKF":
        module.state = state
        module.covar = _diag_flat(covar_diag)
        module.qNoise = _diag_flat([sigma**2] * 3 + [(sigma / 10) ** 2] * 3)
    else:
        module.state = state
        module.x = [0.0] * size
        module.covar = _diag_flat(covar_diag)
        module.qProcVal = sigma**2
        module.eKFSwitch = est.ekf_switch
        if est.type == "okeefeEKF":
            module.omega = [0.0, 0.0, 0.0]
    if est.type in {"sunlineSuKF", "sunlineUKF"}:
        module.alpha, module.beta, module.kappa = 0.02, 2.0, 0.0


def _diag_flat(diagonal: list[float]) -> list[float]:
    """A square diagonal matrix, flattened row by row."""
    size = len(diagonal)
    flat = [0.0] * (size * size)
    for index, value in enumerate(diagonal):
        flat[index * size + index] = value
    return flat


def _diag_flat_36(*variances: float) -> list[float]:
    """Flatten a 6x6 diagonal covariance (padded to 36 entries)."""
    diag = list(variances) + [0.0] * (6 - len(variances))
    flat = [0.0] * 36
    for index, value in enumerate(diag):
        flat[index * 6 + index] = value
    return flat


def _sensor_mount(ctx: SimContext, bundle: SpacecraftBundle, name: str) -> np.ndarray:
    """Return a star tracker's case-to-body DCM, identity when unmounted."""
    module = ctx.modules_by_tag.get(f"{bundle.config.name}_{name}")
    dcm = getattr(module, "dcm_CB", None)
    if dcm is None:
        return np.eye(3)
    return np.asarray(dcm, dtype=float).reshape(3, 3)


class _StSensorToAttBridge(sysModel.SysModel):
    """Convert star-tracker ``STSensorMsg`` quaternions to ``STAttMsg`` MRPs."""

    def __init__(self) -> None:
        """Initialize the message pair lists."""
        super().__init__()
        self.pairs: list[tuple[Any, Any, np.ndarray]] = []
        self.att_msgs: list[Any] = []

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write a zero attitude so downstream readers are initialized."""
        for _, att_msg, _ in self.pairs:
            att_msg.write(
                messaging.STAttMsgPayload(),
                CurrentSimNanos,
                self.moduleID,
            )

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Convert every sensor measurement to a body-frame MRP."""
        for sensor_msg, att_msg, mount in self.pairs:
            sensed = sensor_msg.read()
            quat = [float(component) for component in sensed.qInrtl2Case]
            if not any(quat):
                continue  # sensor has not written yet; keep the reset value
            c_bn = mount.T @ rbk.EP2C(np.asarray(quat))
            payload = messaging.STAttMsgPayload()
            payload.timeTag = sensed.timeTag
            payload.MRP_BdyInrtl = [float(component) for component in rbk.C2MRP(c_bn)]
            att_msg.write(payload, CurrentSimNanos, self.moduleID)


class _DumpRearm(sysModel.SysModel):
    """Re-arm a ``thrMomentumManagement`` module on a fixed period.

    The module computes delta-H only on ``Reset`` and ``thrMomentumDumping``
    ignores requests stamped at ``t = 0``, so without re-arming nothing fires.
    """

    def __init__(self, desat: Any, period: float) -> None:
        """Store the module to re-arm and the trigger period in seconds."""
        super().__init__()
        self.desat = desat
        self.period_ns = int(period * 1e9)

    def Reset(self, CurrentSimNanos: int) -> None:
        """No state to reset."""

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Re-arm the delta-H evaluation on period multiples past t=0."""
        if CurrentSimNanos and CurrentSimNanos % self.period_ns == 0:
            self.desat.Reset(CurrentSimNanos)


class _ReferenceAttitude(sysModel.SysModel):
    """Publish a fixed attitude for a pointing module to build its frame in."""

    def __init__(self) -> None:
        """Create the destination navigation message."""
        super().__init__()
        self.attMsg = messaging.NavAttMsg()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write an identity attitude so readers start valid."""
        self._write(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Re-write the identity attitude."""
        self._write(CurrentSimNanos)

    def _write(self, CurrentSimNanos: int) -> None:
        """Emit an identity payload stamped with the current time."""
        payload = messaging.NavAttMsgPayload()
        payload.timeTag = CurrentSimNanos
        self.attMsg.write(payload, CurrentSimNanos, self.moduleID)


def pointing_attitude(ctx: SimContext, bundle: SpacecraftBundle) -> Any:
    """Return the fixed attitude message that ``bundle``'s pointing builds on."""
    cached = bundle.fsw.get("pointing_attitude")
    if cached is not None:
        return cached
    source = _ReferenceAttitude()
    source.ModelTag = f"{bundle.config.name}_pointingAttitude"
    ctx.add_fsw(source)
    ctx.register_tag(source.ModelTag, source)
    bundle.fsw["pointing_attitude"] = source.attMsg
    return bundle.fsw["pointing_attitude"]


def ensure_trans_msg(ctx: SimContext, bundle: SpacecraftBundle) -> Any:
    """Return the vehicle's ``NavTransMsg``, adding a truth ``SimpleNav`` if needed."""
    cached = bundle.fsw.get("trans_msg")
    if cached is not None:
        return cached
    fsw = bundle.config.fsw
    if fsw is not None and fsw.opnav is not None and fsw.opnav.filter is not None:
        bundle.fsw["trans_msg"] = opnav_nav_msg(bundle)
        return bundle.fsw["trans_msg"]
    if fsw is not None and fsw.ephemeris_nav is not None:
        bundle.fsw["trans_msg"] = build_ephemeris_nav(ctx, bundle, fsw.ephemeris_nav)
        return bundle.fsw["trans_msg"]
    estimator = bundle.fsw.get("estimator")
    if estimator is not None and hasattr(estimator, "transOutMsg"):
        bundle.fsw["trans_msg"] = estimator.transOutMsg
        return bundle.fsw["trans_msg"]
    nav = simpleNav.SimpleNav()
    nav.ModelTag = f"{bundle.config.name}_navTrans"
    nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    ctx.add_fsw(nav)
    ctx.register_tag(nav.ModelTag, nav)
    bundle.fsw["trans_msg"] = nav.transOutMsg
    return bundle.fsw["trans_msg"]


class _SpiceToEphemeris(sysModel.SysModel):
    """Re-publish a ``SpicePlanetStateMsg`` as an ``EphemerisMsg``.

    The ephemeris-driven guidance modules read ``EphemerisMsg``, while
    ``SpiceInterface`` writes the distinct ``SpicePlanetStateMsg`` type;
    this bridge copies position, velocity and orientation each tick.
    """

    def __init__(self, spice_msg: Any, out_msg: Any) -> None:
        """Store the source message and the ephemeris destination."""
        super().__init__()
        self.spice_msg = spice_msg
        self.out_msg = out_msg

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write a zero-initialized ephemeris so readers start clean."""
        self.out_msg.write(
            messaging.EphemerisMsgPayload(),
            CurrentSimNanos,
            self.moduleID,
        )

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Copy the live SPICE state into the ephemeris message."""
        planet = self.spice_msg.read()
        payload = messaging.EphemerisMsgPayload()
        payload.timeTag = CurrentSimNanos
        payload.r_BdyZero_N = [float(x) for x in planet.PositionVector]
        payload.v_BdyZero_N = [float(x) for x in planet.VelocityVector]
        j2k_to_planet = np.array(planet.J20002Pfix, dtype=float).reshape(3, 3)
        payload.sigma_BN = [float(x) for x in rbk.C2MRP(j2k_to_planet)]
        # [omega~] in the body frame is -dC/dt C^T.
        rate = np.array(planet.J20002Pfix_dot, dtype=float).reshape(3, 3)
        skew = -rate @ j2k_to_planet.T
        payload.omega_BN_B = [float(skew[2, 1]), float(skew[0, 2]), float(skew[1, 0])]
        self.out_msg.write(payload, CurrentSimNanos, self.moduleID)


def _ephem_from(ctx: SimContext, source: Any, key: str) -> Any:
    """Return a cached ``EphemerisMsg`` carrying the same state as ``source``."""
    cache: dict[str, Any] = ctx.__dict__.setdefault("_ephem_msgs", {})
    if key in cache:
        return cache[key]
    out = messaging.EphemerisMsg()
    if "SpicePlanetState" in type(source).__name__:
        bridge = _SpiceToEphemeris(source, out)
        bridge.ModelTag = f"ephem_{key}"
        ctx.add_dyn(bridge)
        ctx.register_tag(bridge.ModelTag, bridge)
    else:
        out.subscribeTo(source)
    body = ctx.config.world.central_body.lower() if key == "central" else key
    errors = next(
        (e for e in ctx.config.world.ephemeris_errors if e.body.lower() == body), None
    )
    if errors is not None:
        noisy = cache.get(f"{body} with errors")
        if noisy is None:
            noisy = cache[f"{body} with errors"] = _with_errors(ctx, out, errors, body)
        out = noisy
    cache[key] = out
    return out


def _with_errors(ctx: SimContext, truth: Any, errors: EphemerisErrors, key: str) -> Any:
    """``truth`` through ``planetNav``, streamed as ``<body>.ephemeris_estimate``."""
    nav = planetNav.PlanetNav()
    nav.ModelTag = f"ephem_{key}_errors"
    sigmas = [errors.position_sigma_m] * 3 + [errors.velocity_sigma_mps] * 3
    bounds = [errors.position_bound_m] * 3 + [errors.velocity_bound_mps] * 3
    nav.PMatrix = np.diag(sigmas + [0.0] * 6).tolist()
    # A zero bound fixes the attitude and rate errors at zero.
    nav.walkBounds = bounds + [0.0] * 6
    nav.ephemerisInMsg.subscribeTo(truth)
    ctx.add_dyn(nav)
    ctx.register_tag(nav.ModelTag, nav)
    ctx.add_scenario_recorder(f"{key}.ephemeris_estimate", nav.ephemerisOutMsg)
    return nav.ephemerisOutMsg


def ephem_for(ctx: SimContext, name: str, purpose: str) -> Any:
    """Return an ``EphemerisMsg`` for body ``name`` (bridging SPICE output)."""
    return _ephem_from(ctx, body_state_msg(ctx, name, purpose), name.lower())


def _central_ephem(ctx: SimContext) -> Any | None:
    """Return the central body's live ephemeris message when SPICE-driven."""
    if ctx.central_body is None:
        return None
    for name, body in ctx.grav_factory.gravBodies.items():
        if body is ctx.central_body:
            return ctx.planet_state_msgs.get(str(name).lower())
    return None


def body_position_msg(ctx: SimContext, name: str) -> Any:
    """A body's ``SpicePlanetStateMsg``; an unplaced central body is at the origin."""
    lowered = name.lower()
    msg = ctx.planet_state_msgs.get(lowered)
    if msg is not None:
        return msg
    if lowered == ctx.config.world.central_body.lower():
        origin = ctx.__dict__.get("_central_origin_msg")
        if origin is None:
            payload = messaging.SpicePlanetStateMsgPayload()
            payload.PlanetName = lowered
            origin = messaging.SpicePlanetStateMsg().write(payload)
            ctx.__dict__["_central_origin_msg"] = origin
        return origin
    return body_state_msg(ctx, name, f"body {name!r}")


def body_state_msg(ctx: SimContext, name: str, purpose: str) -> Any:
    """Return the ephemeris message for ``name``; the Sun's may be ``[world.sun]``."""
    lowered = name.lower()
    msg = ctx.planet_state_msgs.get(lowered)
    if msg is None and lowered == "sun":
        msg = ctx.ensure_sun_msg()
    if msg is None:
        raise BuildError(
            f"{purpose} needs the ephemeris of {name!r}; enable [world.spice] "
            f"and add {name!r} to [[world.gravities]]"
        )
    return msg


class _GroundStateWriter(sysModel.SysModel):
    """Publish a ``GroundStateMsg`` for a fixed geodetic point on a SPICE body."""

    def __init__(
        self,
        planet_msg: Any,
        out_msg: Any,
        lat_deg: float,
        lon_deg: float,
        elevation: float,
        radius_eq: float,
        radius_polar: float,
    ) -> None:
        """Store the ephemeris source, destination and point coordinates."""
        super().__init__()
        self.planet_msg = planet_msg
        self.out_msg = out_msg
        self.radii = (radius_eq, radius_polar)
        self.point = (lat_deg, lon_deg, elevation)
        self.set_point(lat_deg, lon_deg, elevation)

    def set_point(self, lat_deg: float, lon_deg: float, elevation: float) -> None:
        """Move the target to a geodetic latitude, longitude and elevation."""
        self.point = (lat_deg, lon_deg, elevation)
        lat = np.radians(lat_deg)
        lon = np.radians(lon_deg)
        a, b = self.radii
        # geodetic latitude is defined by the surface normal of the ellipsoid
        normal = np.array(
            [np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)]
        )
        # surface point along that normal, offset by the elevation
        gamma = np.sqrt(
            (a * normal[0]) ** 2 + (a * normal[1]) ** 2 + (b * normal[2]) ** 2
        )
        surface = np.array([a * a * normal[0], a * a * normal[1], b * b * normal[2]])
        self.body_fixed = surface / gamma + elevation * normal

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write a zero-initialized message so readers start clean."""
        self.out_msg.write(
            messaging.GroundStateMsgPayload(),
            CurrentSimNanos,
            self.moduleID,
        )

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Rotate the body-fixed point into the inertial frame."""
        planet = self.planet_msg.read()
        dcm_bn = np.array(planet.J20002Pfix, dtype=float).reshape(
            3, 3
        )  # N -> planet-fixed
        position = np.array([float(x) for x in planet.PositionVector])
        r_l_n = position + dcm_bn.T @ self.body_fixed
        payload = messaging.GroundStateMsgPayload()
        # locationPointing reads r_LN_N: the location's inertial position
        payload.r_LN_N = [float(x) for x in r_l_n]
        payload.r_LP_N = [float(x) for x in r_l_n - position]
        norm = float(np.linalg.norm(r_l_n))
        payload.rHat_LP_N = (
            [float(x) / norm for x in r_l_n] if norm > 0.0 else [0.0, 0.0, 0.0]
        )
        self.out_msg.write(payload, CurrentSimNanos, self.moduleID)


_Guidance = tuple[Any, Any, str]


def _build_guidance(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: FswSection, nav_msg: Any
) -> tuple[Any, str]:
    """Build the attitude-reference module; return its msg and kind.

    ``kind`` is ``"ref"`` for an ``AttRefMsg`` consumed by
    ``attTrackingError``, or ``"guid"`` for a module that emits the
    tracking error (``AttGuidMsg``) directly.
    """
    guid = cfg.guidance
    if guid is None:
        return None, "ref"
    builder = builder_for(_GUIDANCE_BUILDERS, guid.type, "guidance")
    handles: dict[str, Any] = {}
    ref, out_msg, kind = builder(
        ctx, bundle, guid, nav_msg, bundle.config.name, handles
    )
    apply_params(ref, guid.params, f"guidance {ref.ModelTag!r}")
    ctx.add_fsw(ref)
    ctx.register_tag(ref.ModelTag, ref)
    bundle.fsw["guidance"] = ref
    if "ground_state" in handles:
        bundle.fsw["ground_state"] = handles["ground_state"]
    return out_msg, kind


def _subscribe_orbit_frame(ctx: SimContext, bundle: SpacecraftBundle, ref: Any) -> None:
    """Feed own translation and the central body's ephemeris to ``ref``."""
    ref.transNavInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    planet = _central_ephem(ctx)
    if planet is not None:
        ref.celBodyInMsg.subscribeTo(_ephem_from(ctx, planet, "central"))


def _guide_inertial3d(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: Inertial3DGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = inertial3D.inertial3D()
    ref.ModelTag = f"{prefix}_inertial3D"
    ref.sigma_R0N = list(guid.sigma_R0N)
    return ref, ref.attRefOutMsg, "ref"


def _guide_inertial3d_spin(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: Inertial3DSpinGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = inertial3DSpin.inertial3DSpin()
    ref.ModelTag = f"{prefix}_inertial3DSpin"
    ref.sigma_RN = list(guid.sigma_R0N)
    ref.omega_RR0_R0 = [float(np.radians(w)) for w in guid.rate_deg_s]
    return ref, ref.attRefOutMsg, "ref"


def _guide_opnav_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: OpNavPointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    opnav = bundle.config.fsw.opnav if bundle.config.fsw else None
    assert opnav is not None  # the schema requires [spacecraft.fsw.opnav]
    ref = opNavPoint.opNavPoint()
    ref.ModelTag = f"{prefix}_opNavPoint"
    ref.alignAxis_C = list(guid.align_axis_C)
    ref.omega_RN_B = [float(np.radians(w)) for w in guid.search_rate_deg_s]
    ref.timeOut = guid.timeout_s
    ref.smallAngle = float(np.radians(0.001))
    ref.imuInMsg.subscribeTo(nav_msg)
    ref.cameraConfigInMsg.subscribeTo(camera_config_msg(ctx, opnav.camera))
    ref.opnavDataInMsg.subscribeTo(opnav_measurement_msg(bundle))
    return ref, ref.attGuidanceOutMsg, "guid"


def _guide_velocity_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: VelocityPointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = velocityPoint.velocityPoint()
    ref.ModelTag = f"{prefix}_velocityPoint"
    ref.mu = guid.mu if guid.mu is not None else ctx.central_mu
    _subscribe_orbit_frame(ctx, bundle, ref)
    return ref, ref.attRefOutMsg, "ref"


def _guide_hill_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: HillPointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = hillPoint.hillPoint()
    ref.ModelTag = f"{prefix}_hillPoint"
    _subscribe_orbit_frame(ctx, bundle, ref)
    return ref, ref.attRefOutMsg, "ref"


def _guide_sun_safe_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: SunSafePointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    sun_direction = bundle.fsw.get("sun_direction")
    if sun_direction is None:
        sunline = sunlineEphem.sunlineEphem()
        sunline.ModelTag = f"{prefix}_sunlineEphem"
        sunline.scPositionInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
        sunline.scAttitudeInMsg.subscribeTo(nav_msg)
        sunline.sunPositionInMsg.subscribeTo(
            _ephem_from(ctx, ctx.ensure_sun_msg(), "sun")
        )
        ctx.add_fsw(sunline)
        ctx.register_tag(sunline.ModelTag, sunline)
        sun_direction = sunline.navStateOutMsg
    ref = sunSafePoint.sunSafePoint()
    ref.ModelTag = f"{prefix}_sunSafePoint"
    ref.sHatBdyCmd = list(guid.sun_axis_B)
    ref.sunAxisSpinRate = guid.spin_rate
    ref.sunDirectionInMsg.subscribeTo(sun_direction)
    ref.imuInMsg.subscribeTo(nav_msg)
    return ref, ref.attGuidanceOutMsg, "guid"


def _guide_location_pointing(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: LocationPointingGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    name = bundle.config.name
    ref = locationPointing.locationPointing()
    ref.ModelTag = f"{prefix}_locationPointing"
    latlon = guid.target_latlon or []
    ref.pHat_B = list(guid.point_axis_B)
    ref.cHat_B = list(guid.scan_axis_B)
    # Ground targets rotate with the planet, so the module needs own attitude.
    ref.scAttInMsg.subscribeTo(nav_msg)
    ref.scTransInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    if guid.target_body is not None:
        ref.celBodyInMsg.subscribeTo(
            ephem_for(ctx, guid.target_body, "locationPointing")
        )
    elif guid.target_position_N is not None:
        target = messaging.NavTransMsgPayload()
        target.r_BN_N = list(guid.target_position_N)
        target_msg = messaging.NavTransMsg().write(target)
        ref.scTargetInMsg.subscribeTo(target_msg)
        handles.update(
            target_msg=target_msg,
            payload=target,
            target_position_N=list(guid.target_position_N),
        )
    elif guid.target_strip is not None:
        strip = ctx.strip_mods[guid.target_strip]
        ref.locationstripInMsg.subscribeTo(strip.currentStripStateOutMsg)
    else:
        planet = _central_ephem(ctx)
        if planet is None:
            raise BuildError(
                f"spacecraft {name!r}: locationPointing target_latlon needs "
                "the central body's SPICE orientation"
            )
        writer = _GroundStateWriter(
            planet,
            messaging.GroundStateMsg(),
            latlon[0],
            latlon[1],
            latlon[2],
            float(ctx.central_body.radEquator),
            float(ctx.central_body.radEquator) * float(ctx.central_body.radiusRatio),
        )
        writer.ModelTag = f"{prefix}_groundState"
        ctx.add_fsw(writer)
        ctx.register_tag(writer.ModelTag, writer)
        ref.locationInMsg.subscribeTo(writer.out_msg)
        handles["ground_state"] = writer
    return ref, ref.attRefOutMsg, "ref"


def _guide_vehicle_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: VehiclePointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = locationPointing.locationPointing()
    ref.ModelTag = f"{prefix}_vehiclePoint"
    # With scTargetInMsg the module aligns pHat_B with own minus target
    # position, so the axis is negated to point at the target.
    ref.pHat_B = [-float(v) for v in guid.point_axis_B]
    ref.cHat_B = list(guid.scan_axis_B)
    # Own attitude here would be echoed back as the reference, zeroing the error.
    ref.scAttInMsg.subscribeTo(pointing_attitude(ctx, bundle))
    ref.scTransInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    # The target's nav is registered first so tick 1 reads a written state.
    ref.scTargetInMsg.subscribeTo(ensure_trans_msg(ctx, ctx.bundles[guid.target]))
    handles["target"] = guid.target
    return ref, ref.attRefOutMsg, "ref"


def _guide_celestial_two_body_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: CelestialTwoBodyPointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = celestialTwoBodyPoint.celestialTwoBodyPoint()
    ref.ModelTag = f"{prefix}_celestialTwoBodyPoint"
    ref.transNavInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    ref.celBodyInMsg.subscribeTo(
        ephem_for(ctx, guid.target_body, "celestialTwoBodyPoint")
    )
    ref.secCelBodyInMsg.subscribeTo(
        ephem_for(ctx, guid.constraint_body, "celestialTwoBodyPoint")
    )
    return ref, ref.attRefOutMsg, "ref"


def _guide_waypoint_reference(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: WaypointReferenceGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    path = ctx.scenario_path(str(guid.waypoint_file))
    ref = waypointReference.WaypointReference()
    ref.ModelTag = f"{prefix}_waypointReference"
    ref.dataFileName = str(path)
    ref.delimiter = guid.delimiter
    ref.attitudeType = guid.attitude_type
    ref.useReferenceFrame = guid.reference_frame
    ref.headerLines = guid.header_lines
    return ref, ref.attRefOutMsg, "ref"


def _guide_solar_array_point(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: SolarArrayPointGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    # The schema allows only simpleNav here; it carries the Sun direction.
    nav = bundle.fsw["estimator"]
    nav.sunStateInMsg.subscribeTo(ctx.ensure_sun_msg())
    ref = oneAxisSolarArrayPoint.oneAxisSolarArrayPoint()
    ref.ModelTag = f"{prefix}_solarArrayPoint"
    ref.attNavInMsg.subscribeTo(nav_msg)
    ref.h1Hat_B = list(_unit(guid.heading_B))
    ref.a1Hat_B = list(_unit(guid.array_axis_B))
    if guid.array_normal_B is not None:
        ref.a2Hat_B = list(_unit(guid.array_normal_B))
    ref.alignmentPriority = 0 if guid.priority == "heading" else 1
    if guid.heading_N is not None:
        ref.hHat_N = list(_unit(guid.heading_N))
    else:
        assert guid.target_body is not None
        ref.ephemerisInMsg.subscribeTo(
            ephem_for(ctx, guid.target_body, "solarArrayPoint")
        )
        ref.transNavInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    return ref, ref.attRefOutMsg, "ref"


def _unit(vector: list[float]) -> np.ndarray:
    array = np.asarray(vector, dtype=float)
    return array / np.linalg.norm(array)


def _adjust_reference(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: FswSection, ref_msg: Any
) -> Any:
    """Rotate and offset the guidance's reference; return the message to track."""
    name = bundle.config.name
    rotation = cfg.reference_rotation
    if rotation is not None:
        if isinstance(rotation, MrpRotationReference):
            module = mrpRotation.mrpRotation()
            module.mrpSet = list(rotation.sigma_RR0)
            module.omega_RR0_R = list(rotation.omega_RR0_R)
        else:
            module = eulerRotation.eulerRotation()
            module.angleSet = [math.radians(a) for a in rotation.angles_deg]
            module.angleRates = [math.radians(r) for r in rotation.rates_dps]
            if rotation.raster:
                raster = _build_raster(ctx, name, rotation.raster)
                module.desiredAttInMsg.subscribeTo(raster.attStateOutMsg)
        module.ModelTag = f"{name}_{rotation.type}"
        module.attRefInMsg.subscribeTo(ref_msg)
        apply_params(module, rotation.params, f"reference {module.ModelTag!r}")
        ctx.add_fsw(module)
        ctx.register_tag(module.ModelTag, module)
        bundle.fsw["reference_rotation"] = module
        ref_msg = module.attRefOutMsg
    if cfg.reference_offset_B is not None:
        correction = attRefCorrection.attRefCorrection()
        correction.ModelTag = f"{name}_attRefCorrection"
        correction.sigma_BcB = list(cfg.reference_offset_B)
        correction.attRefInMsg.subscribeTo(ref_msg)
        ctx.add_fsw(correction)
        ctx.register_tag(correction.ModelTag, correction)
        bundle.fsw["reference_offset"] = correction
        ref_msg = correction.attRefOutMsg
    return ref_msg


def _build_raster(ctx: SimContext, name: str, legs: list[RasterLeg]) -> Any:
    """``rasterManager`` cycling through ``legs``; added before its eulerRotation."""
    raster = rasterManager.rasterManager()
    raster.ModelTag = f"{name}_rasterManager"
    raster.scanningAngles = [math.radians(a) for leg in legs for a in leg.angles_deg]
    raster.scanningRates = [math.radians(r) for leg in legs for r in leg.rates_dps]
    raster.rasterTimes = [leg.duration_s for leg in legs]
    raster.numRasters = len(legs)
    ctx.add_fsw(raster)
    ctx.register_tag(raster.ModelTag, raster)
    quiet = _WarningsOnly(raster)
    quiet.ModelTag = f"{name}_rasterLog"
    ctx.add_fsw(quiet)
    ctx.hold(quiet)
    return raster


class _WarningsOnly(sysModel.SysModel):
    """Lower a C module's logger to warnings; it logs every raster leg change.

    The logger exists only once the simulation initializes, so this runs in Reset.
    """

    def __init__(self, module: Any) -> None:
        super().__init__()
        self.module = module

    def Reset(self, CurrentSimNanos: int) -> None:
        self.module.bskLogger.setLogLevel(bskLogging.BSK_WARNING)


def _build_torque_filter(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: TorqueFilterConfig, ctrl: Any
) -> Any:
    """A ``lowPassFilterTorqueCommand`` after the control law; return it."""
    module = lowPassFilterTorqueCommand.lowPassFilterTorqueCommand()
    module.ModelTag = f"{bundle.config.name}_torqueFilter"
    module.wc = 2.0 * math.pi * cfg.cutoff_hz
    module.h = float(ctx.config.simulation.dt.fsw)
    module.cmdTorqueInMsg.subscribeTo(ctrl.cmdTorqueOutMsg)
    apply_params(module, cfg.params, f"torque filter {module.ModelTag!r}")
    ctx.add_fsw(module)
    ctx.register_tag(module.ModelTag, module)
    bundle.fsw["torque_filter"] = module
    return module


def _guide_constrained_slew(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: ConstrainedSlewGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    model = build_constrained_slew(ctx, bundle, guid, prefix)
    return model, model.attRefOutMsg, "ref"


def _guide_spacecraft_pointing(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: SpacecraftPointingGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    ref = spacecraftPointing.spacecraftPointing()
    ref.ModelTag = f"{prefix}_spacecraftPointing"
    axis = np.asarray(guid.alignment_B, dtype=float)
    ref.alignmentVector_B = [float(x) for x in axis / np.linalg.norm(axis)]
    ref.chiefPositionInMsg.subscribeTo(ensure_trans_msg(ctx, ctx.bundles[guid.target]))
    ref.deputyPositionInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    return ref, ref.attReferenceOutMsg, "ref"


def _guide_hill_to_att_ref(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: HillToAttRefGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> _Guidance:
    hill = hillStateConverter.hillStateConverter()
    hill.ModelTag = f"{prefix}_hillToAttRefState"
    hill.chiefStateInMsg.subscribeTo(ensure_trans_msg(ctx, ctx.bundles[guid.chief]))
    hill.depStateInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    base = inertial3D.inertial3D()
    base.ModelTag = f"{prefix}_hillToAttRefBase"
    base.sigma_R0N = list(guid.sigma_R0N)
    for module in (hill, base):
        ctx.add_fsw(module)
        ctx.register_tag(module.ModelTag, module)
    ref = hillToAttRef.hillToAttRef()
    ref.ModelTag = f"{prefix}_hillToAttRef"
    ref.gainMatrix = hillToAttRef.MultiArray([list(row) for row in guid.gain])
    ref.relMRPMin = -guid.mrp_limit
    ref.relMRPMax = guid.mrp_limit
    ref.hillStateInMsg.subscribeTo(hill.hillStateOutMsg)
    ref.attRefInMsg.subscribeTo(base.attRefOutMsg)
    ctx.add_scenario_recorder(
        f"{bundle.config.name}.hill_state", hill.hillStateOutMsg, task=FSW_TASK
    )
    return ref, ref.attRefOutMsg, "ref"


_GUIDANCE_BUILDERS: dict[str, Callable[..., _Guidance]] = {
    "inertial3D": _guide_inertial3d,
    "inertial3DSpin": _guide_inertial3d_spin,
    "opNavPoint": _guide_opnav_point,
    "velocityPoint": _guide_velocity_point,
    "hillPoint": _guide_hill_point,
    "sunSafePoint": _guide_sun_safe_point,
    "locationPointing": _guide_location_pointing,
    "vehiclePoint": _guide_vehicle_point,
    "dockAlign": guide_dock_align,
    "celestialTwoBodyPoint": _guide_celestial_two_body_point,
    "waypointReference": _guide_waypoint_reference,
    "solarArrayPoint": _guide_solar_array_point,
    "constrainedSlew": _guide_constrained_slew,
    "spacecraftPointing": _guide_spacecraft_pointing,
    "hillToAttRef": _guide_hill_to_att_ref,
}


def _build_tracking_error(
    ctx: SimContext, bundle: SpacecraftBundle, nav_msg: Any, ref_msg: Any
) -> Any:
    """Build attitude tracking error combining nav attitude and reference."""
    err = attTrackingError.attTrackingError()
    err.ModelTag = f"{bundle.config.name}_attErr"
    if nav_msg is not None:
        err.attNavInMsg.subscribeTo(nav_msg)
    if ref_msg is not None:
        err.attRefInMsg.subscribeTo(ref_msg)
        bundle.fsw["reference"] = ref_msg
    ctx.add_fsw(err)
    ctx.register_tag(err.ModelTag, err)
    bundle.fsw["tracking_error"] = err
    return err.attGuidOutMsg


def _build_deadband(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: PointingDeadbandConfig, err_msg: Any
) -> Any:
    """Zero the tracking error inside the deadband so control commands nothing."""
    deadband = simpleDeadband.simpleDeadband()
    deadband.ModelTag = f"{bundle.config.name}_deadband"
    deadband.innerAttThresh = float(np.radians(cfg.inner_att_deg))
    deadband.outerAttThresh = float(np.radians(cfg.outer_att_deg))
    deadband.innerRateThresh = float(np.radians(cfg.inner_rate_dps))
    deadband.outerRateThresh = float(np.radians(cfg.outer_rate_dps))
    deadband.guidInMsg.subscribeTo(err_msg)
    apply_params(deadband, cfg.params, f"deadband {deadband.ModelTag!r}")
    ctx.add_fsw(deadband)
    ctx.register_tag(deadband.ModelTag, deadband)
    bundle.fsw["deadband"] = deadband
    return deadband.attGuidOutMsg


def _build_control(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    control: ControlConfig,
    err_msg: Any,
) -> Any:
    """Build the attitude control law and subscribe it to error/config msgs."""
    if control.type == "mrpFeedback":
        ctrl = mrpFeedback.mrpFeedback()
        ctrl.ModelTag = f"{bundle.config.name}_mrpFeedback"
        ctrl.K = control.k
        ctrl.P = control.p
        ctrl.Ki = control.ki
        ctrl.integralLimit = control.resolved_integral_limit()
        ctrl.knownTorquePntB_B = list(control.known_torque)
        ctrl.guidInMsg.subscribeTo(err_msg)
        ctrl.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
        if bundle.rw is not None:
            ctrl.rwParamsInMsg.subscribeTo(bundle.rw.cfg_msg)
            ctrl.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
        apply_params(ctrl, control.params, f"control {ctrl.ModelTag!r}")
        ctx.add_fsw(ctrl)
        ctx.register_tag(ctrl.ModelTag, ctrl)
        return ctrl
    if control.type == "mrpPDRust":
        ctrl = mrpPDRust.mrpPDRust()
        ctrl.ModelTag = f"{bundle.config.name}_mrpPDRust"
        ctrl.setK(control.k)
        ctrl.setP(control.p)
        ctrl.setKnownTorquePntB_B(list(control.known_torque))
        ctrl.guidInMsg.subscribeTo(err_msg)
        ctrl.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
        apply_params(ctrl, control.params, f"control {ctrl.ModelTag!r}")
        ctx.add_fsw(ctrl)
        ctx.register_tag(ctrl.ModelTag, ctrl)
        return ctrl
    if control.type == "mrpPD":
        ctrl = mrpPD.mrpPD()
        ctrl.ModelTag = f"{bundle.config.name}_mrpPD"
        ctrl.K = control.k
        ctrl.P = control.p
        ctrl.knownTorquePntB_B = list(control.known_torque)
        ctrl.guidInMsg.subscribeTo(err_msg)
        ctrl.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
        apply_params(ctrl, control.params, f"control {ctrl.ModelTag!r}")
        ctx.add_fsw(ctrl)
        ctx.register_tag(ctrl.ModelTag, ctrl)
        return ctrl
    if control.type == "rateServo":
        if control.steering == "prv":
            steering = prvSteering.prvSteering()
        else:
            steering = mrpSteering.mrpSteering()
        steering.ModelTag = f"{bundle.config.name}_{control.steering}Steering"
        steering.omega_max = control.max_rate
        steering.K1 = control.steering_k1
        steering.K3 = control.steering_k3
        steering.guidInMsg.subscribeTo(err_msg)
        ctx.add_fsw(steering)
        ctx.register_tag(steering.ModelTag, steering)
        bundle.fsw["steering"] = steering
        ctrl = rateServoFullNonlinear.rateServoFullNonlinear()
        ctrl.ModelTag = f"{bundle.config.name}_rateServo"
        ctrl.P = control.p
        ctrl.Ki = control.ki
        ctrl.integralLimit = control.resolved_integral_limit()
        ctrl.knownTorquePntB_B = list(control.known_torque)
        ctrl.guidInMsg.subscribeTo(err_msg)
        ctrl.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
        ctrl.rateSteeringInMsg.subscribeTo(steering.rateCmdOutMsg)
        if bundle.rw is not None:
            ctrl.rwParamsInMsg.subscribeTo(bundle.rw.cfg_msg)
            ctrl.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
        apply_params(ctrl, control.params, f"control {ctrl.ModelTag!r}")
        ctx.add_fsw(ctrl)
        ctx.register_tag(ctrl.ModelTag, ctrl)
        return ctrl
    raise BuildError(f"unsupported control type {control.type!r}")


def _build_live_mass_properties(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """Feed the FSW the whole vehicle's mass properties through ``simpleMassProps``.

    The output starts with the configured hub values, so modules that read it
    at reset see a mass and inertia before the first dynamics step.
    """
    props = simpleMassProps.SimpleMassProps()
    props.ModelTag = f"{bundle.config.name}_massProps"
    props.scMassPropsInMsg.subscribeTo(bundle.sc.scMassOutMsg)
    props.vehicleConfigOutMsg.write(bundle.veh_config_msg.read())
    ctx.add_fsw(props, priority=100)
    ctx.register_tag(props.ModelTag, props)
    bundle.fsw["mass_properties"] = props
    bundle.veh_config_msg = props.vehicleConfigOutMsg


def _build_allocation(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    allocation: AllocationConfig,
    ctrl: Any,
    nav_msg: Any,
    err_msg: Any,
) -> None:
    """Build the torque-to-device allocation."""
    if allocation.type == "rwMotorTorque":
        if bundle.rw is None:
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: rwMotorTorque allocation "
                "requires a reactionWheels effector"
            )
        alloc = rwMotorTorque.rwMotorTorque()
        alloc.ModelTag = f"{bundle.config.name}_rwMotorTorque"
        rw_cfg = bundle.config.reaction_wheels()
        if rw_cfg is None:  # guarded by ScenarioConfig cross-check too
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: rwMotorTorque allocation "
                "requires a reactionWheels effector"
            )
        alloc.numControlAxes = 3
        alloc.controlAxes_B = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        alloc.rwParamsInMsg.subscribeTo(bundle.rw.cfg_msg)
        alloc.vehControlInMsg.subscribeTo(ctrl.cmdTorqueOutMsg)
        bundle.rw.torque_in.subscribeTo(alloc.rwMotorTorqueOutMsg)
        apply_params(alloc, allocation.params, f"allocation {alloc.ModelTag!r}")
        ctx.add_fsw(alloc)
        ctx.register_tag(alloc.ModelTag, alloc)
        bundle.fsw["allocation"] = alloc
        return
    if allocation.type == "thrusterTorque":
        thruster = bundle.thruster
        if thruster is None:
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: thrusterTorque allocation "
                "requires a thrusters effector"
            )
        if allocation.carry_force:
            mapping = forceTorqueThrForceMapping.forceTorqueThrForceMapping()
            mapping.ModelTag = f"{bundle.config.name}_forceTorqueThrForceMapping"
            mapping.cmdTorqueInMsg.subscribeTo(ctrl.cmdTorqueOutMsg)
            mapping.thrConfigInMsg.subscribeTo(thruster.cfg_msg)
            mapping.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
            ctx.add_fsw(mapping)
            ctx.register_tag(mapping.ModelTag, mapping)
            bundle.fsw["force_mapping"] = mapping
        else:
            mapping = _build_thr_force_mapping(
                ctx,
                bundle,
                f"{bundle.config.name}_thrForceMapping",
                ctrl.cmdTorqueOutMsg,
                ang_err_thresh=allocation.ang_err_thresh,
            )
            mapping.thrForceSign = allocation.force_sign
        on_time_msg = _build_firing_logic(ctx, bundle, allocation, mapping)
        thruster.effector.cmdsInMsg.subscribeTo(on_time_msg)
        thruster.cmd_src_msg = on_time_msg
        bundle.fsw["allocation"] = mapping
        return
    if allocation.type == "dipoleMapping":
        mtb = _require_mtb_torque_path(ctx, bundle)
        chain = _build_dipole_chain(ctx, bundle, ctrl.cmdTorqueOutMsg)
        if allocation.steering_matrix is not None:
            bundle.fsw["dipole_mapping"].steeringMatrix = list(
                allocation.steering_matrix
            )
        mtb.effector.mtbCmdInMsg.subscribeTo(chain)
        mtb.cmd_src_msg = chain
        bundle.fsw["allocation"] = bundle.fsw["dipole_mapping"]
        return
    if allocation.type == "cmgSteering":
        _build_cmg_steering(ctx, bundle, allocation, ctrl, nav_msg, err_msg)
        return
    raise BuildError(f"unsupported allocation type {allocation.type!r}")


def _build_cmg_steering(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    allocation: CmgSteeringAllocation,
    ctrl: Any,
    nav_msg: Any,
    err_msg: Any,
) -> None:
    """Chain velocity steering and the gimbal-rate servo onto the gyro set."""
    cmg = bundle.cmg
    if cmg is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: cmgSteering allocation "
            "requires a cmgs effector"
        )
    count = len(cmg.effector.VSCMGData)
    name = bundle.config.name
    steering = vscmgVelocitySteering.VscmgVelocitySteering()
    steering.ModelTag = f"{name}_cmgSteering"
    steering.setMu(allocation.mu)
    steering.setW0_s([allocation.wheel_weight] * count)
    steering.setW_g([allocation.gimbal_weight] * count)
    steering.vscmgParamsInMsg.subscribeTo(cmg.cfg_msg)
    steering.vehControlInMsg.subscribeTo(ctrl.cmdTorqueOutMsg)
    steering.attNavInMsg.subscribeTo(nav_msg)
    steering.attGuideInMsg.subscribeTo(err_msg)
    steering.speedsInMsg.subscribeTo(cmg.effector.speedOutMsg)
    apply_params(steering, allocation.params, f"allocation {steering.ModelTag!r}")

    servo = vscmgGimbalRateServo.VscmgGimbalRateServo()
    servo.ModelTag = f"{name}_cmgServo"
    servo.setK_gammaDot(allocation.gimbal_rate_gain)
    servo.vsmcgParamsInMsg.subscribeTo(cmg.cfg_msg)
    servo.vscmgRefStatesInMsg.subscribeTo(steering.vscmgRefStatesOutMsg)
    servo.attInMsg.subscribeTo(nav_msg)
    servo.speedsInMsg.subscribeTo(cmg.effector.speedOutMsg)
    # the dynamics read the torques before the FSW first writes them
    servo.cmdsOutMsg.write(messaging.VSCMGArrayTorqueMsgPayload())
    cmg.effector.cmdsInMsg.subscribeTo(servo.cmdsOutMsg)
    cmg.cmd_src_msg = servo.cmdsOutMsg
    for module in (steering, servo):
        ctx.add_fsw(module)
        ctx.register_tag(module.ModelTag, module)
    bundle.fsw["allocation"] = steering
    bundle.fsw["cmg_servo"] = servo


def _build_thr_force_mapping(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    tag: str,
    torque_msg: Any,
    ang_err_thresh: float | None = None,
) -> Any:
    """Build ``thrForceMapping`` mapping a torque msg to thruster pulses."""
    thruster = bundle.thruster
    if thruster is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: thruster force mapping "
            "requires a thrusters effector"
        )
    mapping = thrForceMapping.thrForceMapping()
    mapping.ModelTag = tag
    mapping.thrForceSign = 1
    mapping.numControlAxes = 3
    mapping.controlAxes_B = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    if ang_err_thresh is not None:
        mapping.angErrThresh = ang_err_thresh
    mapping.cmdTorqueInMsg.subscribeTo(torque_msg)
    mapping.thrConfigInMsg.subscribeTo(thruster.cfg_msg)
    mapping.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
    ctx.add_fsw(mapping)
    ctx.register_tag(mapping.ModelTag, mapping)
    return mapping


def _build_firing_logic(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    allocation: ThrusterTorqueAllocation,
    mapping: Any,
) -> Any:
    """Convert mapped pulse forces to thruster on-times; return the msg."""
    name = bundle.config.name
    thruster = bundle.thruster
    if thruster is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: thruster firing requires "
            "a thrusters effector"
        )
    if allocation.firing == "schmitt":
        firing = thrFiringSchmitt.thrFiringSchmitt()
        firing.ModelTag = f"{name}_thrFiring"
        firing.thrMinFireTime = allocation.min_fire_time
        firing.level_on = allocation.level_on
        firing.level_off = allocation.level_off
        firing.thrConfInMsg.subscribeTo(thruster.cfg_msg)
        firing.thrForceInMsg.subscribeTo(mapping.thrForceCmdOutMsg)
        apply_params(firing, allocation.params, f"firing {firing.ModelTag!r}")
        ctx.add_fsw(firing)
        ctx.register_tag(firing.ModelTag, firing)
        bundle.fsw["thruster_firing"] = firing
        return firing.onTimeOutMsg
    if allocation.firing == "remainder":
        firing = thrFiringRemainder.thrFiringRemainder()
        firing.ModelTag = f"{name}_thrFiring"
        firing.thrMinFireTime = allocation.min_fire_time
        firing.thrConfInMsg.subscribeTo(thruster.cfg_msg)
        firing.thrForceInMsg.subscribeTo(mapping.thrForceCmdOutMsg)
        apply_params(firing, allocation.params, f"firing {firing.ModelTag!r}")
        ctx.add_fsw(firing)
        ctx.register_tag(firing.ModelTag, firing)
        bundle.fsw["thruster_firing"] = firing
        return firing.onTimeOutMsg
    firing = thrFiringRound.ThrFiringRound()
    firing.ModelTag = f"{name}_thrFiring"
    devices = list(thruster.factory.thrusterList.values())
    firing.setNumThrusters(len(devices))
    firing.setThrForceMax([float(device.u_max) for device in devices])
    firing.setThrMinFireTime(allocation.min_fire_time)
    firing.setControlPeriodSec(ctx.config.simulation.dt.fsw)
    firing.setOnTimeResolutionSec(allocation.min_fire_time)
    firing.thrForceInMsg.subscribeTo(mapping.thrForceCmdOutMsg)
    ctx.add_fsw(firing)
    ctx.register_tag(firing.ModelTag, firing)
    bundle.fsw["thruster_firing"] = firing
    return firing.thrOnTimeOutMsg


def _require_mtb_torque_path(ctx: SimContext, bundle: SpacecraftBundle) -> Any:
    """Validate that the vehicle can produce magnetic dipole commands."""
    if bundle.mtb is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: dipole commands require an "
            "mtb effector"
        )
    return bundle.mtb


def _body_field_msg(ctx: SimContext, bundle: SpacecraftBundle) -> Any:
    """Return the body-frame magnetic field from an internal magnetometer."""
    cached = bundle.fsw.get("body_field")
    if cached is not None:
        return cached
    field_msg = ctx.env_msgs.get((bundle.config.name, MAGNETIC_FIELD))
    if field_msg is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: dipole commands need an "
            "[environment.magnetic_field] model (field drives the torque "
            "conversion)"
        )
    tam = magnetometer.Magnetometer()
    tam.ModelTag = f"{bundle.config.name}_mtbFieldSensor"
    tam.magInMsg.subscribeTo(field_msg)
    tam.stateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    ctx.add_fsw(tam)
    ctx.register_tag(tam.ModelTag, tam)
    comm = tamComm.tamComm()
    comm.ModelTag = f"{bundle.config.name}_mtbFieldComm"
    # the internal TAM shares the body frame; dcm_BS defaults to zeros
    comm.dcm_BS = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    comm.tamInMsg.subscribeTo(tam.tamDataOutMsg)
    ctx.add_fsw(comm)
    ctx.register_tag(comm.ModelTag, comm)
    bundle.fsw["body_field"] = comm.tamOutMsg
    return comm.tamOutMsg


def _default_dipole_steering(bundle: SpacecraftBundle) -> list[float]:
    """Least-squares steering matrix (N x 3, row-major) for the MTB set.

    ``dipoleMapping`` defaults to a zero matrix, so one must always be set.
    """
    bars = [
        bar
        for effector in bundle.config.effectors
        if effector.type == "mtb"
        for bar in effector.bars
    ]
    axes = [bar.direction_B for bar in bars]
    normed = [
        [float(component) / np.linalg.norm(axis) for component in axis] for axis in axes
    ]
    steering = np.linalg.pinv(np.array(normed).T)
    return [float(value) for value in steering.flatten()]


def _build_dipole_chain(
    ctx: SimContext, bundle: SpacecraftBundle, torque_msg: Any
) -> Any:
    """Chain ``torque2Dipole`` + ``dipoleMapping`` onto a torque request."""
    mtb = bundle.mtb
    if mtb is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: dipole commands require an "
            "mtb effector"
        )
    t2d = torque2Dipole.torque2Dipole()
    t2d.ModelTag = f"{bundle.config.name}_torque2Dipole"
    t2d.tauRequestInMsg.subscribeTo(torque_msg)
    t2d.tamSensorBodyInMsg.subscribeTo(_body_field_msg(ctx, bundle))
    ctx.add_fsw(t2d)
    ctx.register_tag(t2d.ModelTag, t2d)
    mapping = dipoleMapping.dipoleMapping()
    mapping.ModelTag = f"{bundle.config.name}_dipoleMapping"
    mapping.dipoleRequestBodyInMsg.subscribeTo(t2d.dipoleRequestOutMsg)
    mapping.mtbArrayConfigParamsInMsg.subscribeTo(mtb.params_msg)
    mapping.steeringMatrix = _default_dipole_steering(bundle)
    ctx.add_fsw(mapping)
    ctx.register_tag(mapping.ModelTag, mapping)
    bundle.fsw["dipole_mapping"] = mapping
    return mapping.dipoleRequestMtbOutMsg


#: thrForceMapping scales forces down when the torque-direction error exceeds
#: angErrThresh; that error never exceeds pi, so a delta-H impulse is never scaled.
_NO_SATURATION_SCALING = 3.15


def _build_momentum_management(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    management: MomentumManagementConfig,
) -> None:
    """Build wheel-momentum dumping through thrusters or MTBs."""
    if bundle.rw is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: momentum management requires "
            "a reactionWheels effector"
        )
    if management.type == "thrMomentumDumping":
        thruster = bundle.thruster
        if thruster is None:
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: thrMomentumDumping "
                "requires a thrusters effector"
            )
        if thruster.cmd_src_msg is not None:
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: thrMomentumDumping and "
                "the thrusterTorque allocation both drive the thruster "
                "command input; keep the allocation on rwMotorTorque"
            )
        desat = thrMomentumManagement.thrMomentumManagement()
        desat.ModelTag = f"{bundle.config.name}_thrMomentumManagement"
        desat.hs_min = management.hs_min
        desat.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
        desat.rwConfigDataInMsg.subscribeTo(bundle.rw.cfg_msg)
        rearm = _DumpRearm(desat, management.rearm_period)
        rearm.ModelTag = f"{bundle.config.name}_thrDumpRearm"
        # The re-arm runs first so the module evaluates delta-H in the same tick.
        ctx.add_fsw(rearm)
        ctx.add_fsw(desat)
        ctx.register_tag(desat.ModelTag, desat)
        bundle.fsw["dump_rearm"] = rearm  # keep the Python model alive
        mapping = _build_thr_force_mapping(
            ctx,
            bundle,
            f"{bundle.config.name}_thrForceMapping",
            desat.deltaHOutMsg,
            ang_err_thresh=_NO_SATURATION_SCALING,
        )
        dump = thrMomentumDumping.thrMomentumDumping()
        dump.ModelTag = f"{bundle.config.name}_thrDump"
        dump.thrMinFireTime = management.thr_min_fire_time
        dump.maxCounterValue = management.max_counter_value
        dump.thrusterConfInMsg.subscribeTo(thruster.cfg_msg)
        dump.deltaHInMsg.subscribeTo(desat.deltaHOutMsg)
        dump.thrusterImpulseInMsg.subscribeTo(mapping.thrForceCmdOutMsg)
        thruster.effector.cmdsInMsg.subscribeTo(dump.thrusterOnTimeOutMsg)
        thruster.cmd_src_msg = dump.thrusterOnTimeOutMsg
        apply_params(dump, management.params, f"momentum dump {dump.ModelTag!r}")
        ctx.add_fsw(dump)
        ctx.register_tag(dump.ModelTag, dump)
        bundle.fsw["momentum_management"] = dump
        return
    if management.type == "mtbMomentumManagementSimple":
        mtb = _require_mtb_torque_path(ctx, bundle)
        if mtb.cmd_src_msg is not None:
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: "
                "mtbMomentumManagementSimple and the dipoleMapping "
                "allocation both drive the MTB command input"
            )
        mtb_mms = mtbMomentumManagementSimple.mtbMomentumManagementSimple()
        mtb_mms.ModelTag = f"{bundle.config.name}_mtbMomentumMgmt"
        mtb_mms.Kp = management.kp
        mtb_mms.rwParamsInMsg.subscribeTo(bundle.rw.cfg_msg)
        mtb_mms.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
        apply_params(mtb_mms, management.params, f"momentum mgmt {mtb_mms.ModelTag!r}")
        ctx.add_fsw(mtb_mms)
        ctx.register_tag(mtb_mms.ModelTag, mtb_mms)
        chain = _build_dipole_chain(ctx, bundle, mtb_mms.tauMtbRequestOutMsg)
        mtb.effector.mtbCmdInMsg.subscribeTo(chain)
        mtb.cmd_src_msg = chain
        bundle.fsw["momentum_management"] = mtb_mms
        if management.feedforward:
            _build_mtb_feedforward(ctx, bundle, chain)
        return
    if management.type == "mtbMomentumManagement":
        _build_mtb_momentum_management(ctx, bundle, management)
        return
    if management.type == "thrustRWDesat":
        _build_thrust_rw_desat(ctx, bundle, management)
        return
    raise BuildError(f"unsupported momentum management {management.type!r}")


def _wheel_allocation(bundle: SpacecraftBundle, kind: str) -> Any:
    """The vehicle's ``rwMotorTorque`` allocation, which ``kind`` adjusts."""
    alloc = bundle.fsw.get("allocation")
    if alloc is None or not hasattr(alloc, "rwMotorTorqueOutMsg"):
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: {kind} adjusts the wheel torques; "
            'declare allocation type "rwMotorTorque"'
        )
    return alloc


def _build_mtb_feedforward(
    ctx: SimContext, bundle: SpacecraftBundle, dipole_msg: Any
) -> None:
    """``mtbFeedforward``: the wheels' command less the bars' torque."""
    mtb = _require_mtb_torque_path(ctx, bundle)
    torque = bundle.fsw.get("allocated_torque")
    if torque is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: mtbFeedforward corrects the "
            "controller's torque; declare [spacecraft.fsw.control]"
        )
    feed = mtbFeedforward.mtbFeedforward()
    feed.ModelTag = f"{bundle.config.name}_mtbFeedforward"
    feed.vehControlInMsg.subscribeTo(torque)
    feed.dipoleRequestMtbInMsg.subscribeTo(dipole_msg)
    feed.tamSensorBodyInMsg.subscribeTo(_body_field_msg(ctx, bundle))
    feed.mtbArrayConfigParamsInMsg.subscribeTo(mtb.params_msg)
    ctx.add_fsw(feed)
    ctx.register_tag(feed.ModelTag, feed)
    bundle.fsw["mtb_feedforward"] = feed


def _build_mtb_momentum_management(
    ctx: SimContext, bundle: SpacecraftBundle, management: MtbMomentumManagementMM
) -> None:
    """``mtbMomentumManagement`` between the wheel allocation and the wheels."""
    rw = bundle.rw
    mtb = _require_mtb_torque_path(ctx, bundle)
    assert rw is not None
    if mtb.cmd_src_msg is not None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: mtbMomentumManagement and the "
            "dipoleMapping allocation both drive the MTB command input"
        )
    alloc = _wheel_allocation(bundle, "mtbMomentumManagement")
    count = len(rw.factory.rwList)
    targets = management.target_speeds_rpm or [0.0] * count
    if len(targets) != count:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: mtbMomentumManagement has "
            f"{len(targets)} target speeds for {count} wheels"
        )
    manager = mtbMomentumManagement.mtbMomentumManagement()
    manager.ModelTag = f"{bundle.config.name}_mtbMomentumManagement"
    manager.cGain = management.gain
    manager.wheelSpeedBiases = [float(rpm) * 2.0 * np.pi / 60.0 for rpm in targets]
    manager.rwParamsInMsg.subscribeTo(rw.cfg_msg)
    manager.rwSpeedsInMsg.subscribeTo(rw.speed_msg)
    manager.mtbParamsInMsg.subscribeTo(mtb.params_msg)
    manager.tamSensorBodyInMsg.subscribeTo(_body_field_msg(ctx, bundle))
    manager.rwMotorTorqueInMsg.subscribeTo(alloc.rwMotorTorqueOutMsg)
    apply_params(manager, management.params, f"momentum mgmt {manager.ModelTag!r}")
    ctx.add_fsw(manager)
    ctx.register_tag(manager.ModelTag, manager)
    rw.torque_in.subscribeTo(manager.rwMotorTorqueOutMsg)
    mtb.effector.mtbCmdInMsg.subscribeTo(manager.mtbCmdOutMsg)
    mtb.cmd_src_msg = manager.mtbCmdOutMsg
    bundle.fsw["momentum_management"] = manager


def _build_thrust_rw_desat(
    ctx: SimContext, bundle: SpacecraftBundle, management: ThrustRWDesat
) -> None:
    """``thrustRWDesat`` firing the thrusters against the wheel momentum."""
    rw, thruster = bundle.rw, bundle.thruster
    assert rw is not None
    if thruster is None or thruster.cmd_src_msg is not None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: thrustRWDesat needs a thruster "
            "set nothing else commands"
        )
    constellation = messaging.RWConstellationMsgPayload()
    wheels = list(rw.factory.rwList.values())
    constellation.numRW = len(wheels)
    elements = []
    for wheel in wheels:
        element = messaging.RWConfigElementMsgPayload()
        element.gsHat_B = [float(x) for x in np.ravel(wheel.gsHat_B)]
        element.Js = float(wheel.Js)
        element.uMax = float(wheel.u_max)
        elements.append(element)
    constellation.reactionWheels = elements
    constellation_msg = messaging.RWConstellationMsg().write(constellation)
    bundle.held.append(constellation_msg)
    desat = thrustRWDesat.thrustRWDesat()
    desat.ModelTag = f"{bundle.config.name}_thrustRWDesat"
    desat.DMThresh = management.threshold
    desat.thrFiringPeriod = management.firing_period_s
    desat.maxFiring = management.max_firing_s
    desat.rwSpeedInMsg.subscribeTo(rw.speed_msg)
    desat.rwConfigInMsg.subscribeTo(constellation_msg)
    desat.thrConfigInMsg.subscribeTo(thruster.cfg_msg)
    desat.vecConfigInMsg.subscribeTo(bundle.veh_config_msg)
    apply_params(desat, management.params, f"momentum dump {desat.ModelTag!r}")
    ctx.add_fsw(desat)
    ctx.register_tag(desat.ModelTag, desat)
    thruster.effector.cmdsInMsg.subscribeTo(desat.thrCmdOutMsg)
    thruster.cmd_src_msg = desat.thrCmdOutMsg
    bundle.fsw["momentum_management"] = desat


def _build_desaturation(
    ctx: SimContext, bundle: SpacecraftBundle, desaturation: DesaturationConfig
) -> None:
    """Insert ``rwNullSpace`` between the motor-torque allocation and RWs."""
    if desaturation.type != "rwNullSpace":
        raise BuildError(f"unsupported desaturation {desaturation.type!r}")
    allocation = bundle.fsw.get("allocation")
    if bundle.rw is None or not isinstance(allocation, rwMotorTorque.rwMotorTorque):
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: rwNullSpace desaturation "
            "requires an rwMotorTorque allocation with reactionWheels"
        )
    wheels = bundle.config.reaction_wheels()
    num_wheels = len(wheels.wheels) if wheels else 0
    speeds = messaging.RWSpeedMsgPayload()
    speeds.wheelSpeeds = list(desaturation.desired_speeds or [0.0] * num_wheels)
    bias_msg = messaging.RWSpeedMsg().write(speeds)
    constellation = messaging.RWConstellationMsgPayload()
    constellation.numRW = num_wheels
    constellation.reactionWheels = [
        messaging.RWConfigElementMsgPayload(
            gsHat_B=list(wheel.direction_B),
            Js=wheels.inertia if wheels else 0.0,
            uMax=wheel.max_torque if wheel.max_torque is not None else 1e10,
        )
        for wheel in (wheels.wheels if wheels else [])
    ]
    constellation_msg = messaging.RWConstellationMsg().write(constellation)
    null_space = rwNullSpace.rwNullSpace()
    null_space.ModelTag = f"{bundle.config.name}_rwNullSpace"
    null_space.OmegaGain = desaturation.omega_gain
    if desaturation.tau is not None:
        null_space.tau = desaturation.tau
    null_space.rwMotorTorqueInMsg.subscribeTo(allocation.rwMotorTorqueOutMsg)
    null_space.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
    null_space.rwConfigInMsg.subscribeTo(constellation_msg)
    null_space.rwDesiredSpeedsInMsg.subscribeTo(bias_msg)
    apply_params(null_space, desaturation.params, f"desat {null_space.ModelTag!r}")
    bundle.rw.torque_in.subscribeTo(null_space.rwMotorTorqueOutMsg)
    ctx.add_fsw(null_space)
    ctx.register_tag(null_space.ModelTag, null_space)
    bundle.fsw["desaturation"] = null_space
