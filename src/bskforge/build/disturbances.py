#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Disturbance build phase: gravity gradient, drag and SRP effectors."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from Basilisk.simulation import (
    ExtPulsedTorque,
    GravityGradientEffector,
    dragDynamicEffector,
    extForceTorque,
    facetDragDynamicEffector,
    facetSRPDynamicEffector,
    igbmNoiseStateEffector,
    meanRevertingNoiseStateEffector,
    radiationPressure,
    svIntegrators,
)

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import (
    ATMOSPHERE,
    ECLIPSE,
    MIDPOINT_PRIORITY,
    WIND,
)
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.effectors import (
    DensityNoise,
    DragDisturbance,
    ExternalTorqueDisturbance,
    GravityGradientDisturbance,
    SolarRadiationPressureDisturbance,
    TorquePulseDisturbance,
)

DISTURBANCE_BUILDERS: dict[str, Callable[..., None]] = {}


def disturbance_builder(type_name: str) -> Callable[[Callable], Callable]:
    """Register a builder function for a disturbance ``type``."""

    def _decorator(fn: Callable) -> Callable:
        DISTURBANCE_BUILDERS[type_name] = fn
        return fn

    return _decorator


@disturbance_builder("gravityGradient")
def _build_gravity_gradient(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: GravityGradientDisturbance
) -> None:
    """Attach the gravity-gradient effector for the central body."""
    effector = GravityGradientEffector.GravityGradientEffector()
    effector.ModelTag = f"{bundle.config.name}_gravGrad"
    effector.addPlanetName(str(ctx.central_body.planetName))
    apply_params(effector, cfg.params, f"disturbance {effector.ModelTag!r}")
    bundle.sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)


@disturbance_builder("drag")
def _build_drag(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: DragDisturbance
) -> None:
    """Attach the drag effector fed by the atmosphere model."""
    atmo_msg = ctx.env_msgs.get((bundle.config.name, ATMOSPHERE))
    if atmo_msg is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: a drag disturbance needs "
            "an [environment.atmosphere] model to source density"
        )
    if cfg.model == "faceted":
        effector = facetDragDynamicEffector.FacetDragDynamicEffector()
        for facet in cfg.facets:
            effector.addFacet(
                facet.area,
                facet.drag_coeff,
                list(facet.normal_B),
                list(facet.location_B),
            )
    else:
        effector = dragDynamicEffector.DragDynamicEffector()
        effector.coreParams.projectedArea = cfg.area
        effector.coreParams.dragCoeff = cfg.drag_coeff
        if cfg.density_noise is not None:
            noise = _density_noise(ctx, bundle, cfg.density_noise)
            effector.densityCorrectionStateName = noise.getStateName()
    effector.ModelTag = f"{bundle.config.name}_drag"
    effector.atmoDensInMsg.subscribeTo(atmo_msg)
    wind_msg = ctx.env_msgs.get((bundle.config.name, WIND))
    if wind_msg is not None:
        effector.windVelInMsg.subscribeTo(wind_msg)
    apply_params(effector, cfg.params, f"disturbance {effector.ModelTag!r}")
    bundle.sc.addDynamicEffector(effector)
    env = bundle.resolved_env
    if env is not None and env.atmosphere is not None and env.atmosphere.midpoint:
        # The effector holds the density it last read, so it reads before the step.
        ctx.add_dyn(effector, priority=MIDPOINT_PRIORITY - 1)
    else:
        ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)


def _density_noise(ctx: SimContext, bundle: SpacecraftBundle, cfg: DensityNoise) -> Any:
    """The noise state on the vehicle, integrated by a stochastic integrator.

    The igbm factor has multiplicative noise, which SOSRA does not take.
    """
    name = bundle.config.name
    if cfg.type == "igbm":
        noise = igbmNoiseStateEffector.IgbmNoiseStateEffector()
        noise.setMean(cfg.mean if cfg.mean is not None else 1.0)
        integrator = svIntegrators.svStochasticIntegratorSRIW1(bundle.sc)
    else:
        noise = meanRevertingNoiseStateEffector.MeanRevertingNoiseStateEffector()
        integrator = svIntegrators.svStochasticIntegratorSOSRA(bundle.sc)
    noise.ModelTag = f"{name}_densityNoise"
    noise.setStateName(f"{name}_densityCorrection")
    noise.setStationaryStd(cfg.std)
    noise.setTimeConstant(cfg.time_constant)
    seed = ctx.config.simulation.seed
    if seed is not None:
        integrator.setRNGSeed(seed + list(ctx.bundles).index(name))
    bundle.sc.addStateEffector(noise)
    bundle.sc.setIntegrator(integrator)
    bundle.held.extend([noise, integrator])
    ctx.register_tag(noise.ModelTag, noise)
    return noise


@disturbance_builder("solarRadiationPressure")
def _build_srp(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: SolarRadiationPressureDisturbance,
) -> None:
    """Attach the SRP effector (optionally eclipse-shadowed)."""
    if cfg.model == "surface":
        # build_surface adds it once the bodies its facets turn with exist.
        return
    if cfg.model == "faceted":
        effector = facetSRPDynamicEffector.FacetSRPDynamicEffector()
        effector.setNumFacets(len(cfg.facets))
        for facet in cfg.facets:
            effector.addFacet(
                facet.area,
                _IDENTITY_DCM,
                list(facet.nHat_B),
                [0.0, 0.0, 1.0],
                list(facet.location_B),
                facet.diffuse_coeff,
                facet.specular_coeff,
            )
        effector.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    else:
        effector = radiationPressure.RadiationPressure()
        effector.area = cfg.area
        effector.coefficientReflection = cfg.reflection_coeff
        effector.sunEphmInMsg.subscribeTo(ctx.ensure_sun_msg())
    effector.ModelTag = f"{bundle.config.name}_srp"
    eclipse_msg = ctx.env_msgs.get((bundle.config.name, ECLIPSE))
    if eclipse_msg is not None:
        effector.sunEclipseInMsg.subscribeTo(eclipse_msg)
    apply_params(effector, cfg.params, f"disturbance {effector.ModelTag!r}")
    bundle.sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)


_IDENTITY_DCM = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


@disturbance_builder("externalTorque")
def _build_external_torque(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: ExternalTorqueDisturbance
) -> None:
    """Attach a constant force and torque that no actuator commanded."""
    effector = extForceTorque.ExtForceTorque()
    effector.ModelTag = f"{bundle.config.name}_{cfg.name}"
    effector.extTorquePntB_B = list(cfg.torque_B)
    if cfg.force_B is not None:
        effector.extForce_B = list(cfg.force_B)
    apply_params(effector, cfg.params, f"disturbance {effector.ModelTag!r}")
    bundle.sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)


@disturbance_builder("torquePulse")
def _build_torque_pulse(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: TorquePulseDisturbance
) -> None:
    """Attach a bipolar torque pulse train."""
    effector = ExtPulsedTorque.ExtPulsedTorque()
    effector.ModelTag = f"{bundle.config.name}_{cfg.name}"
    effector.pulsedTorqueExternalPntB_B = list(cfg.amplitude_B)
    effector.pulseInterval = cfg.interval_s
    effector.countOnPulse = int(cfg.on_ticks)
    effector.countOff = int(cfg.off_ticks)
    apply_params(effector, cfg.params, f"disturbance {effector.ModelTag!r}")
    bundle.sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)


def build_disturbances(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """Build every ``[[spacecraft.disturbances]]`` effector of a vehicle."""
    for dist_cfg in bundle.config.disturbances:
        builder = DISTURBANCE_BUILDERS.get(dist_cfg.type)
        if builder is None:  # pragma: no cover - union is closed
            raise BuildError(f"unknown disturbance type {dist_cfg.type!r}")
        builder(ctx, bundle, dist_cfg)
