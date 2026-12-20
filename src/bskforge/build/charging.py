#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Charging build phase: GEO plasma, vehicle potentials and electrostatic forces.

One ``msmForceTorque`` holds every ``[spacecraft.charging]`` vehicle and pushes on
each through an ``extForceTorque`` of its own, so it never shares the control path's.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import (
    dentonFluxModel,
    extForceTorque,
    facetedSpacecraftModel,
    facetedSpacecraftProjectedArea,
    msmForceTorque,
    simpleVoltEstimator,
    spacecraftChargingDynamics,
    spacecraftChargingEquilibrium,
)
from Basilisk.utilities import simHelpers
from Basilisk.utilities.supportDataTools.dataFetcher import DataFile, get_path

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import earth_state_msg
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.charging import PlasmaSection


def build_charging(ctx: SimContext) -> None:
    """Build the plasma, the potentials and the electrostatic forces."""
    charged = [b for b in ctx.bundles.values() if b.config.charging is not None]
    if not charged:
        return
    equilibrium = [
        b
        for b in charged
        if b.config.charging and b.config.charging.potential == "equilibrium"
    ]
    plasma = ctx.config.plasma
    flux_msg = _build_plasma(ctx, charged[0], plasma) if plasma is not None else None
    solved: dict[str, Any] = {}
    if equilibrium:
        if plasma is None or flux_msg is None:
            raise BuildError('potential = "equilibrium" needs a [plasma] section')
        pair = _build_equilibrium(ctx, charged, plasma, flux_msg)
        solved = {b.config.name: pair[b.config.name] for b in equilibrium}
    dynamic = [
        b
        for b in charged
        if b.config.charging and b.config.charging.potential == "dynamic"
    ]
    if dynamic:
        solved = _build_dynamic(ctx, dynamic, plasma)

    msm = msmForceTorque.MsmForceTorque()
    msm.ModelTag = "electrostatics"
    for index, bundle in enumerate(charged):
        cfg = bundle.config.charging
        assert cfg is not None
        name = bundle.config.name
        msm.addSpacecraftToModel(
            bundle.sc.scStateOutMsg,
            messaging.DoubleVector([s.radius for s in cfg.spheres]),
            simHelpers.npList2EigenXdVector(
                [np.asarray(s.position_B, dtype=float) for s in cfg.spheres]
            ),
        )
        volt_msg = solved.get(name)
        if volt_msg is None:
            volt_msg = messaging.VoltMsg().write(
                messaging.VoltMsgPayload(voltage=float(cfg.voltage or 0.0))  # ty: ignore
            )
            ctx.hold(volt_msg)
        msm.voltInMsgs[index].subscribeTo(volt_msg)
        ctx.add_scenario_recorder(f"{name}.potential", volt_msg)
        if cfg.estimate is not None:
            meter = simpleVoltEstimator.SimpleVoltEstimator()
            meter.ModelTag = f"{name}_voltEstimator"
            meter.PMatrix = [cfg.estimate.sigma_v]
            meter.walkBounds = [cfg.estimate.bound_v]
            meter.voltInMsg.subscribeTo(volt_msg)
            ctx.add_dyn(meter)
            ctx.register_tag(meter.ModelTag, meter)
            ctx.add_scenario_recorder(f"{name}.potential_estimate", meter.voltOutMsg)
    ctx.add_dyn(msm)
    ctx.register_tag(msm.ModelTag, msm)
    for index, bundle in enumerate(charged):
        name = bundle.config.name
        effector = extForceTorque.ExtForceTorque()
        effector.ModelTag = f"{name}_electrostatic"
        effector.cmdForceInertialInMsg.subscribeTo(msm.eForceOutMsgs[index])
        bundle.electrostatic_force = msm.eForceOutMsgs[index]
        effector.cmdTorqueInMsg.subscribeTo(msm.eTorqueOutMsgs[index])
        bundle.sc.addDynamicEffector(effector)
        ctx.add_dyn(effector)
        ctx.register_tag(effector.ModelTag, effector)
        ctx.add_scenario_recorder(
            f"{name}.electrostatic_force", msm.eForceOutMsgs[index]
        )
        ctx.add_scenario_recorder(
            f"{name}.electrostatic_torque", msm.eTorqueOutMsgs[index]
        )


def _build_dynamic(
    ctx: SimContext, bundles: list[SpacecraftBundle], plasma: PlasmaSection | None
) -> dict[str, Any]:
    """Integrate the pair's potentials from their currents; return each by name.

    The vehicle with a beam is Basilisk's servicer, else the first of the pair.
    """
    pair = sorted(bundles, key=lambda b: b.config.charging.beam is None)  # ty: ignore
    module = spacecraftChargingDynamics.SpacecraftChargingDynamics()
    module.ModelTag = "chargingDynamics"
    thermal = (plasma or PlasmaSection()).thermal
    module.setTempElectrons(thermal.electron_temperature_eV)
    module.setDensityElectrons(thermal.electron_density)
    module.setTempIons(thermal.ion_temperature_eV)
    module.setDensityIons(thermal.ion_density)
    module.setBulkVelocityIons(thermal.ion_bulk_velocity)
    module.setTempPhotoelectrons(thermal.photoelectron_temperature_eV)
    module.setFluxPhotoelectrons(thermal.photoelectron_flux)
    messages = {}
    for role, bundle in zip(("servicer", "target"), pair, strict=True):
        cfg = bundle.config.charging
        assert cfg is not None
        name = bundle.config.name
        getattr(module, f"set{role.capitalize()}PotentialInit")(
            float(cfg.voltage or 0.0)
        )
        getattr(module, f"set{role.capitalize()}Capacitance")(cfg.capacitance_F)
        getattr(module, f"{role}StateInMsg").subscribeTo(bundle.sc.scStateOutMsg)
        surface, sunlit = _exposed_areas(ctx, bundle)
        getattr(module, f"{role}SurfaceAreaInMsg").subscribeTo(surface)
        getattr(module, f"{role}SunlitAreaInMsg").subscribeTo(sunlit)
        for stream, current in (
            ("photoelectric_current", "PhotoelectricCurrent"),
            ("plasma_electron_current", "PlasmaElectronCurrent"),
            ("plasma_ion_current", "PlasmaIonCurrent"),
            ("beam_current", "EBCurrent"),
        ):
            ctx.add_scenario_recorder(
                f"{name}.{stream}", getattr(module, f"{role}{current}OutMsg")
            )
        messages[name] = getattr(module, f"{role}PotentialOutMsg")
        if cfg.beam is not None:
            beam = messaging.ElectronBeamMsgPayload()
            beam.energyEB = cfg.beam.energy_eV
            beam.currentEB = cfg.beam.current_A
            beam.alphaEB = cfg.beam.alpha
            beam_msg = messaging.ElectronBeamMsg().write(beam)
            ctx.hold(beam_msg)
            module.electronBeamInMsg.subscribeTo(beam_msg)
    # Ahead of the force model, which reads the potentials it writes.
    ctx.add_dyn(module, priority=-2)
    ctx.register_tag(module.ModelTag, module)
    return messages


def _exposed_areas(ctx: SimContext, bundle: SpacecraftBundle) -> tuple[Any, Any]:
    """The vehicle's whole and sunlit areas, fixed or from its facets."""
    cfg = bundle.config.charging
    assert cfg is not None
    name = bundle.config.name
    if cfg.facets is None:
        fixed = []
        for area in (cfg.surface_area, cfg.sunlit_area):
            msg = messaging.ProjectedAreaMsg().write(
                messaging.ProjectedAreaMsgPayload(area=float(area or 0.0))  # ty: ignore
            )
            ctx.hold(msg)
            fixed.append(msg)
        return fixed[0], fixed[1]
    facets = sorted(cfg.facets, key=lambda f: f.body is None)
    model = facetedSpacecraftModel.FacetedSpacecraftModel()
    model.ModelTag = f"{name}_facets"
    model.setNumTotalFacets(len(facets))
    for index, facet in enumerate(facets):
        element = messaging.FacetElementMsgPayload()
        element.area = facet.area
        element.nHat_F = _unit(facet.normal_B)
        element.dcm_F0B = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        hinge = np.asarray(facet.hinge_B if facet.body else [0.0] * 3, dtype=float)
        element.r_FB_B = [float(x) for x in hinge]
        element.r_CopF_F = [float(x) for x in np.asarray(facet.location_B) - hinge]
        element.rotHat_F = _unit(facet.axis_B) if facet.axis_B else [0.0, 0.0, 0.0]
        element_msg = messaging.FacetElementMsg().write(element)
        ctx.hold(element_msg)
        model.facetElementInMsgs[index].subscribeTo(element_msg)
        if facet.body is not None:
            model.addArticulatedFacet(bundle.bodies[facet.body].spinningBodyOutMsg)
    ctx.add_dyn(model)
    ctx.register_tag(model.ModelTag, model)
    area = facetedSpacecraftProjectedArea.FacetedSpacecraftProjectedArea()
    area.ModelTag = f"{name}_sunlitArea"
    area.setNumFacets(len(facets))
    for index in range(len(facets)):
        area.facetElementBodyInMsgs[index].subscribeTo(
            model.facetElementBodyOutMsgs[index]
        )
    area.spacecraftStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    area.sunStateInMsg.subscribeTo(ctx.ensure_sun_msg())
    ctx.add_dyn(area)
    ctx.register_tag(area.ModelTag, area)
    ctx.add_scenario_recorder(f"{name}.surface_area", area.surfaceAreaOutMsg)
    ctx.add_scenario_recorder(f"{name}.sunlit_area", area.totalProjectedAreaOutMsg)
    return area.surfaceAreaOutMsg, area.totalProjectedAreaOutMsg


def _unit(vector: Any) -> list[float]:
    """``vector`` scaled to unit length."""
    array = np.asarray(vector, dtype=float)
    return [float(x) for x in array / np.linalg.norm(array)]


def _build_plasma(
    ctx: SimContext, bundle: SpacecraftBundle, plasma: PlasmaSection
) -> Any:
    """The Denton GEO flux at ``bundle``'s position, recorded as ``plasma.flux``."""
    module = dentonFluxModel.DentonFluxModel()
    module.ModelTag = "plasma"
    module.kpIndex = plasma.kp
    module.numOutputEnergies = plasma.energies
    electrons = get_path(DataFile.DentonGEOData[f"model_e_array_{plasma.data}"])
    ions = get_path(DataFile.DentonGEOData[f"model_i_array_{plasma.data}"])
    module.configureDentonFiles(str(electrons), str(ions))
    module.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    module.earthStateInMsg.subscribeTo(earth_state_msg(ctx, "[plasma]"))
    module.sunStateInMsg.subscribeTo(ctx.ensure_sun_msg())
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    ctx.add_scenario_recorder("plasma.flux", module.fluxOutMsg)
    return module.fluxOutMsg


def _build_equilibrium(
    ctx: SimContext,
    bundles: list[SpacecraftBundle],
    plasma: PlasmaSection,
    flux_msg: Any,
) -> dict[str, Any]:
    """Solve the pair's potentials against the plasma; return each message by name.

    ``bundles`` is the charged pair, the first being Basilisk's servicer.
    """
    module = spacecraftChargingEquilibrium.SpacecraftChargingEquilibrium()
    module.ModelTag = "chargingEquilibrium"
    module.plasmaFluxInMsg.subscribeTo(flux_msg)
    yields = plasma.yields
    count = plasma.energies
    module.setYieldSEEelectron(
        np.asarray(yields.see_electron if yields else [0.0] * count)
    )
    module.setYieldSEEion(np.asarray(yields.see_ion if yields else [0.0] * count))
    module.setYieldBackscattered(
        np.asarray(yields.backscattered if yields else [0.0] * count)
    )
    for index, bundle in enumerate(bundles):
        module.addSpacecraft(bundle.sc.scStateOutMsg)
        cfg = bundle.config.charging
        if cfg is not None and cfg.sunlit_area is not None:
            module.setSunlitAreaDefault(index, cfg.sunlit_area)
    apply_params(module, plasma.params, f"plasma {module.ModelTag!r}")
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    return {
        bundle.config.name: module.voltOutMsgs[index]
        for index, bundle in enumerate(bundles)
    }
