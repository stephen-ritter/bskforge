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
    msmForceTorque,
    simpleVoltEstimator,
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
