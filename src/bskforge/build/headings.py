#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Body-frame directions to celestial bodies: ``[spacecraft] headings``."""

from __future__ import annotations

from Basilisk.simulation import planetHeading

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.fsw import body_state_msg


def build_headings(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """A ``planetHeading`` per named body, streamed as ``<vehicle>.heading_<body>``."""
    name = bundle.config.name
    for body in bundle.config.headings:
        module = planetHeading.PlanetHeading()
        module.ModelTag = f"{name}_heading_{body.lower()}"
        module.planetPositionInMsg.subscribeTo(
            body_state_msg(ctx, body, f"spacecraft {name!r} heading")
        )
        module.spacecraftStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.add_scenario_recorder(
            f"{name}.heading_{body.lower()}", module.planetHeadingOutMsg
        )
