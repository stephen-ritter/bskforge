#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Uploaded ephemerides: the vehicle's own orbit fitted for its flight software.

The fit is of a two-body prediction from the initial state, so it parts from
the truth as perturbations act; past ``span_s`` it holds its end values.
"""

from __future__ import annotations

from itertools import pairwise
from typing import Any

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import chebyPosEphem, ephemNavConverter, oeStateEphem
from Basilisk.utilities import orbitalMotion

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.errors import BuildError
from bskforge.schema.fsw import EphemerisNavConfig

#: Samples fitted per record.
SAMPLES = 200


def build_ephemeris_nav(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: EphemerisNavConfig
) -> Any:
    """Return the ``NavTransMsg`` that ``ephemNavConverter`` makes from the fit."""
    name = bundle.config.name
    mu = ctx.central_mu
    if mu is None:
        raise BuildError(f"spacecraft {name!r}: ephemeris_nav needs a central body")
    r0 = np.asarray(bundle.sc.hub.r_CN_NInit, dtype=float).ravel()
    v0 = np.asarray(bundle.sc.hub.v_CN_NInit, dtype=float).ravel()
    span = cfg.span_s or ctx.config.simulation.duration
    edges = np.linspace(0.0, span, cfg.records + 1)
    clock = messaging.TDBVehicleClockCorrelationMsg().write(
        messaging.TDBVehicleClockCorrelationMsgPayload()  # ty: ignore
    )
    bundle.held.append(clock)
    if cfg.model == "chebyshev":
        module = chebyPosEphem.chebyPosEphem()
        records = [
            _position_record(mu, r0, v0, lo, hi, cfg) for lo, hi in _pairs(edges)
        ]
        out_msg = module.posFitOutMsg
    else:
        module = oeStateEphem.oeStateEphem()
        module.muCentral = mu
        records = [_element_record(mu, r0, v0, lo, hi, cfg) for lo, hi in _pairs(edges)]
        out_msg = module.stateFitOutMsg
    module.ModelTag = f"{name}_ephemerisFit"
    # Unused records repeat the last: the module takes the record whose midpoint
    # is nearest, and an empty record's midpoint is 0.
    module.ephArray = records + [records[-1]] * (len(module.ephArray) - len(records))
    module.clockCorrInMsg.subscribeTo(clock)
    # Ahead of the default-priority FSW stack, which reads the estimate it feeds.
    ctx.add_fsw(module, priority=40)
    ctx.register_tag(module.ModelTag, module)
    converter = ephemNavConverter.ephemNavConverter()
    converter.ModelTag = f"{name}_ephemNavConverter"
    converter.ephInMsg.subscribeTo(out_msg)
    ctx.add_fsw(converter, priority=39)
    ctx.register_tag(converter.ModelTag, converter)
    ctx.add_scenario_recorder(
        f"{name}.ephemeris_nav", converter.stateOutMsg, task=FSW_TASK
    )
    return converter.stateOutMsg


def _pairs(edges: np.ndarray) -> list[tuple[float, float]]:
    """Consecutive ``(start, end)`` pairs of ``edges``."""
    return [(float(a), float(b)) for a, b in pairwise(edges)]


def _samples(lo: float, hi: float) -> tuple[np.ndarray, np.ndarray]:
    """Chebyshev nodes on ``[-1, 1]`` and the times they stand for."""
    nodes = np.cos(np.pi * (np.arange(SAMPLES) + 0.5) / SAMPLES)
    return nodes, 0.5 * (lo + hi) + 0.5 * (hi - lo) * nodes


def _predict(mu: float, r0: np.ndarray, v0: np.ndarray, t: float) -> Any:
    """Two-body elements at time ``t`` from the initial state."""
    elements: Any = orbitalMotion.rv2elem(mu, r0, v0)
    n = np.sqrt(mu / abs(elements.a) ** 3)
    if elements.e < 1.0:
        mean = orbitalMotion.E2M(orbitalMotion.f2E(elements.f, elements.e), elements.e)
        elements.f = orbitalMotion.E2f(
            orbitalMotion.M2E(mean + n * t, elements.e), elements.e
        )
    else:
        mean = orbitalMotion.H2N(orbitalMotion.f2H(elements.f, elements.e), elements.e)
        elements.f = orbitalMotion.H2f(
            orbitalMotion.N2H(mean + n * t, elements.e), elements.e
        )
    return elements


def _position_record(
    mu: float,
    r0: np.ndarray,
    v0: np.ndarray,
    lo: float,
    hi: float,
    cfg: EphemerisNavConfig,
) -> Any:
    """A ``chebyPosEphem`` record fitting the position over ``[lo, hi]``."""
    nodes, times = _samples(lo, hi)
    positions = np.array(
        [orbitalMotion.elem2rv(mu, _predict(mu, r0, v0, t))[0] for t in times]
    )
    record = chebyPosEphem.ChebyEphemRecord()
    record.nChebCoeff = cfg.coefficients
    record.ephemTimeMid = 0.5 * (lo + hi)
    record.ephemTimeRad = 0.5 * (hi - lo)
    coeffs = [
        np.polynomial.chebyshev.chebfit(nodes, positions[:, axis], cfg.coefficients - 1)
        for axis in range(3)
    ]
    flat = np.concatenate(coeffs)
    record.posChebyCoeff = [float(c) for c in flat] + [0.0] * (
        chebyPosEphem.MAX_CHEB_COEFF - flat.size
    )
    return record


def _element_record(
    mu: float,
    r0: np.ndarray,
    v0: np.ndarray,
    lo: float,
    hi: float,
    cfg: EphemerisNavConfig,
) -> Any:
    """An ``oeStateEphem`` record fitting the elements over ``[lo, hi]``."""
    nodes, times = _samples(lo, hi)
    predicted = [_predict(mu, r0, v0, t) for t in times]
    elliptic = predicted[0].e < 1.0
    to_mean = orbitalMotion.E2M if elliptic else orbitalMotion.H2N
    to_eccentric = orbitalMotion.f2E if elliptic else orbitalMotion.f2H
    anomaly = np.unwrap([to_mean(to_eccentric(el.f, el.e), el.e) for el in predicted])
    series = {
        "rPeriapCoeff": [el.a * (1.0 - el.e) for el in predicted],
        "eccCoeff": [el.e for el in predicted],
        "incCoeff": [el.i for el in predicted],
        # Unwrapped: an angle at 0 or 2*pi flips between them from sample to sample.
        "argPerCoeff": list(np.unwrap([el.omega for el in predicted])),
        "RAANCoeff": list(np.unwrap([el.Omega for el in predicted])),
        "anomCoeff": list(anomaly),
    }
    record = oeStateEphem.ChebyOERecord()
    record.nChebCoeff = cfg.coefficients
    record.ephemTimeMid = 0.5 * (lo + hi)
    record.ephemTimeRad = 0.5 * (hi - lo)
    record.anomalyFlag = 1
    for field, values in series.items():
        fit = np.polynomial.chebyshev.chebfit(nodes, values, cfg.coefficients - 1)
        setattr(
            record,
            field,
            [float(c) for c in fit] + [0.0] * (oeStateEphem.MAX_OE_COEFF - fit.size),
        )
    return record
