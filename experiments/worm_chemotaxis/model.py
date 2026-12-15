"""Point-agent model of C. elegans salt chemotaxis on the zombiebubble swarm.

The values are fixed by PROTOCOL.md.  Units: mm, s, mM.
"""
from __future__ import annotations

import ctypes
from dataclasses import dataclass

import numpy as np

from zombiebubble.simulation import Swarm

# Movement (Iino and Yoshida 2009).
DT = 0.6
SPEED = 0.12
CURVE_SD = 32.3             # deg/mm
GUIDEPOST_STEPS = 20        # 12 s
WEATHERVANE_GAIN = 12.7     # (deg/mm) per (mM/mm)
BASAL_PIROUETTE = 0.0197    # 1/s

# Salt field.
SPOT_UMOL = 2.5
SPOT_AGES = (19 * 3600.0, 4 * 3600.0)
DIFFUSION = 1.5e-3          # mm^2/s
THICKNESS = 1.8             # mm

# Assay.
AGENTS = 30
STEPS = 2000                # 20 minutes
PLATE_RADIUS = 45.0
SOURCE = np.array([22.0, 0.0])
CONTROL = -SOURCE
REGION_RADIUS = 10.0
DROP_RADIUS = 2.0

# Social layer.
COHESION_RADIUS = 5.0
SEPARATION_RADIUS = 1.0
FORCE_RATIO = (1.0, 0.6, 1.5)   # cohesion, alignment, separation


@dataclass(frozen=True)
class Condition:
    pirouette: bool = True
    weathervane: bool = True
    valence: int = 1        # +1 attraction, -1 avoidance
    force: float = 0.0      # k
    alpha: float = 0.0      # sharing coefficient
    ratio: tuple = FORCE_RATIO  # changed only by explore.py


def salt(pos: np.ndarray, elapsed: float) -> tuple[np.ndarray, np.ndarray]:
    """Concentration (mM) and its gradient (mM/mm) at each position."""
    rel = pos - SOURCE
    r2 = np.sum(rel * rel, axis=1)
    conc = np.zeros(len(pos))
    grad = np.zeros_like(pos)
    for age in SPOT_AGES:
        t = age + elapsed
        spread = 4.0 * DIFFUSION * t
        # umol / mm^3 = mol/L, hence the factor 1000 for mM.
        c = 1000.0 * SPOT_UMOL / (4.0 * np.pi * THICKNESS * DIFFUSION * t)
        c = c * np.exp(-r2 / spread)
        conc += c
        grad += (-2.0 / spread) * c[:, None] * rel
    return conc, grad


def pirouette_rate(dcdt: np.ndarray) -> np.ndarray:
    """Pirouettes per second as a function of dC/dt (mM/s)."""
    return 0.023 / (0.40 + np.exp(140.0 * dcdt)) + 0.0033


class Randomness:
    """All random numbers of one plate, drawn before the run.

    Drawing them up front makes plate i use identical numbers in every
    condition.
    """

    def __init__(self, seed: int, agents: int = AGENTS, steps: int = STEPS):
        rng = np.random.default_rng(seed)
        radius = DROP_RADIUS * np.sqrt(rng.random(agents))
        angle = rng.uniform(-np.pi, np.pi, agents)
        self.start = np.column_stack([radius * np.cos(angle), radius * np.sin(angle)])
        self.heading = rng.uniform(-np.pi, np.pi, agents)
        self.guideposts = rng.normal(0.0, CURVE_SD, (steps // GUIDEPOST_STEPS + 2, agents))
        self.pirouette = rng.random((steps, agents))
        self.new_heading = rng.uniform(-np.pi, np.pi, (steps, agents))


def reflect_at_wall(pos: np.ndarray, theta: np.ndarray) -> None:
    """Mirror, in place, the agents that have crossed the rim of the plate."""
    dist = np.linalg.norm(pos, axis=1)
    out = dist > PLATE_RADIUS
    if not out.any():
        return
    normal = pos[out] / dist[out, None]
    heading = np.column_stack([np.cos(theta[out]), np.sin(theta[out])])
    heading -= 2.0 * np.sum(heading * normal, axis=1)[:, None] * normal
    theta[out] = np.arctan2(heading[:, 1], heading[:, 0])
    pos[out] = normal * PLATE_RADIUS


def simulate(cond: Condition, seed: int, agents: int = AGENTS, steps: int = STEPS) -> dict:
    """Run one plate and return its metrics."""
    rnd = Randomness(seed, agents, steps)
    pos = rnd.start.copy()
    theta = rnd.heading.copy()

    swarm = Swarm(agents)
    swarm.set_cohesion_radius(COHESION_RADIUS)
    swarm.set_separation_radius(SEPARATION_RADIUS)
    swarm.set_cohesion_weight(cond.force * cond.ratio[0])
    swarm.set_alignment_weight(cond.force * cond.ratio[1])
    swarm.set_separation_weight(cond.force * cond.ratio[2])
    swarm.set_max_speed(10.0)   # the speed is fixed below, not by the engine

    # Buffers shared with the library (x, y, z per agent; the plate is x-z).
    positions = np.zeros((agents, 3), np.float32)
    velocities = np.zeros((agents, 3), np.float32)
    signal = np.zeros(agents, np.float32)
    shared = np.zeros(agents, np.float32)
    positions_c = np.ctypeslib.as_ctypes(positions.reshape(-1))
    velocities_c = np.ctypeslib.as_ctypes(velocities.reshape(-1))
    signal_c = np.ctypeslib.as_ctypes(signal)
    shared_c = np.ctypeslib.as_ctypes(shared)

    previous = salt(pos, 0.0)[0]
    dropped = 0

    for step in range(steps):
        positions[:, 0] = pos[:, 0]
        positions[:, 2] = pos[:, 1]
        swarm.set_positions_from(positions_c)

        conc, grad = salt(pos, step * DT)
        dcdt = (conc - previous) / DT
        previous = conc
        if cond.alpha > 0.0:
            signal[:] = dcdt
            dropped += swarm.diffuse_scalar(signal_c, shared_c, cond.alpha)
            dcdt = shared.astype(np.float64)

        # Gradual curving: random part, plus the weathervane bias.
        post, rest = divmod(step, GUIDEPOST_STEPS)
        low, high = rnd.guideposts[post], rnd.guideposts[post + 1]
        curve = low + (high - low) * (rest / GUIDEPOST_STEPS)
        if cond.weathervane:
            normal_gradient = -np.sin(theta) * grad[:, 0] + np.cos(theta) * grad[:, 1]
            curve = curve + cond.valence * WEATHERVANE_GAIN * normal_gradient
        theta = theta + np.radians(curve * SPEED * DT)

        # Pirouettes.
        rate = pirouette_rate(cond.valence * dcdt) if cond.pirouette else BASAL_PIROUETTE
        turn = rnd.pirouette[step] < rate * DT
        theta = np.where(turn, rnd.new_heading[step], theta)

        # Flocking forces change the heading; the speed stays constant.
        if cond.force > 0.0:
            velocities[:, 0] = SPEED * np.cos(theta)
            velocities[:, 2] = SPEED * np.sin(theta)
            swarm.set_velocities_from(velocities_c)
            swarm.step(DT)
            swarm.velocities_into(velocities_c)
            theta = np.arctan2(velocities[:, 2], velocities[:, 0]).astype(np.float64)

        pos = pos + SPEED * DT * np.column_stack([np.cos(theta), np.sin(theta)])
        reflect_at_wall(pos, theta)

    near_source = np.linalg.norm(pos - SOURCE, axis=1) < REGION_RADIUS
    near_control = np.linalg.norm(pos - CONTROL, axis=1) < REGION_RADIUS
    gaps = np.linalg.norm(pos[:, None, :] - pos[None, :, :], axis=2)
    return {
        "ci": float(near_source.mean() - near_control.mean()),
        "progress": float(pos[:, 0].mean() / SOURCE[0]),
        "neighbours": float(((gaps < COHESION_RADIUS).sum(axis=1) - 1).mean()),
        "dropped": int(dropped),
    }
