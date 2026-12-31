"""Editable AI-authored controller proposals. SI units; jaw force is per finger."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Policy:
    samples: int
    height: float
    force: float
    bandwidth: float
    transit: float


def direct(obs, barrier):
    return Policy(1, 0.10, 2, 14, 0.65)


def clearance(obs, barrier):
    return Policy(1, max(0.11, barrier + 0.05), 4, 18, 0.95)


def reference(obs, barrier):
    return Policy(9, max(0.12, barrier + 0.06), 6, 26, 1.2)


POLICIES = dict(direct=direct, clearance=clearance, reference=reference)
