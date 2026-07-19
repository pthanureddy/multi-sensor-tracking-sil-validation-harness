"""Executable Python reference for the constant-velocity axis filter math."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class AxisFilter:
    position: float
    velocity: float
    p00: float
    p01: float
    p10: float
    p11: float

    @classmethod
    def initialized(
        cls,
        position: float,
        velocity: float,
        position_variance: float,
        velocity_variance: float,
    ) -> "AxisFilter":
        return cls(position, velocity, position_variance, 0.0, 0.0, velocity_variance)

    def predict(self, delta_seconds: float, acceleration_variance: float) -> None:
        self.position += self.velocity * delta_seconds
        dt2 = delta_seconds * delta_seconds
        dt3 = dt2 * delta_seconds
        dt4 = dt2 * dt2
        old00, old01, old10, old11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = old00 + delta_seconds * (old01 + old10) + dt2 * old11 + 0.25 * dt4 * acceleration_variance
        self.p01 = old01 + delta_seconds * old11 + 0.5 * dt3 * acceleration_variance
        self.p10 = old10 + delta_seconds * old11 + 0.5 * dt3 * acceleration_variance
        self.p11 = old11 + dt2 * acceleration_variance

    def update_position(self, measurement: float, variance: float) -> None:
        innovation_variance = self.p00 + max(variance, 1.0e-9)
        gain_position = self.p00 / innovation_variance
        gain_velocity = self.p10 / innovation_variance
        residual = measurement - self.position
        self.position += gain_position * residual
        self.velocity += gain_velocity * residual
        old00, old01, old10, old11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = (1.0 - gain_position) * old00
        self.p01 = (1.0 - gain_position) * old01
        self.p10 = old10 - gain_velocity * old00
        self.p11 = old11 - gain_velocity * old01

    def update_velocity(self, measurement: float, variance: float) -> None:
        innovation_variance = self.p11 + max(variance, 1.0e-9)
        gain_position = self.p01 / innovation_variance
        gain_velocity = self.p11 / innovation_variance
        residual = measurement - self.velocity
        self.position += gain_position * residual
        self.velocity += gain_velocity * residual
        old00, old01, old10, old11 = self.p00, self.p01, self.p10, self.p11
        self.p00 = old00 - gain_position * old10
        self.p01 = old01 - gain_position * old11
        self.p10 = (1.0 - gain_velocity) * old10
        self.p11 = (1.0 - gain_velocity) * old11

