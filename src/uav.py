from __future__ import annotations
import numpy as np


class UAV:
    def __init__(
        self,
        uav_id: int,
        position: list[float] | np.ndarray,
        is_leader: bool = False,
        max_speed: float = 8.0,
    ) -> None:
        self.uav_id = uav_id
        self.position = np.array(position, dtype=float)
        self.velocity = np.zeros(3, dtype=float)
        self.is_leader = is_leader
        self.active = True
        self.assigned_task_id: int | None = None
        self.max_speed = max_speed
        self.trajectory: list[np.ndarray] = [self.position.copy()]

    def apply_velocity(
        self,
        desired_vel: np.ndarray,
        dt: float,
        bounds: tuple[float, float, float],
    ) -> None:
        if not self.active:
            self.velocity[:] = 0.0
            return

        vel = np.array(desired_vel, dtype=float)
        speed = float(np.linalg.norm(vel))
        if speed > self.max_speed:
            vel = vel * (self.max_speed / speed)

        self.velocity = vel
        self.position = np.clip(
            self.position + self.velocity * dt,
            0.0,
            np.array(bounds, dtype=float),
        )

        self.trajectory.append(self.position.copy())
        if len(self.trajectory) > 40:
            self.trajectory.pop(0)

    def fail(self) -> None:
        self.active = False
        self.is_leader = False
        self.velocity[:] = 0.0
        self.assigned_task_id = None