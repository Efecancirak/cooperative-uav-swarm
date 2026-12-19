from __future__ import annotations
import numpy as np
from src.uav import UAV
from src.communication import CommunicationNetwork


def generate_formation_offsets(
    num_uavs: int, spacing: float = 7.0, shape: str = "v"
) -> list[np.ndarray]:
    offsets: list[np.ndarray] = []
    if num_uavs <= 0:
        return offsets

    if shape == "circle":
        radius = max(spacing, (num_uavs * spacing) / (2.0 * np.pi))
        for i in range(num_uavs):
            angle = 2.0 * np.pi * i / num_uavs
            offsets.append(
                np.array([radius * np.cos(angle), radius * np.sin(angle), 0.0], dtype=float)
            )
        base = offsets[0].copy()
        return [o - base for o in offsets]

    for i in range(num_uavs):
        if i == 0:
            offsets.append(np.zeros(3, dtype=float))
        elif shape == "line":
            offsets.append(np.array([0.0, i * spacing, 0.0], dtype=float))
        else:  # V formasyonu
            rank = (i + 1) // 2
            side = 1.0 if i % 2 == 1 else -1.0
            offsets.append(
                np.array([-rank * spacing * 0.8, side * rank * spacing, 0.0], dtype=float)
            )
    return offsets


def compute_control_velocity(
    uav: UAV,
    active_uavs: list[UAV],
    offset_map: dict[int, np.ndarray],
    comm: CommunicationNetwork,
    target_pos: np.ndarray | None,
    mode: str = "fast_scan",
    safe_distance: float = 6.0,
    k_goal: float = 0.85,
    k_form: float = 0.95,
    k_sep: float = 12.0,
) -> np.ndarray:
    # 1. Hedefe yönelim kuvveti
    v_goal = np.zeros(3, dtype=float)
    if target_pos is not None:
        diff = target_pos - uav.position
        dist = float(np.linalg.norm(diff))
        if dist > 1e-6:
            goal_speed = min(k_goal * dist, 6.5)
            v_goal = (diff / dist) * goal_speed

    # 2. Consensus tabanlı formasyon kuvveti (gecikmeli komşu konumlarını kullanır)
    v_form = np.zeros(3, dtype=float)
    if mode == "formation":
        neighbors = comm.get_neighbors(uav.uav_id)
        count = 0
        for nid in neighbors:
            if nid not in offset_map:
                continue
            n_pos = comm.get_delayed_position(nid)
            if n_pos is None:
                continue
            desired_rel = offset_map[nid] - offset_map[uav.uav_id]
            v_form += (n_pos - uav.position) - desired_rel
            count += 1
        if count > 0:
            v_form = k_form * (v_form / count)

    # 3. Yapay potansiyel alan tabanlı çarpışma önleme (ayrılma kuralı)
    v_sep = np.zeros(3, dtype=float)
    for other in active_uavs:
        if other.uav_id == uav.uav_id:
            continue
        diff = uav.position - other.position
        dist = float(np.linalg.norm(diff))
        if dist < safe_distance:
            if dist < 1e-5:
                direction = np.array(
                    [uav.uav_id - other.uav_id, 0.5, 0.2], dtype=float
                )
                direction /= float(np.linalg.norm(direction))
                dist = 0.5
            else:
                direction = diff / dist
            repulsion = k_sep * (safe_distance - dist) / max(dist, 0.5)
            v_sep += direction * repulsion

    sep_norm = float(np.linalg.norm(v_sep))
    if sep_norm > 14.0:
        v_sep = v_sep * (14.0 / sep_norm)

    return v_goal + v_form + v_sep


def compute_formation_error(
    active_uavs: list[UAV], offsets: list[np.ndarray]
) -> float:
    if len(active_uavs) < 2:
        return 0.0
    leader = active_uavs[0]
    errors: list[float] = []
    for i in range(1, len(active_uavs)):
        actual_rel = active_uavs[i].position - leader.position
        desired_rel = offsets[i] - offsets[0]
        errors.append(float(np.linalg.norm(actual_rel - desired_rel)))
    return float(np.mean(errors))