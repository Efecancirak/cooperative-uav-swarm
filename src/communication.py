from __future__ import annotations
import networkx as nx
import numpy as np
from src.uav import UAV


class CommunicationNetwork:
    def __init__(
        self,
        comm_range: float = 45.0,
        packet_loss_prob: float = 0.0,
        delay_steps: int = 0,
        seed: int = 42,
    ) -> None:
        self.comm_range = comm_range
        self.packet_loss_prob = packet_loss_prob
        self.delay_steps = delay_steps
        self.rng = np.random.default_rng(seed)
        self.graph = nx.Graph()
        self.message_count = 0
        # Alt grup kopması: bu kümedeki İHA'lar kümenin dışındakilerle haberleşemez
        # (ör. dağ/bina arkasında kalma veya bölgesel karıştırma - jamming)
        self.isolated_group: set[int] = set()
        self._state_history: dict[int, list[np.ndarray]] = {}

    def record_states(self, uavs: list[UAV]) -> None:
        max_len = max(self.delay_steps + 2, 2)
        for u in uavs:
            if not u.active:
                continue
            hist = self._state_history.setdefault(u.uav_id, [])
            hist.append(u.position.copy())
            if len(hist) > max_len:
                hist.pop(0)

    def get_delayed_position(self, uav_id: int) -> np.ndarray | None:
        hist = self._state_history.get(uav_id)
        if not hist:
            return None
        idx = max(0, len(hist) - 1 - self.delay_steps)
        return hist[idx]

    def build_graph(self, uavs: list[UAV]) -> nx.Graph:
        self.graph.clear()
        active_uavs = [u for u in uavs if u.active]

        for u in active_uavs:
            self.graph.add_node(u.uav_id)

        for i in range(len(active_uavs)):
            for j in range(i + 1, len(active_uavs)):
                u1, u2 = active_uavs[i], active_uavs[j]
                if (u1.uav_id in self.isolated_group) != (u2.uav_id in self.isolated_group):
                    continue  # bağlantı kopuk: iki farklı alt grup arasında mesaj geçmez
                dist = float(np.linalg.norm(u1.position - u2.position))
                if dist <= self.comm_range:
                    self.message_count += 1
                    if self.rng.random() >= self.packet_loss_prob:
                        self.graph.add_edge(u1.uav_id, u2.uav_id, weight=dist)

        return self.graph

    def get_neighbors(self, uav_id: int) -> list[int]:
        if uav_id not in self.graph:
            return []
        return list(self.graph.neighbors(uav_id))

    def get_edges(self) -> list[tuple[int, int]]:
        return list(self.graph.edges())

    def component_of(self, uav_id: int) -> set[int]:
        """Bu İHA'ya (çok atlamalı) mesajla ulaşılabilen İHA'lar kümesi."""
        if uav_id not in self.graph:
            return set()
        return set(nx.node_connected_component(self.graph, uav_id))

    def get_connected_components(self) -> list[set[int]]:
        return list(nx.connected_components(self.graph))
