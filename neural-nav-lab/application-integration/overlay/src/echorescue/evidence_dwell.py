"""Opt-in offline evidence-completion experiment; never used by live launchers."""
from collections import Counter

from echorescue.config import SimulationConfig
from echorescue.coordination import FrontierAssignment
from echorescue.models import DroneStatus, Position
from echorescue.multi_simulation import DroneRuntime
from echorescue.rescue_qualification_benchmark import EndToEndSimulation


class EvidenceDwellSimulation(EndToEndSimulation):
    """Spend at most two extra cycles per sighting location, six per drone.

    Only current, local positive sensor observations can request a stationary
    cycle. Existing detector and observer evidence rules remain authoritative.
    The normal movement resolver and execution energy guards still run.
    """

    def __init__(self, config: SimulationConfig, enabled: bool = False) -> None:
        if (config.knowledge_mode != 'shared' or config.survivor_sensor != 'visual'
                or config.smoke_profile != 'off' or config.perception_noise != 'off'
                or config.uncertainty_profile != 'off' or config.failure_schedule):
            raise ValueError('dwell experiment requires clean static shared visual grid missions')
        super().__init__(config, False)
        self.dwell_enabled = enabled
        self.dwell_per_person: Counter[tuple[str, Position]] = Counter()
        self.dwell_per_drone: Counter[str] = Counter()
        self.dwell_decisions: list[dict[str, object]] = []

    def _pending_dwell(self, runtime: DroneRuntime) -> Position | None:
        drone = runtime.drone.identifier
        if (not self.dwell_enabled or runtime.drone.status is not DroneStatus.EXPLORE
                or runtime.holding_for_relay or runtime.yield_hold_until_step > self.steps
                or self.dwell_per_drone[drone] >= 6):
            return None
        backed = {finding.cell for finding in self.evidence.findings.values()}
        # Reading recorded local positives avoids consulting world survivors or
        # ground-truth visibility when choosing an action.
        candidates = sorted(cell for cell, step in runtime.last_survivor_observation_step.items()
                            if step == self.steps and cell not in backed
                            and self.dwell_per_person[drone, cell] < 2)
        return candidates[0] if candidates else None

    def _allocate_frontiers(self) -> dict[str, FrontierAssignment]:
        # A detector claim can precede fresh observer support. Allow that final
        # bounded completion cycle before the normal no-frontier return path.
        if (not self.occupancy_map.frontiers()
                and not (self._detected_survivors - self._confirmed_survivors)
                and any(self._pending_dwell(r) is not None for r in self._ordered_runtimes())):
            return {}
        return super()._allocate_frontiers()

    def _plan_explore_intention(
        self, runtime: DroneRuntime, assignment: FrontierAssignment | None
    ) -> Position:
        cell = self._pending_dwell(runtime)
        if cell is not None:
            path = self._known_return_path(runtime, avoid_other_drones=False)
            cost = self.config.wait_energy_cost + self.config.sensor_energy_cost
            affordable = path is not None and runtime.battery.permits_return_reserve(
                cost, self._return_energy_cost(runtime, path) + self._return_coordination_allowance(runtime),
                self.config.energy_safety_reserve)
            drone = runtime.drone.identifier
            self.dwell_decisions.append({'step': self.steps, 'drone': drone,
                'cell': [cell.x, cell.y], 'origin': [runtime.drone.position.x, runtime.drone.position.y],
                'accepted': affordable, 'whole_action_cost': cost,
                'remaining_before': runtime.battery.remaining})
            if affordable:
                self.dwell_per_person[drone, cell] += 1
                self.dwell_per_drone[drone] += 1
                return runtime.drone.position
        return super()._plan_explore_intention(runtime, assignment)
