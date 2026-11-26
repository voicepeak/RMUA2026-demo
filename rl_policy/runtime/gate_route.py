"""Track the live gates used by the model_3300 joint PPO actor."""

from dataclasses import dataclass

import numpy as np


@dataclass
class WorldGate:
    stamp: float
    center: np.ndarray
    normal: np.ndarray
    observations: int = 1


class ObservedGateRoute:
    def __init__(self, gate):
        self.crossed = 0
        self.next_gate = None
        self.gate = gate
        self.past_current_gate = False

    @property
    def target(self):
        return None if self.past_current_gate else self.gate

    def exit_heading(self):
        axis = self.gate.normal[:2]
        return axis / np.linalg.norm(axis)

    def observe(self, gates, position):
        position = np.asarray(position)
        if not self.past_current_gate and (position - self.gate.center) @ self.gate.normal >= 0.:
            self.past_current_gate = True
            self.crossed += 1
        current_stamp = self.gate.stamp
        for gate in gates:
            offset = gate.center - self.gate.center
            if (gate.stamp > current_stamp and not self.past_current_gate
                    and np.linalg.norm(offset) < 2.):
                self.gate = WorldGate(gate.stamp, .2 * gate.center + .8 * self.gate.center,
                                      gate.normal, gate.observations)
                continue
            exit_heading = self.exit_heading()
            forward_distance = offset[:2] @ exit_heading
            lateral_distance = offset[:2] @ (-exit_heading[1], exit_heading[0])
            ahead = gate.center - position
            # While approaching, reserve the next slot for the immediate successor.
            # After crossing, reacquire from the forward view if that slot was missed.
            follow_visible_gate = self.past_current_gate and ahead[:2] @ exit_heading > 0.
            if (forward_distance >= 8. and (forward_distance <= 32. or follow_visible_gate)
                    and abs(lateral_distance) <= max(5., .6 * forward_distance)
                    and abs(offset[2]) <= max(3., .26 * forward_distance)
                    and ahead @ gate.normal > 0.):
                if self.next_gate is None:
                    self.next_gate = gate
                elif gate.stamp > self.next_gate.stamp:
                    delta = gate.center - self.next_gate.center
                    if np.linalg.norm(delta) < 3. or delta[:2] @ exit_heading < 0.:
                        self.next_gate = gate
        if self.past_current_gate and self.next_gate is not None:
            self.gate = self.next_gate
            self.past_current_gate = False
            self.next_gate = None
