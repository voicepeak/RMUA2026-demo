"""Record the model_3300 probe's evidence and input provenance."""
import hashlib
import json
import math

import numpy as np


def run_provenance(model, centerlines):
    course = [{"file": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
              for path in centerlines]
    return {
        "model_sha256": hashlib.sha256(model.read_bytes()).hexdigest(),
        "centerline": course[0]["file"],
        "centerline_sha256": course[0]["sha256"],
        "course_centerlines": course,
    }


class EvidenceError(RuntimeError):
    """The diagnostic run cannot be recorded."""


class RunEvidence:
    def __init__(self, run_dir):
        self.actions_path = run_dir / "joint_actions.jsonl"
        self.commands_path = run_dir / "joint_commands.jsonl"
        self.summary_path = run_dir / "joint_summary.json"
        self.actions = self.commands = None

    @property
    def started(self):
        return self.actions is not None

    @staticmethod
    def _close(stream):
        try:
            stream.close()
        except OSError as error:
            raise EvidenceError(f"EVIDENCE_CLOSE {stream.name}: {error}") from error

    @classmethod
    def _open(cls, stack, path):
        try:
            stream = path.open("x", encoding="utf-8")
        except OSError as error:
            raise EvidenceError(f"EVIDENCE_OPEN {path.name}: {error}") from error
        stack.callback(cls._close, stream)
        return stream

    def start(self, stack):
        for path in (self.actions_path, self.commands_path, self.summary_path):
            if path.exists():
                raise EvidenceError(f"EVIDENCE_EXISTS {path.name}")
        self.actions = self._open(stack, self.actions_path)

    def start_commands(self, stack):
        self.commands = self._open(stack, self.commands_path)

    @staticmethod
    def _write_row(stream, row):
        try:
            stream.write(json.dumps(row) + "\n")
        except OSError as error:
            raise EvidenceError(f"EVIDENCE_WRITE {stream.name}: {error}") from error

    def record_action(self, state, action, target, *, gate, gates, station, segment, offset, heading):
        stamp = state.metadata.stamp
        self._write_row(self.actions, {
            "stamp": stamp,
            "action": action.tolist(),
            "gate_center_ned": gate.center.tolist() if gate is not None else None,
            "gate_normal_ned": gate.normal.tolist() if gate is not None else None,
            "gate_age_s": stamp - gate.stamp if gate is not None else None,
            "gate_input": target[0].tolist(),
            "observed_gate_centers_ned": [item.center.tolist() for item in gates],
            "route_station_m": station,
            "route_segment": segment,
            "route_offset_m": float(np.linalg.norm(offset)),
            "route_heading_deg": math.degrees(heading),
            "state_health": state.health.value,
            "position_ned": state.position_ned,
        })

    def record_command(self, state, elapsed, values, phase, action, crossings):
        native_sent = phase == "actor"
        self._write_row(self.commands, {
            "stamp": state.metadata.stamp,
            "elapsed_s": elapsed,
            "position_ned": state.position_ned,
            "vel_cmd": values,
            "actor": native_sent,
            "phase": phase,
            "native_action_sent": native_sent,
            "model_velocity_frd": action.tolist() if native_sent else None,
            "measured_speed_mps": float(np.linalg.norm(state.velocity_ned)),
            "estimated_gate_crossings": crossings,
        })

    def write_summary(self, summary):
        try:
            with self.summary_path.open("x", encoding="utf-8") as stream:
                json.dump(summary, stream, indent=2)
                stream.write("\n")
        except OSError as error:
            raise EvidenceError(f"EVIDENCE_SUMMARY {self.summary_path.name}: {error}") from error
