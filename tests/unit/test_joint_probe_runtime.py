"""Check the model_3300 entry point and its evidence failure boundary."""
from contextlib import nullcontext, redirect_stdout
import hashlib
from io import StringIO
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from interfaces.contracts import Health, Metadata
from rl_policy.runtime import official_joint_probe as probe
from rl_policy.runtime.centerline import Centerline, CenterlineCourse
from rl_policy.runtime.evidence import RunEvidence
from rl_policy.runtime.vel_output import VelOutput


def state(stamp, z=-1.8, yaw=0.):
    return SimpleNamespace(
        metadata=Metadata(stamp, stamp + .1, 0, "test"),
        position_ned=(0., 0., z),
        velocity_ned=(0., 0., 0.),
        orientation_wxyz=(math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)),
        health=Health.OK,
    )


def read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


class JointProbeRuntimeTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.model = self.directory / "model.onnx"
        self.model.write_bytes(b"injected actor")
        self.route = self.directory / "route.yaml"
        self.route.write_text("waypoints: [[0, 0, -1.8], [30, 0, -1.8]]\n", encoding="utf-8")
        self.course = CenterlineCourse([Centerline.from_yaml(self.route)])

    def run_probe(self, ticks, continuous=True, failing_log=None):
        args = SimpleNamespace(model=self.model, centerline=[self.route], run_dir=self.directory,
                               continuous=continuous, zero_gates=True, duration=5.)
        snapshots = [state(10.), *(snapshot for current in ticks for snapshot in (current, current))]
        sensors = Mock()
        sensors.read.side_effect = [(snapshot, {}) for snapshot in snapshots]
        inputs = Mock()
        depth = np.ones((1, 1, 20, 80), dtype=np.float32)
        inputs.read.return_value = (), depth
        inputs.current_depth.return_value = depth
        inputs.diagnostics.return_value = {"stereo_pair_events": {}, "pose_rejection_reasons": {}}
        actor = Mock()
        actor.step.return_value = np.array([3., 2., 1.])
        publisher = Mock()
        publisher.get_num_connections.return_value = 1
        rospy = SimpleNamespace(
            init_node=Mock(), get_name=lambda: "probe",
            get_param=lambda _: "test-scene", Publisher=Mock(return_value=publisher),
            is_shutdown=Mock(side_effect=[False] * len(ticks) + [True]),
            Time=SimpleNamespace(from_sec=lambda stamp: stamp),
        )
        rosgraph = SimpleNamespace(Master=lambda _node: SimpleNamespace(
            getSystemState=lambda: ([], [("/airsim_node/drone_1/lidar", ["probe"])], []),
        ))
        lease = Mock(side_effect=lambda *_: nullcontext())
        modules = {
            "rospy": rospy, "rosgraph": rosgraph,
            "control.control_authority.lease": SimpleNamespace(ControlLease=lease, check_graph=Mock()),
        }
        if continuous:
            modules["airsim_ros.msg"] = SimpleNamespace(VelCmd=lambda: SimpleNamespace(header=SimpleNamespace()))
        open_log = RunEvidence._open

        def open_with_fault(stack, path):
            stream = open_log(stack, path)
            if path.name == failing_log:
                return SimpleNamespace(name=stream.name, write=Mock(side_effect=OSError("injected disk failure")))
            return stream

        with patch.dict("sys.modules", modules), patch.multiple(
            probe, FlightSensors=Mock(return_value=sensors), JointObservations=Mock(return_value=inputs),
            JointActor=Mock(return_value=actor), time=SimpleNamespace(monotonic=time.monotonic, sleep=Mock()),
        ), patch.object(RunEvidence, "_open", side_effect=open_with_fault), redirect_stdout(StringIO()):
            code = probe.run(args, self.course)
        sensors.close.assert_called_once()
        inputs.close.assert_called_once()
        summary = json.loads((self.directory / "joint_summary.json").read_text(encoding="utf-8"))
        return code, summary, rospy, publisher, lease

    def test_continuous_probe_records_the_three_phases_and_legacy_payload(self):
        code, summary, rospy, publisher, lease = self.run_probe(
            [state(10.05, z=0.), state(10.1, yaw=math.pi / 2), state(10.2), state(10.25), state(10.31)],
        )
        self.assertEqual(code, 0)
        lease.assert_called_once_with("test-scene", "VEL")
        self.assertEqual(rospy.Publisher.call_args.args[0], "/airsim_node/drone_1/vel_body_cmd")
        publisher.unregister.assert_called_once()
        actions = read_rows(self.directory / "joint_actions.jsonl")
        commands = read_rows(self.directory / "joint_commands.jsonl")
        self.assertEqual([row["phase"] for row in commands], ["beta_climb", "beta_align", "actor", "actor"])
        messages = [call.args[0] for call in publisher.publish.call_args_list]
        self.assertEqual([msg.header.seq for msg in messages], [0, 1, 2, 3])
        self.assertEqual([row["stamp"] for row in actions], [10.2, 10.31])
        self.assertEqual(commands[-1]["vel_cmd"], [3., 2., -1., 0.])
        self.assertEqual((messages[-1].vx, messages[-1].vy, messages[-1].vz), (3., 2., -1.))
        self.assertEqual(actions[0]["action"], [3., 2., 1.])
        self.assertEqual(summary["actor_commands"], summary["native_commands"])
        self.assertEqual(summary["commands"], 4)
        self.assertEqual(summary["model_sha256"], hashlib.sha256(self.model.read_bytes()).hexdigest())
        self.assertIsNone(summary["fault"])

    def test_read_only_probe_has_actions_without_vel_output(self):
        code, summary, rospy, publisher, lease = self.run_probe([state(10.05)], continuous=False)
        self.assertEqual(code, 0)
        self.assertEqual(summary["mode"], "read-only")
        self.assertEqual(summary["actions"], 1)
        self.assertEqual(summary["commands"], 0)
        self.assertFalse((self.directory / "joint_commands.jsonl").exists())
        rospy.Publisher.assert_not_called()
        publisher.publish.assert_not_called()
        lease.assert_not_called()

    def test_action_log_failure_prevents_publication_and_closes_output(self):
        code, summary, _, publisher, _ = self.run_probe(
            [state(10.05)], failing_log="joint_actions.jsonl",
        )
        self.assertEqual(code, 2)
        self.assertIn("EVIDENCE_WRITE", summary["fault"])
        self.assertEqual(summary["commands"], 0)
        publisher.publish.assert_not_called()
        publisher.unregister.assert_called_once()

    def test_command_log_failure_still_counts_the_command_already_published(self):
        code, summary, _, publisher, _ = self.run_probe(
            [state(10.05), state(10.2)], failing_log="joint_commands.jsonl",
        )
        self.assertEqual(code, 2)
        self.assertIn("EVIDENCE_WRITE", summary["fault"])
        self.assertEqual(summary["commands"], 1)
        self.assertEqual(summary["native_commands"], 1)
        publisher.publish.assert_called_once()
        publisher.unregister.assert_called_once()

    def test_existing_evidence_is_not_overwritten(self):
        previous = self.directory / "joint_summary.json"
        previous.write_text("previous result", encoding="utf-8")
        args = SimpleNamespace(run_dir=self.directory, continuous=True, zero_gates=True)
        with redirect_stdout(StringIO()) as stdout:
            code = probe.run(args, self.course)
        self.assertEqual(code, 2)
        self.assertIn("EVIDENCE_EXISTS", json.loads(stdout.getvalue())["fault"])
        self.assertEqual(previous.read_text(encoding="utf-8"), "previous result")
        self.assertFalse((self.directory / "joint_actions.jsonl").exists())

    def test_vel_output_checks_graph_before_publish(self):
        rospy = SimpleNamespace(Time=SimpleNamespace(from_sec=lambda stamp: stamp))
        monitor = Mock()
        monitor.check.side_effect = RuntimeError("ROS_GRAPH_STALE")
        publisher = Mock()
        output = VelOutput(rospy, lambda: SimpleNamespace(header=SimpleNamespace()), publisher, monitor)
        with self.assertRaisesRegex(RuntimeError, "ROS_GRAPH_STALE"):
            output.publish(state(10.1).metadata, 0, (1., 0., 0., 0.))
        publisher.publish.assert_not_called()
