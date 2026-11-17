"""Deployment uses real temporary Git repos; no systemd or hardware commands."""

import importlib.util
import subprocess
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest import mock

import grpc
from hil_interface.grpc_gen import amb_control_pb2 as amb
from hil_interface.grpc_gen import hardware_pb2 as hw
from hil_interface.grpc_gen import rw_control_pb2 as rw


spec = importlib.util.spec_from_file_location("deploy", Path(__file__).parents[1] / "tools/deploy.py")
deploy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(deploy)


class DeploymentTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.source = Path(self.temp.name, "source")
        self.repo = Path(self.temp.name, "production")
        subprocess.run(("git", "init", "-q", "--initial-branch=Interface", str(self.source)), check=True)
        deploy.git(self.source, "config", "user.name", "Deployment test")
        deploy.git(self.source, "config", "user.email", "test@example.invalid")
        self.previous = self.change("interface_package/src/runtime.py", "old = True\n")
        subprocess.run(("git", "clone", "-q", str(self.source), str(self.repo)), check=True)

    def change(self, path, text):
        file = self.source / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text)
        deploy.git(self.source, "add", path)
        deploy.git(self.source, "commit", "-qm", "Test update")
        return deploy.git(self.source, "rev-parse", "HEAD")

    def test_clean_fast_forward_is_accepted_without_mutating_production(self):
        commit = self.change("interface_package/src/runtime.py", "old = False\n")
        self.assertEqual(deploy.preflight(self.source, self.repo, commit), (self.previous, True))
        self.assertEqual(deploy.git(self.repo, "rev-parse", "HEAD"), self.previous)

    def test_wrong_commit_and_same_directory_are_refused(self):
        for source, commit in ((self.source, "bad"), (self.source, "0" * 40),
                               (self.repo, self.previous)):
            with self.subTest(source=source, commit=commit), self.assertRaises(RuntimeError):
                deploy.preflight(source, self.repo, commit)

    def test_local_changes_are_preserved(self):
        file = self.repo / "interface_package/src/runtime.py"
        file.write_text("operator_edit = True\n")
        with self.assertRaisesRegex(RuntimeError, "local changes"):
            deploy.preflight(self.source, self.repo, self.previous)
        self.assertEqual(file.read_text(), "operator_edit = True\n")

    def test_wrong_branch_is_refused(self):
        deploy.git(self.repo, "checkout", "-qb", "operator-work")
        with self.assertRaisesRegex(RuntimeError, "branch Interface"):
            deploy.preflight(self.source, self.repo, self.previous)

    def test_older_commit_cannot_overwrite_newer_production(self):
        commit = self.change("notes.txt", "new\n")
        deploy.git(self.repo, "fetch", str(self.source), commit)
        deploy.git(self.repo, "merge", "--ff-only", commit)
        deploy.git(self.source, "checkout", "--detach", self.previous)
        with self.assertRaisesRegex(RuntimeError, "history differs"):
            deploy.preflight(self.source, self.repo, self.previous)

    def test_dependencies_and_units_require_manual_installation(self):
        for path in ("interface_package/requirements.txt", "interface_package/requirements-ui.txt",
                     "interface_package/pyproject.toml", "interface_package/systemd/hil-hardware.service"):
            commit = self.change(path, "changed\n")
            with self.subTest(path=path), self.assertRaisesRegex(RuntimeError, "manually"):
                deploy.preflight(self.source, self.repo, commit)
            deploy.git(self.source, "revert", "--no-edit", "HEAD")

    def test_docs_only_update_needs_no_restart(self):
        commit = self.change("interface_package/docs/notes.md", "docs\n")
        # Patch only the restart command, keeping actual Git subprocesses.
        original = subprocess.run
        commands = []

        def execute(args, **kwargs):
            if args[0] in ("sudo", "systemctl"):
                commands.append(args)
                return subprocess.CompletedProcess(args, 0)
            return original(args, **kwargs)

        with mock.patch.object(deploy.subprocess, "run", side_effect=execute):
            deploy.deploy(self.source, self.repo, commit)
        self.assertEqual(commands, [])
        self.assertEqual(deploy.git(self.repo, "rev-parse", "HEAD"), commit)

    def test_active_hardware_prevents_any_checkout_or_restart(self):
        commit = self.change("interface_package/src/runtime.py", "old = False\n")
        original = subprocess.run
        commands = []

        def execute(args, **kwargs):
            if args[0] == "sudo":
                commands.append(args)
                return subprocess.CompletedProcess(args, 0)
            return original(args, **kwargs)

        with mock.patch.object(deploy.subprocess, "run", side_effect=execute), \
                mock.patch.object(deploy, "check_idle", side_effect=RuntimeError("AMB active")):
            with self.assertRaisesRegex(RuntimeError, "AMB active"):
                deploy.deploy(self.source, self.repo, commit)
        self.assertEqual(deploy.git(self.repo, "rev-parse", "HEAD"), self.previous)
        self.assertFalse(any("restart" in args and "-l" not in args for args in commands))

    def test_failed_health_rolls_back_to_previous_commit(self):
        commit = self.change("interface_package/src/runtime.py", "old = False\n")
        original = subprocess.run
        restarts = []

        def execute(args, **kwargs):
            if args[0] == "sudo":
                if "-l" not in args:
                    restarts.append(args)
                return subprocess.CompletedProcess(args, 0)
            return original(args, **kwargs)

        with mock.patch.object(deploy.subprocess, "run", side_effect=execute), \
                mock.patch.object(deploy, "check_idle"), \
                mock.patch.object(deploy, "wait_healthy", side_effect=[RuntimeError("unhealthy"), None]):
            with self.assertRaisesRegex(RuntimeError, "unhealthy"):
                deploy.deploy(self.source, self.repo, commit)
        self.assertEqual(deploy.git(self.repo, "rev-parse", "HEAD"), self.previous)
        self.assertEqual(len(restarts), 2)


class IdleRpcTests(unittest.TestCase):
    """Real gRPC subscriptions on an ephemeral localhost port; no device drivers."""

    def setUp(self):
        self.messages = {
            "AMB": amb.AMBStatus(), "RW": rw.RWStatus(), "SubscribeAttitude": hw.Attitude(),
            "SubscribeRWTele": hw.RWTele(motors=[hw.RWMotor(motor_id=i) for i in range(1, 5)]),
            "SubscribeMassDist": hw.MassDistance(dist_one=.2, dist_two=.2, dist_three=.2, dist_four=.2),
        }
        self.stale = False
        self.moving = False
        self.mass_samples = 0
        server = grpc.server(ThreadPoolExecutor(max_workers=3))

        def handler(key):
            def stream(request, context):
                message = self.messages[key]
                message.header.stamp.FromNanoseconds(time.time_ns() - (5_000_000_000 if self.stale else 0))
                if key == "SubscribeMassDist":
                    self.mass_samples += 1
                    if self.moving and self.mass_samples > 1:
                        message.dist_one += .001
                yield message
            return grpc.unary_stream_rpc_method_handler(stream, response_serializer=lambda msg: msg.SerializeToString())

        server.add_generic_rpc_handlers((
            grpc.method_handlers_generic_handler("hil.amb_control.v1.AMBControlService", {"SubscribeStatus": handler("AMB")}),
            grpc.method_handlers_generic_handler("hil.rw_control.v1.RWControlService", {"SubscribeStatus": handler("RW")}),
            grpc.method_handlers_generic_handler("hil.hardware.v1.HardwareService", {
                name: handler(name) for name in ("SubscribeAttitude", "SubscribeRWTele", "SubscribeMassDist")
            }),
        ))
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        self.addCleanup(lambda: server.stop(None))
        channel_factory = grpc.insecure_channel
        patch = mock.patch.object(grpc, "insecure_channel", side_effect=lambda target: channel_factory(f"127.0.0.1:{port}"))
        patch.start()
        self.addCleanup(patch.stop)
        sleep = mock.patch.object(deploy.time, "sleep")
        sleep.start()
        self.addCleanup(sleep.stop)

    def test_idle_rig_passes_using_read_only_rpcs(self):
        deploy.check_idle(Path("/unused"))

    def test_active_controllers_and_home_are_refused(self):
        for key, field in (("RW", "state"), ("AMB", "state"), ("AMB", "homing"), ("AMB", "zeroing")):
            message = self.messages[key]
            setattr(message, field, 1)
            with self.subTest(key=key, field=field), self.assertRaisesRegex(RuntimeError, "active"):
                deploy.check_idle(Path("/unused"))
            setattr(message, field, 0)

    def test_stale_status_is_refused(self):
        self.stale = True
        with self.assertRaisesRegex(RuntimeError, "Stale"):
            deploy.check_idle(Path("/unused"))

    def test_turning_wheel_or_missing_telemetry_is_refused(self):
        for rpm in (25, float("nan")):
            self.messages["SubscribeRWTele"].motors[0].rpm = rpm
            with self.subTest(rpm=rpm), self.assertRaisesRegex(RuntimeError, "Wheels"):
                deploy.check_idle(Path("/unused"))

    def test_manual_mass_move_is_refused_even_when_amb_is_stopped(self):
        self.moving = True
        with self.assertRaisesRegex(RuntimeError, "Masses moving"):
            deploy.check_idle(Path("/unused"))

    def test_invalid_attitude_is_refused(self):
        self.messages["SubscribeAttitude"].roll = float("nan")
        with self.assertRaisesRegex(RuntimeError, "Attitude unavailable"):
            deploy.check_idle(Path("/unused"))


if __name__ == "__main__":
    unittest.main()
