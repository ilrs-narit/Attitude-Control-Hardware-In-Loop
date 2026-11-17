"""Deploy a tested Git checkout on Latte; never fetch from the production remote."""

import argparse
import fcntl
import math
import re
import subprocess
import sys
import time
from pathlib import Path


SERVICES = ("hil-hardware", "hil-rw-control", "hil-amb-control")
RESTART = ("sudo", "-n", "/usr/bin/systemctl", "restart", *SERVICES)


def git(repo, *args):
    return subprocess.check_output(("git", "-C", str(repo), *args), text=True).strip()


def preflight(source, repo, commit):
    if not re.fullmatch(r"[0-9a-f]{40}", commit):
        raise RuntimeError("Expected a full tested commit SHA")
    if source == repo or git(source, "rev-parse", "HEAD") != commit:
        raise RuntimeError("Source must be a separate checkout of the tested commit")
    if git(repo, "branch", "--show-current") != "Interface":
        raise RuntimeError("Production must be on branch Interface")
    if git(repo, "status", "--porcelain"):
        raise RuntimeError("Production has local changes; preserve and reconcile them first")
    previous = git(repo, "rev-parse", "HEAD")
    # Check in the full source checkout, without changing the production repo.
    try:
        git(source, "merge-base", "--is-ancestor", previous, commit)
    except subprocess.CalledProcessError as error:
        raise RuntimeError("Production history differs from Interface; reconcile it before deploying") from error
    changed = git(source, "diff", "--name-only", previous, commit).splitlines()
    protected = ("interface_package/requirements", "interface_package/systemd/",
                 "interface_package/pyproject.toml")
    if any(path.startswith(protected) for path in changed):
        raise RuntimeError("Dependencies or service units changed; update them manually first")
    return previous, any(path.startswith("interface_package/src/") for path in changed)


def check_idle(repo, *, tls=False):
    """Read-only RPCs: controllers stopped, fresh telemetry and stationary motors."""
    sys.path.insert(0, str(repo / "interface_package" / "src"))
    import grpc
    from hil_interface.grpc_gen import amb_control_pb2 as amb, amb_control_pb2_grpc
    from hil_interface.grpc_gen import hardware_pb2 as hw, hardware_pb2_grpc
    from hil_interface.grpc_gen import rw_control_pb2 as rw, rw_control_pb2_grpc

    metadata = ()
    if tls:
        directory = Path.home() / ".config/hil-tls"
        credentials = grpc.ssl_channel_credentials((directory / "cert.pem").read_bytes())
        metadata = (("authorization", "Bearer " + (directory / "token").read_text().strip()),)

    def channel(port):
        if tls:
            return grpc.secure_channel(f"127.0.0.1:{port + 10}", credentials,
                                       options=(("grpc.ssl_target_name_override", "hil-rig"),))
        return grpc.insecure_channel(f"127.0.0.1:{port}")

    def sample(stub, method, request):
        stream = getattr(stub, method)(request, timeout=3, metadata=metadata)
        try:
            msg = next(stream)
            age = time.time() - msg.header.stamp.ToNanoseconds() / 1e9
            if not 0 <= age < 2:
                raise RuntimeError(f"Stale {method} telemetry")
            return msg
        finally:
            stream.cancel()

    with channel(50052) as connection:
        status = sample(rw_control_pb2_grpc.RWControlServiceStub(connection),
                        "SubscribeStatus", rw.RWStatusRequest())
        if status.state != rw.RW_STOP:
            raise RuntimeError("RW active; stop it before deployment")
    with channel(50053) as connection:
        status = sample(amb_control_pb2_grpc.AMBControlServiceStub(connection),
                        "SubscribeStatus", amb.AMBStatusRequest())
        if status.state != amb.AMB_STOP or status.centering or status.zeroing or status.homing or status.busy:
            raise RuntimeError("AMB active; stop it before deployment")
    with channel(50051) as connection:
        stub = hardware_pb2_grpc.HardwareServiceStub(connection)
        attitude = sample(stub, "SubscribeAttitude", hw.AttitudeSubscribeRequest())
        if not all(math.isfinite(getattr(attitude, field)) for field in
                   ("roll", "pitch", "yaw", "x_rate", "y_rate", "z_rate")):
            raise RuntimeError("Attitude unavailable")
        wheels = sample(stub, "SubscribeRWTele", hw.RWTeleSubscribeRequest())
        if len(wheels.motors) != 4 or {m.motor_id for m in wheels.motors} != {1, 2, 3, 4} or any(
            not math.isfinite(m.rpm) or abs(m.rpm) > 1 or
            not math.isfinite(m.torque) or abs(m.torque) > 0.001
            for m in wheels.motors
        ):
            raise RuntimeError("Wheels moving or unavailable")
        first = sample(stub, "SubscribeMassDist", hw.MassDistSubscribeRequest())
        time.sleep(1)
        last = sample(stub, "SubscribeMassDist", hw.MassDistSubscribeRequest())
        for field in ("dist_one", "dist_two", "dist_three", "dist_four"):
            a, b = getattr(first, field), getattr(last, field)
            if not math.isfinite(a) or not math.isfinite(b) or abs(a - b) > 0.0001:
                raise RuntimeError("Masses moving or unavailable")


def wait_healthy(repo):
    end = time.monotonic() + 40
    while True:
        try:
            for service in SERVICES:
                subprocess.run(("systemctl", "is-active", "--quiet", service), check=True)
            check_idle(repo)
            check_idle(repo, tls=True)
            return
        except Exception:
            if time.monotonic() >= end:
                raise
            time.sleep(2)


def deploy(source, repo, commit):
    with (repo / ".git" / "hil-deploy.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        previous, server_changed = preflight(source, repo, commit)
        if previous == commit:
            wait_healthy(repo)
            return
        if server_changed:
            subprocess.run(("sudo", "-n", "-l", *RESTART[2:]), check=True)
            check_idle(repo)
        git(repo, "fetch", "--no-tags", "--no-write-fetch-head", str(source), commit)
        git(repo, "merge", "--ff-only", commit)
        try:
            if server_changed:
                subprocess.run(RESTART, check=True)
                wait_healthy(repo)
        except Exception:
            if git(repo, "status", "--porcelain") or git(repo, "rev-parse", "HEAD") != commit:
                raise RuntimeError("Health check failed; local edits prevent automatic rollback")
            git(repo, "reset", "--keep", previous)
            subprocess.run(RESTART, check=True)
            wait_healthy(repo)
            raise
        print(f"Deployed {commit}; previous commit {previous}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--repo", required=True, type=Path)
    parser.add_argument("--commit", required=True)
    args = parser.parse_args()
    deploy(args.source.resolve(), args.repo.resolve(), args.commit)
