"""Exercise the guarded SDK enqueue boundary on the native simulated sender."""

import hashlib
import json
import time
from importlib import resources

import libpytianji
import numpy as np
import pytest

roboguard = pytest.importorskip("xense_roboguard")
pin = pytest.importorskip("pinocchio")
pytestmark = pytest.mark.skipif(
    not hasattr(libpytianji.NativeTianjiController, "configure_collision_guard"),
    reason="build libpytianji with LIBPYTIANJI_ROBOGUARD_SOURCE",
)


def make_controller(tmp_path, obstacle_angle):
    urdf = resources.files(libpytianji) / "urdf/marvin_m6.urdf"
    model = pin.buildModelFromUrdf(str(urdf))
    q = pin.neutral(model)
    q[model.joints[model.getJointId("Joint2_L")].idx_q] = obstacle_angle
    data = model.createData()
    pin.framesForwardKinematics(model, data, q)
    midpoint = data.oMf[model.getFrameId("TCP_Link_L")].translation.tolist()

    def box(name, frame, group, center):
        return {
            "name": name,
            "frame": frame,
            "group": group,
            "type": "box",
            "size": [0.006] * 3,
            "xyz": center,
            "rpy": [0] * 3,
        }

    profile = tmp_path / "collision.json"
    profile.write_text(
        json.dumps(
            {
                "schema": 1,
                "urdf_sha256": hashlib.sha256(urdf.read_bytes()).hexdigest(),
                "margin_m": 0.005,
                "allowed_link_pairs": [],
                "shapes": [
                    box("wrist", "TCP_Link_L", "left", [0] * 3),
                    box("obstacle", "Link_Base", "environment", midpoint),
                ],
            }
        )
    )
    arms = tuple(
        roboguard.Arm(
            side,
            tuple(f"Joint{index}_{suffix}" for index in range(1, 8)),
            f"Base_{suffix}",
            f"TCP_Link_{suffix}",
        )
        for side, suffix in (("left", "L"), ("right", "R"))
    )
    station = roboguard.Station(urdf, profile, arms)
    native = libpytianji.NativeTianjiController("127.0.0.1", "unused", simulate=True)
    native.configure_collision_guard(station)
    native.set_recording_enabled(True)
    return native


@pytest.fixture
def controller(tmp_path):
    native = make_controller(tmp_path, 0.13)
    native.start()
    try:
        yield native
    finally:
        native.stop()


def test_unsafe_initial_feedback_prevents_first_send(tmp_path):
    native = make_controller(tmp_path, 0.0)
    try:
        with pytest.raises(RuntimeError, match="Unsafe measured Tianji startup geometry"):
            native.start()
        assert not any(e["event"] == "sdk_enqueue" for e in native.drain_recording_events())
    finally:
        native.stop()


def test_blocked_home_never_completes_and_fresh_safe_home_works(controller):
    zero = np.zeros(7)
    blocked = zero.copy()
    blocked[1] = 0.26
    sequence = controller.request_joint_trajectory(blocked, zero, 0.35)
    with pytest.raises(RuntimeError, match="intercepted"):
        controller.wait_for_trajectory(2)
    status = controller.get_status().as_dict()
    assert status["collision_failed_trajectory_sequence"] == sequence
    assert status["trajectory_done_sequence"] < sequence
    held = status["collision_accepted_q"][1]
    assert 0 < held < 0.13
    assert controller.request_joint_trajectory(zero, zero, 0.35) > sequence
    assert controller.wait_for_trajectory(2)
    assert controller.get_state().as_dict()["q"][1] == pytest.approx(0, abs=0.003)


def test_cartesian_interception_holds_future_packets_until_pedal_release(controller):
    identity = np.eye(4).ravel()
    goal = identity.copy()
    goal[7] = 0.26
    mask = [True, False]

    def submit(pose, enabled=True):
        controller.submit_cartesian_targets(pose, identity, [enabled, False], mask)

    submit(identity)
    time.sleep(0.03)
    deadline = time.monotonic() + 2
    while not controller.get_status().as_dict()["collision_latched"]:
        submit(goal)
        assert time.monotonic() < deadline
        time.sleep(0.015)
    held = controller.get_status().as_dict()["collision_accepted_q"][1]
    assert 0 < held < 0.13
    for _ in range(8):
        submit(identity)
        time.sleep(0.015)
    assert controller.get_status().as_dict()["collision_latched"]
    assert controller.get_state().as_dict()["q"][1] == pytest.approx(held)

    submit(identity, enabled=False)
    time.sleep(0.025)
    submit(identity)
    time.sleep(0.025)
    submit(identity)
    deadline = time.monotonic() + 1
    while abs(controller.get_state().as_dict()["q"][1]) > 0.002:
        assert time.monotonic() < deadline
        time.sleep(0.015)
    assert not controller.get_status().as_dict()["collision_latched"]
    events = controller.drain_recording_events()
    assert any(e["event"] == "collision_hold" and e["candidate_q"][1] >= e["q"][1] for e in events)
    assert max(e["q"][1] for e in events if e["event"] == "sdk_enqueue") < 0.13
