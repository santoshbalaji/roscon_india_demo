"""Both candidate generators use the requested checker and never move on search."""

import copy
import json
import math
import os
import subprocess
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from roscon_msgs.msg import IKSearch, IKSolutions
from sensor_msgs.msg import JointState


@pytest.mark.parametrize(
    "case",
    ["normal", "missing_model", "blocked", "direct", "direct_blocked", "exhaustive"],
)
def test_learned_search(case, tmp_path):
    missing_model = case == "missing_model"
    direct = case.startswith("direct")
    blocked = case.endswith("blocked")
    model_path = os.environ["IK_MODEL"]
    if direct:
        # Synthetic test model: every component mean is an exact known IK solution.
        with open(model_path) as stream:
            model = json.load(stream)
        model["output_weights"] = [
            [0.0] * model["hidden_size"] for _ in model["output_bias"]
        ]
        q = [0.0, -0.2, -0.6, -1.0, 1.0, 0.0]
        for component in range(model["components"]):
            for joint, value in enumerate(q):
                normalized = (
                    2
                    * (value - model["lower"][joint])
                    / (model["upper"][joint] - model["lower"][joint])
                    - 1
                )
                model["output_bias"][model["components"] + component * 6 + joint] = (
                    math.atanh(normalized)
                )
        model_path = str(tmp_path / "exact_model.json")
        with open(model_path, "w") as stream:
            json.dump(model, stream)
    log = (tmp_path / "node.log").open("w")
    process = subprocess.Popen(
        [
            os.environ["IK_EXECUTABLE"],
            "--ros-args",
            "--params-file",
            os.environ["IK_PARAMETERS"],
            "-p",
            "mdn_device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            "-p",
            "collision_device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            # Fixed reference pose for collision/solution-count assertions.
            "-p",
            "initial_joints:=[0.0, -0.2, -0.6, -1.0, 1.0, 0.0]",
            "-p",
            "solution_limit:=" + ("0" if case == "exhaustive" else "3"),
            "-p",
            "urdf_file:=" + os.environ["IK_URDF"],
            "-p",
            "environment_file:="
            + os.environ["IK_BLOCKED" if blocked else "IK_ENVIRONMENT"],
            "-p",
            "learned_model:="
            + ("/missing/model.json" if missing_model else model_path),
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    rclpy.init()
    node = rclpy.create_node("learned_ik_test")
    received = {}
    qos = rclpy.qos.QoSProfile(
        depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
    )
    subscriptions = [
        node.create_subscription(
            JointState, "joint_states", lambda m: received.update(joints=m), 10
        ),
        node.create_subscription(
            PoseStamped, "ik_target_pose", lambda m: received.update(target=m), 10
        ),
        node.create_subscription(
            IKSolutions, "ik_solutions", lambda m: received.update(result=m), qos
        ),
    ]
    publisher = node.create_publisher(IKSearch, "ik_search", 10)

    def wait(predicate, seconds=90):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None, "IK node exited"
            rclpy.spin_once(node, timeout_sec=0.03)
            if predicate():
                return
        raise AssertionError("IK search timed out")

    def search(request):
        generation = received["result"].generation
        publisher.publish(request)
        wait(
            lambda: received["result"].generation > generation
            and received["result"].complete
            and received["result"].method == request.method
        )
        return received["result"]

    try:
        wait(lambda: len(received) == 3 and publisher.get_subscription_count() > 0)
        initial = list(received["joints"].position)
        request = IKSearch()
        request.target = copy.deepcopy(received["target"])
        request.candidates = 8 if direct else 32
        request.random_seed = 42
        backends = ("fcl",) if missing_model else ("fcl", "spheres", "sdf")
        for method in (("learned",) if blocked else ("ipopt", "learned")):
            request.method = method
            for backend in backends:
                request.collision_backend = backend
                result = search(request)
                assert result.collision_backend == backend
                assert list(received["joints"].position) == initial
                if missing_model and method == "learned":
                    assert not result.solutions
                    assert result.check_errors == 1
                    assert "Unavailable" in result.last_rejection
                    continue
                assert result.check_errors == 0, result.last_rejection
                assert result.seeds_total == (
                    17 if method == "ipopt" else request.candidates
                )
                assert 0 < result.seeds_tried <= result.seeds_total
                if blocked or case == "exhaustive":
                    assert result.seeds_tried == result.seeds_total
                elif result.seeds_tried < result.seeds_total:
                    assert len(result.solutions) == 3
                if blocked:
                    assert not result.solutions, backend
                    assert result.environment_collision_rejections > 0, backend
                    continue
                assert result.solutions, (method, backend, result.last_rejection)
                for candidate in result.solutions:
                    assert candidate.position_error <= 0.005
                    assert candidate.orientation_error <= 0.02
                    assert candidate.minimum_singular_value >= 0.05
                distances = [
                    sum((a - b) ** 2 for a, b in zip(s.joints.position, initial))
                    for s in result.solutions
                ]
                assert distances == sorted(distances)
                print(
                    method,
                    backend,
                    len(result.solutions),
                    "solutions;",
                    result.elapsed_ms,
                    "ms",
                )
        log.flush()
        logs = (tmp_path / "node.log").read_text()
        if direct:
            assert "skipping correction and IPOPT" in logs
            assert "[IPOPT] Starting learned candidate" not in logs
        elif not missing_model:
            assert "[MDN DLS] Candidate" in logs
        assert "[IPOPT] Starting learned candidate" not in logs
        # Invalid requests clear previously available choices and report an error.
        request.collision_backend = "unknown"
        result = search(request)
        assert not result.solutions and result.check_errors == 1
        request.collision_backend = "fcl"
        request.target.pose.orientation.x = 0.0
        request.target.pose.orientation.y = 0.0
        request.target.pose.orientation.z = 0.0
        request.target.pose.orientation.w = 0.0
        result = search(request)
        assert not result.solutions and result.check_errors == 1
    finally:
        log.close()
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
