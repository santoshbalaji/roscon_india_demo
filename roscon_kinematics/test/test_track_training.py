"""Exercise both 7-DOF solvers and the real train/reload services."""

import copy
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from roscon_msgs.msg import IKSearch, IKSolutions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger


def test_track_training(tmp_path):
    model = tmp_path / "model.json"
    log = (tmp_path / "nodes.log").open("w")
    ik = subprocess.Popen(
        [
            os.environ["IK_EXECUTABLE"],
            "--ros-args",
            "--params-file",
            os.environ["IK_PARAMETERS"],
            "-p",
            "mdn_device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            "-p",
            "collision_device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            "-p",
            "urdf_file:=" + os.environ["TRACK_URDF"],
            "-p",
            "base_link:=track_base",
            "-p",
            "initial_joints:=[0.0, 0.0, -0.2, -0.6, -1.0, 1.0, 0.0]",
            "-p",
            "environment_file:=" + os.environ["IK_ENVIRONMENT"],
            "-p",
            "learned_model:=" + os.environ["TRACK_MODEL"],
            "-p",
            "trained_model:=" + str(model),
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    trainer = subprocess.Popen(
        [
            "/usr/bin/python3",
            os.environ["TRAINING_NODE"],
            "--ros-args",
            "-p",
            "device:=" + os.environ.get("ROSCON_TEST_DEVICE", "cpu"),
            "-p",
            "urdf_file:=" + os.environ["TRACK_URDF"],
            "-p",
            "base_link:=track_base",
            "-p",
            "training_directory:=" + str(tmp_path),
            "-p",
            "samples:=200",
            "-p",
            "epochs:=1",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    rclpy.init()
    node = rclpy.create_node("track_training_test")
    data = {}
    qos = rclpy.qos.QoSProfile(
        depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
    )
    subscriptions = [
        node.create_subscription(
            JointState, "joint_states", lambda m: data.update(joints=m), 10
        ),
        node.create_subscription(
            PoseStamped, "ik_target_pose", lambda m: data.update(target=m), 10
        ),
        node.create_subscription(
            IKSolutions, "ik_solutions", lambda m: data.update(result=m), qos
        ),
        node.create_subscription(
            String, "ik_training_status", lambda m: data.update(training=m.data), qos
        ),
    ]
    search = node.create_publisher(IKSearch, "ik_search", 10)
    train = node.create_client(Trigger, "ik_train_model")
    reload = node.create_client(Trigger, "ik_reload_model")

    def wait(predicate, timeout=90):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert ik.poll() is None and trainer.poll() is None, (
                tmp_path / "nodes.log"
            ).read_text()
            rclpy.spin_once(node, timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError((tmp_path / "nodes.log").read_text())

    try:
        wait(
            lambda: len(data) == 4
            and train.service_is_ready()
            and search.get_subscription_count()
        )
        initial = list(data["joints"].position)
        assert len(initial) == 7 and data["joints"].name[0] == "track_joint"
        for method in ("ipopt", "learned"):
            for backend in ("fcl", "spheres", "sdf"):
                generation = data["result"].generation
                request = IKSearch()
                request.target = copy.deepcopy(data["target"])
                request.method = method
                request.collision_backend = backend
                request.candidates = 24
                request.random_seed = 42
                search.publish(request)
                wait(
                    lambda: data["result"].generation > generation
                    and data["result"].complete
                    and data["result"].method == method
                )
                result = data["result"]
                assert result.check_errors == 0, result.last_rejection
                assert result.solutions, (method, result.last_rejection)
                assert len(result.solutions) <= 3
                for solution in result.solutions:
                    assert len(solution.joints.position) == 7
                    assert solution.position_error <= 0.005
                    assert solution.orientation_error <= 0.02
                assert list(data["joints"].position) == initial
        future = train.call_async(Trigger.Request())
        wait(future.done)
        assert future.result().success
        duplicate = train.call_async(Trigger.Request())
        wait(duplicate.done)
        assert not duplicate.result().success
        wait(
            lambda: data["training"].startswith(
                ("Training complete:", "Training failed:")
            )
        )
        assert data["training"].startswith("Training complete:"), data["training"]
        assert model.exists()
        assert json.loads(model.read_text())["training"]["device"] == os.environ.get(
            "ROSCON_TEST_DEVICE", "cpu"
        )
        assert list(data["joints"].position) == initial
        # Failed reload leaves the active, successfully trained model on disk.
        original = model.read_bytes()
        (tmp_path / "candidate.json").write_text("{}")
        future = reload.call_async(Trigger.Request())
        wait(future.done)
        assert not future.result().success
        assert model.read_bytes() == original
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for process in (trainer, ik):
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        log.close()
