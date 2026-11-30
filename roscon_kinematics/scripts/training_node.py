#!/usr/bin/env python3
"""Run dataset generation and MDN training outside the IK process.

A timer monitors one child process at a time, so ROS services stay responsive.
The existing model stays active until training and compatibility checks succeed.
"""

import os
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class TrainingNode(Node):
    def __init__(self):
        super().__init__("ik_training")
        defaults = dict(
            urdf_file="",
            base_link="base_link",
            tip_link="flange",
            joint_margin=0.01,
            training_directory="",
            samples=40000,
            epochs=80,
            device="cuda",
            python_executable=(
                str(Path(os.environ["VIRTUAL_ENV"]) / "bin/python")
                if "VIRTUAL_ENV" in os.environ
                else sys.executable
            ),
        )
        self.options = {
            key: self.declare_parameter(key, value).value
            for key, value in defaults.items()
        }
        self.directory = Path(self.options["training_directory"]).expanduser()
        self.bin = (
            Path(get_package_prefix("roscon_kinematics")) / "lib/roscon_kinematics"
        )
        self.process = None
        self.log = None
        self.future = None
        self.reload_deadline = 0.0
        self.stage = ""
        self.last_status = ""
        self.status = self.create_publisher(
            String,
            "ik_training_status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.reload = self.create_client(Trigger, "ik_reload_model")
        self.service = self.create_service(Trigger, "ik_train_model", self.start)
        self.timer = self.create_timer(0.5, self.poll)
        self.report(
            f"Ready to train on {self.options['device']} ({self.options['samples']} samples, {self.options['epochs']} epochs)."
        )

    def report(self, text):
        if text != self.last_status:
            self.status.publish(String(data=text))
            self.get_logger().info(text)
            self.last_status = text

    def run(self, command, stage):
        self.stage = stage
        self.report("Training: " + stage)
        env = os.environ.copy()
        env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", PYTHONUNBUFFERED="1")
        self.process = subprocess.Popen(
            command, stdout=self.log, stderr=subprocess.STDOUT, env=env
        )

    def start(self, request, response):
        if self.process is not None or self.future is not None:
            response.message = "Training is already running."
            return response
        if not self.reload.service_is_ready():
            response.message = "IK backend is unavailable."
            return response
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            self.log = (self.directory / "training.log").open("w")
            self.run(
                [
                    str(self.bin / "generate_ik_data"),
                    self.options["urdf_file"],
                    self.options["base_link"],
                    self.options["tip_link"],
                    str(self.directory / "dataset"),
                    str(self.options["samples"]),
                    "123",
                    str(self.options["joint_margin"]),
                ],
                "generating FK samples",
            )
            response.success = True
            response.message = "Training started; the current model remains available."
        except Exception as error:
            self.fail(str(error))
            response.message = str(error)
        return response

    def fail(self, message):
        self.process = None
        self.future = None
        if self.log:
            self.log.close()
            self.log = None
        self.report("Training failed: " + message)

    def poll(self):
        if self.future is not None:
            if not self.future.done() and time.monotonic() > self.reload_deadline:
                self.reload.remove_pending_request(self.future)
                self.future.cancel()
                self.fail("Model reload timed out; check the IK backend.")
                return
            if self.future.done():
                try:
                    result = self.future.result()
                    self.report(
                        (
                            "Training complete: "
                            if result.success
                            else "Training failed: "
                        )
                        + result.message
                    )
                except Exception as error:
                    self.report("Training failed: " + str(error))
                self.future = None
            return
        if self.process is None:
            return
        code = self.process.poll()
        if code is None:
            # The trainer prints one progress line every ten epochs.
            lines = (self.directory / "training.log").read_text().splitlines()
            if lines:
                self.report("Training: " + lines[-1])
            return
        self.process = None
        if code != 0:
            self.fail(
                f'{self.stage} exited with code {code}; see {self.directory / "training.log"}'
            )
            return
        try:
            if self.stage == "generating FK samples":
                self.run(
                    [
                        self.options["python_executable"],
                        "-u",
                        str(self.bin / "train_mdn.py"),
                        "--data",
                        str(self.directory / "dataset"),
                        "--output",
                        str(self.directory / "candidate.json"),
                        "--device",
                        self.options["device"],
                        "--epochs",
                        str(self.options["epochs"]),
                    ],
                    "fitting MDN",
                )
            else:
                self.log.close()
                self.log = None
                # Reload validates the candidate before replacing the in-memory model.
                self.report("Training: validating and loading model")
                self.future = self.reload.call_async(Trigger.Request())
                self.reload_deadline = time.monotonic() + 15.0
        except Exception as error:
            self.fail(str(error))

    def stop(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        if self.log:
            self.log.close()


def main():
    rclpy.init()
    node = TrainingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
