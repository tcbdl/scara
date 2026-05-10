#!/usr/bin/env python3

"""Record SCARA simulation topics and plot sampled result curves."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import matplotlib

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


@dataclass
class Sample:
    time: float
    q: list[float]
    dq: list[float]
    ddq: list[float]
    tau: list[float]
    tau_ext: list[float]


@dataclass
class LatestTorque:
    tau: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    tau_ext: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])


class ScaraResultRecorder(Node):
    def __init__(self, sample_stride: int, duration: Optional[float]) -> None:
        super().__init__("scara_result_recorder")
        self.sample_stride = max(1, sample_stride)
        self.duration = duration
        self.message_count = 0
        self.start_time: Optional[float] = None
        self.samples: list[Sample] = []
        self.latest_torque = LatestTorque()
        self.done = False

        self.create_subscription(Float64MultiArray, "scara/actual", self.on_actual, 50)
        self.create_subscription(Float64MultiArray, "scara/torque", self.on_torque, 50)

    def on_torque(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 6:
            self.get_logger().warn("Ignored scara/torque message with fewer than 6 values.")
            return

        self.latest_torque = LatestTorque(
            tau=list(msg.data[0:3]),
            tau_ext=list(msg.data[3:6]),
        )

    def on_actual(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 9:
            self.get_logger().warn("Ignored scara/actual message with fewer than 9 values.")
            return

        now = self.get_clock().now().nanoseconds * 1.0e-9
        if self.start_time is None:
            self.start_time = now

        elapsed = now - self.start_time
        self.message_count += 1

        if (self.message_count - 1) % self.sample_stride == 0:
            self.samples.append(
                Sample(
                    time=elapsed,
                    q=list(msg.data[0:3]),
                    dq=list(msg.data[3:6]),
                    ddq=list(msg.data[6:9]),
                    tau=self.latest_torque.tau,
                    tau_ext=self.latest_torque.tau_ext,
                )
            )

        if self.duration is not None and elapsed >= self.duration:
            self.done = True


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sample-stride",
        type=int,
        default=10,
        help="Record one sample every N scara/actual messages.",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=10.6,
        help="Recording duration in seconds. Use a value <= 0 to record until Ctrl-C.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path.cwd() / "scara_results",
        help="Directory for CSV and PNG outputs.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Open an interactive plot window after saving the PNG.",
    )
    return parser.parse_args()


def write_csv(samples: list[Sample], csv_path: Path) -> None:
    header = [
        "time",
        "q1",
        "q2",
        "q3",
        "dq1",
        "dq2",
        "dq3",
        "ddq1",
        "ddq2",
        "ddq3",
        "tau1",
        "tau2",
        "tau3",
        "tau_ext1",
        "tau_ext2",
        "tau_ext3",
    ]

    with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(header)
        for sample in samples:
            writer.writerow(
                [
                    sample.time,
                    *sample.q,
                    *sample.dq,
                    *sample.ddq,
                    *sample.tau,
                    *sample.tau_ext,
                ]
            )


def plot_group(ax, times: list[float], values: list[list[float]], title: str, ylabel: str) -> None:
    labels = ("joint1", "joint2", "joint3")
    for index, label in enumerate(labels):
        ax.plot(times, [row[index] for row in values], label=label, linewidth=1.3)
    ax.set_title(title)
    ax.set_xlabel("time [s]")
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best")


def save_plot(samples: list[Sample], png_path: Path, show: bool) -> None:
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    times = [sample.time for sample in samples]
    q_values = [sample.q for sample in samples]
    dq_values = [sample.dq for sample in samples]
    ddq_values = [sample.ddq for sample in samples]
    tau_values = [sample.tau for sample in samples]

    fig, axes = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
    plot_group(axes[0], times, q_values, "Joint Position", "q [rad, rad, m]")
    plot_group(axes[1], times, dq_values, "Joint Velocity", "dq [rad/s, rad/s, m/s]")
    plot_group(axes[2], times, ddq_values, "Joint Acceleration", "ddq [rad/s^2, rad/s^2, m/s^2]")
    plot_group(axes[3], times, tau_values, "Control Torque / Force", "tau [Nm, Nm, N]")
    fig.tight_layout()
    fig.savefig(png_path, dpi=160)

    if show:
        plt.show()

    plt.close(fig)


def main() -> int:
    args = parse_args()
    duration = None if args.duration <= 0.0 else args.duration

    rclpy.init()
    node = ScaraResultRecorder(args.sample_stride, duration)

    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    samples = node.samples
    node.destroy_node()
    rclpy.shutdown()

    if not samples:
        print("No samples recorded. Start scara_sim_node before running this script.")
        return 1

    args.output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = args.output_dir / "scara_results.csv"
    png_path = args.output_dir / "scara_results.png"

    write_csv(samples, csv_path)
    save_plot(samples, png_path, args.show)

    print(f"Recorded {len(samples)} samples.")
    print(f"Wrote {csv_path}")
    print(f"Wrote {png_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
