import shlex
import signal
import time
from pathlib import Path

import typer

from .common import (
    DEFAULT_ROS_SETUP_ROOT,
    InputMode,
    Profile,
    Sequence,
    build_odom_args,
    proc_has_descendants,
    resolve_dataset_dir,
    start_proc,
    terminate_proc,
)

app = typer.Typer(help="Run the ROS 2 validation pipeline around the C++ TUM feed.")


def build_cpp_feed_cmd(
    dataset: Path,
    rate: float,
    max_diff: float,
    feed_start_delay: float,
    feed_queue_depth: int,
    rgb_frame_id: str,
    depth_frame_id: str,
) -> str:
    dataset_dir = dataset.expanduser().resolve()
    return (
        "ros2 run tum_dataset_tools tum_xyz_feed --ros-args "
        f"-p dataset_path:={shlex.quote(str(dataset_dir))} "
        f"-p rate:={rate} "
        f"-p max_diff:={max_diff} "
        f"-p start_delay_sec:={feed_start_delay} "
        f"-p image_queue_depth:={feed_queue_depth} "
        f"-p rgb_frame_id:={rgb_frame_id} "
        f"-p depth_frame_id:={depth_frame_id}"
    )


def build_inspector_cmd(
    feed_queue_depth: int,
    inspector_burst_threshold: float,
    inspector_stall_threshold: float,
    inspector_summary_period: float,
) -> str:
    return (
        "ros2 run tum_dataset_tools tum_feed_inspector --ros-args "
        f"-p queue_depth:={feed_queue_depth} "
        f"-p burst_threshold_sec:={inspector_burst_threshold} "
        f"-p stall_threshold_sec:={inspector_stall_threshold} "
        f"-p summary_period_sec:={inspector_summary_period}"
    )


@app.command("run")
def run_ros2(
    input_mode: InputMode = typer.Option(
        InputMode.DATASET, help="Pipeline input mode."
    ),
    sequence: Sequence = typer.Option(
        Sequence.FREIBURG1_XYZ,
        help="Named TUM RGB-D sequence under ./TUM.",
    ),
    dataset: Path | None = typer.Option(
        None,
        exists=True,
        file_okay=False,
        dir_okay=True,
        help="Full dataset path. Overrides --sequence when set.",
    ),
    bag: Path | None = typer.Option(None, help="ROS 2 bag path when input-mode=bag."),
    ros_setup: str = typer.Option(
        str(DEFAULT_ROS_SETUP_ROOT),
        help="ROS 2 installation root or a specific setup script path.",
    ),
    profile: Profile = typer.Option(Profile.DEFAULT, help="ROS 2 experiment profile."),
    rate: float = typer.Option(1.0, min=0.01, help="Replay speed multiplier."),
    feed_start_delay: float = typer.Option(
        2.0, min=0.0, help="Seconds the C++ feed waits before replay starts."
    ),
    feed_queue_depth: int = typer.Option(
        50, min=1, help="QoS queue depth used by the feed and inspector."
    ),
    with_inspector: bool = typer.Option(
        True, help="Launch the feed inspector alongside the pipeline."
    ),
    inspector_summary_period: float = typer.Option(
        5.0, min=0.1, help="Inspector summary period in wall time seconds."
    ),
    inspector_burst_threshold: float = typer.Option(
        0.005, min=0.0, help="Inspector burst threshold in wall time seconds."
    ),
    inspector_stall_threshold: float = typer.Option(
        0.2, min=0.0, help="Inspector stall threshold in wall time seconds."
    ),
    startup_delay: float = typer.Option(
        4.0, min=0.0, help="Delay before starting bag playback when input-mode=bag."
    ),
    grace_seconds: float = typer.Option(
        5.0, min=0.0, help="Extra wait time after input finishes before shutdown."
    ),
    queue_size: int = typer.Option(100, min=1, help="RTAB-Map topic_queue_size."),
    sync_queue_size: int = typer.Option(100, min=1, help="RTAB-Map sync_queue_size."),
    max_diff: float = typer.Option(
        0.02, min=0.0, help="Maximum RGB/depth pairing gap."
    ),
    rtabmap_viz: bool = typer.Option(
        True, help="Launch the RTAB-Map visualization UI."
    ),
    rviz: bool = typer.Option(True, help="Launch RViz."),
    dry_run: bool = typer.Option(
        False, help="Print resolved commands without executing them."
    ),
) -> None:
    managed = []
    use_sim_time = input_mode in {InputMode.BAG, InputMode.DATASET}
    dataset_dir = resolve_dataset_dir(dataset, sequence)

    def cleanup() -> None:
        for proc in reversed(managed):
            terminate_proc(proc)

    def on_signal(signum: int, frame: object) -> None:
        cleanup()
        raise typer.Exit(130)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    odom_args = build_odom_args(profile.value)
    tracking_frame = "camera_link"
    rgb_frame = "openni_rgb_optical_frame"
    depth_frame = "openni_depth_optical_frame"

    try:
        commands: list[tuple[str, str]] = [
            (
                "static_tf_rgb",
                "ros2 run tf2_ros static_transform_publisher "
                "--x 0 --y 0 --z 0 "
                "--roll -1.5707963267948966 --pitch 0 --yaw -1.5707963267948966 "
                f"--frame-id {tracking_frame} "
                f"--child-frame-id {rgb_frame}",
            ),
            (
                "static_tf_depth",
                "ros2 run tf2_ros static_transform_publisher "
                "--x 0 --y 0 --z 0 "
                "--roll -1.5707963267948966 --pitch 0 --yaw -1.5707963267948966 "
                f"--frame-id {tracking_frame} "
                f"--child-frame-id {depth_frame}",
            ),
        ]

        if input_mode == InputMode.DATASET:
            if with_inspector:
                commands.append(
                    (
                        "feed_inspector",
                        build_inspector_cmd(
                            feed_queue_depth=feed_queue_depth,
                            inspector_burst_threshold=inspector_burst_threshold,
                            inspector_stall_threshold=inspector_stall_threshold,
                            inspector_summary_period=inspector_summary_period,
                        ),
                    )
                )
            commands.append(
                (
                    "dataset_publisher",
                    build_cpp_feed_cmd(
                        dataset=dataset_dir,
                        rate=rate,
                        max_diff=max_diff,
                        feed_start_delay=feed_start_delay,
                        feed_queue_depth=feed_queue_depth,
                        rgb_frame_id=rgb_frame,
                        depth_frame_id=depth_frame,
                    ),
                )
            )

        odom_args_segment = (
            f'odom_args:="{odom_args}" ' if odom_args is not None else ""
        )
        commands.append(
            (
                "rtabmap",
                "ros2 launch rtabmap_launch rtabmap.launch.py "
                f"use_sim_time:={'true' if use_sim_time else 'false'} "
                'rtabmap_args:="--delete_db_on_start" '
                f"{odom_args_segment}"
                "rgb_topic:=/tum/rgb/image "
                "depth_topic:=/tum/depth/image "
                "camera_info_topic:=/tum/rgb/camera_info "
                f"frame_id:={tracking_frame} "
                "approx_sync:=true "
                "approx_sync_max_interval:=0.02 "
                f"topic_queue_size:={queue_size} "
                f"sync_queue_size:={sync_queue_size} "
                f"rtabmap_viz:={'true' if rtabmap_viz else 'false'} "
                f"rviz:={'true' if rviz else 'false'}",
            )
        )

        bag_command: tuple[str, str] | None = None
        if input_mode == InputMode.BAG:
            if bag is None:
                raise typer.BadParameter("--bag is required when --input-mode=bag.")
            bag_dir = bag.expanduser().resolve()
            bag_command = (
                "bag_play",
                f"ros2 bag play {shlex.quote(str(bag_dir))} --clock --rate {rate}",
            )

        if dry_run:
            typer.echo(f"[DRY-RUN] dataset          {dataset_dir}")
            typer.echo(f"[DRY-RUN] sequence         {sequence.value}")
            for name, command in commands:
                typer.echo(f"[DRY-RUN] {name:16s} {command}")
            if bag_command is not None:
                typer.echo(f"[DRY-RUN] {bag_command[0]:16s} {bag_command[1]}")
            return

        for name, command in commands[:2]:
            managed.append(start_proc(name, command, ros_setup))

        if input_mode == InputMode.DATASET:
            for name, command in commands[2:-1]:
                managed.append(start_proc(name, command, ros_setup))
            time.sleep(feed_start_delay)

        managed.append(start_proc(*commands[-1], ros_setup))

        if bag_command is not None:
            time.sleep(startup_delay)
            managed.append(start_proc(*bag_command, ros_setup))

        active_input = next(
            proc
            for proc in managed
            if proc.name in {"bag_play", "dataset_publisher"}
        )
        input_descendants_observed = False

        while True:
            for proc in managed:
                return_code = proc.popen.poll()
                if return_code is not None and return_code != 0:
                    raise RuntimeError(
                        f"Process exited earlier than expected: {proc.name}, returncode={return_code}"
                    )

            has_descendants = proc_has_descendants(active_input.popen.pid)
            input_descendants_observed = input_descendants_observed or has_descendants
            if active_input.popen.poll() is not None:
                break
            if input_descendants_observed and not has_descendants:
                break
            time.sleep(0.5)

        time.sleep(grace_seconds)
        cleanup()
    except typer.Exit:
        cleanup()
        raise
    except Exception as exc:
        typer.echo(f"[ERROR] {exc}", err=True)
        cleanup()
        raise typer.Exit(1) from exc
