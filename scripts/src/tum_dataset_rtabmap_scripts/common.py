import os
import shlex
import signal
import subprocess
import time
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

WORKSPACE_DIR = Path(__file__).resolve().parents[3]
TUM_DATASET_ROOT = WORKSPACE_DIR / "TUM"
LOCAL_ROS_SETUP_ROOT = WORKSPACE_DIR / "install"
DEFAULT_ROS_SETUP_ROOT = Path("/opt/ros/humble")
SYNC_DIR_NAME = ".rtabmap_sync"

FREIBURG1_RGB_INTRINSICS = {
    "fx": 517.3,
    "fy": 516.5,
    "cx": 318.6,
    "cy": 255.3,
}


class Profile(str, Enum):
    DEFAULT = "default"
    FEATURE_TYPE_1_MAX_FEATURES_600 = "feature_type_1_max_features_600"
    FEATURE_TYPE_1_MAX_FEATURES_600_F2M_MAX_SIZE_4000 = (
        "feature_type_1_max_features_600_f2m_max_size_4000"
    )
    FEATURE_TYPE_1_MAX_FEATURES_600_F2M_MAX_SIZE_4000_MAX_NEW_FEATURES_600 = (
        "feature_type_1_max_features_600_f2m_max_size_4000_max_new_features_600"
    )


class InputMode(str, Enum):
    DATASET = "dataset"
    BAG = "bag"


class Sequence(str, Enum):
    FREIBURG1_XYZ = "freiburg1_xyz"
    FREIBURG1_DESK = "freiburg1_desk"


@dataclass(frozen=True)
class FrameEntry:
    timestamp: float
    relative_path: str


@dataclass(frozen=True)
class ManagedProc:
    name: str
    popen: subprocess.Popen[str]


SEQUENCE_TO_DIRNAME = {
    Sequence.FREIBURG1_XYZ: "rgbd_dataset_freiburg1_xyz",
    Sequence.FREIBURG1_DESK: "rgbd_dataset_freiburg1_desk",
}


SHELL_SETUP_SUFFIXES = {
    "bash": "bash",
    "zsh": "zsh",
    "sh": "sh",
}

SHELL_SOURCE_COMMANDS = {
    "bash": "source",
    "zsh": "source",
    "sh": ".",
}

SHELL_AND_OPERATORS = {
    "bash": "&&",
    "zsh": "&&",
    "sh": "&&",
}


def parse_index_file(path: Path) -> list[FrameEntry]:
    entries: list[FrameEntry] = []
    for raw_line in path.read_text().splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        stamp_text, rel_path = line.split(maxsplit=1)
        entries.append(FrameEntry(timestamp=float(stamp_text), relative_path=rel_path))
    return entries


def resolve_dataset_dir(dataset: Path | None, sequence: Sequence) -> Path:
    if dataset is not None:
        return dataset.expanduser().resolve()
    return (TUM_DATASET_ROOT / SEQUENCE_TO_DIRNAME[sequence]).resolve()


def associate_frames(
    rgb_entries: list[FrameEntry],
    depth_entries: list[FrameEntry],
    max_diff: float,
) -> list[tuple[FrameEntry, FrameEntry]]:
    pairs: list[tuple[FrameEntry, FrameEntry]] = []
    depth_index = 0

    for rgb in rgb_entries:
        while depth_index + 1 < len(depth_entries) and abs(
            depth_entries[depth_index + 1].timestamp - rgb.timestamp
        ) <= abs(depth_entries[depth_index].timestamp - rgb.timestamp):
            depth_index += 1

        if depth_index >= len(depth_entries):
            break

        depth = depth_entries[depth_index]
        if abs(depth.timestamp - rgb.timestamp) <= max_diff:
            pairs.append((rgb, depth))

    return pairs


def ensure_symlink(target: Path, link_path: Path) -> None:
    if link_path.exists() or link_path.is_symlink():
        link_path.unlink()
    link_path.symlink_to(target)


def clear_tree(root: Path) -> None:
    if not root.exists():
        return

    for child in sorted(root.rglob("*"), reverse=True):
        if child.is_symlink() or child.is_file():
            child.unlink()
        elif child.is_dir():
            child.rmdir()


def write_calibration_file(path: Path) -> None:
    fx = FREIBURG1_RGB_INTRINSICS["fx"]
    fy = FREIBURG1_RGB_INTRINSICS["fy"]
    cx = FREIBURG1_RGB_INTRINSICS["cx"]
    cy = FREIBURG1_RGB_INTRINSICS["cy"]
    path.write_text(
        "\n".join(
            [
                "%YAML:1.0",
                "---",
                "camera_name: rtabmap_calib",
                "image_width: 640",
                "image_height: 480",
                "camera_matrix:",
                "   rows: 3",
                "   cols: 3",
                f"   data: [ {fx}, 0., {cx}, 0., {fy}, {cy}, 0., 0., 1. ]",
                "distorsion_coefficients:",
                "   rows: 1",
                "   cols: 5",
                "   data: [ 0., 0., 0., 0., 0. ]",
                "distortion_model: plumb_bob",
                "rectification_matrix:",
                "   rows: 3",
                "   cols: 3",
                "   data: [ 1., 0., 0., 0., 1., 0., 0., 0., 1. ]",
                "projection_matrix:",
                "   rows: 3",
                "   cols: 4",
                f"   data: [ {fx}, 0., {cx}, 0., 0., {fy}, {cy}, 0., 0., 0., 1., 0. ]",
                "local_transform:",
                "   rows: 3",
                "   cols: 4",
                "   data: [ 0., 0., 1., 0., -1., 0., 0., 0., 0., -1., 0., 0. ]",
                "",
            ]
        )
    )


def prepare_sync_dirs(dataset_dir: Path, max_diff: float, force: bool) -> tuple[Path, Path, int]:
    rgb_txt = dataset_dir / "rgb.txt"
    depth_txt = dataset_dir / "depth.txt"
    if not rgb_txt.exists() or not depth_txt.exists():
        raise FileNotFoundError(f"Missing rgb.txt or depth.txt in dataset directory: {dataset_dir}")

    sync_root = dataset_dir / SYNC_DIR_NAME
    rgb_sync = sync_root / "rgb_sync"
    depth_sync = sync_root / "depth_sync"

    if force:
        clear_tree(sync_root)

    rgb_sync.mkdir(parents=True, exist_ok=True)
    depth_sync.mkdir(parents=True, exist_ok=True)

    rgb_entries = parse_index_file(rgb_txt)
    depth_entries = parse_index_file(depth_txt)
    pairs = associate_frames(rgb_entries, depth_entries, max_diff=max_diff)
    if not pairs:
        raise RuntimeError("No valid RGB/depth pairs found. Check the dataset and max_diff.")

    for index, (rgb, depth) in enumerate(pairs):
        stamp = f"{index:06d}_{rgb.timestamp:.6f}"
        ensure_symlink((dataset_dir / rgb.relative_path).resolve(), rgb_sync / f"{stamp}.png")
        ensure_symlink((dataset_dir / depth.relative_path).resolve(), depth_sync / f"{stamp}.png")

    groundtruth = dataset_dir / "groundtruth.txt"
    if groundtruth.exists():
        ensure_symlink(groundtruth.resolve(), sync_root / "groundtruth.txt")

    write_calibration_file(sync_root / "rtabmap_calib.yaml")
    return sync_root, rgb_sync, len(pairs)


def build_profile_args(profile: str) -> list[str]:
    if profile == "default":
        return []
    if profile == "feature_type_1_max_features_600":
        return ["--Vis/FeatureType", "1", "--Vis/MaxFeatures", "600"]
    if profile == "feature_type_1_max_features_600_f2m_max_size_4000":
        return [
            "--Vis/FeatureType",
            "1",
            "--Vis/MaxFeatures",
            "600",
            "--OdomF2M/MaxSize",
            "4000",
        ]
    if profile == "feature_type_1_max_features_600_f2m_max_size_4000_max_new_features_600":
        return [
            "--Vis/FeatureType",
            "1",
            "--Vis/MaxFeatures",
            "600",
            "--OdomF2M/MaxSize",
            "4000",
            "--OdomF2M/MaxNewFeatures",
            "600",
        ]
    raise ValueError(f"Unknown profile: {profile}")


def build_odom_args(profile: str) -> str | None:
    profile_args = build_profile_args(profile)
    if not profile_args:
        return None
    return " ".join(profile_args)


def detect_shell() -> tuple[str, str]:
    shell_path = os.environ.get("SHELL", "/bin/sh")
    shell_name = Path(shell_path).name or "sh"
    if shell_name not in SHELL_SETUP_SUFFIXES:
        shell_name = "sh"
        shell_path = "/bin/sh"
    return shell_path, shell_name


def resolve_setup_script(setup_root_or_script: str | Path, shell_name: str) -> Path:
    path = Path(setup_root_or_script).expanduser()
    if path.is_file():
        return path.resolve()

    setup_suffix = SHELL_SETUP_SUFFIXES.get(shell_name, "sh")
    candidates = [
        path / f"setup.{setup_suffix}",
        path / "setup.sh",
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve()
    raise FileNotFoundError(
        f"Could not find a ROS setup script for shell '{shell_name}' under: {path}"
    )


def shell_cmd(command: str, ros_setup: str) -> list[str]:
    shell_path, shell_name = detect_shell()
    setups = [resolve_setup_script(ros_setup, shell_name)]
    if LOCAL_ROS_SETUP_ROOT.exists():
        setups.append(resolve_setup_script(LOCAL_ROS_SETUP_ROOT, shell_name))
    source_command = SHELL_SOURCE_COMMANDS[shell_name]
    and_operator = SHELL_AND_OPERATORS[shell_name]
    source_chain = f" {and_operator} ".join(
        f"{source_command} {shlex.quote(str(setup))}" for setup in setups
    )
    # Replace the shell with the ROS command so poll()/signals track the real process.
    return [shell_path, "-c", f"{source_chain} {and_operator} exec {command}"]


def start_proc(name: str, command: str, ros_setup: str) -> ManagedProc:
    popen = subprocess.Popen(
        shell_cmd(command, ros_setup),
        stdout=None,
        stderr=None,
        preexec_fn=os.setsid,
        text=True,
    )
    return ManagedProc(name=name, popen=popen)


def proc_has_descendants(root_pid: int) -> bool:
    completed = subprocess.run(
        ["ps", "-eo", "pid=,ppid="],
        check=True,
        capture_output=True,
        text=True,
    )

    children_by_parent: dict[int, set[int]] = {}
    for raw_line in completed.stdout.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        pid_text, ppid_text = line.split(maxsplit=1)
        pid = int(pid_text)
        parent_pid = int(ppid_text)
        children_by_parent.setdefault(parent_pid, set()).add(pid)

    pending = list(children_by_parent.get(root_pid, set()))
    seen = set(pending)
    while pending:
        current = pending.pop()
        for child in children_by_parent.get(current, set()):
            if child not in seen:
                seen.add(child)
                pending.append(child)

    return bool(seen)


def terminate_proc(proc: ManagedProc, timeout: float = 5.0) -> None:
    if proc.popen.poll() is not None:
        return

    try:
        os.killpg(os.getpgid(proc.popen.pid), signal.SIGINT)
    except ProcessLookupError:
        return

    deadline = time.time() + timeout
    while time.time() < deadline:
        if proc.popen.poll() is not None:
            return
        time.sleep(0.1)

    try:
        os.killpg(os.getpgid(proc.popen.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
