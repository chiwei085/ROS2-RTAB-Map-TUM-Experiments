from __future__ import annotations

import shlex
import subprocess
from pathlib import Path

import typer

from .common import Profile, Sequence, build_profile_args, prepare_sync_dirs, resolve_dataset_dir

app = typer.Typer(help="Run RTAB-Map standalone against TUM RGB-D datasets.")


@app.command("run")
def run_standalone(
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
    profile: Profile = typer.Option(Profile.DEFAULT, help="Standalone experiment profile."),
    max_diff: float = typer.Option(0.02, help="Maximum RGB/depth pairing gap in seconds."),
    output_root: Path | None = typer.Option(
        None, help="Output root directory, defaults to dataset/.runs."
    ),
    output_name: str = typer.Option("rtabmap", help="RTAB-Map output database prefix."),
    skip: int = typer.Option(0, min=0, help="Forwarded to rtabmap-rgbd_dataset --skip."),
    force_sync: bool = typer.Option(False, help="Rebuild the .rtabmap_sync links before running."),
    dry_run: bool = typer.Option(False, help="Print the command without executing it."),
) -> None:
    dataset_dir = resolve_dataset_dir(dataset, sequence)
    sync_root, _, pair_count = prepare_sync_dirs(
        dataset_dir=dataset_dir,
        max_diff=max_diff,
        force=force_sync,
    )

    resolved_output_root = (
        output_root.expanduser().resolve()
        if output_root is not None
        else (dataset_dir / ".runs").resolve()
    )
    run_dir = resolved_output_root / f"{dataset_dir.name}_{profile.value}"
    run_dir.mkdir(parents=True, exist_ok=True)

    cmd = [
        "rtabmap-rgbd_dataset",
        "--output",
        str(run_dir),
        "--output_name",
        output_name,
        "--skip",
        str(skip),
        *build_profile_args(profile.value),
        str(sync_root),
    ]

    typer.echo(f"[INFO] dataset      : {dataset_dir}")
    typer.echo(f"[INFO] sequence     : {sequence.value}")
    typer.echo(f"[INFO] sync root    : {sync_root}")
    typer.echo(f"[INFO] frame pairs  : {pair_count}")
    typer.echo(f"[INFO] profile      : {profile.value}")
    typer.echo(f"[INFO] output dir   : {run_dir}")
    typer.echo(f"[INFO] command      : {' '.join(shlex.quote(part) for part in cmd)}")

    if dry_run:
        return

    completed = subprocess.run(cmd, check=False)
    if completed.returncode != 0:
        raise typer.Exit(completed.returncode)
