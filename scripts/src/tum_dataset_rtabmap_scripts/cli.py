import typer

from .ros2 import app as ros2_app
from .standalone import app as standalone_app

app = typer.Typer(
    help="Formal CLI for repeatable TUM RGB-D RTAB-Map experiments.",
    no_args_is_help=True,
)
app.add_typer(standalone_app, name="standalone")
app.add_typer(ros2_app, name="ros2")


def main() -> None:
    app()


if __name__ == "__main__":
    main()
