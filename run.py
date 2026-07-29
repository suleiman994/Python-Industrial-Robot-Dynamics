"""Run Robotics Series Phase 5."""

from pathlib import Path
import subprocess
import sys


def main() -> None:
    root = Path(__file__).resolve().parent
    subprocess.run(
        [
            sys.executable,
            str(
                root
                / "experiments"
                / "industrial_robot_dynamics.py"
            ),
        ],
        cwd=root,
        check=True,
    )


if __name__ == "__main__":
    main()
