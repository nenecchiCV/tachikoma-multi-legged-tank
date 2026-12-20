#!/usr/bin/env python
"""Validate the Python QDD actuator implementation against the MATLAB trace."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "rl_ws" / "python"))

from tachikoma_rl.qdd_actuator import qdd_actuator_params, qdd_actuator_step  # noqa: E402

VARIANTS = {
    1: "GIM8108-8",
    2: "GIM6010-8",
    3: "GM3506-2Hub",
    4: "RepeatMax24-27Hub",
}


def validate(csv_path: Path, tolerance: float = 2e-12) -> dict[str, float | int]:
    max_state_error = 0.0
    max_output_error = 0.0
    count = 0
    with csv_path.open(newline="", encoding="utf-8") as fid:
        for row in csv.DictReader(fid):
            params = qdd_actuator_params(VARIANTS[int(row["variantId"])])
            tau_next, info = qdd_actuator_step(
                float(row["tauStatePrev"]),
                float(row["tauCmd"]),
                float(row["omega"]),
                float(row["dt"]),
                params,
                float(row["frictionScale"]),
            )
            max_state_error = max(max_state_error, abs(tau_next - float(row["tauStateNext"])))
            max_output_error = max(max_output_error, abs(float(info["tau_output"]) - float(row["tauOutput"])))
            count += 1
    if max_state_error > tolerance or max_output_error > tolerance:
        raise SystemExit(
            f"actuator mismatch: state={max_state_error:.3e}, output={max_output_error:.3e}, "
            f"tolerance={tolerance:.3e}"
        )
    return {"rows": count, "max_state_error": max_state_error, "max_output_error": max_output_error}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "csv",
        nargs="?",
        type=Path,
        default=REPO_ROOT / "rl_ws" / "assets" / "actuator" / "qdd_reference.csv",
    )
    parser.add_argument("--tolerance", type=float, default=2e-12)
    args = parser.parse_args()
    result = validate(args.csv, args.tolerance)
    print(
        f"QDD actuator match: rows={result['rows']}, "
        f"max state error={result['max_state_error']:.3e}, "
        f"max output error={result['max_output_error']:.3e}"
    )


if __name__ == "__main__":
    main()
