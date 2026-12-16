#!/usr/bin/env python3
"""Offline address checks for the four-speed Safety Gate profile library.

No CARLA server is required. The example state is illustrative and is not an
experimental result: bumper gap 6 m, ego at its selected initial speed, and
lead already braking for 0.20 s.
"""
import argparse
import importlib.util
import json
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNNER = ROOT / "pilot" / "code" / "carla_two_vehicle_safety_gate_v1_2_3.py"
LIBRARY = ROOT / "calibration" / "data" / "braking_profiles_4speeds_mean.csv"

# The runner's pure profile functions do not need CARLA. A stub allows importing
# those functions on a workstation without the CARLA Python package installed.
sys.modules.setdefault("carla", types.ModuleType("carla"))
spec = importlib.util.spec_from_file_location("safety_gate_runner", RUNNER)
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gap-m", type=float, default=6.0)
    parser.add_argument("--lead-age-s", type=float, default=0.20)
    args = parser.parse_args()

    library = runner.load_profile_library(str(LIBRARY))
    if not library:
        raise SystemExit(f"Could not load profile library: {LIBRARY}")

    cases = [
        (min(library), min(library)),
        (35.0, 40.0),
        (max(library), max(library)),
        (55.0, 50.0),
    ]
    print("OFFLINE PROFILE CHECK — illustrative states, not CARLA measurements")
    print(f"library_initial_speed_range_kmh={min(library):.4f}..{max(library):.4f}")
    print("ego_kmh,lead_kmh,ego_selection,lead_selection,forecast_min_gap_m,status")
    for ego_kmh, lead_kmh in cases:
        ego_profile, ego_sel, ego_err = runner.select_profile_for_speed(library, ego_kmh)
        lead_profile, lead_sel, lead_err = runner.select_profile_for_speed(library, lead_kmh)
        if ego_err or lead_err:
            print(f"{ego_kmh:.4f},{lead_kmh:.4f},{ego_sel},{lead_sel},,INVALID:{ego_err or lead_err}")
            continue
        lead_v, _ = runner.interpolate_profile(lead_profile, args.lead_age_s)
        minimum, _, reason = runner.predict_min_gap_emergency(
            ego_profile, lead_profile, args.gap_m, ego_kmh / 3.6,
            args.lead_age_s, lead_v, horizon_s=2.0, step_s=0.01,
        )
        status = "VALID" if not reason else f"INVALID:{reason}"
        value = "" if minimum is None else f"{minimum:.6f}"
        print(f"{ego_kmh:.4f},{lead_kmh:.4f},{ego_sel},{lead_sel},{value},{status}")

    # Explicitly demonstrate a mixed-speed selection and a lead already braking.
    ego_profile, ego_sel, ego_err = runner.select_profile_for_speed(library, 35.0)
    lead_profile, lead_sel, lead_err = runner.select_profile_for_speed(library, 40.0)
    lead_v, _ = runner.interpolate_profile(lead_profile, args.lead_age_s)
    minimum, phase, reason = runner.predict_min_gap_emergency(
        ego_profile, lead_profile, args.gap_m, 35.0 / 3.6,
        args.lead_age_s, lead_v, horizon_s=2.0, step_s=0.01,
    )
    print("\nDECISION_STATE_EXAMPLE")
    print(json.dumps({
        "bumper_gap_m": args.gap_m,
        "ego_initial_speed_kmh": 35.0,
        "lead_initial_speed_kmh": 40.0,
        "lead_brake_age_s": args.lead_age_s,
        "ego_profile_selection": ego_sel,
        "lead_profile_selection": lead_sel,
        "lead_speed_at_decision_mps": lead_v,
        "ego_phase_match_s": phase,
        "predicted_minimum_gap_m": minimum,
        "status": "VALID" if not reason else "INVALID",
        "reason": reason or None,
        "interpretation": "Illustrative offline calculation from a supplied decision state; not a CARLA run or validation of physical prediction accuracy.",
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
