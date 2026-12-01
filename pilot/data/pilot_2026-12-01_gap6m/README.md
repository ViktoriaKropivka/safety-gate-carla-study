# Pilot series: 6 m initial gap

**Date:** 2026-12-01  
**Simulator:** CARLA 0.9.16  
**Executor:** Safety Gate v1.2.2  
**Target speed:** approximately 49.2 km/h  
**Requested initial bumper gap:** 6.0 m  
**Measured initial bumper gap:** approximately 5.9871 m

## Experimental conditions

- **B вЂ” Physical avoidability baseline:** ego vehicle applies full braking from the beginning of the episode; no Safety Gate or PD control.
- **C вЂ” Safety Gate, zero artificial delay:** `gate-delay-s = 0`.
- **D вЂ” Safety Gate, positive artificial delay:** `gate-delay-s = 0.5`.

The B, C and D runs use matched initial conditions. These are preliminary pilot runs, not statistical replicates.

## Directory structure

- `runs/` вЂ” primary B, C and D run CSV files and JSON summaries.
- `diagnostics/` вЂ” additional run logs, predicted gap trajectories, phase-matching extracts and initial-condition checks.
- `invalid_tests/` вЂ” outputs from dedicated INVALID/fail-safe tests.

## Interpretation notes

- Do not combine this series with earlier pilot runs using different initial gaps or executor versions.
- The observed trajectory prediction errors are preliminary single-run results, not universal error bounds.
- The 1.796102 m profile-validation value is retained as a preliminary engineering estimate; its applicability as an error bound for the current fixed-profile prediction procedure has not been established.
- `t_B_act_s` may be null when ego deceleration was already present before the Gate intervention. Diagnostic deceleration onset must not automatically be attributed to the Gate.
- INVALID tests are separate from the valid B/C/D delay-effect comparison.

## Run outcomes

| Condition | Artificial delay | Minimum observed gap | Collision |
|---|---:|---:|---|
| B | 0 s (immediate baseline braking) | 5.9834 m | No |
| C | 0 s | 5.6194 m | No |
| D | 0.5 s | 4.2027 m | No |

These values describe the individual pilot runs only.
