# Airbrake Authority Analysis

Run the fixed 0%/100% deployment comparison from the repository root:

```text
python3 analysis/airbrake_authority.py /path/to/design.ork \
    --output analysis/airbrake_authority_results.csv
```

The tool reads the first up-to-date saved OpenRocket simulation, extracts the
burnout state and closed-vehicle coast drag curve, and computes fixed 0%, 25%,
50%, 75%, and 100% exposed-area cases with identical initial conditions.

The airbrake model comes from the 2026-2027 PDR leading rack-and-pinion design:

- 100% exposed area: 130.6 cm2
- preliminary flat-plate drag coefficient: 1.28
- full surface stroke: 38.5 mm

The physics input is exposed-area percentage, not flap angle. Results remain
preliminary until CFD or test data provides a drag coefficient as a function of
Mach number and deployment percentage.

The input `.ork` is not modified.
