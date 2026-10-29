# Airbrake Authority Analysis

Run the fixed 0%/100% deployment comparison from the repository root:

```text
python3 analysis/airbrake_authority.py /path/to/design.ork \
    --output analysis/airbrake_authority_results.csv
```

The tool reads the first up-to-date saved OpenRocket simulation, extracts the
burnout state and closed-vehicle coast drag curve, and computes two coast cases
with identical initial conditions.

The 100% case uses the incremental difference between the inherited DRACO
45-degree and 0-degree `Cd * area` tables. Results are preliminary until those
tables are replaced with validated aerodynamic data for the current vehicle.

The input `.ork` is not modified.
