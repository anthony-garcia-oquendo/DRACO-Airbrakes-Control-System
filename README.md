# DRACO-Airbrakes-Control-System
This project will contain the airbrakes control system, with simulations and data files utilized by DRACO in the NASA USLI 2025-2026 rocketry competition. 

This project uses **Python 3.11**.

A virtual environment is required to ensure consistent dependencies.

## Current HIL development

The 2026-2027 real-time HIL architecture, PDR exposed-area model, source
ownership map, test commands, evidence, and known limitations are documented in
[`docs/current_project_status.md`](docs/current_project_status.md).

The original SITL remains available as a reference. New HIL work is isolated
on branch `yahir/hil-validation` and uses a 0-100% exposed-area command.


## Acknowledgements
Portions of this project were inspired by the apogee control system
developed by the University of Notre Dame rocket team.

Reference repository:
https://github.com/EamonTracey/apogee

This project acknowledges and respects the original authorship and
license terms of the referenced repository. All reused or adapted
code complies with the original license.
