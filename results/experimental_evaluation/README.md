# Experimental evaluation — F1TENTH online learning MPC

Five selected simulation runs, plus an additional Silverstone baseline. All reported measurements are derived from the author's supplied experiment archives. This folder contains processed numerical results and figures; the controller implementation is unchanged.

## Results overview

**21.23% mean per-track lap-time reduction** · **1,812 completed laps** · **1,432 valid laps (79.03%)**.

| Track | Initial (s) | Best valid (s) | Reduction | Reference (s)* | Valid laps |
|---|---:|---:|---:|---:|---:|
| [Austin](Austin/README.md) | 79.400 | 64.322 | 18.99% | 59.024 | 175/214 |
| [Brands Hatch](BrandsHatch/README.md) | 58.400 | 47.184 | 19.21% | 45.632 | 166/175 |
| [São Paulo](SaoPaulo/README.md) | 62.500 | 47.770 | 23.57% | 47.441 | 281/371 |
| [Silverstone](Silverstone/README.md) | 79.300 | 62.093 | 21.70% | 60.643 | 595/807 |
| [Zandvoort](Zandvoort/README.md) | 69.100 | 53.419 | 22.69% | 51.746 | 215/245 |

\* Calculated reference trajectory times, not measured simulator lap times or optimality bounds.

![Learning curves](comparison_learning.png)

![First 175 completed laps](comparison_first_175.png)

![Lap validity](comparison_validity.png)

## Track reports

- [Austin](Austin/README.md) — racing lines, speed profiles, tracking, learning history and CSV data.
- [Brands Hatch](BrandsHatch/README.md) — racing lines, speed profiles, tracking, learning history and CSV data.
- [São Paulo](SaoPaulo/README.md) — racing lines, speed profiles, tracking, learning history and CSV data.
- [Silverstone — baseline](Silverstone_baseline/README.md) — racing lines, speed profiles, tracking, learning history and CSV data.
- [Silverstone](Silverstone/README.md) — racing lines, speed profiles, tracking, learning history and CSV data.
- [Zandvoort](Zandvoort/README.md) — racing lines, speed profiles, tracking, learning history and CSV data.

## Data and reproducibility

- [Five-track summary](summary_five_tracks.csv) and [all six runs](summary_all_runs.csv)
- [Uploaded YAML comparison](uploaded_yaml_comparison.csv) (unverified runtime settings)
- [Sector tracking](all_sector_tracking.csv)
- [Methodology and limitations](METHODOLOGY.md)
- [Source manifest](source_manifest.csv) — names, byte sizes and SHA-256 checksums of the original source files.

The full input dataset is `Final_Results.zip` (retained separately by the author; not bundled here). Check the repository's [Releases](https://github.com/GeorgiosStasinos/f1tenth-mpc-controller/releases) for availability. The raw archive includes third-party track/reference files; redistribution requires verification of their terms and attribution. To reproduce the analysis with the original input archive locally:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements-analysis.txt
unzip /path/to/Final_Results.zip -d /path/to/raw
python analyze.py /path/to/raw/Final_Results /path/to/regenerated_results
```

Run the commands from this directory. The analysis environment is separate from the ROS 2 controller environment. The requirements list is not a frozen environment lockfile. No new simulator runs were conducted for this publication package.

## Scope and limitations

These are selected runs, not a statistically controlled generalization study. The runtime code revision and exact active parameters for each historical run were not supplied. Reference times are calculated, and some record profiles were subsequently reverted. See the methodology for geometry conventions, missing telemetry, and off-track reconstruction caveats. Third-party track and reference data remain subject to their original terms; see the controller repository's attribution and verify dataset-specific permissions before redistribution.
