# São Paulo — experimental results

| Metric | Value |
|---|---:|
| Completed laps | 371 |
| Valid laps | 281 (75.74%) |
| Initial lap | 62.500 s |
| Best valid lap | 47.770 s |
| Best lap index (zero-based) | 223 |
| Lap-time reduction | 23.57% |
| Calculated reference time | 47.441 s |
| Final-window median valid lap | 48.063 s |
| Final-window median lateral RMS | 20.11 cm |

Source archive: `succesfull_logs.zip`. Final-window metrics use valid laps in the final 30 completed laps. The final retained reference is not necessarily the reference used during the record lap.

## Racing-line comparison

![Racing-line comparison](01_racing_lines.png)

[Vector figure (SVG)](01_racing_lines.svg)

## Learning curve

![Learning curve](02_learning_curve.png)

[Vector figure (SVG)](02_learning_curve.svg)

## Velocity profiles

![Velocity profiles](03_speed_profiles.png)

[Vector figure (SVG)](03_speed_profiles.svg)

## Curvature

![Curvature](04_curvature.png)

[Vector figure (SVG)](04_curvature.svg)

## Tracking by sector

![Tracking by sector](05_tracking_by_sector.png)

[Vector figure (SVG)](05_tracking_by_sector.svg)

## Geometry and velocity updates

![Geometry and velocity updates](06_learning_updates.png)

[Vector figure (SVG)](06_learning_updates.svg)

## Reconstructed off-track distribution

![Reconstructed off-track distribution](07_offtrack_reconstructed.png)

[Vector figure (SVG)](07_offtrack_reconstructed.svg)

## Numerical data

- [final_geometry_speed.csv](final_geometry_speed.csv)
- [geometry_history.csv](geometry_history.csv)
- [lap_metrics.csv](lap_metrics.csv)
- [offtrack_audit.csv](offtrack_audit.csv)
- [reference_projected.csv](reference_projected.csv)
- [sector_tracking.csv](sector_tracking.csv)

[Back to overview](../README.md) · [Methodology and limitations](../METHODOLOGY.md)
