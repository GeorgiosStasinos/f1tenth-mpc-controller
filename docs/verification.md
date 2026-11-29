# Verification record

## Completed in the archive-generation environment

- Read the actual uploaded archive. The integrated source contains 3,977 lines. The new central node contains 422 lines (17 Python package modules including `__init__.py`).
- AST comparison: all four core classes (`Track`, `FrenetProjector`, `RacingLineManager`, `VelocityProfileManager`), 31 original non-constructor node methods, three utilities and `main()` are unchanged, ignoring source locations. Constructor is equivalent after inlining the two parameter helper methods and normalizing the two home-relative path defaults. See `refactor_audit.txt`.
- Python 3.8 grammar compatibility checked using Python 3.13 AST feature-version parsing (not execution under Python 3.8).
- Setuptools source build succeeded and collected all 17 modules.
- Synthetic closed-circle geometry / seam projection test passed.
- Numerical comparison against the original with mocked ROS messages: 77 declared parameters (different test log-directory overrides), track geometry and initial speed profile matched; bitwise identical reference horizon, nominal rollout, ATV matrices and QP matrices for three synthetic states, including near the wrap seam. SciPy linear-programming feasibility check passed for these three QP constraint sets. This checks feasibility, not optimality or OSQP behavior.
- With ROS test doubles and a deliberately mocked failed solve, both controllers produced identical fallback drive commands and populated telemetry/RViz messages.
- A real Python spawned worker processed a synthetic invalid lap, serialized the manager pair and returned a result; asynchronous handover preserved manager identity. An import-only OSQP placeholder was used, with no solver invocation in this test.

## Not verified here

The container did not have ROS 2, Python 3.8 or the Python OSQP binding; OSQP installation was unavailable. Therefore real OSQP optimal solutions, the actual ROS node/launch file under Foxy, `colcon build`, and closed-loop simulator performance have not been tested here. The supplied tests include those requiring actual dependencies and skip them when unavailable. Run them on the intended system before the A/B simulation. No claim of error-free operation or improved lap times is made.

## Scope and files

Only the two original absolute default paths were made home-relative; numerical parameters, algorithms, ROS interface and worker handover were kept. New packaging, launch, YAML and tests were added. The source archive's Git database, Python caches, zone metadata and two fully commented legacy scripts are omitted. Four standalone development scripts and 38 historical CSVs are kept separately. The original simulator and its map CSVs were not provided; neither is included. The source archive did not specify a usable license or a real maintainer email, so those require author confirmation before publication.

Final packaged pytest result in this container: **3 passed, 3 skipped** (geometry and metadata checks passed; real OSQP / ROS-dependent checks skipped). YAML matches all 75 literal defaults including scalar types. All 38 archived CSVs and four standalone scripts were verified byte-for-byte against the upload.
