# Evaluation

## Check the implementation

Run `Evaluation/verify.sh out-demo` from the repository root in the [build environment](../README.md). Choose an output directory that does not exist. The script runs the Java tests, builds [the OCCT example generator](examples.cpp), checks volumes against the construction dimensions and writes STEP files. [ExampleChecks](ExampleChecks.java) verifies the detected features, warnings, violations and numeric values. The absolute allowance of 10⁻⁹ applies only to comparisons with these analytic values. It does not change validation thresholds.

| Model | Input | Expected feature | Expected violation |
|---|---|---|---|
| short | 8 mm diameter, 20 mm height | 1 tube | None |
| limit | 8 mm diameter, 24 mm height | 1 tube | Margin 0 mm |
| tall | 8 mm diameter, 26 mm height | 1 tube | Margin -2 mm |
| plain | Plastic plate, 50 × 30 × 5 mm | 0 markings | Missing marking at 8.25 g |
| marked | Same plate with eight rectangular recesses | 1 marking, 8 engraved contours | None |
| thin | 0.6 to 1.0 mm | 1 transition | Thickness 0.6 mm |
| change | 1.0 to 1.1 mm | 1 transition | Change 0.1 mm |
| regular | 1.0 to 1.4 mm | 1 transition | None |

The parts contain no explicit tolerances. The cases test the nominal path through the tolerance-aware functions. They do not measure error under varying dimensions.

## Compare one input

```bash
Evaluation/compare.sh UC3 /path/to/part.step out-comparison
```

For UC1 append `--plastic` if appropriate. The script records the input SHA-256, imports the part once and passes the same classified graph to each mode. Each mode starts a fresh Java process. Detection and validation share geometry. A separate process runs the standalone SELECT on the exported graph.

| Mode | Reuse within the geometry scope |
|---|---|
| B0 | Geometry only |
| B1 | B0 plus completed calls with the same ordered arguments and eligible intermediate values |
| B2 | B1 plus results for reversed operands where the operator permits reversal |
| B3 | B2 plus conclusions from axes, curvature or dihedral classes, and angle bounds |

[Agreement](Agreement.java) compares each mode to B0. It checks statements whose predicate or asserted class belongs to the public UC vocabularies, complete SHACL reports up to blank node renaming, and SELECT columns and rows including RDF types, lexical forms and duplicate counts. It ignores row order. Within each mode, it checks that the SELECT returns the same focus nodes and values as the SHACL violations. Warnings are separate. A mismatch fails the command. The directory retains the reports and rows for inspection.

The summaries give nanoseconds for rule execution and validation, including geometry built on demand. The timers exclude STEP import, ELK, repository loading, file export and the later standalone SELECT. These single runs include JVM warm-up. They do not establish a speedup or prove that the shared geometry algorithm is correct.

## Historical measurements

These tables summarize previous experiments. They do not measure this checkout. The script above compares modes on one use case. It does not reproduce the historical batch scheduler.

### ABC runtime and kernel calls

The [250 ABC models](ABC.md) completed all three use cases in B0, B1, B2, B3 and OCCT. They average 39,531 B-Rep elements per model.

### Separate ABC operator comparison

The operator comparison used ABC v00 STEP batches 0001 (123 files) and 0002 (377 files). From 600 registered inputs ordered by size and SHA-256, the experiment selected zero-based ranks floor(599i/499) for i from 0 to 499. Of 500 models, 499 ran with OWL inference. The largest ran without it after the OWL run exceeded two hours. Interpret these aggregates accordingly.

The B3 run scheduled 5,000 calls per signature. Each comparison uses results returned by both B3 and the [direct STEP path](../Baseline). Missing mappings and expression errors do not count as agreement. The reference shares algorithms for several predicates. A match does not establish geometric correctness.

| Boolean signature | Paired calls | Different |
|---|---:|---:|
| parallel | 3,572 | 0 |
| orthogonal | 4,099 | 0 |
| concentric | 4,899 | 0 |
| coplanar | 4,701 | 0 |
| intersects | 4,873 | 0 |
| in | 4,859 | 2 |
| skew | 4,789 | 0 |
| tangent | 4,443 | 2 |
| connected | 4,746 | 2 |
| projOverlap | 4,981 | 3 |
| convex/1 | 4,420 | 0 |
| concave/1 | 4,408 | 0 |
| convex/2 | 4,449 | 4 |
| concave/2 | 4,431 | 1 |
| asymptotic | 4,794 | 0 |
| withinZone | 4,951 | 0 |
| rotationalSupport | 0 | unavailable |
| **Total** | **73,415** | **14** |

Of 85,000 planned Boolean calls, 11,585 lacked a pair of Boolean answers. This includes all 5,000 calls to the historical rotationalSupport signature.

| Metric | Paired | Nonzero references | Mean absolute difference | Mean absolute relative difference (%) |
|---|---:|---:|---:|---:|
| minDistance (mm) | 4,871 | 3,475 | 3.97041e-12 | 9.64045e-11 |
| minAngle (rad) | 4,060 | 2,366 | 9.07901e-18 | 0.105812 |
| volume (mm³) | 220 | 220 | 0.00884639 | 5.45357e-06 |

Relative differences use the absolute OCCT value as denominator. Of 1,396 zero distance references none differed. One of 1,694 zero angles differed. Near-zero angles make percentages sensitive to rounding. Volume compares sums over all source solids per model. Of 250 selected models, 28 lacked a complete sum and two lacked a source solid.

### Tolerance data

The [NIST test cases](https://www.nist.gov/ctl/smart-connected-systems-division/smart-connected-manufacturing-systems-group/mbe-pmi-0) comprise eleven parts. The second FTC06 row is a separately exported variant. The counts measure how many source tolerance links produced a numeric tuple in RDF. They do not measure the accuracy of propagated intervals. FTC10 contained three fits without numeric limits.

| STEP file | Source links | Numeric tuples |
|---|---:|---:|
| `nist_ctc_01_ap242.stp` | 8 | 8 |
| `nist_ctc_02_ap242.stp` | 7 | 7 |
| `nist_ctc_03_ap242.stp` | 8 | 8 |
| `nist_ctc_04_ap242.stp` | 7 | 7 |
| `nist_ctc_05_ap242.stp` | 2 | 2 |
| `nist_ftc_06_ap242.stp` | 19 | 19 |
| `nist_ftc_06_ap242_nx.stp` | 19 | 19 |
| `nist_ftc_07_ap242.stp` | 17 | 17 |
| `nist_ftc_08_ap242.stp` | 9 | 9 |
| `nist_ftc_09_ap242.stp` | 21 | 21 |
| `nist_ftc_10_ap242.stp` | 23 | 20 |
| `nist_ftc_11_ap242.stp` | 4 | 4 |
| **Total** | **144** | **141** |

For a separate experiment on part deformation, see [Monte Carlo](../Baseline). A finite sample does not establish exact bounds.

### Restricted industrial evaluation

| Part family | Checks |
|---|---|
| Injection-molded plastic | UC1 marking and UC3 tube stability |
| Tailor rolled blanks | UC2 wall transitions |

The industrial inputs, identifiers, per-part measurements and results are private.
