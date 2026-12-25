# Localising against the jacket's CAD model (offline)

Written 25 December 2026, before the test was run. No new flights.

## Question

Can the vehicle find its horizontal position by matching its sonar against the jacket's CAD model, with no position prior, and does the heading sensor pick the right face?

## Data

The 24 missions of the second study that were scored (8 stock with the check logging, 8 stock with the check refusing, 8 L5). Void attempts are excluded.

## Method

- **Map:** the jacket mesh and anodes from the scenario file; for L5 missions also the added hardware, as an as-built model would.
- **Query:** all sonar returns in a 30 s window, placed relative to each other with dead reckoning, the depth sensor and the heading. No ground truth is used to select or place returns.
- **Search:** every horizontal position within 35 m of the jacket's axis (0.5 m grid, then refined). Score: how close the returns fall to the map (likelihood field).
- **Heading known:** the measured heading is used.
- **Heading unknown:** the four turns of 0, 90, 180 and 270 degrees are all searched.
- **Success:** the best position is within 1 m of the true position, horizontally. Ground truth is used only for this.

## Criteria, fixed before running

| | Condition | Meaning if it fails |
|---|---|---|
| C1 | Stock, heading known: at least 90 % of windows succeed | Sonar against the CAD model cannot localise this vehicle alone; the new mission needs more than this |
| C2 | Stock, heading unknown: the true face wins in at most 50 % of windows | The test is not sensitive to the symmetry |
| C3 | Stock: success with heading minus success without is at least 30 points | Heading is not what resolves the face |
| C4 | L5, heading unknown: the true face wins in at least 75 % of windows | Asymmetric hardware alone does not resolve the face |

**Decision:** the node-inspection mission with CAD localisation is worth building if C1 passes.

Secondary, no criterion: windows of 10 and 60 s; a heading error of 5, 10 and 20 degrees that the search does not know about.

## Limits known in advance

Simulated sonar with Gaussian range noise, clear water, the exact CAD model as the map, no marine growth, and a perfect compass in the "heading known" case. A pass shows the geometry carries enough information, not that it would work at sea.

## Results (25 December 2026)

Run with `eval/map_localise.py`; numbers in `eval/figures/map_localise*.json`. 24 missions, 663 stock and 347 L5 windows of 30 s.

| | Criterion | Result | Verdict |
|---|---|---|---|
| C1 | stock, heading known, at least 90 % within 1 m | 663 of 663, median error 0.08 m | pass |
| C2 | stock, heading unknown, true face in at most 50 % | 99.8 % | **fail** |
| C3 | heading adds at least 30 points | 0.2 points | **fail** |
| C4 | L5, heading unknown, true face in at least 75 % | 100 % | pass |

By the decision rule (C1) the new mission is worth building. C2 and C3 failed: sonar matched against the exact model does not need the heading to choose the face. On the stock jacket 7.4 % of the underwater surface (south and west sides: cable tubes, anodes) has no counterpart under a quarter turn.

### Secondary (pre-registered, no criterion; heading known)

| Setting | Stock within 1 m | L5 within 1 m |
|---|---|---|
| 10 s windows | 100 % of 1985 | 100 % of 1037 |
| 60 s windows | 100 % of 327 | 100 % of 171 |
| 5 degree heading error, not searched | 3.9 % (median error 1.53 m) | 16.7 % (1.48 m) |
| 10 degree | 0 % (2.93 m) | 0 % (2.79 m) |
| 20 degree | 0 % (6.29 m) | 0 % (6.37 m) |

### After seeing the data (exploratory)

- **Fittings removed from the map, left in the water** (`--symmetric-map`; parts with no counterpart within 0.3 m under a quarter turn are dropped). Stock: heading known 100 %; heading unknown true face 84.8 % (65 to 92 % by mission). The median spread between the four turns' scores falls from 0.088 to 0.007, so the choice is nearly a tie even where it is right. It does not fall to chance; what residual asymmetry is left was not isolated.
- **Heading searched as well as position** (`eval/map_localise_yaw.py`, 10 degree error, every 10th window): 111 of 111 within 1 m; remaining heading error median 0.0, 95th percentile 0.5 degrees.

### Reading

The simulation is too clean for the success rate to discriminate between methods: exact model, Gaussian range noise, no fouling, no false returns. The next test needs a difference between the model and the structure, and sonar effects the simulator does not have.
