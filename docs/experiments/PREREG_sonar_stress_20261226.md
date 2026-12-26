# Pre-registration: sonar-to-CAD localisation under stress

Written 26 December 2026, before any stressed run.

## Decision this follows

ORB-SLAM3 is out of the navigation filter (`slam:=false`, the default).
Navigation is DVL, gyro and depth, to be corrected by sonar matched against the
jacket's CAD model. The camera is for inspection images.

## Question

The clean test (`PREREG_map_localisation_20261225.md`) localised every window.
Does it still work when the structure differs from the drawing, the sonar is
imperfect and the heading has drifted?

## Data

The same 24 recorded missions (16 stock, 8 L5), cut into the same 30 s windows
(1010 in the clean test). No new flights. Returns or the map are altered as
below; ground truth may be used to alter the data and to score, never by the
localiser.

## Heading, in every condition

Each window's dead-reckoning heading is turned by an offset drawn uniformly
from -15 to +15 degrees. The search covers corrections of +/-20 degrees at 2.5
degrees, then +/-2 degrees at 0.5 degrees around the best.

## Conditions

| Name | What is altered |
|---|---|
| C0 | Heading offset only |
| G50, G100, G200 | Marine growth: each return moved toward the sensor by a patchy thickness, one value per 0.5 m cell of the structure, uniform from 0 to twice the mean (mean 50, 100, 200 mm) |
| M10, M25 | Drawing incomplete: 1.5 m radius balls removed from the map until 10% or 25% of the structure is gone |
| D25 | Members broken or gone: echoes from such balls (25%) removed, map unchanged |
| X30, X60 | Dropouts: each ping loses a contiguous sector of 30% or 60% of its beams |
| F10, F30 | False echoes: 10% or 30% of returns replaced, half longer (multipath, +0.5 to 5 m), half shorter (clutter) |
| **K (primary)** | G100, M10, X30 and F10 together |

Random draws are seeded, with a new draw for each mission. The growth levels
are chosen as stress levels; they are not taken from a design standard.

## What counts

A window gives a **fix**, which is **accepted** if both hold:

- the best score exceeds the best score of any answer 3 m or more away, over
  all headings tried, by at least **0.02**;
- the heading correction found is inside the search, below 20 degrees.

A fix is **correct** if it is within **0.5 m** and **3 degrees** of truth.
A window with fewer than 150 returns after thinning gives no fix, and still
counts in the total.

The 0.02 margin was chosen after seeing the clean results (median margin over
wrong faces 0.082 stock, 0.223 L5, 0.007 with fittings off the map).

## Pass marks, on condition K, both scenes pooled

| | Measure | Pass |
|---|---|---|
| P1 | Windows with an accepted, correct fix | at least 70% |
| P2 | Windows with an accepted, **wrong** fix | at most 1% |
| P3 | Longest run without an accepted, correct fix, in any mission | at most 4 windows (2 min) |

Stock and L5 are also reported separately. The other conditions have no pass
mark; they show which stress does the damage.

## Decision rule

- **All three pass:** put the sonar fix into the navigation loop.
- **P2 fails:** do not put it in the loop. An accepted wrong fix is the same
  failure as a wrong-face loop closure. A new rejection rule needs a new test
  written first.
- **P2 passes, P1 or P3 fails:** improve the localiser first.

A change to any rule above after seeing results makes that result exploratory.

## When the camera comes back

ORB-SLAM3 (or any visual odometry) returns to navigation only if, with the DVL
cut for 30 s while holding 2 m from a node, it at least halves the position
drift of IMU and depth alone. That needs new flights and its own
pre-registration.

## What this cannot show

The sonar in these recordings is a flat fan with no vertical beam width, the
water is still, and every mission is the same 17 m orbit. An imaging sonar,
currents and close-range paths need new flights.
