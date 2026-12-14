# Perceptual Aliasing in Stereo ORB-SLAM3 Around a Four-Fold Symmetric Subsea Structure: Characterisation, Cost, and a Controlled Test

Yadunandan P, Blesson Mathews Luke, and Abraham Sampson

*Generated from `main.tex` by `tex2md.py`. Edit `main.tex`, not this file.*

## Abstract

Autonomous inspection of offshore wind jacket foundations needs navigation accurate to a few metres without satellite positioning. Visual SLAM is the usual way to limit the drift of dead reckoning, but a four-legged jacket is nearly four-fold symmetric, so a camera can mistake one face for another. We study this in simulation with a BlueROV2 Heavy carrying a Doppler velocity log, an inertial unit, a depth sensor, a multibeam sonar and stereo cameras running stock ORB-SLAM3. In 9 of 20 complete missions, ORB-SLAM3 closed a loop to the wrong face and turned its whole estimate by 90 or 180 degrees about the jacket's axis. A vehicle that trusted SLAM through such a closure would have built a sonar model of the jacket 2.9 to 19.1 m RMS from its CAD model. Fused with dead reckoning, with SLAM positions accepted only within 5 m of it, the estimate ended up to 4.7 m wrong, while dead reckoning alone stayed within 0.65 m. Adding different hardware to the faces reduced wrong-face closures in two pre-registered tests (0 of 3 and 0 of 8, against 2 of 3 and 2 of 8), but neither difference was significant. Checking each match against the heading sensor flagged all 5 wrong-face matches and none of 27 correct ones in 24 missions. Because SLAM was aligned to dead reckoning, it inherited dead reckoning's drift: fusing beat dead reckoning in only 1 of 24 missions, and not significantly with a drifting gyroscope.

*Index terms:* Autonomous underwater vehicles, visual SLAM, loop closure, perceptual aliasing, offshore wind, jacket inspection, dead reckoning.

## I. Introduction

Traditionally, inspection of offshore wind jacket foundations is carried out using remotely operated vehicles (ROVs) deployed from surface vessels [1], [2]. Operations and maintenance (O&M) can make up as much as 30 % of the cost of offshore wind energy, and the EU ATLANTIS project suggests that robotic inspection and maintenance can reduce the O&M costs by up to 50 % [1]. An autonomous underwater vehicle (AUV) requires less support vessel and crew than a tethered ROV, but only when it can be accurately tracked with respect to the structure. To conduct close-range inspection, the standoff distance should be at least a few metres on every structural face. Error in horizontal position as little as a few metres can lead to collisions or unscanned areas of a face.

Satellite navigation (GNSS/GPS) cannot be used underwater, as radio signals attenuate quickly in water. Acoustic positioning, using ultra-short baseline (USBL) or long baseline (LBL) arrays, relies on a surface vessel or seabed transponders [3], [4]. Without them, the vehicle dead-reckons using velocity from a Doppler velocity log (DVL), attitude from an inertial measurement unit (IMU), and depth from a pressure sensor. Deterministic errors (the scale factor of the DVL and its misalignment to the vehicle's body), rather than white noise, are the primary error sources in an installed DVL-inertial system, and the horizontal position error grows with distance travelled [5], [6]. A typical remedy is visual simultaneous localization and mapping (SLAM) [7]: it remembers where the vehicle has been, closes the loop and propagates the correction along the trajectory.

A four-legged offshore jacket with X-braces at four levels, such as the UpWind 5 MW reference jacket [8], is almost four-fold symmetric about its vertical axis in its primary steel, even if secondary hardware, such as boat landings, J-tubes, anodes, cables and ladders, does not follow the symmetry to the same degree. This means that a visual place recognition algorithm can match a view of one structural face with a prior view of another, similar face. Geometric verification, such as RANSAC [9], cannot reject such a match, since congruent faces have a valid transform. The result is a wrong-face loop closure, which re-poses the estimate by a symmetry operation (90° or 180°) about the structure's vertical axis.

This paper investigates the problem in simulation with a BlueROV2 Heavy equipped with a DVL, an inertial unit, a pressure sensor, a multibeam sonar and stereo cameras. The cameras run stock ORB-SLAM3 [10], whose pose reaches an extended Kalman filter (EKF) [11] through a loosely coupled bridge. We address five problems:

1. Characterizing how often wrong-face loop closures occur in a full inspection, what rotation about the structure's axis they apply, and where in the mission and the depth profile they happen.
2. Measuring what they cost in vehicle position, in homing, and in a 3D multibeam sonar reconstruction compared against the jacket's CAD model.
3. Testing whether breaking the face symmetry with hardware reduces wrong-face closures, in pre-registered runs paired by DVL unit.
4. Showing how a loosely coupled bridge, with frame conversion, similarity alignment, jump resets and consistency gating, behaves on rotations about the axis and on re-locks.
5. Testing an in-flight heading check and a bridge that quarantines SLAM after a jump, and checking whether fusing SLAM beats dead reckoning with a compass or with a drifting gyroscope.

The contributions are:

1. A characterization of wrong-face closures (90° or 180° turns about the axis) across 20 complete baseline missions, including ground-truth revisit checks and where they cluster near the seabed.
2. Their cost: reconstructions that trust SLAM alone are 2.9–19.1 m RMS from the CAD, and when the bridge re-aligns after a closure it admits 1.2–2.9 m position errors through a 5 m gate, leaving a lasting EKF error of up to 4.7 m while dead reckoning stays within 0.65 m.
3. Two pre-registered, DVL-paired symmetry comparisons guided by CAD face-similarity scores (3 pairs per group at the stopping rule; 8 pairs per group later), using a SLAM-free reference filter and depth-sensor height to avoid circular or height-drift artifacts.
4. An in-flight 45° heading check tested over 24 missions (flagging 5 of 5 wrong-face matches and 0 of 27 same-place matches) and a quarantine bridge (median fused error under 0.4 m in both wrong-face missions), together with evidence that fusing SLAM aligned to dead reckoning does not beat dead reckoning, in flight or in 72 offline gyroscope replays.

All results come from one simulated scene, one SLAM implementation and small samples, and no online drift-correcting alignment was tested. Section II reviews related work, Section III describes the testbed, bridge, heading check and protocols, Section IV presents the results, Section V discusses them and their limits, and Section VI concludes.

## II. Related Work

The horizontal error of dead reckoning grows with time, and how it grows decides how it should be modelled in simulation. White-noise velocity error gives a position error that grows with the square root of time. Calibration experiments on real underwater navigation systems, however, find that the scale-factor error of the DVL and its misalignment to the inertial unit are the main sources of position error [5]. Both are constant for a given installation, so their error adds up with distance instead of averaging out. DVL misalignment is calibrated in situ for this reason [6]. Scale-factor errors of 0.1 to 0.7 % have been reported on four DVL-inertial systems [5], and the Water Linked DVL A50 has a long-term accuracy of 1.01 % [12]. A simulator without these errors therefore makes dead reckoning look better than it is. We model both (Section III).

ORB-SLAM3 [10] tracks image features and keeps several maps in its Atlas. If tracking is lost, it starts a new map, and it merges maps when it recognises a place seen in both. Underwater visual SLAM is difficult because of poor visibility, changing light and image distortion by the water [13], [14]. Multi-sensor systems add sonar and inertial data to overcome this [15]. We use an unmodified stereo system on purpose, since the failure investigated in this work comes from the geometry of the structure and not from one implementation of SLAM. Other place-recognition systems based on visual appearance or geometric similarity may therefore be affected as well.

Appearance-based place recognition [16], [17] can misidentify a place when two locations look similar, a problem known as perceptual aliasing [18]. The usual defence is to check that two observations fit one rigid transform (RANSAC [9] or joint compatibility [19]), but when the two locations are geometrically congruent this check fails. False closures can also be rejected after they are proposed, by switchable constraints [20], max-mixtures [21] or pairwise consistency [22]. ROVER [23] checks each candidate loop closure against the odometry trajectory in repetitive environments. This is close to a consistency check against dead reckoning, and its authors note that it can be misled by large odometry error. We see the same in our offline checks (Section IV-F). Odometry-based consistency checking is therefore prior art, not our contribution.

In its stereo-inertial mode, ORB-SLAM3 rejects a loop closure that turns the map by more than 20° in yaw. This is in its source code, not in its paper [10], and it does not apply to map merges or relocalisations. Kimera-RPGO [24] checks the rotation of each loop closure against odometry before a pairwise consistency test [22]. It needs odometry linking the two poses, so it cannot test a merge between separate maps. Another method trains visual representations to tell whether two images show the same surface or two similar ones [25]. It relies on small visual differences, which identical faces do not have. Our *heading check* applies the same idea with an independent heading sensor, to the loop closures, merges and relocalisations of stereo-only SLAM, with a threshold set by the symmetry of the structure. We claim its test, not the idea.

Object SLAM handles symmetric objects by keeping several pose hypotheses [26], [27], by using camera pose estimates as priors for symmetric keypoints [28], or by discarding pose parameters that are ambiguous because of symmetry [29]. Localisation on a symmetric map can keep every equally likely pose alive [30]. The closest work on inspection is a sonar-based AUV localisation system for symmetric underwater assets, which look nearly the same from opposite sides; it resolves this with a particle filter and place recognition [31]. That system localises a vehicle against a known map; it does not address wrong loop closures in a map built by SLAM. That symmetry makes a measurement ambiguous is not new. What we did not find, in a search that was not a systematic review, is a measurement of how often and how badly camera loop closure fails to the wrong face of an offshore jacket. Nor did we find a controlled change of a structure's symmetry to test the cause.

Trajectory evaluation compares the estimated trajectory with an independent reference and measures the difference [32], [33]. A navigation filter anchored to the reference it is evaluated against, or scored through an alignment fitted to it, is scored against itself, and the score cannot show it (Section III). We therefore score every filter against ground truth it never sees. Pre-registration [34] is rare in the robotics literature we have read and easy to do in simulation. We follow a pre-registered protocol and report the predictions that failed.

## III. Testbed and Methods



### A. Simulator and scene

The testbed is the Stonefish marine simulator (v1.3) with its ROS 2 interface [35]. The vehicle is a BlueROV2 Heavy with eight thrusters, four vectored in the horizontal plane and four vertical, so all six degrees of freedom can be controlled. The mission commands surge, sway, heave and yaw, and holds roll and pitch at zero. The water is 25 m deep (Jerlov type 0.22, overhead sun) over a flat seabed. The vehicle starts 20 m from the jacket, which rises from the seabed through the surface (Figs. 1 and 2). Its mesh, which we call the CAD model, is not an engineering model of a real foundation but the wind-turbine model included in the open-source stonefish_bluerov2 package. It has four legs and X-braces, in the general layout of a jacket foundation [8]; its crane, boat landing and cable tubes are not symmetric. Ground truth is the simulator's own pose; it is used only for evaluation and never for navigation.

Fig. 1 shows the architecture of the testbed. The simulator provides camera, DVL, inertial, depth and sonar data. ORB-SLAM3 sends its output to the bridge, which aligns the SLAM position to the navigation frame. The main filter combines DVL, inertial, depth and the position from the bridge, and the vehicle navigates on this estimate. A second filter does not use SLAM; this dead-reckoning filter is what the bridge aligns its output to. Ground truth is supplied only to the evaluation.

![Fig. 1](../../eval/figures/fig_system.png)

**Fig. 1.** The testbed. The simulator supplies camera, DVL, inertial, depth and sonar data. ORB-SLAM3 feeds the bridge, which aligns its position to the navigation frame. The main filter fuses DVL, inertial, depth and the bridge's position, and the vehicle steers on it. A second filter without SLAM (dead reckoning) is what the bridge aligns to. Ground truth reaches only the scorer.

![Fig. 2](../../eval/figures/fig_scene.png)

**Fig. 2.** The simulated scene, from the simulator's viewer. (a) The jacket with topside and crane, water rendering off. (b), (c) Under water at mid-depth: the structure fades with distance. (d) The BlueROV2 Heavy at the surface. Viewer screenshots, not images from the vehicle's cameras.

### B. Sensors

The stereo cameras have a 75° field of view, a resolution of 640 by 480 pixels and a baseline of 0.145 m. The images are rendered at 30 frames per second and processed by SLAM at 12 frames per second.

The simulator models DVL error as white noise, which does not represent the main error sources of a real DVL. To include them, we add two errors: a scale error on each axis, and a small misalignment between the instrument and the vehicle. The measured velocity is

```latex
\mathbf{v}_m = \mathbf{S}\,\Delta\mathbf{R}\,\mathbf{v}, \qquad \mathbf{S} = \mathrm{diag}(1+e_x,\,1+e_y,\,1+e_z).
```

The scale errors have a standard deviation of 1.01 %, the long-term accuracy quoted for the DVL A50 [12], and the misalignment is 0.5° per axis. Misalignment is usually removed in practice by in-situ calibration [6], but we found no source for its typical size, so 0.5° is our assumption. Both errors are drawn once per mission from an integer seed and held, so each seed is one physical DVL unit; we call them unit 0, unit 1, and so on. For every mission the realised errors were recovered from the recorded velocities, and all matched their seed to within 0.001.

The inertial unit has attitude noise of 0.1°, rate noise of 1°/s and no yaw drift. Both filters use its yaw as an absolute heading, so it acts as a perfect compass. In the offline experiments of Section III-J it is replaced by a drifting gyroscope.

A pressure sensor measures depth. The multibeam sonar has a forward-facing horizontal fan of 90° with 128 beams at 10 Hz, a range of 0.25 to 50 m and a range noise of 0.1 m. The sonar returns a horizontal slice at the vehicle's depth, so a three-dimensional model of the structure exists only because the vehicle moves up and down the jacket.

### C. Navigation

The main navigation filter is a 15-state extended Kalman filter (EKF) running at 50 Hz, implemented with robot_localization [11]. It combines DVL velocity, inertial attitude and angular rate, and depth. SLAM enters through one input, its horizontal position. The output of this filter is called *SLAM fused*, and the vehicle navigates on it.

A second copy of the same filter, without the SLAM input, provides *dead reckoning*. The bridge aligns SLAM to this filter and not to the main filter, which already contains SLAM. This separation is necessary because an alignment fitted to the filter that uses it agrees with itself whether or not it is right. On 25 November 2026 we found a configuration fault that had kept the dead-reckoning filter from fusing depth: its depth input was numbered with a gap, and the filter skipped it without reporting an error. This affected only the estimated height, not any horizontal value in this paper. Every reconstruction that uses dead reckoning therefore takes its height from the depth sensor, which is within 1 cm of the ground truth. The 24 missions of the second study were flown with the configuration as registered.

Stock ORB-SLAM3 [10] is used in stereo mode, with 1500 features per frame, a scale factor of 1.2 with eight pyramid levels, a close-point threshold of 40 baselines (5.8 m) and the default Atlas. Fig. 3 shows ORB-SLAM3 during a mission: most matched features lie on the edges of the braces and legs.

![Fig. 3](../../eval/figures/fig_orbslam.png)

**Fig. 3.** ORB-SLAM3 during a mission, two screenshots of its own viewer. (a) The left camera image facing one face of the jacket; green squares are matched features, most on the edges of braces and legs. (b) The map from the side: a sparse set of points on the brace edges, which is what the place recogniser matches between faces.

ORB-SLAM3 reports positions in its own map frame, whose origin, heading and scale are arbitrary. A bridge node of ours converts them into the navigation frame. The *bridge* fits a similarity transform of the horizontal plane (a rotation, a translation and one scale factor) between the SLAM map and dead reckoning. The transform is fitted over the previous 75 s and updated every 5 s, and its scale is limited to 0.75 to 1.25. Each published position has a variance of at least 0.05 m², increased when the fit is poor.

The bridge has three protections against wrong SLAM positions. The first is a *jump reset*: if consecutive SLAM positions differ by more than 5 m, the alignment is discarded, and a new one is fitted once the window holds at least 5 m of horizontal spread. We call this *re-aligning*. The second is a *consistency gate*, which rejects any SLAM position more than 5 m from dead reckoning. The third is a *map-collapse detector*, which discards the alignment if the SLAM map suddenly shrinks. Before 20 October 2026 an earlier bridge fitted only a rotation, without scale. Results fused through that bridge depend on it and are not used to judge what fusing SLAM does.

For the 24 missions of the second study the bridge was given a *quarantine*. After a jump of more than 5 m within one map, the bridge stops publishing SLAM positions for the rest of the mission, and the main filter runs on dead reckoning alone. Re-aligning was removed in this case because, when 39 recordings were replayed through the bridge, all nine re-alignments after such a jump were wrong (median error 0.85 to 4.07 m).

### D. Mission

The vehicle holds 17 m from the jacket's vertical axis, using the shortest sonar range and an offset learned online, and keeps pointing at the jacket. It descends, approaches the structure, then inspects its four faces: at each face it sweeps from 22 m depth to 1 m and back, and between faces it orbits at about 9.5 m depth. After the fourth face it returns to the first, rises and returns to the start. A mission lasts 1100 to 1500 s and is one *lap* of 130 to 133 m.

There are three simple control loops: a proportional standoff loop on the shortest sonar range (gain 0.30), a proportional-derivative heading loop (0.60, 0.55) and a proportional-integral speed loop (1.2, 0.35). Until 21 October 2026 the vehicle turned towards home while rising, which pointed its cameras into open water. From then on it rises facing the jacket and turns only at the start of the return. Missions flown before and after this change are not compared with each other.

### E. Classifying a loop closure

Each loop closure is located from the “Loop detected” line in ORB-SLAM3's log, and the largest step in the SLAM track near it is taken as the correction. A similarity transform from the SLAM map to the world is fitted on the 150 s before the closure, so the position after the closure is placed by a transform that knew nothing of the closure.

For each closure we report three quantities: the *jump* (the size of the correction), the change in distance from the jacket's vertical axis, and the *turn* about that axis. A jump under 3 m is *correct*. A larger jump is *wrong-face* if the distance from the axis changes by less than 10 % and the turn is within 15° of 90° or 180°; any other larger jump is *other*. If the alignment window before the closure is too short or its fit too poor, the closure is *unclassified*; such closures are counted, not dropped. The rule was fixed before most of the data were recorded and has not been changed.

Two checks against ground truth were also fixed in advance. The first tests whether the vehicle's true position after the closure is a place it had visited before. The second tests whether the estimated position after the closure lands on a place the vehicle really visited.

### F. The sonar reconstruction

The sonar returns are placed in the world with each navigation source's position and compared with the CAD mesh. The same returns are used for every source, namely those within 0.5 m of the mesh when placed with the true position, so any difference between the reconstructions comes from position error alone. With the true position the reconstruction error is 7.3 to 7.4 cm RMS, consistent with the sonar's 10 cm range noise. This is the limit set by the sensor; no navigation source can do better.

*SLAM trusted alone* rebuilds the jacket as a vehicle would have if it had followed ORB-SLAM3's own position through a wrong-face closure, with the alignment fitted before the closure and then held. It is computed from the recording; no vehicle flew this way.

### G. Breaking the symmetry

To test whether the symmetry causes wrong-face closures, variants of the jacket add hardware to chosen faces: risers, sacrificial anodes and horizontal pipes (Fig. 4). How alike two faces are is computed from the CAD geometry alone. Points are sampled between 1 and 22 m depth, the band the vehicle inspects. Each face is cut out and rotated into a common frame, and iterative closest point (ICP) registration with a 1.0 m inlier threshold is run between every pair of faces, in both directions. The *pair score* is the lower of the two fitness values; a score of 1 means the two faces are interchangeable.

![Fig. 4](../../eval/figures/fig_cad.png)

**Fig. 4.** The jacket from the CAD. (a) The stock jacket. (b), (c) L5 from opposite sides. (d) L5 seen straight on from outside each face, with that face's own hardware: three risers (face 0), two anode columns (face 1), seven horizontal pipe runs (face 2); face 3 is bare.

![Fig. 5](../../eval/figures/fig_symmetry.png)

**Fig. 5.** How alike the faces are, measured from the CAD before any flight: the pair score of each two faces (1 means interchangeable) for the stock jacket, L4 and L5. Values above L5's criterion of 0.8 are in bold.

Every pair of faces on the stock jacket scores 1.00 (Fig. 5). The first variant, L4, puts the same hardware on two faces. Its mean pair score is lower, 0.72, but two pairs stay interchangeable (1.00 and 0.95), which we noticed only after L4 had been flown. The second variant, L5, puts different hardware on three faces and leaves the fourth bare. It was built to a criterion fixed before its first flight: no pair of faces above 0.8. Its worst pair scores 0.79.

The *first paired test* compares the stock jacket with L5 on DVL units 0, 1 and 2. Missions were flown in pairs, with the order of the two jackets alternating. The endpoint was at least one wrong-face closure before the vehicle returns home, tested by a one-sided exact Fisher test at α = 0.05 with the mission as the unit. Unclassified closures were scored both ways.

A mission was void, and re-flown, if SLAM never started, the recording failed, the vehicle collided or did not finish, the DVL unit did not match its seed, or its orbit radius differed from its pair's by more than 1 m. The registered stop rule ended the test after three pairs if fewer than three of the three stock missions had a wrong-face closure. The best possible result, three wrong-face missions on the stock jacket and none on L5, gives p = 0.05.

### H. The heading check

Before ORB-SLAM3 applies a loop closure, map merge or relocalisation, the heading check compares the turn that the match implies between its two keyframes with the turn measured by the vehicle's heading sensor between the same two times. On a four-fold symmetric structure a wrong-face match is off by about 90° and a correct match by about 0°. The threshold is therefore half the symmetry angle, 45°.

The check has two modes. In logging-only mode it records every decision and leaves ORB-SLAM3's behaviour unchanged. In refusing mode it refuses matches whose heading error exceeds the threshold: a refused loop closure or map merge is not applied to the map, and for a refused relocalisation the next candidate is tried. Because the check uses a heading sensor rather than the SLAM map, it can also test merges and relocalisations between separate maps.

With a drifting gyroscope, the heading error of a correct match grows with the time between its two keyframes. Before the flights, we checked offline that the 45° margin holds for the gyroscopes of Section III-J. It does, except for a low-cost gyroscope that is not recalibrated after a temperature change.

### I. The second pre-registered study

The second study was registered on 16 November 2026, after the first paired test had stopped and before any of its own flights. It has three groups: the stock jacket with the heading check logging only, the stock jacket with the check refusing, and L5 with the check logging only. Each group was flown once on each of eight DVL units (seeds 0, 1, 2, 3, 5, 7, 26 and 29), with the group order rotating, and all missions used the quarantine bridge.

The endpoint was at least one accepted wrong-face loop closure, map merge or relocalisation before the vehicle returns home. Two comparisons were tested, stock against stock with the check, and stock against L5, each by a one-sided exact Fisher test at 0.05, with Holm-adjusted values alongside. With eight missions per group, 4 of 8 against 0 of 8 gives p = 0.038. The registration assumed a stock rate of 0.59, from an earlier count since corrected to 9 of 20 missions; at that rate this outcome had a probability of 0.81.

The logging-only groups record every decision of the heading check, so its hits and false alarms are measured on a fresh set of missions. Whether each match was correct is decided from the true positions at its two keyframe times. The scoring script was committed before any outcome was read.

### J. Heading from a gyroscope (offline)

The simulated heading is perfect. Near a steel structure a real vehicle cannot rely on a magnetometer, so it integrates a gyroscope instead. To test whether SLAM helps when the heading drifts, the 24 missions of the second study were replayed offline through the same filters and bridge, with the heading replaced by

```latex
\psi' = \psi + s\,(\psi - \psi_0) + b\,t + w(t),
```

where b is the gyroscope bias, s the scale error and w(t) an angle random walk. These errors are drawn per DVL unit for three grades of gyroscope:

- a low-cost MEMS gyroscope calibrated in the water: bias 36°/h (one standard deviation, from the ICM-20602 datasheet's 0.01°/s per °C for a 1°C change) and scale error 1 %. This is the registered primary grade;
- the same gyroscope calibrated on deck: bias 360°/h, for a 10°C change;
- a tactical-grade gyroscope of the ADIS16495 class: bias 0.8°/h.

With the heading left unchanged, the replay reproduced a recorded mission to a median of 1.8 mm for dead reckoning and 2.3 cm for SLAM fused. The replay is open loop: the vehicle follows the recorded path, and ORB-SLAM3 is not re-run. The criterion for the primary grade was registered on 27 November 2026, before any replay with a corrupted heading ran: SLAM helps only if the fused median error is lower than that of dead reckoning in more than half of the 24 missions and a one-sided Wilcoxon signed-rank test gives p < 0.05.

### K. Protocol

Every experiment was registered in the project repository before it was run: the groups, the DVL units, the predictions and the results that would falsify them. The recording script refuses to start if the group named for a run does not match the running system. Failed predictions and void runs are recorded in the registrations, and every deviation from them is listed in Appendix A.

## IV. Results

The results come from three sets of missions (Table I). The earlier recordings give the count of wrong-face closures and the sonar reconstructions. Eleven flights with the current bridge show what the bridge does after a wrong-face closure, and include the first paired test. The 24 missions of the second pre-registered study test the heading check and the quarantine; replayed offline, they also test a drifting gyroscope.

**Table I.** Data used

| Dates (2026) | Missions | Used for |
| --- | --- | --- |
| Sep 5 – Oct 16 | Stock jacket, earlier code versions; four without SLAM | closure count; reconstructions; dead reckoning |
| Oct 20 – 22 | 11 with the current bridge: 3 stock, 2 on L4, 3 stock and 3 on L5 paired by DVL unit; 1 with the earlier bridge | bridge behaviour; first paired test |
| Nov 17 – 27 | 24: stock, stock with the heading check, L5; eight DVL units | heading check; quarantine; gyroscope replay |

### A. Dead reckoning holds on one lap

One lap is 130 to 133 m of path. Without SLAM, dead reckoning from the DVL, inertial unit and depth sensor ended 0.11 to 0.51 m from the truth (Table II). The three DVL units differ because each carries its own fixed scale and misalignment error. In the eleven later flights dead reckoning stayed within 0.09 to 0.36 m RMS and never exceeded 0.65 m. Adding a yaw drift of 3°/h barely changed this (0.20 m RMS), because an orbit never takes the vehicle far from where it started. When the sonar is placed with dead reckoning, the rebuilt jacket is a median 13 cm RMS from its CAD model over 18 recordings (8 to 25 cm), against 7.3 cm with the true position. Over one lap, then, dead reckoning leaves SLAM little drift to correct.

**Table II.** Dead reckoning over one lap, without SLAM

| DVL error model | Final error (m) | % of path | RMS (m) |
| --- | --- | --- | --- |
| White noise only | 0.04 | 0.01 | 0.03 |
| Unit 0 | 0.11 | 0.08 | 0.10 |
| Unit 1 | 0.34 | 0.26 | 0.20 |
| Unit 2 | 0.51 | 0.37 | 0.36 |

### B. Wrong-face loop closures

*What they look like.* A wrong-face closure moves the whole estimate by a symmetry of the jacket. It turns the estimate by about 90° (once 180°) about the jacket's axis, leaves its distance from the axis almost unchanged, and moves it 23.5 to 33 m (Table III, Fig. 6). All twelve wrong-face closures in the data have this shape; correct closures moved the estimate by less than 2 m. In the later flights, ground truth shows that each wrong-face estimate landed within 1.0 m of a place the vehicle had really visited, on another face. Four of them came as the vehicle returned to its starting face, so the place recogniser could have matched the face it was actually looking at and picked a different one.

![Fig. 6](../../eval/figures/closures_classes.png)

**Fig. 6.** The twelve loop closures classified in the earlier recordings. Wrong-face closures turn the estimate by about 90° (once 180°) about the jacket's axis; correct ones move it by less than 2 m.

**Table III.** Loop closures in the later flights

| Flight | Time (s) | Jump (m) | Turn (°) | Class |
| --- | --- | --- | --- | --- |
| Stock, unit 0 | 1034 | 23.5 | +88.5 | wrong face |
| Stock, unit 1 | 1018 | 24.4 | +90.1 | wrong face |
| Stock, unit 2 | 1024 | 24.6 | +90.9 | wrong face |
| L4, unit 0 | 331 | 24.2 | +89.8 | wrong face |
| L4, unit 1 | 336 | 23.8 | +89.8 | wrong face |
| Stock (paired), unit 0 | 758 | 32.8 | +179.7 | wrong face |
| Stock (paired), unit 0 | 802 | 11.1 | +32.5 | otherᵃ |
| Stock (paired), unit 1 | 1025 | 25.1 | +92.2 | wrong face |
| L5, unit 0 | 1021 | 1.7 | -5.7 | correct |
| L5, unit 1 | 1026 | 1.0 | -3.0 | correct |

ᵃ New map after tracking was lost.

*How often.* Of 20 complete missions on the stock jacket with SLAM running, 9 had a wrong-face closure (45 %; 95 % interval 23 to 68 %) and 4 had no closure at all (Table IV). The rate was higher after 20 October (5 of 6) than before (4 of 14; one-sided p = 0.04). The navigation, camera settings and controller all changed between the two periods, the split was chosen after seeing the data, and one more recording would move p to 0.06. We therefore do not put the difference down to any one change.

**Table IV.** Complete stock-jacket missions with SLAM running

| Dates (2026) | Missions | Wrong-face | No closure |
| --- | --- | --- | --- |
| Sep 5 – 22 | 6 | 3 | 0 |
| Oct 12 | 1 | 0 | 1 |
| Oct 14 – 16 | 7 | 1 | 3 |
| Oct 20 | 3 | 3 | 0 |
| Oct 21 – 22 | 3 | 2 | 0 |
| Total | 20 | 9 | 4 |

*Where.* Most wrong-face closures happened at the bottom of a face (Fig. 7): 9 of 12 at 20 m depth or deeper, where the vehicle slows and turns at the end of a sweep, against 1 of 11 correct closures (median depth 20.8 against 18.0 m; Mann–Whitney p = 0.005). We chose the 20 m threshold after looking at the data, so this result describes these missions and is not a test. The wrong match was always to the bottom of the previous face, visited 145 to 222 s earlier. We do not know why the bottom of a face is more prone to it. The jacket is equally symmetric at every depth, and no camera images were recorded that could show what ORB-SLAM3 matched.

![Fig. 7](../../eval/figures/fig_where.png)

**Fig. 7.** Depth of the vehicle at each classified closure. Bars: medians. Nine of twelve wrong-face closures fell at 20 m or deeper; the dashed line at 20 m was chosen after looking at the data.

### C. What a wrong-face closure costs

*If the vehicle trusted SLAM.* Following ORB-SLAM3's own position through a wrong-face closure, the sonar builds a second, rotated copy of the jacket on top of the first (Fig. 8). Across ten missions this gives 2.9 to 19.1 m RMS from the CAD after the closure (median 6.0 m; the largest after the 180° closure). In the five earlier missions it was 0.26 to 0.73 m before the closure. No vehicle flew this way; these numbers are rebuilt from recordings. Figs. 9 and 10 show ORB-SLAM3's map and the position error before and after one such closure.

![Fig. 8](../../eval/figures/recon_3d.png)

![Fig. 8](../../eval/figures/recon_explain.png)

**Fig. 8.** The jacket rebuilt from the vehicle's sonar in one mission, coloured by distance to the CAD. Top: with (a) the true position, 7 cm RMS; (b) dead reckoning, 9 cm; (c) SLAM fused through the earlier bridge, 1.8 m; (d) SLAM trusted alone, 4.5 m. Bottom: (e) share of points within a given distance of the CAD; (f) RMS through the mission.

![Fig. 9](../../eval/figures/slam_map_3d.png)

**Fig. 9.** ORB-SLAM3's own map in the mission of Fig. 8, coloured by distance to the CAD. Share of points within 25 cm: (a) sonar with dead reckoning, 99 %; (b) the map before the wrong-face closure, 21 %; (c) after it, 7 %.

![Fig. 10](../../eval/figures/closures_cost.png)

**Fig. 10.** One wrong-face closure, same mission. (a) Bearing error about the jacket's axis: the closure turns the estimate by 88°. (b) Position error: SLAM trusted alone (solid) goes from tenths of a metre to 10 to 30 m; dead reckoning (dashed) stays near 0.1 m.

*What the bridge did.* The bridge does not pass a 24 m jump on. It drops its alignment and publishes nothing until it can fit a new one, and what happened next depended on when the closure came (Table V). In four flights the closure came in the last 24 to 444 s of the mission. The bridge never re-aligned, dead reckoning took the vehicle home, and the fused estimate stayed within 1.2 m. The bridge did not catch these errors; SLAM simply stopped contributing before they could do harm. In three flights the closure came mid-mission. The bridge re-aligned after 172 to 219 s, and its first positions were 1.2 to 2.9 m wrong. The consistency gate, which rejects positions more than 5 m from dead reckoning, let them through. The filter, told they were accurate to about 0.2 m, followed them, and in two of the three flights the fused estimate ended 4 to 5 m wrong (Figs. 11 and 12). SLAM is the only input that measures absolute horizontal position, so once it has pulled the estimate off, nothing pulls it back.

**Table V.** What the bridge did after each wrong-face closure

| Flight | Closure (s) | Bridge silent | First positions after re-alignment, error (m) | Fused, final (m) | Dead reckoning, final (m) |
| --- | --- | --- | --- | --- | --- |
| Stock, unit 0 | 1034 | to the end | – | 0.49 | 0.12 |
| Stock, unit 1 | 1018 | to the end | – | 0.36 | 0.27 |
| Stock, unit 2 | 1024 | to the end | – | 0.33 | 0.64 |
| Stock (paired), unit 1 | 1025 | to the end | – | 0.84 | 0.04 |
| L4, unit 0 | 331 | 176 s, then 257 s | 2.5, then 1.9 | 4.15 | 0.14 |
| L4, unit 1 | 336 | 172 s, then shorter | 1.2, then 0.04 to 3.2 | 1.25 | 0.55 |
| Stock (paired), unit 0 | 758 | 219 s, then 37 and 160 s | 2.9, 2.6, 1.6 | 4.74 | 0.02 |

![Fig. 11](../../eval/figures/fig_story.png)

**Fig. 11.** One wrong-face closure followed through a flight (stock, unit 0, the 180° closure). (a) Plan view: ORB-SLAM3's position jumps 33 m across the jacket at 758 s; red dots are the positions the bridge published after re-aligning. (b) Error against time: the bridge is silent for 219 s, its first positions after re-aligning are about 3 m wrong, the 5 m gate admits them, and the fused estimate ends 4.7 m wrong while dead reckoning stays under 0.2 m.

![Fig. 12](../../eval/figures/fig_nav.png)

**Fig. 12.** Position error through each later flight. Solid: SLAM fused (the vehicle steers on it). Dashed: dead reckoning, same flight. Triangles: wrong-face closures; circles: correct ones. Dotted: the 5 m gate.

*The 5 m gate limits the error.* In every later flight the published SLAM position stayed within 5 m of dead reckoning, and in the seven flights where the fused error grew, it peaked at 4.4 to 5.0 m (Fig. 13). A SLAM position that is 4.9 m wrong still passes the gate. Across thirteen re-alignments, the first positions published were 0.04 to 4.85 m wrong (median 1.9 m).

![Fig. 13](../../eval/figures/fig_gate_plateau.png)

**Fig. 13.** The fused error (orange) against the distance of each published SLAM position from dead reckoning (dots), the quantity the 5 m gate tests. Dashed: dead-reckoning error.

*The same failure without a wrong-face closure.* The four flights without one (three on L5, one stock) still ended with the fused estimate 4.4 to 4.8 m wrong and the vehicle 6.3 to 6.7 m from home (Fig. 14). In each, ORB-SLAM3 lost its map during the return home. In the two flights where we measured it, the bridge then re-aligned using positions that were 4.8 m wrong, and the gate accepted them. None of these four flights ended within the 2 m radius around home that counts a mission as complete.

![Fig. 14](../../eval/figures/fig_endstate.png)

**Fig. 14.** Where each later flight ended. (a) Final error of the fused estimate; dashed, the 5 m gate. (b) True distance from home; dashed, the 2 m radius at which the mission counts as complete. Orange: the flight had a wrong-face closure.

### D. Fusing SLAM does not help on one lap

Before the first wrong-face closure, the fused estimate was 4 to 69 % less accurate than dead reckoning in nine of the eleven later flights (for example 0.17 against 0.12 m RMS on DVL unit 0). In the other two, which had only 100 s of data, it was 3 and 12 % better. Fusing SLAM also made the sonar reconstruction worse in every flight (Table VI, Fig. 15): by 9 to 63 % on DVL units 0 to 2, and to 1.18 m against 9 cm in the flight where the bridge re-aligned using wrong positions. An earlier version of this comparison showed a gain from fusing. That gain came from the configuration fault in the dead-reckoning filter (Section III-C), and the numbers here are corrected for it.

**Table VI.** Sonar reconstruction, RMS distance to the CAD

| Flight | True position | Dead reckoning | SLAM fused | Change | SLAM trusted alone, after the closure |
| --- | --- | --- | --- | --- | --- |
| Stock, unit 0 | 7.4 cm | 9.7 cm | 15.9 cm | +63 % | 9.98 m |
| Stock, unit 1 | 7.3 cm | 15.9 cm | 17.3 cm | +9 % | 6.16 m |
| Stock, unit 2 | 7.3 cm | 20.1 cm | 23.4 cm | +16 % | 3.64 m |
| Stock (paired), unit 0 | 7.3 cm | 9.4 cm | 1.18 m | +1157 % | 19.1 m |
| Stock (paired), unit 1 | 7.3 cm | 15.2 cm | 19.2 cm | +26 % | 2.91 m |
| Stock (paired), unit 2 | 7.3 cm | 19.6 cm | 42.1 cm | +115 % | no closure |
| Earlier bridge, unit 1 | 7.3 cm | 15.2 cm | 45.0 cm | +196 % | no closure |

![Fig. 15](../../eval/figures/fig_recon_sim2.png)

**Fig. 15.** Sonar reconstruction RMS to the CAD, by flight and navigation source (log scale). The bar for SLAM trusted alone is after the closure only.

### E. Is the symmetry the cause?

The first modified jacket, L4, failed as a test: two of its faces stayed almost identical (pair score 0.95; Fig. 5), and both L4 flights had a wrong-face closure between exactly those faces. We found the flaw only after flying. The second, L5, met the criterion set before it was flown (no pair above 0.8; worst 0.79).

In the first paired test (Table VII, Fig. 16), 2 of 3 stock missions and 0 of 3 L5 missions had a wrong-face closure (one-sided Fisher p = 0.20; with three missions per group, the best possible result is p = 0.05). Because fewer than 3 of 3 stock missions had one, the registered stop rule ended the test. One more stock flight, with the earlier bridge, had no wrong-face closure. A single flight can neither show nor rule out an effect of the bridge.

L5's hardware also gives the cameras many more features to track. If L5 had fewer wrong-face closures, the test could not tell whether the broken symmetry or the extra features made the difference. The same hardware distorts the fit of ORB-SLAM3's map to the CAD (Fig. 17), so we use L5 flights only to count closures, never for reconstruction scores.

**Table VII.** First paired test: stock against L5, same DVL unit

| Flight | Wrong face | Time (s) | Turn (°) | Orbit radius (m) |
| --- | --- | --- | --- | --- |
| Stock, unit 0 | yes | 758 | +179.7 | 17.15 |
| L5, unit 0 | no | – | – | 17.06 |
| Stock, unit 1 | yes | 1025 | +92.2 | 16.95 |
| L5, unit 1 | no | – | – | 16.88 |
| Stock, unit 2 | no | – | – | 17.27 |
| L5, unit 2 | no | – | – | 17.13 |

![Fig. 16](../../eval/figures/fig_control.png)

**Fig. 16.** The first paired test. (a) Closures in time, stock above and L5 below, one row per DVL unit; filled triangle, wrong face (turn in degrees above it); open circle, correct. (b) Size of each correction against its turn, for every closure.

![Fig. 17](../../eval/figures/fig_contam.png)

**Fig. 17.** Distance of ORB-SLAM3's map points to the bare-jacket CAD, stock against L5. (a) Map placed by the true trajectory: the two look alike. (b) Map fitted to the CAD: the L5 map fits worse.

### F. Checking a closure offline

We scored three simple checks offline on eleven earlier closures, adding increasing dead-reckoning drift (Fig. 18). The *size* check flags a correction too large for the uncertainty of dead reckoning. The *revisit* check flags a closure where dead reckoning says the vehicle had not been before. The *chord* check flags a correction whose length equals the distance across the orbit between two faces a quarter or half a turn apart, 24 or 34 m. With the drift of one lap, all three tell wrong-face closures from correct ones. As the drift grows, the size and revisit checks start to miss at about 7 m and miss every wrong-face closure by 18 m, while the chord check catches all of them up to about 24 m. However, we designed the chord check after seeing the data, the revisit check would miss a wrong-face closure made where the vehicle really had been before (Section IV-B), and none of the three ran on the vehicle. The heading check did (Section IV-G).

![Fig. 18](../../eval/figures/gates_vs_drift.png)

**Fig. 18.** Three closure checks, scored offline with dead-reckoning drift added. (a) Share of wrong-face closures caught. (b) Share of correct closures wrongly flagged. Dark band: the drift of one lap.

### G. The heading check in flight

We flew 24 missions: eight on the stock jacket, eight on the stock jacket with the heading check switched on, and eight on L5, each group on the same eight DVL units. Three void attempts were re-flown (Appendix A). Before the return home, a wrong-face closure was accepted in 2 of 8 stock missions and in none of the others (Table VIII). The difference is not significant (p = 0.23). Wrong-face closures were rarer than in the earlier missions (2 of 8 against 9 of 20), and at that rate eight missions per group had only an 11 % chance of showing a difference. Pooled with the first paired test, as a secondary analysis, stock against L5 is 4 of 11 against 0 of 11 (p = 0.045).

The check itself worked (Table IX). Its heading error separated the two kinds of match without overlap: all 5 wrong-face matches were off by 86 to 90°, and all 27 correct ones by less than 2°. When it was allowed to refuse, it refused three wrong-face closures and no correct one. No L5 mission produced a wrong-face match.

**Table VIII.** Wrong-face closures accepted before the return home

| Jacket | Heading check | Missions with one | p (Holm) |
| --- | --- | --- | --- |
| Stock | off | 2 of 8 | reference |
| Stock | on | 0 of 8 | 0.23 (0.47) |
| L5 | off | 0 of 8 | 0.23 (0.47) |

One-sided Fisher test against the stock group. One stock closure could not be classified; counted as wrong-face, p = 0.10 (Holm 0.20).

**Table IX.** Every match the heading check saw, 24 missions

| Match | Number | Heading error (°) | Flagged |
| --- | --- | --- | --- |
| Wrong face | 5 | 86.0 to 90.1 | 5 |
| Correct | 27 | 0.0 to 1.8 | 0 |

28 loop closures and 4 relocalisations; no map merge was proposed. Threshold 45°.

### H. The quarantine in flight

In these 24 missions the bridge stopped using SLAM for the rest of the mission after any jump larger than 5 m. This quarantine fired in both stock missions with a wrong-face closure and in none of the other 22 (Table X). In those two, the fused estimate stayed close to dead reckoning (median 0.23 and 0.38 m, against 0.17 and 0.34 m), and the vehicle ended 2.0 and 2.3 m from home. The quarantine does not catch every failure, because it only acts on a jump. In one stock mission the bridge re-aligned five times and rejected 118 alignments without any jump, and the fused error reached 3.82 m against 0.07 m for dead reckoning.

**Table X.** The quarantine, 24 missions

| Group | Wrong-face | Quarantined | False alarms |
| --- | --- | --- | --- |
| Stock | 2 | 2 | 0 |
| Stock, check on | 0 | 0 | 0 |
| L5 | 0 | 0 | 0 |

### I. Fusing SLAM with a compass or a gyroscope

The simulated compass gives a perfect heading. As flown, fusing SLAM was worse than dead reckoning in 23 of 24 missions and at the end of all 24 (median 0.40 against 0.31 m; Table XI). In 20 of the 24, ORB-SLAM3 lost its map during the return home.

Replacing the compass with an integrated gyroscope, offline, did not change the answer. Fusing was better in 9 of 24 missions with the registered low-cost gyroscope (p = 0.77) and in none with a tactical-grade one. With a low-cost gyroscope calibrated on deck, dead reckoning drifted to a median of 8.1 m, and fusing was better in 15 of 24 (p = 0.08), but only by a few per cent. Fig. 19 shows why: the fused error follows the dead-reckoning error over three orders of magnitude. The bridge re-aligns SLAM to dead reckoning every 5 s, so SLAM inherits dead reckoning's drift and cannot correct it.

**Table XI.** Does fusing SLAM beat dead reckoning? Median horizontal error over 24 missions, for each heading source

| Heading source | Dead reckoning (m) | SLAM fused (m) | Missions where fusing helped | p |
| --- | --- | --- | --- | --- |
| Compass (as flown) | 0.31 | 0.40 | 1 of 24 | – |
| Tactical-grade gyroscope | 0.29 | 0.39 | 0 of 24 | 1.00 |
| Low-cost gyroscope, calibrated in water | 0.67 | 0.71 | 9 of 24 | 0.77 |
| Low-cost gyroscope, calibrated on deck | 8.11 | 7.75 | 15 of 24 | 0.08 |

![Fig. 19](../../eval/figures/fig_g3_mechanism.png)

**Fig. 19.** Fusing SLAM against dead reckoning, one point per mission. (a) Fused error against dead-reckoning error; below the dashed line, fusing helped. (b) Their ratio. The fused error tracks the dead-reckoning error because the bridge re-aligns SLAM to dead reckoning every 5 s.

## V. Discussion



### A. What the study shows

*Dead reckoning is enough on one lap, and fusing SLAM did not help.* With a DVL whose systematic error follows its datasheet, dead reckoning held position to 0.1 to 0.5 m and rebuilt the jacket to a median 13 cm RMS, against 7 cm with the true position. Fusing SLAM made position worse in nine of eleven flights and the reconstruction worse in all of them; in the 24 later missions it was worse in 23, and with a drifting gyroscope it was never significantly better. The reason is the design of the bridge: it aligns SLAM to dead reckoning, so it inherits dead reckoning's error and cannot correct it.

*Stock ORB-SLAM3 closes loops to the wrong face, and the failure has a recognisable shape.* Each wrong-face closure turns the estimate by 90° (once 180°) about the jacket's axis, keeps its distance from the axis, and lands it within 1 m of a place the vehicle really visited, on another face. A match to an unrelated place would not do this. The shape strongly suggests that the symmetry causes these closures, but it does not test that.

*The bridge does as much damage as the closure.* After a wrong-face closure the bridge goes silent. If the mission ends first, SLAM is simply off and the vehicle is safe. If the bridge re-aligns mid-mission, its first positions are 1 to 3 m wrong, the 5 m gate lets them through, and nothing else in the filter can pull the estimate back. How wrong the estimate gets is set by the 5 m gate, not by the 23.5 to 33 m size of the closure. The same happens without any wrong-face closure when ORB-SLAM3 loses its map.

*Whether the symmetry is the cause is still open.* Both pre-registered tests went the way a symmetry cause predicts (2 of 3 against 0 of 3, and 2 of 8 against 0 of 8), and neither could show it, because the stock jacket produced fewer wrong-face closures than either design assumed. The rate also varied: 4 of 14 missions before 20 October, 5 of 6 after, and 2 of 8 in the second study. Two stock missions on the same jacket met the same point of the mission with different outcomes, so something besides the symmetry also decides when a closure goes wrong. It may be the path the vehicle flies, which depends on the bridge; one flight with the earlier bridge cannot say. The failed L4 design also showed that an average over pairs of faces can hide one pair that is still interchangeable, so a symmetry measure used for design should report its worst pair.

*A wrong-face match can be caught before it is applied.* Its turn disagrees with the heading sensor by about 90°, while a correct match agrees within 2°. A 45° threshold flagged every wrong-face match and no correct one in 24 missions. With a perfect heading this is easy; with a drifting gyroscope the margin depends on the grade and calibration of the gyroscope.

### B. What to change in a bridge like this one

Two changes were flown, the heading check and the quarantine. The rest are hypotheses.

- *Stop re-aligning SLAM to dead reckoning.* Fixing the alignment while dead reckoning is still good, and refitting only on clear evidence, is the change that could let SLAM correct drift. It can be tested offline with the replay of Section III-J.
- *Do not trust the first positions after re-aligning.* Hold a new alignment back until its window has real horizontal spread and the fit is close, or publish its positions as less certain.
- *Scale the gate with the uncertainty of dead reckoning,* for example with a chi-squared test. A fixed 5 m gate passes a 4.9 m error.
- *Let the filter recover.* Only SLAM observes absolute horizontal position, so a bad pull is permanent. Limiting how fast SLAM may move the estimate would limit the damage.

An operator of a vehicle like this one should not let a loop closure, merge or relocalisation move the estimate by tens of metres without checking its turn against the heading sensor, and should not let a SLAM source that has just re-aligned pull the filter by metres. On a single lap, dead reckoning is the better estimate.

### C. Lessons for simulation studies

These come from one simulator, not from a comparison of simulators.

- A white-noise DVL makes dead reckoning look far better than a real unit. Per-unit scale and misalignment errors must be modelled and checked in the recorded data. Likewise, a simulated inertial unit whose yaw does not drift is a compass, which a vehicle next to steel does not have.
- An alignment fitted to the filter it feeds always looks right by its own measure. Fitting it to a separate filter makes it possible to tell when it is wrong.
- A filter's inputs should be checked from its output, not from its configuration file: a silently skipped depth input reversed one of our results.
- The failures concentrated near the seabed. A study that tests only mid-depth views, or reports one rate over all depths, would miss this.
- Missions with no closure belong in the denominator: counting only missions that had a closure overstated the rate (10 of 17 against 9 of 20).
- The label in a recording's name cannot be trusted; two of ours were wrong, and every mission's DVL unit was recovered from its data.

### D. Limitations

*One simulated scene and one SLAM system.* Every mission ran in the simulator's clear water around one jacket, with one stereo SLAM system and one mission profile. Real water adds turbidity, marine growth and changing light, all of which change which views are matched, and the simulated sonar noise is Gaussian. We claim the geometric shape of the failure, not its frequency. Deeper water and a second SLAM front end were attempted and gave no usable result. In a deeper scene the stereo ORB-SLAM3 map was distorted by about 4 m RMS, and stereo-inertial ORB-SLAM3 diverged after each loss of tracking.

*Small controls that change two things.* With three missions per group the best possible result gives p = 0.05; with eight, stock needed 4 of 8 and produced 2. L5 breaks the symmetry but also gives the cameras many more features, and the design cannot separate the two. The pair score is a geometric measure on the CAD and says nothing directly about the features the cameras see.

*An uncertain rate.* Wrong-face closures occurred in 9 of 20 stock missions (95 % interval 23 to 68 %), and the rate differed between periods in which several things changed at once.

*The cost numbers.* SLAM trusted alone is computed from recordings; no vehicle flew it. The fused results describe this bridge and its 5 m gate, and a different bridge would behave differently. The analysis of the gate was not registered.

*Dead reckoning on one lap.* An orbit never takes the vehicle far from where its heading was last known, and our DVL model has no temperature effects, loss of bottom lock or beam failures. The strong showing of dead reckoning is a statement about single-lap missions. The drifting heading was tested only offline and open loop, without re-running ORB-SLAM3.

*Samples.* Closures within a mission are not independent. The earlier recordings span several versions of the code, and seven were flown with the navigation filter anchored to ground truth until 8 October 2026, although SLAM itself used only the cameras. Only the first closure of a mission is classified with an alignment that no earlier closure has disturbed.

*Offline checks.* The closure checks of Section IV-F were scored offline, and the chord check was designed after seeing the data. Only the heading check was flown.

*Literature.* Our search for prior work was not systematic, so every statement that something has not been done is conditional on it. Reference [1] is a project report whose cost figures are its own, [12] is a manufacturer's datasheet, and [31] is a workshop paper.

*The depth fault.* The height of dead reckoning drifted in every mission (Section III-C). Every number that depends on height uses the depth sensor instead; horizontal numbers are unaffected.

## VI. Conclusion

We asked what stereo SLAM adds to the navigation of an inspection vehicle that already has a DVL, an inertial unit and a depth sensor, around a four-fold symmetric jacket, and scored the answer on both the vehicle's position and the sonar model it delivers. In simulation, on one lap, dead reckoning alone was accurate to a fraction of a metre and rebuilt the jacket to a median 13 cm RMS. Stock ORB-SLAM3 added one recognisable hazard: a loop closure to the wrong face, which turned the whole estimate by 90° or 180° about the jacket's axis in 9 of 20 complete missions. Trusting SLAM through such a closure rebuilt the jacket metres wrong. The fused estimate stayed close only when the mission ended before the bridge re-aligned. When it re-aligned mid-mission, its 5 m gate let 1 to 3 m errors through and left the estimate up to 4.7 m wrong.

Whether the symmetry causes these closures is still open: two pre-registered tests pointed that way (p = 0.20 and 0.23) but were too small for the rate the stock jacket actually produced. Two remedies worked in flight. A check of each match against the heading sensor caught all 5 wrong-face matches and none of 27 correct ones, and a bridge that stops using SLAM after a jump kept the median fused error under 0.4 m in both missions with a wrong-face closure. Neither made SLAM useful. Aligned to dead reckoning, SLAM beat it in only 1 of 24 missions, and not significantly with any of three drifting gyroscopes over 72 replays. The next steps are a bridge that does not inherit the drift of dead reckoning, a test of the cause sized for the rate actually seen, a second structure and SLAM system, and real data.

## Appendix A. Deviations from the registrations

- The stock mission on unit 0 of the first paired test was flown before that test was registered, to check the change to the controller. It is disclosed in the registration and counted, because it used the new controller, the stock scene and DVL unit 0.
- The endpoint changed from “the first closure is wrong-face” (L4 registration) to “at least one wrong-face closure before the return home” (L5 registration), because closures come in pairs and the first is not special. The L4 flights are not scored under the new endpoint.
- The L4 control was stopped by its registered rule after two flights, both with a wrong-face closure, and was then found to be flawed (one pair of faces stayed at 0.95). L5 was designed afterwards, its criterion fixed and registered before its first flight.
- The time limit on the first paired test was extended; its statistical stop rule was not changed. The stop rule ended the test after three pairs, as registered. The three DVL units planned for its second stage were flown later, in the second study.
- One stock flight with the earlier bridge was flown after the stop, as a single discriminating run. It is outside the registered design and not in any test.
- Exploratory, decided after seeing the data: the rate by period, where in the mission closures fall (the 20 m threshold was chosen after looking), the analysis of the bridge's silences and first positions, the comparison of position before the first closure, and the check of the L5 map. One of the two ground-truth checks of Section III-E, as registered, failed for four of seven wrong-face closures, those at a true revisit; the classifier was not changed. On 24 October 2026 the denominator of the rate was corrected from missions that had a closure (10 of 17) to all complete missions (9 of 20).
- The second study is a separate registration. Its pooled comparison with the first paired test (p = 0.045) is secondary only. Three of its four allowed re-flights were used: two missions flown with the visualiser running, against the registered setup, and one attempt with the wrong SLAM configuration, which the recording script refused. All three were decided before any outcome was read, and choices the registration left open were logged and committed before scoring.
- The first two launches of the gyroscope replay failed in the test harness before any replay finished, and the whole batch ran three times, where the registration allowed one re-run of a failed replay. Playback was raised from 4 to 16 times real time before any corrupted replay finished, after a check that it reproduced a recorded mission.
- The missing depth input of the dead-reckoning filter (Section III-C) was found during the second study and left in place, so that the configuration stayed as registered. Every height-dependent number was corrected afterwards.

The registrations, the list of recordings, the analysis scripts and the commands that regenerate every number and figure are in the project repository.

## References

1. ATLANTIS, “The Atlantic Testing Platform for Maritime Robotics: New Frontiers for Inspection and Maintenance of Offshore Energy Infrastructures,” EU Horizon 2020 grant agreement 871571 (coordinator INESC TEC), Periodic Reporting for period 2, 1 July 2021 – 31 December 2023, CORDIS, Publications Office of the European Union, 2023.
2. C. Mai, S. Pedersen, L. Hansen, K. L. Jepsen, and Z. Yang, “Subsea infrastructure inspection: A review study,” in *Proc. IEEE Int. Conf. Underwater System Technology: Theory and Applications (USYS)*, 2016, pp. 71–76.
3. J. C. Kinsey, R. M. Eustice, and L. L. Whitcomb, “A survey of underwater vehicle navigation: Recent advances and new challenges,” in *Proc. IFAC Conf. Manoeuvring and Control of Marine Craft*, 2006.
4. L. Paull, S. Saeedi, M. Seto, and H. Li, “AUV navigation and localization: A review,” *IEEE J. Ocean. Eng.*, vol. 39, no. 1, pp. 131–149, 2014.
5. K. Tang, J. Wang, W. Li, and W. Wu, “A novel INS and Doppler sensors calibration method for long range underwater vehicle navigation,” *Sensors*, vol. 13, no. 11, pp. 14583–14600, 2013.
6. G. Troni and L. L. Whitcomb, “Advances in in situ alignment calibration of Doppler and high/low-end attitude sensors for underwater vehicle navigation: Theory and experimental evaluation,” *J. Field Robot.*, vol. 32, no. 5, pp. 655–674, 2015.
7. X. Wang, X. Fan, P. Shi, J. Ni, and Z. Zhou, “An overview of key SLAM technologies for underwater scenes,” *Remote Sens.*, vol. 15, no. 10, p. 2496, 2023.
8. F. Vorpahl, W. Popko, and D. Kaufer, “Description of a basic model of the ‘UpWind reference jacket’ for code comparison in the OC4 project under IEA Wind Annex 30,” Fraunhofer IWES, Tech. Rep., Jul. 2013.
9. M. A. Fischler and R. C. Bolles, “Random sample consensus: A paradigm for model fitting with applications to image analysis and automated cartography,” *Commun. ACM*, vol. 24, no. 6, pp. 381–395, 1981.
10. C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, and J. D. Tardós, “ORB-SLAM3: An accurate open-source library for visual, visual–inertial, and multimap SLAM,” *IEEE Trans. Robot.*, vol. 37, no. 6, pp. 1874–1890, 2021.
11. T. Moore and D. Stouch, “A generalized extended Kalman filter implementation for the Robot Operating System,” in *Intelligent Autonomous Systems 13*, ser. Advances in Intelligent Systems and Computing. Springer, 2016, pp. 335–348.
12. Water Linked AS, “The world's smallest DVL – DVL A50,” Product datasheet, 2 pp., 2026, accessed 24 Oct. 2026. [Online]. Available: https://waterlinked.com/datasheets/dvl-a50.
13. K. Köser and U. Frese, “Challenges in underwater visual navigation and SLAM,” in *AI Technology for Underwater Robots*. Springer, 2020, pp. 125–135.
14. M. Heshmat, L. Saad Saoud, M. Abujabal, A. Sultan, M. Elmezain, L. Seneviratne, and I. Hussain, “Underwater SLAM meets deep learning: Challenges, multi-sensor integration, and future directions,” *Sensors*, vol. 25, no. 11, p. 3258, 2025.
15. S. Rahman, A. Quattrini Li, and I. Rekleitis, “SVIn2: A multi-sensor fusion-based underwater SLAM system,” *Int. J. Robot. Res.*, vol. 41, no. 11–12, pp. 1022–1042, 2022.
16. D. Gálvez-López and J. D. Tardós, “Bags of binary words for fast place recognition in image sequences,” *IEEE Trans. Robot.*, vol. 28, no. 5, pp. 1188–1197, 2012.
17. M. Cummins and P. Newman, “FAB-MAP: Probabilistic localization and mapping in the space of appearance,” *Int. J. Robot. Res.*, vol. 27, no. 6, pp. 647–665, 2008.
18. S. Lowry, N. Sünderhauf, P. Newman, J. J. Leonard, D. Cox, P. Corke, and M. J. Milford, “Visual place recognition: A survey,” *IEEE Trans. Robot.*, vol. 32, no. 1, pp. 1–19, 2016.
19. J. Neira and J. D. Tardós, “Data association in stochastic mapping using the joint compatibility test,” *IEEE Trans. Robot. Autom.*, vol. 17, no. 6, pp. 890–897, 2001.
20. N. Sünderhauf and P. Protzel, “Switchable constraints for robust pose graph SLAM,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2012, pp. 1879–1884.
21. E. Olson and P. Agarwal, “Inference on networks of mixtures for robust robot mapping,” *Int. J. Robot. Res.*, vol. 32, no. 7, pp. 826–840, 2013, first presented at RSS 2012.
22. J. G. Mangelson, D. Dominic, R. M. Eustice, and R. Vasudevan, “Pairwise consistent measurement set maximization for robust multi-robot map merging,” in *Proc. IEEE Int. Conf. Robot. Autom. (ICRA)*, 2018, pp. 2916–2923.
23. J. Yu, J. Yang, J. Jiao, A. Hu, Z. Liu, J. Wang, P. Tan, and H. Zhang, “ROVER: Robust loop closure verification with trajectory prior in repetitive environments,” *IEEE Trans. Autom. Sci. Eng.*, vol. 23, pp. 8476–8489, 2026, arXiv:2508.13488.
24. A. Rosinol, M. Abate, Y. Chang, and L. Carlone, “Kimera: An open-source library for real-time metric-semantic localization and mapping,” in *Proc. IEEE Int. Conf. Robot. Autom. (ICRA)*, 2020, pp. 1689–1696.
25. R. Cai, J. Tung, Q. Wang, H. Averbuch-Elor, B. Hariharan, and N. Snavely, “Doppelgangers: Learning to disambiguate images of similar structures,” in *Proc. IEEE/CVF Int. Conf. Comput. Vis. (ICCV)*, 2023, pp. 34–44.
26. J. Fu, Q. Huang, K. Doherty, Y. Wang, and J. J. Leonard, “A multi-hypothesis approach to pose ambiguity in object-based SLAM,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2021, pp. 7639–7646, arXiv:2108.01225.
27. Z. Lu, Q. Huang, K. Doherty, and J. Leonard, “Consensus-informed optimization over mixtures for ambiguity-aware object SLAM,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2021, arXiv:2107.09265.
28. N. Merrill, Y. Guo, X. Zuo, X. Huang, S. Leutenegger, X. Peng, L. Ren, and G. Huang, “Symmetry and uncertainty-aware object SLAM for 6DoF object pose estimation,” in *Proc. IEEE/CVF Conf. Comput. Vis. Pattern Recognit. (CVPR)*, 2022, pp. 14881–14890, arXiv:2205.01823.
29. T. Lee, Y. Jang, and H. J. Kim, “Object-based SLAM utilizing unambiguous pose parameters considering general symmetry types,” in *Proc. IEEE Int. Conf. Robot. Autom. (ICRA)*, 2023, pp. 2120–2126, arXiv:2303.07872.
30. J. N. Sanchez, A. Milstein, and E. Williamson, “Robust global localization using clustered particle filtering,” in *Proc. AAAI Conf. Artif. Intell. (AAAI)*, 2002, arXiv:cs/0204044.
31. E. Olivastri, D. Fusaro, W. Li, S. Mosco, and A. Pretto, “A sonar-based AUV positioning system for underwater environments with low infrastructure density,” in *IEEE ICRA Workshop on Field Robotics*, 2024, arXiv:2405.01971.
32. J. Sturm, N. Engelhard, F. Endres, W. Burgard, and D. Cremers, “A benchmark for the evaluation of RGB-D SLAM systems,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2012, pp. 573–580.
33. Z. Zhang and D. Scaramuzza, “A tutorial on quantitative trajectory evaluation for visual(-inertial) odometry,” in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, 2018, pp. 7244–7251.
34. B. A. Nosek, C. R. Ebersole, A. C. DeHaven, and D. T. Mellor, “The preregistration revolution,” *Proc. Natl. Acad. Sci. USA*, vol. 115, no. 11, pp. 2600–2606, 2018.
35. P. Cieślak, “Stonefish: An advanced open-source simulation tool designed for marine robotics, with a ROS interface,” in *Proc. OCEANS 2019 – Marseille*, 2019, pp. 1–6.
