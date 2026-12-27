# Qingyun-2 navigation with a Mid-360 model

[Project overview](../../README.md) · [Lab introduction](../../docs/lab-brief.md) · [Installation](../../docs/clean-install.md) · [Simulation profile](qingyun2.json)

The navigation question is whether a controller can make a detour and then reach the goal using local returns and estimated motion. A fixed-height Isaac Lab evaluation tests decisions. A second experiment in Gazebo measures what the simulated vehicle does when PX4 tracks those decisions. All results here come from simulation.

## Review a flight first

Open [Review.html](Fixtures/Review.html) from a local checkout or run `Run-Qingyun.cmd`. The page works offline and connects to no vehicle. It opens on the single post. Select **All three controllers**. Pause, drag the timeline, and switch to **Top view**. Select **Inspect LiDAR** on a Gazebo track to see its own sector readings. Compare the final gap at the same navigation time, then inspect each endpoint. One aircraft stopping on screen while another continues means that its recorded segment ended. The aircraft flew separately.

Select the second Gazebo run to see another flight on the same layout. In **Isaac Lab**, choose any of the 106 layouts, or use **Loop these three** to revisit 91000, 91005 and 91020. The goal-distance graph and the exit times help distinguish a wait at the start from a long detour. The browser replays recorded positions. The separate live Kit display recomputes commands.

| Purpose | Entry | Scope |
| --- | --- | --- |
| Run 1 | [outcomes.csv](Fixtures/outcomes.csv) | 318 Isaac Lab rows and 18 Gazebo rows |
| Run 2 | [replication.csv](Fixtures/replication.csv) | 18 new Gazebo rows with ULog hashes, including all failures |
| Additional Gazebo flights | [transfer.csv](Fixtures/transfer.csv) | Nine existing Isaac rows and nine new Gazebo flights on three known starts |
| Startup records | [starts.json](Fixtures/starts.json) | Pre-navigation interruptions, reasons and links by digest to their single retries |
| Goal checks | [proximity.csv](Fixtures/proximity.csv) | Closest pose sample, closest estimate tick and time-matched measured distance for all 36 flights |
| Selection | [winner.json](Fixtures/winner.json) | Seed scores, profile, actor, training and protocol identities |
| Actor | [actor_v2.json](Fixtures/actor_v2.json) | Portable inference weights for seed 7 |
| Prior actor | [prior selection](Prior/winner.json) | Frozen 40-input Qingyun-2 policy from v0.4.0, seed 17 |
| Hold or retreat | [diagnostics.csv](Fixtures/diagnostics.csv) | Actor and guard controls in Torch |
| Model choice | [validation.csv](Fixtures/validation.csv) | Two training schedules on the same 60 validation layouts |
| Missing returns | [loss.csv](Fixtures/loss.csv) | 200 additional layouts and seven input conditions |
| Isaac Lab partial loss | [kit_loss.csv](Fixtures/kit_loss.csv) · [replay](Fixtures/Loss.html) | 4,200 full trajectories, including the 2,800 matched PPO checks |
| Components | [components.csv](Fixtures/components.csv) | Five settings per seed on a further 200 layouts |

## From the hardware information to the model

The vehicle values follow the air-ground system description V1.0, p. 3 and the airframe hardware guide, sections 3.1 to 3.6. Sensor settings follow the supplied upward-facing mapping and relocalization launch configurations. The generic SO(3) example has a 0.98 kg mass and different arm dimensions, so the vehicle-specific guide takes precedence. The repository contains the derived parameters and our simulator implementation. It omits the private hardware bundle.

| Quantity | Input from the platform or manufacturer | How the simulation uses it |
| --- | --- | --- |
| Frame | 360 mm wheelbase. Overall size 480 × 480 × 315 mm | Treat the wheelbase as a motor diagonal. Put the hubs at ±0.12728 m on each horizontal axis. Body FLU coordinates convert to PX4 FRD by changing the lateral sign for the motor allocation. |
| Mass | 2.13–2.36 kg with battery. 3 kg maximum takeoff mass. 0.6 kg maximum additional load | Use the midpoint 2.245 kg including battery and four 0.016 kg rotor proxies. The payload ceiling is not an installed mass. |
| Inertia and propulsion | No measured inertia tensor, thrust curve or motor response in the supplied data | Uniform body approximation, disc rotors with 0.102 m radius, PX4 SITL motor plugins. Calibration is outstanding. |
| Energy | 6S, 22.2 V nominal, 5,300 mAh, 10–13 min quoted flight time | Simulated 690 s drain setting. Audit cell count, capacity, voltage and telemetry gaps. No endurance estimate follows from short flights. |
| Speed and space | Configured speed limit 5 m/s | Bound the navigation request to 1 m/s, with a 1 m/s² nominal acceleration limit. Emergency holds and projections can override the ramp. Room width 12 m, four collision walls 9.5 m tall, post height 2.5 m. |
| Horizontal geometry | Half diagonal of the overall footprint | Disk radius 0.33941 m. Center limit ±5.66059 m on each axis. Near-obstacle check at 0.68941 m including the 0.35 m margin. The goal radius is separately 0.35 m. |
| Flight height | Research condition | Reference 1.5 m above the resting center. The modeled center starts 0.1575 m above ground. Isaac Lab uses a fixed height. Gazebo can deviate. |

### Sensor frames and clocks

The [Livox Mid-360 specifications](https://www.livoxtech.com/mid-360/specs) give 360° azimuth, −7° to +52° elevation, 200,000 first returns per second and a typical frame rate of 10 Hz. Range depends on reflectivity. The model uses the 40 m limit at 10% reflectivity and retains 70 m at 80% for reference. The 0.1 m physical detection limit does not imply precision close to the sensor.

1. The supplied mapping launchers choose `twd:=up`. The driver settings publish at 20 Hz and apply roll 0°, pitch −30° and yaw 180° in `mid360_up.json`. Apply `Rz Ry Rx` once. Driver translation is zero. The unresolved mechanical placement is modeled at (0, 0, 0.112) m in the body frame.
2. Point-LIO lists a 0.4 m blind threshold, four lines, a 0.1 s LiDAR interval and a 0.005 s IMU interval. Its translation (−0.011, −0.02329, 0.04412) m relates the LiDAR and IMU. It is not a measured lever arm to the aircraft center. The mapping cutoff of 100 m does not extend sensor range. Point-LIO is not running in this comparison.
3. [mid360.cc](mid360.cc) samples 500 × 20 directions every 50 ms. Alternate frames shift by half a column. Rays intersect the registered floor, walls and cylinders. A hit produces a point. The 10,000 samples per frame are a ray budget. Occlusion, tilt and range can reduce the number of returns. This analytical model has no calibrated reflectance, noise, motion distortion or proprietary beam pattern.
4. A Gazebo Transport reader receives packed XYZ on `/wia/mid360/points`. The plugin uses the simulated pose to form body-relative displacements in east, north, up (ENU) axes. This is privileged simulation geometry. The tracker uses PX4 estimates for goal and velocity. Gazebo truth scores the trajectory. The controller never receives the obstacle list.
5. At each 100 ms decision, [sensor_link.py](sensor_link.py) rejects stale, repeated, nonfinite or wholly empty frames. [platform_model.py](platform_model.py) keeps hits within ±0.85 m of the body center. Points inside 0.4 m but above the physical minimum produce a stop signal. The closest horizontal return in each 10° sector is clipped to 6 m. The new actor receives a separate return flag. The display uses −1 for a missing direction and 600 for a capped return in centimetres. A missing return cannot establish clearance.
6. [mid360_torch.py](mid360_torch.py) evaluates the even exposure at each decision in the level fixed-height model. [cpu.py](cpu.py) computes an independent NumPy reference. A timing shift or body rotation in Gazebo can change the sector input even when the layouts agree.

## What reaches the controller

Each sector has two fields. The flag means that at least one qualifying return survived the height and sensor filters **before** clipping. It says nothing about how much of that direction was sampled.

| Sector example | Distance input | Flag | Meaning |
| --- | ---: | ---: | --- |
| No qualifying return | 1 | 0 | Unknown |
| Nearest return at 8 m | 1 | 1 | Observed at or beyond 6 m |
| Nearest return at 3 m | 0.5 | 1 | Measured distance divided by 6 |
| Near alarm below the processing threshold | 0 | 1 | Stop |

The selected actor takes 76 values in order. Positions 0–35 hold the normalized distances. Positions 36–37 hold the relative goal divided by 12 m. Positions 38–39 give east and north velocity in m/s. Positions 40–75 contain the corresponding binary flags. Two 128-unit tanh layers drive two horizontal commands. There is no obstacle list, layout ID or history. The previous Qingyun-2 actor reads the first 40 values. APF uses the ranges and goal. All three use the full scan in the shared near-obstacle rule.

### Does a single flag affect the policy?

Open [decision 43 on flight 50001](Fixtures/Review.html#track=gazebo&layout=single_obstacle-50001&method=PPO&time=4.204&sector=13) in the local release. At 4.204 s the scan contained 8,666 returns. Of these, 2,081 survived the height filter. Twelve of 36 sectors had no qualifying points. The east sector contained a capped return, while 130° was missing. Both ranges were 1. At 50° the original distance was 5.57457 m, giving 0.929095. The display stores centimetres, so it shows 5.57 m and approximately 0.928.

In **Would one flag change the request?** select one of the 23 directions with range 1. For each test the other 75 numbers stay fixed. Changing only the 130° flag from 0 to 1 changed the new actor's east/north request from (0.92110, 0.43425) to (0.94434, 0.42417). The Euclidean change is 0.02533 on a 1 m/s scale. The 40-input network returned (0.87457, 0.43562) in both cases. The [example](Fixtures/flag_example.json) and [check](flag_example.py) use the exact saved input. These offline inferences precede command limits. The recorded feedforward was (0.90452, 0.42643) m/s. No hypothetical command went to PX4.

### How often did the flags change the decision?

The [one-step replay](flag_response.py) used all 5,014 saved decisions from the 36 main Gazebo flights. In 3,650 scans, absent and capped sectors coexisted. For each decision the script first recovered the original request and feedforward velocity. It then repeated that one inference with every flag set to one for the actor. The guard retained the actual scan, and the previous limited velocity and reference were identical. The probe never determined the next state or sent a command.

| [Recorded states](Fixtures/flag_response.csv) | Decisions | At least one missing | Both missing and capped | Changed raw request | Changed limited feedforward |
| --- | ---: | ---: | ---: | ---: | ---: |
| APF | 1,957 | 1,923 | 960 | 0 | 0 |
| Previous PPO | 1,534 | 1,420 | 1,344 | 0 | 0 |
| New PPO | 1,523 | 1,421 | 1,346 | 1,421 | 1,330 |

A change means a Euclidean difference above 0.00001 m/s at the nominal command scale. Averaged over all 1,523 states of the selected policy, the difference was 0.02605 m/s before limiting and 0.01679 m/s afterward. The largest feedforward difference was 0.12610 m/s. Among its 1,346 mixed scans, 1,309 changed the limited velocity. This is an input sensitivity check. A new trajectory would encounter different observations. The [full closed-loop flights](#what-the-tests-establish) and [fixed-height controls](#component-study) answer separate questions.

### What resolves the three stalled starts

On 91000, 91005 and 91020 the initial obstacle was inside the previous hold distance. A zero velocity left the range unchanged and invoked the same hold again on the next tick. Increasing the deadline would leave the cause in place.

1. A near alarm or a range at most 0.58941 m still forces a hold. Above 0.68941 m the normal movement rules apply. Thresholds here are rounded.
2. In between, find the sector with the closest hit. Check the opposite sector and its two neighbours. Each must have a return at 0.75941 m or farther. All hits within 0.71941 m must lie within 70° of the nearest direction.
3. For a nonzero request, test a velocity directly away from the nearest sector. Limit it to 0.2 m/s and require the change to fit the 1 m/s² ramp. Hold if any condition fails. Recompute from the next scan. This local rule gives no guarantee of a free path.
4. [NumPy](platform_model.py), [Torch](../../isaac_lab/uav_isaac/geometry.py) and [the PX4 adapter](sensor_link.py) share this logic. In normal movement, the guest also projects velocity and position lead against a 1.4 s approach horizon and 0.75941 m buffer. ROS 2 supplies references and PX4 SITL tracks them. Gazebo then supplies the next observation.

## How the controller learns

- APF combines unit attraction with repulsion. For a gap `g = max(0.05, distance − radius)`, the weight is `clip(0.06 × (1/g − 1/1.5) / g², 0, 3)`. The resulting vector is bounded. Local forces can cancel.
- A [training teacher](../FlightStudy/Policy/train.py) can use obstacle geometry. It reached all 300 training goals on layouts 0–199 and 20000–20099. Oversampling selected states produced 49,461 weighted rows. These rows are correlated within routes.
- [Training](../../isaac_lab/escape_train.py) starts with 80 epochs of behaviour cloning. Four more passes each relabel learner states on 160 non-recess layouts and train for 14 epochs. The teacher fractions during collection are 0.60, 0.30, 0.12 and 0. The next fit uses the original rows and the latest pass. Velocity noise has standard deviation 0.15 m/s during cloning.
- Each supervised row draws an input condition. There is a 35% chance of leaving the sectors unchanged, a 30% chance of requesting removal of one to six eligible returns, an 18% chance of hiding a 2–6 sector arc, a 12% chance of marking one to four available missing sectors as capped returns and a 5% chance of marking all missing directions as capped. Alarms remain intact. The ranges and flags change together. This augmentation is used in cloning and supervised anchor updates. Online PPO uses ordinary simulated scans.
- Each seed runs 37 rollouts of 64 environments × 128 steps, for 303,104 transitions. The rollout bank mixes 48 standard and 16 varied layouts. PPO uses five epochs per rollout, minibatches of 256 and learning rate 0.000015. Each rollout also includes 16 supervised updates on 512 examples each, at learning rate 0.00004. The final seed-7 anchor pool has 65,886 rows.
- Validation used 20 standard layouts from 10000 and 40 variations from 12000. Seeds 7, 17 and 27 reached 60, 60 and 59 goals, using 7,958, 8,071 and 8,303 steps respectively. Seed 7 won after ties on total arrivals and recess arrivals. Weights were fixed for evaluation.
- The first 76-input pilot (A) exposed sensitivity to missing sectors. It informed a second training schedule (B). On 60 validation layouts with six injected conditions, A reached 289/360 goals and B reached 360/360. Both scored 60/60 without faults. [The decision rule](compare_training.py) requires better perturbed arrivals without losing nominal arrivals or adding collisions. The original 106 cases were already known during development. See [the separate panels](#missing-sector-tests) for post-selection checks.

## What the tests establish

[Run 1](Fixtures/outcomes.csv) uses `qrob01/isaac`, `qmask01-prior/baseline` and `qrob01/retrained`. Its 12 APF and prior flights were also used for a development comparison. Those flights enter the released counts once. [Run 2](Fixtures/replication.csv) uses `qrob02/isaac`, `qrob02-prior/baseline` and `qrob02/retrained`. All 18 Gazebo flights in the repeat were collected independently. Identical Kit rows are counted once.

| Simulation and layout set | APF | Previous PPO (40 inputs) | Retrained PPO (76 inputs) |
| --- | ---: | ---: | ---: |
| Isaac Lab, shared layouts | 4/6 | 6/6 | 6/6 |
| Isaac Lab, standard layouts | 43/60 | 60/60 | 60/60 |
| Isaac Lab, varied layouts | 0/40 | 40/40 | 40/40 |
| Gazebo and PX4, run 1 | 4/6 | 6/6 | 6/6 |
| Gazebo and PX4, run 2 | 4/6 | 6/6 | 6/6 |
| Gazebo and PX4, additional three starts | 0/3 | 3/3 | 3/3 |

The six shared layout IDs are 50000 (open), 50001 (single post), 50003 (corridor), 50012 (staggered), 50004 and 50009 (two recesses). The 60 standard layouts use 90000–90059. The 40 varied layouts use 91000–91039 and are all recess variants. Neither split is a random sample of natural environments. Layouts repeat across Gazebo runs.

In the two main campaigns, **36/36** flights passed the integration checks. The 4 timeouts remain in the 36 outcomes. A passing integration check means the flight produced consistent feedback, commands and logs. A goal arrival requires the realized horizontal position to enter the 0.35 m disk before the deadline without contact. The smallest recorded margin to an obstacle or wall was 0.403 m after accounting for the body disk.

| Navigation time in seconds | APF, runs 1 / 2 | Prior PPO, runs 1 / 2 | Retrained PPO, runs 1 / 2 |
| --- | ---: | ---: | ---: |
| 50000 | 9.16 / 9.24 | 9.26 / 9.18 | 9.27 / 9.24 |
| 50001 | 12.91 / 12.72 | 10.12 / 10.15 | 9.94 / 9.91 |
| 50003 | 9.27 / 9.22 | 9.46 / 9.46 | 9.30 / 9.34 |
| 50012 | 18.36 / 18.51 | 13.78 / 13.75 | 13.84 / 13.76 |
| 50004 | TO / TO | 16.94 / 16.99 | 16.96 / 16.90 |
| 50009 | TO / TO | 16.84 / 17.03 | 16.72 / 16.64 |

TO marks a 24 s timeout. Times exclude arming, takeoff and recovery. The [full-rate proximity check](Fixtures/proximity.csv) distinguishes an estimated crossing from an actual arrival.

There are 12 paired comparisons of the two PPOs on six distinct layouts. Both arrived in all 12. Retraining shortened the recorded time in 7 pairs and lengthened it in 5. The mean reduction was 0.095 s. No main flight used an outward or hold decision. These repeats alone cannot establish a general speed improvement.

The 36 logs contain 5,014 navigation decisions and 180,504 sector samples. Of these, 45,318 (25.11%) were unobserved and 33,372 (18.49%) were observed at the cap. The raw audit reconstructs the scan fields and action limits on every decision. An independent ray model regenerates each decision's observation and checks the original XYZ positions for 146 archived clouds. The maximum age of a cloud at a decision was 52 ms. The worst armed battery-sample gap in a scored ULog was 0.220 s. These counts describe repeated samples within flights.

**Interrupted starts.** The main batches retained 2 battery telemetry interruptions and 0 model attachment failures before navigation. The additional batches retained 1 such interruptions. [The ledger](Fixtures/starts.json) records zero-decision starts and links each to one separate retry. The battery cases landed and disarmed. In the main batches their gaps were 6.120 s, 6.556 s. Review these separately from goal outcomes. An interruption after navigation starts is ineligible for this startup retry. The gap cause is unresolved. The logs do not measure battery endurance.

### What changed on the same 106 layouts

A [Torch diagnostic](mechanisms.py) reproduced timing, outcome, holds, retreats and path lengths for 212 nominal PPO cases against the Kit recordings. With the previous unconditional hold, both networks reached 103/106. With the shared retreat, both reached 106/106. This identifies the immediate cause of the three recoveries. The new actor used 1, 4 and 2 outward ticks on 91000, 91005 and 91020, arriving in 14.2, 13.9 and 14.0 s. Neither the 24 s horizon nor the 0.35 m goal radius changed.

Across 40 varied layouts, the previous and selected policies averaged 14.4225 and 14.155 s to the goal. After first crossing a plane 0.50 m beyond the recess tips, the means were 12.685 and 12.430 s. An exit without arrival has no time-to-goal entry. Switching only the actor's flags to all ones changed 12,632 of 13,010 action vectors by more than 0.00001 m/s on the original observations. Feeding those altered actions back in a separate test still yielded 106 arrivals. The policy responds to the flags, although the nominal arrival count is unchanged.

### Missing-sector tests

After selection, 100 standard layouts from 94000 and 100 varied layouts from 95000 were each tested under seven conditions. Each controller used the same ranked random numbers (seed 38205). The perturbed scan reaches both the controller and the shared guard. Alarm returns are retained. Active sparse losses change each tick. The fixed arc covers the same three directions throughout a trial. A false flag represents a fabricated capped observation in a previously empty sector.

| Condition | Prior / 200 | Selected / 200 |
| --- | ---: | ---: |
| Normal scan | 200 | 200 |
| Drop up to one return per tick | 200 | 200 |
| Drop up to three | 185 | 200 |
| Drop up to six | 74 | 200 |
| Fixed three-sector gap | 138 | 197 |
| False cap in up to one sector | 200 | 200 |
| False caps in up to three sectors | 200 | 200 |

All other outcomes were timeouts. The [replay of all 200 fixed-gap trials](Fixtures/held.json) reproduced three selected-policy failures. On 94087, 95003 and 95031, the guard waited for 209, 183 and 193 ticks because the required opposite cone lacked coverage. In those holds the injected gap itself did not overlap the cone. A changed approach can lead to a pose where the nominal sensor already has a blind region. A missing sector must never be treated as verified clearance.

[An Isaac Lab cross-check](Fixtures/kit_loss.csv) used 200 additional fixed-height environments and seven conditions for APF and the two actors. All 2,800 PPO results agreed with Torch on outcome, step count, holds, changed flags and minimum clearance within 0.00002 m. APF reached 78, 78, 76, 70, 75, 78 and 78 goals in table order. All 4,200 Kit trajectories were rechecked from positions. These two implementations share the geometry code and layouts. Report each case once. These tests are separate from the 106 regression layouts and the PX4 flights. They do not emulate packet timing, physical reflectivity or a complete sensor outage. Counts compare two training pipelines. The [component study](#component-study) provides narrower controls. Exploratory layouts 92000–92099 and 93000–93099 are in the mechanism table only.

The [paired table by family](Fixtures/loss_pairs.csv) compares identical layouts and perturbation schedules. All 138 layouts completed by the prior PPO under the fixed gap were also completed by the new PPO. Only the new PPO finished another 59. Both timed out on the same three. Under six random removals the new PPO finished 126 additional layouts. Of those, 120 were recesses and six were other designs. Layout mix strongly affects the overall percentage.

| Fixed three-sector gap | Layouts | APF | Previous PPO | Retrained PPO |
| --- | ---: | ---: | ---: | ---: |
| Open | 20 | 20 | 15 | 20 |
| Single post | 20 | 18 | 17 | 20 |
| Corridor | 20 | 20 | 18 | 20 |
| Staggered posts | 20 | 17 | 18 | 19 |
| Standard recess | 20 | 0 | 13 | 20 |
| Varied recess | 100 | 0 | 57 | 98 |

For each condition the paired time difference is previous minus new, in seconds, on joint arrivals only. For the 138 shared completions with a fixed gap, the mean was +0.478 s. In the 18 shared corridor completions the mean was -0.111 s. The new actor reached two more corridor goals, yet took a little longer on the routes both finished. Blank timing cells indicate no shared completion. Return masks can diverge as each actor follows a different path.

### Do the flags still matter when the weights stay fixed?

A post-selection [Torch intervention](actor_input.py) used the same actor, all 200 layouts, seven conditions and the same perturbation schedule. It first reproduced the 1,400 unmodified new-policy outcomes, step counts, holds and injected edits. It then set only the network's flags to one at every step. The motion limiter still received the current perturbed scan. Unlike a one-step probe, each action changed future observations through motion.

| Condition | Measured support / 200 | Flags forced to one / 200 | Only measured support reached | Only all ones reached |
| --- | ---: | ---: | ---: | ---: |
| Normal | 200 | 200 | 0 | 0 |
| Up to six removed per step | 200 | 159 | 41 | 0 |
| Same three missing throughout | 197 | 163 | 34 | 0 |

For each of the other four conditions both reached 200/200. All failures during the intervention were timeouts. All 41 additional failures under random loss of six occurred in recesses. The [individual outcomes](Fixtures/actor_input.csv) and [paired totals](Fixtures/actor_input.json) describe repeated Torch evaluations on known layouts. This estimates the effect of withholding support from the trained actor at inference. It does not measure the advantage of adding an input during training, or add independent trials to the Isaac Lab count.

### How to inspect missing sectors

- Open [the LiDAR loss replay](Fixtures/Loss.html) or run `Run-Loss-Review.cmd`. The two views keep the layout, navigation clock and scale aligned. Select **Drop 6**, **Fixed gap** or one of the other five conditions. Switch the controller to change the summary counts. Every displayed position is a recorded 10 Hz centre rounded to the nearest millimetre. The outcome uses the original positions.
- Choose **Next fixed-gap timeout** to jump to a failed example. On 94087 the revised actor first held at 3.1 s. Three sectors centred on east were suppressed. The opposite cone needed 150°, 160° and 170°. None of those directions had a qualifying return, so retreat was blocked for the remaining 209 steps. The red rays mark the injected gap. The dashed gold rays mark missing support in the retreat cone. The cone explanation comes from a matching Torch replay.
- Choose **New PPO succeeds, prior PPO fails** to inspect a disagreement. The plot shows the nominal scan on the left and the selected perturbation on the right. Compare the time, holds and edited sectors. Perturbations change the trajectory, so later observations can differ even on the same layout.

### Transfer of the three starts

[Transfer.html](Fixtures/Transfer.html) and `Run-Transfer-Review.cmd` align the recorded Isaac Lab and Gazebo paths for layouts 91000, 91005 and 91020. Choose a controller and use the slider to compare the first seconds. These rooms were selected because they previously timed out. This is a follow-up on known geometry. The nine Gazebo flights use distinct ULogs. The nine Isaac rows already belong to the primary 318.

| Layout | Controller | Isaac time / retreat / hold | Gazebo time / retreat / hold | Gazebo final goal distance |
| --- | --- | ---: | ---: | ---: |
| 91000 | APF | TO / 1 / 0 | TO / 8 / 0 | 5.281 m |
| 91000 | Previous PPO | 14.40 / 1 / 0 | 20.62 / 9 / 0 | 0.335 m |
| 91000 | Retrained PPO | 14.20 / 1 / 0 | 21.05 / 8 / 0 | 0.346 m |
| 91005 | APF | TO / 4 / 0 | TO / 6 / 0 | 5.416 m |
| 91005 | Previous PPO | 14.30 / 4 / 0 | 19.84 / 8 / 0 | 0.341 m |
| 91005 | Retrained PPO | 13.90 / 4 / 0 | 21.04 / 12 / 11 | 0.336 m |
| 91020 | APF | TO / 2 / 0 | TO / 8 / 0 | 5.235 m |
| 91020 | Previous PPO | 14.80 / 2 / 0 | 20.08 / 10 / 0 | 0.341 m |
| 91020 | Retrained PPO | 14.00 / 2 / 0 | 18.42 / 0 / 0 | 0.325 m |

Each cell gives seconds to goal or TO for timeout or C for contact, followed by counts of outward and hold decisions. 9/9 additional flights passed the integration checks. There were 3 timeouts and 0 contact outcomes. The nine follow-up flights are separate from the two six-layout campaigns. Aircraft attitude, tracking delay and the simulated point clouds can differ across the two environments.

Both PPO policies reached the three goals under PX4 control. Mean times were 20.181 s before retraining and 20.168 s after it. The revised policy used 0.424 s more on 91000 and 1.204 s more on 91005. It saved 1.668 s on 91020. The Isaac regression fixes do not establish a consistent speed gain in Gazebo.

### Component study

A further 200 layouts (96000–96099 and 97000–97099) compare five variants for each of three training seeds, across the same seven conditions using random seed 512933. The 21,000 rows reuse the same layouts. None participates in actor selection. Each seed checks the reconstructed cloning tensors and loss trace against its original checkpoint.

| Variant | Starting point | Subsequent updates |
| --- | --- | --- |
| bc | Cloning and learner-state correction | None |
| anchors | Same supervised checkpoint | 592 supervised updates |
| ppo | Same supervised checkpoint | 303,104 PPO transitions |
| combined | Same supervised checkpoint | PPO plus 592 supervised updates |
| clamped | Same initialization, flags held at one for the networks | Same training schedule as combined |

The clamped actor and critic never receive the observed flags. The guard still sees the current scan, and the altered learner can visit different states during relabeling. [Within-seed contrasts](Fixtures/contrasts.csv) record one-sided arrivals, joint arrivals, neither arriving, and mean steps including failures. Negative paired step differences favour the combined method on joint arrivals. The controls test contributions within this training recipe. They do not estimate the benefit of PPO trained from scratch.

| Arrivals per 200 layouts, seeds 7 / 17 / 27 | Normal | Six random | Three fixed | Mean steps, three fixed |
| --- | ---: | ---: | ---: | ---: |
| bc | 200 / 200 / 200 | 200 / 200 / 200 | 197 / 194 / 195 | 126.875 / 129.135 / 132.255 |
| anchors | 200 / 200 / 197 | 200 / 200 / 200 | 194 / 195 / 194 | 129.550 / 130.550 / 136.360 |
| ppo | 200 / 196 / 200 | 194 / 188 / 192 | 186 / 175 / 178 | 129.090 / 137.230 / 134.470 |
| combined | 200 / 200 / 197 | 200 / 200 / 200 | 194 / 195 / 188 | 129.660 / 130.510 / 137.895 |
| clamped | 186 / 185 / 193 | 200 / 200 / 200 | 173 / 177 / 179 | 146.550 / 139.900 / 138.555 |

All failures in the seven conditions were timeouts. The mean includes each timeout at 240 steps of 0.1 s. Under a fixed gap, only the combined actor succeeded on 22, 19 and 12 layouts per seed when paired with the clamped actor. The reverse happened on 1, 1 and 3. Under random loss of six, those two variants tied at 200/200. Thus this panel supports a benefit of exposing the flags on fixed gaps. The much larger difference against v0.4.0 on random loss cannot be credited to flags alone.

The combined method beat unanchored PPO on fixed gaps for every seed. Against the supervised checkpoint, it lost three, gained one and lost seven arrivals. The evidence does not establish consistent gains from adding PPO to the corrected demonstrations. It supports keeping the supervised control in future comparisons.

### Scoring the closed loop

[proximity.py](proximity.py) reads the full-rate pose file and the decision records after the primary audit. It matches timestamps before comparing distances. A last decision and the terminal pose can occur at different instants. The decimated viewer should not be used to reconstruct sub-tick scoring.

## Run a new comparison

See [clean installation](../../docs/clean-install.md) for host tools, license handling and Ubuntu guest provisioning. Use the named Qingyun launchers for every new command. A dry run only displays the menu. In a new checkout on Windows, use Command Prompt at the project root.

```bat
Run-Qingyun-Full.cmd -Plan
Run-Qingyun.cmd -Mode Check
Run-Qingyun.cmd -Mode Environment
Run-Qingyun-Full.cmd -Run qy01
```

**Full** runs the offline checks, environment checks, CPU paths, Isaac Lab evaluation, Torch and Isaac Lab loss checks, a finite headless display check, 18 closed-loop Gazebo flights and the raw-data audit. It uses the published weights. After a successful interactive audit it opens the checked page, a live Isaac Lab comparison with the selected actor and an Ubuntu replay of that campaign. Existing windows stay open. Use `Run-Complete-Demo.cmd -Run qy01` later to present the same records, or omit `-Run` to show the released examples. `Run-Qingyun-Isaac.cmd` starts the live comparison on its own. Press Space in the Kit viewport to pause or resume. The graphical loop uses a separate Kit data directory. A second request reuses the active display for the same actor and vehicle. On reuse the launcher checks for a new step or scene for up to five seconds. If you see **No new step**, bring the Kit window into view, check the pause icon and press Space once only if paused. A busy GPU can also delay a frame. Check that the time or pair number advances before presenting. Optional `-Headless -NonInteractive` suppresses viewers and prompts and requires prior license acceptance for that session. Use a fresh run name. Recording over an existing campaign is refused.

For a staged run, choose `Run-Qingyun-Steps.cmd -Run qy02`. Alternatively issue the commands below individually. To train all three seeds, begin with `Run-Qingyun.cmd -Mode Train -Run qy02` before creating any other output for that ID. Skip training to use the released actor.

```bat
Run-Qingyun.cmd -Mode CPU -Run qy02
Run-Qingyun.cmd -Mode Isaac -Run qy02
Run-Qingyun.cmd -Mode Stress -Run qy02
Run-Qingyun.cmd -Mode Demo -Run qy02 -Headless
Run-Qingyun.cmd -Mode Gazebo -Run qy02
Run-Qingyun.cmd -Mode Audit -Run qy02
```

| Menu | Meaning | Required installation |
| --- | --- | --- |
| 01 Replay | Open the offline comparison | Local browser |
| 02 Check | Profile tests and published evidence check | Host Python with flight dependencies |
| 03 Environment | Check imports, GPU visibility and guest configuration | Host, Kit, configured guest |
| 04 CPU | Compute 18 paired reference paths | Host Python |
| 05 Isaac | Evaluate all 318 episodes | Kit and a supported NVIDIA GPU |
| 06 Demo | Loop six paired layouts and three regression layouts live, or check nine pairs headlessly | Kit and a supported NVIDIA GPU |
| 07 Gazebo | Collect 12 APF and prior-policy flights, then six new-policy flights | Running managed Ubuntu guest |
| 08 Audit | Check inputs, ULogs, clouds, commands, trajectories and outcomes. Build the HTML and CSV | Completed 04, 05 and 07 for one run |
| 09 Train | Optional training and actor selection | New run ID, Kit and GPU |
| 10 Full | Automated evaluation with published weights | Unused run ID, host and guest |
| 11 Stress | Guard tests, Torch diagnostics, 4,200 fixed-height Kit checks, the loss replay and the frozen-actor intervention | Completed 05, Isaac Python and GPU |
| 12 Regression | Fly APF and both PPO actors in three more Gazebo rooms, then check and align trajectories | Completed 08 for the same ID, guest |

To collect the extra nine flights, include `-WithRegression` on the original Full command or run `Run-Qingyun.cmd -Mode Regression -Run qy02` after step 08. For the second option, keep the same ID. Repeating step 12 verifies existing logs. It never replaces a capture. Review the additional flights using `Run-Transfer-Review.cmd -Run qy02`. Use `Run-Loss-Review.cmd -Run qy02` to view the results of step 11.

Outputs are under `research/FlightStudy/Runs/<name>` and `<name>-prior`. Open `review/Review.html` for that run. Repeat Audit on the same ID to check the stored result. The standalone viewer has no control channel. Step 11 writes `kit-loss/Loss.html` and step 12 writes `transfer/Transfer.html`. `Run-Qingyun-Ubuntu.cmd` installs the **Qingyun-2 Simulation** shortcuts and replays run 1 and the three additional layouts when available in a separate Gazebo world. All three Ubuntu desktop actions are display-only. The released replay covers nine scenes. A local run with only the primary campaign covers six. Use `-NonInteractive` to install without playing. Start the display after acquisition to avoid competing for guest resources.

### Compare trajectories in Gazebo

Open **Qingyun-2 Simulation** on the Ubuntu desktop.

1. **01 Check records** validates the package and prints the two navigation outcomes for each layout.
2. **02 Play Gazebo scenes** draws the measured horizontal motion from above. This is the default for a demonstration. Read time, goal gap and height separately for each vehicle. Pink is APF, cyan is the selected PPO and green is the goal. One controller can finish while the other continues. The moving replay preserves timeouts.
3. **03 Inspect Gazebo in 3D** opens the same pair on adjacent 12 m floors. The model is level, with rotor and LiDAR geometry from the simulation profile. Use the Gazebo camera to examine the flight height and detour. On software graphics the 3D display can take longer than the navigation interval. The viewer may combine up to five samples per display update, retaining the intervening trail points and both endpoints.

The [replay plugin](Replay/QingyunReplay.cc) runs inside Gazebo Sim 8. The [top view](Replay/FixedView.hh) uses Qt software drawing. The 3D view moves a fixed set of scene objects from the [Gazebo GUI render event](https://gazebosim.org/api/sim/8/rendering_plugins.html). Both views read the same [sample table](Replay/play.py) with a 0.16 s spacing. Each display uses a separate Gazebo partition without PX4 or control messages. The logs retain measured navigation times. Replays add no flights to the results.

On first use the guest compiles the plugin. The launcher waits for a changing display timestamp before reporting success. Reopening an active mode requests its own window and checks progress. The top view saves two rotations of pose receipts for inspection. Its time axis targets the original navigation speed. Heavy load or hiding a window can delay GUI updates. Run `python -B -I research/Platform/test_playback.py -v` on the host to verify the packaged source poses, endpoint holds and six-scene fallback.

## Query a flight without changing the experiment

To install the guest playback for a new audited study, run `Run-Qingyun-Ubuntu.cmd -Run qy02`. The guest receives the APF and retrained PPO paths. The browser also includes the frozen policy. For one fresh excluded diagnostic use `Run-Live-Flight.cmd -Run extra01 -Case staggered-50012+PPO`. The checked output is `single/diagnostic.json` in that run folder.

Run `Run-Qingyun.cmd -Mode Records` for the release or append `-Run qy02` to inspect your audited run. The release index contains 363 records. These comprise 318 common Isaac summaries, 36 distinct main Gazebo flights and nine additional Gazebo flights. The 4,200 sensor tests have a separate viewer. The installer uses Python with Tk on the host. Headless verification uses an in-memory SQLite database.

1. Set **Experiment** to **Gazebo run 2**, **Method** to **PPO-frozen**, and **Layout or seed** to **50001**. Choose **Query**. Compare the outcome with run 1.
2. Select a row and choose **Replay selection**. The browser opens the matching track and layout. All 106 Isaac layouts have trajectories.
3. Type a private observation, choose **Save note**, revise it and save again. **Delete note** removes that note after confirmation. A revision number prevents a second editor from overwriting an unseen change. Database triggers protect the measurement table from in-app updates and deletes.
4. Local notes live under `research/FlightStudy/Review` in a separate index for each review digest. Neither the database nor the notes are tracked. The replay page and CSV remain unchanged.

## Reproduce the evidence checks

Run these commands inside a Python 3.11 or 3.12 environment from the repository root. The first line can download dependencies. For browser playback alone, open the HTML file directly.

```sh
python -m pip install -e ".[flight]"
python -B -I research/Platform/test_platform.py
python -B -I research/Platform/render.py --check
python -B -I research/Platform/proximity.py --check
python -B -I research/Platform/check_diagnostics.py
python -B -I research/Platform/contrasts.py --check
python -B -I research/Platform/loss_view.py --check
python -B -I research/Platform/loss_pairs.py --check
python -B -I research/Platform/actor_input.py --check
python -B -I research/Platform/flag_example.py --check
python -B -I research/Platform/flag_response.py --check
python -B -I research/Platform/regression.py --check
python -B -I research/Platform/starts.py --check
python -B -I research/FlightStudy/Tools/catalog.py research/Platform/Fixtures --check
python -B -m unittest discover -s tests -p "test_platform_release.py"
```

The portable checks verify the release files. They cannot regenerate a private ULog. For a fresh run, Audit reconstructs evidence from its own logs using [study.py](study.py) and [validate_platform.py](validate_platform.py). To combine two audited campaigns with identical actors, matching Isaac records and distinct ULogs, use `render.py --data FIRST/comparison.json --repeat SECOND/comparison.json --output NEW_DIRECTORY` and then repeat the command with `--check`. If training produced a different actor, pass `--study FIRST` and compare only matching actors. Keep changed models in separate campaigns.

To repeat the optional component study, train a new three-seed study and use PowerShell 7 at the project root. It requires the local checkpoints. This is separate from Full, which evaluates published weights. The local Step 11 results under `kit-loss` retain full paths. To verify those again, use `python -I -B research/Platform/kit_loss.py --study RUN --panel RUN/fresh --output RUN/kit-loss --check --paths`, with `RUN` replaced by the run directory. The analysis writes under `Runs/<id>/components` and never replaces the study's actor.

```powershell
.\Run-Qingyun.cmd -Mode Train -Run ctrl01
.\research\Platform\Run-Components.ps1 -Run ctrl01 -Plan
.\research\Platform\Run-Components.ps1 -Run ctrl01
```

## Limits before any hardware work

The supplied onboard description lists an Orin NX 16 GB, Ubuntu 22.04, ROS 2 Humble, PX4 1.14.3 and MAVROS. The emulated test guest used Ubuntu 24.04.5, ROS 2 Jazzy, PX4 1.17.0, Gazebo Sim 8.15 and XRCE-DDS. The two software interfaces require separate verification. Our scripts restrict acquisition to the local simulation guest. There is no hardware launch mode.

The next useful evidence would be an independently measured all-up mass, inertia, rotor data and body-to-LiDAR transform, followed by time-synchronized stationary point clouds and pose logs. Compare missing-sector patterns, capped returns, pose error and timing on those logs before drawing any conclusions about transfer. Field performance, dynamic obstacles, free-altitude flight, moving-platform landing and cooperative control remain untested.
