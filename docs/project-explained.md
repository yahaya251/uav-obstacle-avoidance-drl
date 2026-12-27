# How the drone learns to avoid obstacles

[Lab introduction](lab-brief.md) · [Windows and Ubuntu setup](clean-install.md) · [Scan experiment](../research/ScanStudy/README.md) · [Source map](#where-to-look-in-the-code)

**Deep Reinforcement Learning for Autonomous UAV Obstacle Avoidance in Unknown Environments**

A drone knows where its goal is but has no obstacle map. If it always moves directly toward the goal, a pillar on the direct route can leave too little room to turn. This project studies when to make a detour, when to turn back and whether the same decisions survive simulated vehicle dynamics.

The prototype uses one simulated multirotor at a fixed reference height. At inference the policy receives one observation. It depends on localization and a known goal. The current evidence covers static obstacles and horizontal motion.

## Current experiment on the Qingyun-2

Open [the offline replay](../research/Platform/Fixtures/Review.html) from a local checkout. Select all three controllers. The prior actor is the previously selected network, with weights held fixed. Its input now comes from the new sensor model. The retrained actor learned the same 40-input interface using the updated footprint and sensor. APF uses the same observed distances and footprint. All three face the same 24 s deadline.

### What changes at each decision

Consider the single-post route. A tilted synthetic Mid-360 frame gives a set of three-dimensional points relative to the aircraft. The controller keeps an altitude band, finds the nearest horizontal distance in each of 36 directions, and adds four numbers for goal displacement and horizontal velocity. It must infer a detour from this snapshot. When a post blocks the direct route, the policy can start a turn before APF's repulsion is large. Once the path clears, the goal offset favors turning back.

A point in the near blind region triggers a hold. Empty directions remain distinct in the log, but the network sees the same 6 m encoding for unknown and distant sectors. This is a limitation of the current actor. Adding a validity bit per sector would change the input and require retraining and a new comparison.

The Isaac Lab experiment uses fixed-height motion and samples an aligned exposure at every policy tick. Gazebo integrates a rigid body, uses its orientation for ray intersections, and receives position and velocity estimates from the autopilot. Both methods in each Gazebo comparison use the same approach limiter. Changing the simulator changes several factors at once, including the clock, tilt and tracking response.

### What the training and flights show

The controller learns from a teacher on training-only geometry, then receives corrective labels along learner trajectories. Supervised updates continue during PPO. Selection uses validation goals before any test counts are read. The winning seed was 17. See [training and evaluation](../research/Platform/README.md#how-the-controller-learns) for the split IDs, label counts, actor shape, filter and selection rule.

| Test | APF | Prior PPO | Retrained PPO |
| --- | ---: | ---: | ---: |
| Isaac Lab, paired | 4/6 | 5/6 | 6/6 |
| Isaac Lab, standard | 43/60 | 50/60 | 60/60 |
| Isaac Lab, varied | 0/40 | 32/40 | 37/40 |
| Gazebo, run 1 | 4/6 | 4/6 | 6/6 |
| Gazebo, run 2 | 4/6 | 3/6 | 6/6 |

The flight integration checks passed for all 36 PX4 simulations. There were 9 timeouts and no recorded obstacle contacts. The prior actor timed out on the single-post and corridor routes in run 2 after reaching both goals in run 1. On the first recess route it did the reverse.

The large fixed-height test and small flight study should be reported separately. A six-route replicate measures sensitivity on the same layouts. It does not add six independent obstacle designs. A return inside the target radius during the navigation window counts as an arrival. A successful command trace, recovery or exit from a recess alone does not.

## Historical X500 experiments

The following sections explain the earlier `study01` controls. They preserve the setup, the ideal planar ranges and the additional rule-based baselines needed to interpret those data. For current dimensions, sector handling and results, use the [Qingyun-2 guide](../research/Platform/README.md).

## Start with a recorded flight

In a Python 3.11 or 3.12 environment, run the following commands at the repository root.

```sh
python -m pip install -e ".[flight,scan]"
python research/FlightStudy/Tools/replay.py
```

Open `research/FlightStudy/Runs/study01/Compare.html` and select **single_obstacle-50001**. Use the navigation segment of `Flight-3D.html` for a second view. The learned policy passed north of the pillar and reached the target in **10.108 simulated seconds**, travelling **9.261 m**. For basic APF, first contact was logged at 3.972 s and the navigation segment ended at 3.984 s. Compare travel time only on routes both controllers finished.

The replay verifies the [published inputs](../research/FlightStudy/Fixtures/manifest.json) and reconstructs browser views. It opens no simulator and measures no new flight. The figures here use the public `study01` export. Local repeats keep their own provenance.

## How the components fit together

```mermaid
flowchart LR
    A[Training geometry] --> B[Teacher examples]
    B --> C[Behaviour cloning and relabelling]
    C --> D[PPO with supervised updates]
    D --> E[Selected actor]
    F[Gazebo pose and geometry] --> G[36 range minima]
    H[PX4 state estimate] --> I[Goal offset and velocity]
    G --> J[40 inputs]
    I --> J
    J --> E
    E --> K[Bounded tracking reference]
    K --> L[ROS 2 and PX4 SITL]
    L --> M[Gazebo X500]
    M --> F
    M --> H
```

| Track | What changes | What it can establish |
| --- | --- | --- |
| CPU kinematics | Controller or input perturbation | Matched route comparisons without vehicle dynamics |
| Isaac Lab | Training, policy or layout | Fixed-height performance on batched layouts |
| Gazebo with ROS 2 and PX4 SITL | Simulated dynamics and tracking | Feedback, goal arrival, contact, timeouts and flight integration |
| Passive monitor | Scan and telemetry delivery | Message flow while the simulated vehicle stays disarmed |
| Offline recording review | Recorded scan and pose quality | Input eligibility and action disagreement on the same states |

In the active Gazebo study a geometric ray caster uses the simulated vehicle position. PX4 estimates supply the goal offset and velocity. This distinction matters for transfer. The scene can supply idealized obstacle ranges that a real sensor might miss.

## From 40 inputs to two numbers

| Index | Signal | Encoding |
| --- | --- | --- |
| 0–35 | Local obstacle ranges | Minimum over each 10° sector, capped at 6 m and divided by 6 |
| 36–37 | Goal offset | East and north displacement from the estimated position, divided by 12 m |
| 38–39 | Velocity | East and north components in m/s |

The [range builder](../research/CrossSim/Policy/frozen.py) casts 720 rays at 0.5° spacing. Sector zero points east and the index increases counterclockwise. North, west and south are sectors 9, 18 and 27. Keeping directions distinguishes a wall behind the vehicle from an obstacle ahead. A minimum preserves narrow returns but one bad near return can dominate a sector.

The [deterministic actor](../research/FlightStudy/Sim/controller.py) has two 128-unit hidden layers with tanh activations and a two-component linear output. The output is clipped to [−1, 1] per component. Its east and north components request motion. The tracker determines the actual reference.

## How the policy learns

1. **Generate demonstrations.** The [teacher](../research/FlightStudy/Policy/train.py) can read training geometry. It follows intermediate waypoints for selected obstacle families and uses APF on others. The training pool includes 200 regular and 100 augmented layouts. Selected post-turn segments receive extra weight. Repeated rows do not increase the number of independent layouts.
2. **Clone the teacher.** The actor minimizes mean squared error between its predicted action and the demonstration. The initial phase lasts 80 epochs. Velocity channels receive Gaussian noise with standard deviation 0.15 m/s.
3. **Relabel learner states.** A student can drift away from the demonstrations. On a subset of regular layouts the teacher fraction in the driving action falls from 0.60 to 0.30, 0.12 and 0. Each pass combines the original examples with newly labelled states for 14 epochs. This addresses the distribution shift studied by [Ross, Gordon and Bagnell](https://proceedings.mlr.press/v15/ross11a.html). The implementation uses its own mixing and rebalancing schedule.
4. **Fine-tune with PPO.** During training the actor samples a continuous action. The critic estimates discounted return. [Generalized advantage estimation](https://arxiv.org/abs/1506.02438) combines information across time. An action that briefly moves away from the goal can have positive advantage if it leads to an earlier arrival.
5. **Retain demonstrations.** After each PPO training call, 16 additional supervised updates fit the actor to sampled teacher labels. The [training implementation](../isaac_lab/escape_train.py) keeps this separate from PPO. At evaluation the exported actor works without the teacher or critic.

### Reward and policy update

The [Isaac environment](../isaac_lab/uav_isaac/env.py) computes the following step reward.

```text
R = 2 (distance_before - distance_after)
    - 0.01 - 0.02 ||change_in_velocity||²
    - 0.1 max(0, 0.6 - clearance)
    + 20 goal - 20 collision
```

Clearance for this reward uses the minimum of 36 centre rays after motion minus a 0.20 m model radius. The observation uses sector minima. A step gaining 0.08 m with a velocity change of 0.10 m/s and no proximity or terminal term earns 0.1498. A timeout has no extra terminal charge and still counts as a failed attempt.

[Proximal Policy Optimization](https://arxiv.org/abs/1707.06347) compares the new and old action likelihoods on the same observation. For likelihood ratio `r` and advantage `A`, the clipped objective averages `min(r A, clip(r, 0.8, 1.2) A)`. For A = +1 and r = 1.4, this contribution is 1.2. That clipping changes the training incentive. The motion limits are separate.

Each seed uses 64 environments × 128 steps × 37 rollouts = **303,104 transitions**. PPO uses five epochs per rollout, minibatches of 256 and a learning rate of 0.000015. The discount factor is 0.99 and GAE uses 0.95.

### Selection and controlled comparisons

The [protocol](../research/FlightStudy/Protocol.json) trains seeds 7, 17 and 27. The [selection rule](../research/FlightStudy/Policy/select_model.py) ranks the 20 standard and 40 varied validation cases by total arrivals, then U-shaped arrivals, fewer steps and finally lower seed. The published [winner](../research/FlightStudy/Fixtures/winner.json) is seed 27. The six diagnostic layouts do not select the model.

The controlled study crosses two teacher routes, two post-turn weights, two stages (cloning or anchored PPO) and three seeds. Its 24 checkpoints generate a matrix of 2,544 outcomes over 106 layouts, including 636 reused records. The post-exit comparison is restricted to layouts completed and exited by all models. Changing the teacher route had a larger timing effect there than adding anchored PPO. Attribute the results to the complete training procedure. These trials do not establish convergence or an advantage over every other learning method.

## Comparing rules and tracking

**Basic APF** starts with a unit vector toward the goal. It subtracts repulsion along each sector. Clearance is the sector distance minus 0.20 m, floored at 0.05 m. Repulsion begins below 1.5 m of clearance. The resulting vector is limited to unit length.

**APF with a virtual goal** uses [detour.py](../research/FlightStudy/Guidance/detour.py) to mark blocked intervals, search counterclockwise from the goal direction and choose a temporary attraction direction when needed. The scored goal stays fixed.

**Position tracking** limits requested speed and the change from the previous limited reference. The main tracker caps speed at 1 m/s, limits position lead to 0.30 m and requests zero velocity at a minimum range of 0.55 m or less. The [separate approach study](../research/FlightStudy/Sim/approach.py) projects motion onto additional directional limits for both controllers. The guard cannot guarantee an instantaneous stop.

**Feedback** uses [ROS 2 and PX4 SITL](../research/FlightStudy/Sim/feedback.py). A position setpoint and velocity feed-forward use the PX4 north-east-down convention. The policy uses horizontal east-north coordinates. The controller decides approximately every 0.1 simulated seconds. The policy output, the limited reference and measured motion may reverse direction at different times. Their separation includes smoothing, tracking and sampling effects.

## What the published simulation shows

### Public Gazebo replay

| Layout | Basic APF outcome | Selected PPO arrival (s) | PPO path (m) |
| --- | --- | ---: | ---: |
| Open 50000 | Goal | 9.256 | 8.468 |
| Single obstacle 50001 | Collision | 10.108 | 9.261 |
| Corridor 50003 | Goal | 9.248 | 8.514 |
| Staggered 50012 | Collision | 13.328 | 12.239 |
| U-shaped 50004 | Collision | 15.284 | 14.441 |
| U-shaped 50009 | Collision | 15.200 | 14.370 |

These are six matched cases at a nominal height of 1.5 m. The arena is 12 m square, with scoring boundaries at ±5.8 m. Navigation ends on collision, arrival within 0.35 m under the simulator height rules, or a 24 s timeout. Times use the simulator clock. A collision takes priority.

| Study01 series | Rule arrivals / collisions / timeouts | PPO arrivals / collisions / timeouts |
| --- | --- | --- |
| Main APF | 2 / 4 / 0 | 6 / 0 / 0 |
| Filtered APF | 3 / 0 / 3 | 6 / 0 / 0 |
| Filtered APF-VG | 6 / 0 / 0 | Same six filtered PPO records |

The main and filtered series each contain 12 primary measurements and two prior-policy controls. APF-VG adds six new measurements, for **34 unique records**. One main APF collision on 50001 also failed the subsequent integration check. Keep that collision in the navigation denominator. Integration passed in 33 of 34 records. Verification can confirm that a failed flight was recorded correctly.

Among six joint arrivals the virtual-goal rule averaged **0.583 s faster** than filtered PPO. The stronger rule changes the interpretation of the basic APF comparison. These six layouts alone cannot estimate real-world reliability.

### Isaac Lab

| Split | Basic APF | Prior PPO | Selected PPO | APF-VG |
| --- | ---: | ---: | ---: | ---: |
| Standard, 60 | 47 | 56 | 60 | — |
| Varied stress, 40 | 0 | 40 | 40 | — |
| Paired diagnostics, 6 | 4 | 5 | 6 | — |
| New standard, 100 | 80 | 96 | 100 | 100 |
| New varied, 80 | 0 | 80 | 80 | 69 |

Entries count arrivals. Remaining attempts timed out. The [last two splits](../research/FlightStudy/Replication/Plan.json) use a common approach filter and disjoint layout IDs. On the 69 shared arrivals of the new varied split, APF-VG averaged 1.416 s faster. The selected policy reached 11 additional goals. Comparing only successful times would conceal that difference.

Use the generated `metrics.csv`, `Transfer/metrics.csv`, `Guidance/metrics.csv`, `Isaac-All.html`, `Ablation/Compare.html` and `Replication/Compare.html` under `research/FlightStudy/Runs/study01` to inspect these comparisons. The [export](../research/FlightStudy/Fixtures) contains trajectories and inference parameters. A fresh study retains raw simulation logs locally.

## Test the sensor interface

```sh
python research/ScanStudy/planar.py --out runs/scan-01
python research/ScanStudy/planar.py --out runs/scan-01 --check
```

Open `runs/scan-01/Paths.html`. On the single-pillar layout, shift the range indices by one sector while leaving the goal and velocity unchanged. The learned policy now times out. Undo the known 10° shift and the ideal trajectory returns. This synthetic check motivates verifying the sensor frame before interpreting field recordings. It cannot calibrate the sensor.

A possible onboard implementation would assemble 40 inputs, run the actor and pass bounded references to the flight controller. First review synchronized scans and odometry with the platform team. Check field of view, time alignment, mounting orientation, blind sectors and the height of obstacles at the scan plane. The [offline recording review](../research/ScanStudy/README.md) can reject unusable pairs. Ground-vehicle samples remain a proxy. Physical flight and dynamic-obstacle performance remain unverified.

## Where to look in the code

| Question | Start here |
| --- | --- |
| How are observations and limits computed? | [Kinematics](../src/uav_nav/kinematics.py) and [simulation interface](../research/CrossSim/Policy/frozen.py) |
| Where do the teacher labels and actor come from? | [Training](../research/FlightStudy/Policy/train.py) and [export](../research/FlightStudy/Policy/select_model.py) |
| How does the vehicle track the decision? | [Tracker](../research/FlightStudy/Sim/controller.py) and [simulation feedback](../research/FlightStudy/Sim/feedback.py) |
| How are terminal records checked? | [Audit](../research/FlightStudy/Tools/audit.py) and [replay](../research/FlightStudy/Tools/replay.py) |
| How do I repeat an experiment? | [Windows, guest and numbered stages](clean-install.md) and [scan experiments](../research/ScanStudy/README.md) |

Use a fresh study name for a new run. Keep simulation credentials, recordings, incident logs and personal notes outside the public tree.
