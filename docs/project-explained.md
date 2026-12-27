# How the drone learns to avoid obstacles

[Lab introduction](lab-brief.md) · [Windows and Ubuntu setup](clean-install.md) · [Scan experiment](../research/ScanStudy/README.md) · [Source map](#where-to-look-in-the-code)

**Deep Reinforcement Learning for Autonomous UAV Obstacle Avoidance in Unknown Environments**

A drone knows where its goal is but has no obstacle map. If it always moves directly toward the goal, a pillar on the direct route can leave too little room to turn. This project studies when to make a detour, when to turn back and whether the same decisions survive simulated vehicle dynamics.

The prototype uses one simulated multirotor at a fixed reference height. At inference the policy receives one observation. It depends on localization and a known goal. The current evidence covers static obstacles and horizontal motion.

## Current experiment on the Qingyun-2

Open [the offline replay](../research/Platform/Fixtures/Review.html) from a local checkout. Select all three controllers. The current experiment uses the previous Qingyun-2 network from v0.4.0 as its 40-input control, a newly trained 76-input policy, and an artificial potential field (APF). All three use the same nominal sensing geometry, simulated body radius, 0.35 m goal radius and 24 s navigation budget.

### What changes at each decision

Imagine two adjacent directions. The first receives a return from a wall 8 m away. In the second, none of the points falls in the height band. Clipping both distances to 6 m produces two ones after normalization. The new actor gets an extra 1 for the wall and 0 for the unknown direction. It cannot infer that the empty direction is clear. It also cannot tell an 8 m wall from a 10 m wall after clipping.

At 10 Hz the input consists of 36 distances, the relative east and north goal components divided by 12 m, the two horizontal velocity components, and 36 return flags. The actor proposes a velocity using two 128-unit hidden layers. The simulator limits speed and acceleration and checks near obstacles. A close hit can trigger a short outward correction only when there are sufficiently distant returns covering three opposite sectors. A hard stop, blind alarm or unobserved escape direction prevents this correction. The guest also limits closing motion and position lead before passing references through ROS 2 to PX4 SITL.

On the [first single-post flight at 4.204 s](../research/Platform/Fixtures/Review.html#track=gazebo&layout=single_obstacle-50001&method=PPO&time=4.204&sector=13), both east and 130° have range 1. Their flags are 1 and 0. The page lets you flip one of 23 flags while keeping the other 75 inputs fixed. For 130°, the new network's request changes by 0.02533 on the 1 m/s scale. The prior network's request is unchanged. This test measures response to one input in one state. The flight tests measure progress to the goal over many decisions.

### How to read the training comparison

The teacher can see the training scene. Its 300 routes produce 49,461 weighted examples. The policy learns from these actions, receives four rounds of correction on learner states, then trains with PPO and short supervised updates between rollouts. Some supervised inputs lose readings or gain false capped returns. Labels are retained. The online PPO rollouts use normal sensor observations. Seed 7 won on steps after tying seed 17 at 60/60 validation arrivals. A third seed reached 59/60.

**Which change fixed the timeouts?** With the old hold rule both actors stopped at the initial position on 91000, 91005 and 91020. With the shared outward correction both reached 106/106 in Isaac Lab. The selected actor arrived on those three layouts in 14.2, 13.9 and 14.0 s. On the 40 varied layouts it needed 12.430 s after crossing the exit plane, on average, compared with 12.685 s for the previous actor.

**Does the flag matter?** On the same 13,010 states, changing only the 36 flags to ones altered 12,632 requested velocities by more than 0.00001 m/s. This shows sensitivity. On a different 200-layout panel with a persistent missing sector block, the selected pipeline reached 197 goals and the previous one reached 138. The change includes training and sensing. The [five-way training comparison](../research/Platform/README.md#component-study) investigates these contributions separately.

To isolate the effect at inference, a follow-up kept the selected weights fixed. At every step it gave the network 36 ones. The guard still saw the actual perturbed scan. The resulting actions determined the next state. In this [paired Torch test](../research/Platform/Fixtures/actor_input.json), arrivals fell from 200 to 159 when up to six returns were dropped per tick, and from 197 to 163 with a fixed three-sector gap. Without injected loss both reached 200. The comparison reuses the same 200 layouts.

The [per-layout comparison](../research/Platform/Fixtures/loss_pairs.csv) matters because the tests include 120 recesses and only 80 other layouts. In the fixed-gap condition, the previous and new policies reached 68 and 79 of those 80 other goals respectively. The remaining failure was in a staggered scene. These proportions describe this specific mix of simulated layouts.

### Why the new policy still waits in some cases

Open [the recorded loss panel](../research/Platform/Fixtures/Loss.html#layout=94087&condition=stuck3&method=PPO&time=3.1). On layout 94087 the range is already 0.644 m when the revised aircraft stops. The three hidden sectors are centred at 350°, 0° and 10°. Retreat would require returns from 150°, 160° and 170°. None of those directions has a usable return in this position, even before the imposed mask. The actor requests motion, but the guard holds. A valid input flag describes a received point. It cannot certify that an entire direction is safe. This is one of three failures under sustained loss.

The original 91000, 91005 and 91020 starts use the ordinary scan. [View the two simulators together](../research/Platform/Fixtures/Transfer.html) and compare their exit times and individual trajectories. The fixed-height test updates position from limited velocity. The Gazebo controller streams estimated-state references to PX4 and reads the next simulated cloud. Scoring uses the realised motion in each simulator.

### What the flights show

| Simulation and layout set | APF | Previous PPO (40 inputs) | Retrained PPO (76 inputs) |
| --- | ---: | ---: | ---: |
| Isaac Lab, shared layouts | 4/6 | 6/6 | 6/6 |
| Isaac Lab, standard layouts | 43/60 | 60/60 | 60/60 |
| Isaac Lab, varied layouts | 0/40 | 40/40 | 40/40 |
| Gazebo and PX4, run 1 | 4/6 | 6/6 | 6/6 |
| Gazebo and PX4, run 2 | 4/6 | 6/6 | 6/6 |
| Gazebo and PX4, additional three starts | 0/3 | 3/3 | 3/3 |

A fresh Gazebo run uses real-time messages between simulated components. The viewer replays their saved paths. Inspect the same scene in two runs and compare the earliest turn, minimum clearance, and outcome. The estimate drives the controller. Ground truth determines the score. Two repeats on six layouts do not establish vehicle reliability outside simulation. See [the full procedure and results](../research/Platform/README.md).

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

An offline reconstruction for the historical actor would assemble 40 inputs, run the actor and pass bounded references to the flight controller. First review synchronized scans and odometry with the platform team. Check field of view, time alignment, mounting orientation, blind sectors and the height of obstacles at the scan plane. The [offline recording review](../research/ScanStudy/README.md) can reject unusable pairs. Ground-vehicle samples remain a proxy. Physical flight and dynamic-obstacle performance remain unverified.

## Where to look in the code

| Question | Start here |
| --- | --- |
| How are observations and limits computed? | [Kinematics](../src/uav_nav/kinematics.py) and [simulation interface](../research/CrossSim/Policy/frozen.py) |
| Where do the teacher labels and actor come from? | [Training](../research/FlightStudy/Policy/train.py) and [export](../research/FlightStudy/Policy/select_model.py) |
| How does the vehicle track the decision? | [Tracker](../research/FlightStudy/Sim/controller.py) and [simulation feedback](../research/FlightStudy/Sim/feedback.py) |
| How are terminal records checked? | [Audit](../research/FlightStudy/Tools/audit.py) and [replay](../research/FlightStudy/Tools/replay.py) |
| How do I repeat an experiment? | [Windows, guest and numbered stages](clean-install.md) and [scan experiments](../research/ScanStudy/README.md) |

Use a fresh study name for a new run. Keep simulation credentials, recordings, incident logs and personal notes outside the public tree.
