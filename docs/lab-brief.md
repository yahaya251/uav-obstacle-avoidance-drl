# Lab introduction

[Recorded comparison](../research/Platform/Fixtures/Review.html) · [Method and results](../research/Platform/README.md) · [Setup](clean-install.md)

## Forty-second explanation

My project studies how a drone can reach a goal with only a local view of obstacles. If the LiDAR sees a distant wall and sees nothing in the next direction, both distances can look the same. I give the policy one extra flag per direction so it can tell the two cases apart. I train it with demonstrations and PPO, then compare it with a potential field. Isaac Lab tests the decisions. Gazebo checks the motion that results when PX4 follows them.

## What to show

- Open the local review and select **Single post**. Pause before the turn. The colors identify separate flights on the same layout.
- Use **Inspect LiDAR** for one track. The input covers the aircraft's height band. Select a missing sector and a capped one. Both show range 1. Only the capped one has flag 1.
- Choose **Show decision 43** and test the 130° flag. The new actor changes its raw request. The earlier actor ignores the change. Only the recorded command was flown in simulation.
- Compare two runs of the same route. The position estimate guides control. The simulator pose determines arrival.
- Switch to **Isaac Lab**. Choose 91005 and **Loop these three**. With a monitored way out, the shared guard allows a short move away from a nearby obstacle. The fixed-height test also works with the prior actor, so the guard explains these recoveries. The live Isaac Lab window computes commands again. The browser and Ubuntu Gazebo display replay saved measurements.

- Open [the partial-loss recording](../research/Platform/Fixtures/Loss.html#layout=94087&condition=stuck3&method=PPO&time=3.1). The sensor lacks returns in the required retreat direction. This example explains a remaining failure.
- Open [the same three starts in Gazebo](../research/Platform/Fixtures/Transfer.html) to compare the vehicle response with the fixed-height trajectory.

## Questions for the platform team

1. What are the measured mass, center of gravity, motor spacing and propeller dimensions with the installed battery and payload?
2. Can we verify the LiDAR-to-body translation and tilt, the driver rotation already applied, packet timing and the coordinate convention of the pose estimate?
3. Is an approved stationary log of a known target available with synchronized point clouds, transforms and pose? I can first compare the 36 sector distances and proposed velocities offline.

The profile uses the documented Qingyun-2 dimensions and a Mid-360 approximation. Motor response, mount placement and scan pattern still need measurements. The current system has no real-aircraft control mode. The UGV is a potential future source of goal coordinates. This study scores a single simulated UAV with a fixed target.
