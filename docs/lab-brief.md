# Lab introduction

[Recorded comparison](../research/Platform/Fixtures/Review.html) · [Method and results](../research/Platform/README.md) · [Setup](clean-install.md)

## Forty-second explanation

My project studies how a drone can reach a goal when it can only see local obstacles. I turn a modeled LiDAR cloud into 36 directions and add the goal offset and current velocity. The controller proposes horizontal motion ten times per second. I compare an artificial potential field with a policy trained from demonstrations and PPO. In Isaac Lab I can repeat decisions on many layouts. In Gazebo I can check whether PX4 follows them. On the single-post route, the retrained policy starts its turn earlier and reaches the goal in 10.044 seconds in the first run. The next question is how the real sensor sees that same obstacle.

## What to show

- Open the local review and select **Single post**. Pause before the turn. The colors identify separate flights on the same layout.
- Use **Inspect LiDAR** for one track. The input covers the aircraft's height band. A sector with no usable point may also look clear to the policy.
- Show the prior actor across the two Gazebo runs. On this route it arrived once and timed out once. Explain why two runs cannot predict reliability.
- Switch to **Isaac Lab**. The vehicle moves at a fixed height. The live Isaac Lab window computes commands again. The browser and Ubuntu Gazebo display replay saved measurements.

## Questions for the platform team

1. What are the measured mass, center of gravity, motor spacing and propeller dimensions with the installed battery and payload?
2. Can we verify the LiDAR-to-body translation and tilt, the driver rotation already applied, packet timing and the coordinate convention of the pose estimate?
3. Is an approved stationary log of a known target available with synchronized point clouds, transforms and pose? I can first compare the 36 sector distances and proposed velocities offline.

The profile uses the documented Qingyun-2 dimensions and a Mid-360 approximation. Motor response, mount placement and scan pattern still need measurements. The current system has no real-aircraft control mode. The UGV is a potential future source of goal coordinates. This study scores a single simulated UAV with a fixed target.
