# A short lab introduction

[Full project explanation](project-explained.md) · [Run the demonstration](clean-install.md) · [Sensor experiment](../research/ScanStudy/README.md)

## A 40-second explanation

I study how a drone can reach a known goal without a map of the obstacles. The model uses 36 range readings, the goal offset and the current velocity to choose a horizontal direction. I teach it to make detours from examples and then fine-tune it with Proximal Policy Optimization, or PPO. In six closed-loop Gazebo simulations the learned policy reached all six goals. Basic artificial potential fields reached two. I would like to check whether a short, synchronized recording from this platform can provide the inputs the model needs.

## Show one example

From the repository root after installing the flight extra, run `python research/FlightStudy/Tools/replay.py --open`. Find **single_obstacle-50001** in the main comparison. Follow the two paths from the start. The learned policy makes an early detour and reaches the goal in 10.108 s. The basic APF run ends in collision at 3.984 s. These are independent, recorded simulations in the public `study01` replay.

A useful follow-up is the [scan experiment](../research/ScanStudy/README.md). Shift the range readings by one 10° sector. On that same layout the CPU model now times out. This illustrates why the team should check sensor axes.

## How it might fit the aircraft

An onboard computer could assemble 40 inputs, run the actor and pass a bounded motion reference to the autopilot. Current evidence is limited to simulation. First inspect an approved recording offline and separate ground-platform observations from UAV data.

1. Which directions can the onboard sensor see at flight height?
2. Which frames do the scan and pose use, and how are their clocks synchronized?
3. Could we review a short, approved, anonymized sample together?

For context, the virtual-goal rule also reached all six goals with the common approach filter. These six cases cannot establish general superiority or physical flight readiness.
