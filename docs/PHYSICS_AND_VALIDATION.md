# Physics model: current limits and validation plan

The current robot is a differential-drive kinematic model with bounded velocity, acceleration and yaw acceleration. It is deterministic for a fixed configuration/seed, but it is not a rigid-body or motor simulation.

## Do not claim yet
- no mass/inertia integration
- no wheel torque, motor current, voltage sag or gearbox model
- no wheel-ground friction, lateral slip or skid-steer effects
- no calibrated battery electrochemistry
- no measured hardware trajectory validation

## Safe evolution plan
1. Introduce a separate opt-in dynamics model; preserve the existing kinematic model as the baseline.
2. Parameterize wheel radius, track width, mass, yaw inertia, motor torque constant, back-EMF, resistance and friction.
3. Integrate wheel angular velocity and body twist with a stable fixed timestep.
4. Test energy, acceleration, braking distance, straight-line drift and in-place rotation invariants.
5. Compare against recorded real robot trajectories; publish error metrics and parameter provenance.
6. Only then describe the model as calibrated.

## Current API assumptions
World geometry is metres; angular quantities are radians; the robot footprint is a circular collision approximation. Collision prevention is a geometric stop, not contact dynamics.
