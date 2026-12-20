# Project notes

These are the choices and small failures I want to remember if I come back to this project later.

## Why numerical IK?

An analytical solution is possible for this arm, but I wanted to practise the Jacobian method because it carries over better to arms where the geometry is less convenient. The first version used one seed at `(0, 0, 0)`. That was fine for easy targets and unreliable for poses on the left side of the workspace.

The current version tries twelve fixed seeds. I avoided random restarts because the sample output changed on every run, which made debugging annoying.

## Elbow branch problem

For the pick pose, IK found two valid configurations. One needed much more joint travel from the demo start pose. Picking only by final numerical error sometimes selected that awkward branch because its error was slightly smaller.

The solver now accepts a preferred pose and adds joint travel to the score. It is a simple rule, but it makes the demo motion look more sensible.

## Damping and step size

Near a straight arm, the Jacobian becomes poorly conditioned. Plain Newton updates occasionally jumped into a joint limit and stayed there. Damped least squares plus a maximum step of 0.35 rad per iteration fixed most of those cases.

The tolerance is 0.5 mm in position and 0.05 degrees in heading. That is tighter than a small servo arm would probably achieve, but useful for checking the maths.

## Collision checking

Links are treated as line segments and the obstacle as a circle. A 15 mm clearance is added as a rough allowance for link thickness.

My first demo obstacle position collided with the arm for the whole trajectory. That was useful for testing the checker, but not a good demo. The fixture is now placed clear of the default path. A proper next step would be planning around it instead of only reporting the collision.

## PID tuning

The first integral gains were too weak to remove the steady-state error caused by the gravity disturbance. Increasing them helped, but the wrist still overshoots by about 8 degrees in the default demo.

I kept that result in the sample output instead of hiding it. The controller settles inside 2 degrees, but the response is not especially elegant. Gravity feedforward would probably be a better fix than simply increasing integral gain again.

## Things I deliberately left out

- No ROS or Gazebo dependency; the aim was to understand the equations first.
- No numpy or matplotlib; the matrices are only 3x3 and SVG is enough for the plots.
- No hardware claims. Servo backlash and link flex would change the results.
