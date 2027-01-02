# Move one hand while keeping the other still

Imagine a robot holding a tray with its right hand. Its left hand needs to
reach 30 mm back along world X and 40 mm forward along world Y. Turning the
waist helps the left hand reach, but it also moves the tray. How should the
right arm compensate?

This offline exercise uses a fixed-base planar robot with one waist joint and
two joints per arm. We track hand positions only. The tray's orientation and
load are outside this model.

| Run | What changes | What to inspect |
| --- | --- | --- |
| `ik` | Solve inverse kinematics for the left hand at the endpoint | Two joint samples, with no constraint on the intervening path |
| `cartesian` | Solve at 21 equally spaced points along the same line | The hand advances 2.5 mm per sample even when the joint increments vary |
| `body` | Solve for both hands together using all five joints | The waist turns and the right arm compensates at each sample |

## Run from the repository root

Use Python 3.12 and a Rust build that includes `hard plan`. The commands below
use a POSIX shell. No ROS installation or device access is needed.

```sh
cargo build --locked
python3.12 -m venv /tmp/hard-kinematics
. /tmp/hard-kinematics/bin/activate
demo=examples/kinematics
python -m pip install -r "$demo/requirements.txt"
python "$demo/verify.py" target/debug/hard
```

To inspect the JSON for each run, pipe the generated positions (radians)
and timestamps (milliseconds) through the offline planner.

```sh
python "$demo/demo.py" ik        | target/debug/hard plan "$demo/bench.hard" left
python "$demo/demo.py" cartesian | target/debug/hard plan "$demo/bench.hard" left
python "$demo/demo.py" body      | target/debug/hard plan "$demo/bench.hard" body
```

For `body`, look for three goals under the fictional controllers
`/bench/waist_axis`, `/bench/left` and `/bench/right`. At 2000 ms the left
hand has travelled 50 mm. The right hand is still at its initial XY position.
[The verifier](verify.py) reconstructs both positions from the routed angles
using independent trigonometry, with a tolerance of 0.0000001 m per coordinate.
This is a numerical check on a synthetic model.

## Where the controller ends and HARD begins

[The solver](demo.py) uses Modern Robotics for forward kinematics and space
Jacobians. It converts each twist into hand velocity and stacks both hands'
XY tasks in a four-row, five-column Jacobian. Damped least squares updates
the joint angles from the previous sample. Both tasks have equal weight.
A failed solve stops generation before any trajectory is printed.

[The definition](bench.hard) groups joints and maps them to controller
paths. HARD checks names and timing and splits the trajectory offline.
To try another solver, keep the same joint names, units and JSON shape.
To change the geometry, update both the solver and the verification model.

This is kinematic whole-body coordination. It omits dynamics, contact forces,
balance, collision avoidance and velocity limits. The samples do not guarantee
continuous tracking between points. No commands are sent to hardware.

## Optional dependencies

The Python packages are installed separately for this example. HARD does
not bundle their sources or binaries.

- [Modern Robotics 1.1.1](https://pypi.org/project/modern-robotics/1.1.1/) uses the [MIT license](https://github.com/NxRLab/ModernRobotics/blob/master/LICENSE).
- [NumPy 1.26.4](https://pypi.org/project/numpy/1.26.4/) uses the [BSD 3-Clause license](https://github.com/numpy/numpy/blob/v1.26.4/LICENSE.txt).

If distributing an environment or image, review the notices in the actual
wheels, including bundled numerical libraries, and retain applicable notices.
