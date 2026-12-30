# Mobile Robot Cascade PID

This project develops a mathematical model and computer simulation of a
differential-drive mobile robot. Its control system is intended to make the
robot follow commanded linear speed and heading while compensating for
disturbances.

## Differential-drive control flow

The robot has independently driven left and right wheels. The controller runs
repeatedly as a feedback loop:

```mermaid
flowchart LR
    Setpoint["Commanded speed and heading"] --> Outer["Outer motion controller"]
    State["Estimated pose and wheel speeds"] --> Outer
    Outer -->|"desired linear speed v and turn rate ω"| IK["Inverse kinematics"]
    IK -->|"left/right wheel speed targets"| WheelPID["Left and right wheel controllers"]
    Odom["Odometry / forward kinematics"] -->|"measured wheel speeds"| WheelPID
    WheelPID -->|"left/right motor commands"| Motors["Motor models"]
    Motors --> Wheels["Wheel motion"]
    Wheels -->|"encoder ticks"| Odom
    Odom -->|"estimated pose"| State
```

1. **Read feedback:** Each control step receives the left and right encoder
   counts and the elapsed time. The odometry component calculates wheel
   displacement and speed from the encoder-count changes.
2. **Estimate robot motion:** Forward kinematics combines the wheel motion to
   update the robot's estimated position `(x, y)` and heading `θ`. This state,
   along with measured wheel speeds, is the feedback for the controllers.
3. **Calculate desired motion:** The outer motion controller compares the
   commanded speed and heading with the estimated state and determines a
   desired linear speed `v` and angular speed `ω`.
4. **Convert to wheel targets:** Inverse kinematics translates those desired
   robot speeds into individual wheel-speed targets. For wheel separation $L$:

   $$
   v_{\text{left}} = v - \frac{\omega L}{2},
   \qquad
   v_{\text{right}} = v + \frac{\omega L}{2}.
   $$

5. **Control each wheel:** A separate feedback controller for each wheel
   compares its target speed with the measured speed and calculates a motor
   command.
6. **Simulate the plant and repeat:** The motor models update wheel motion in
   response to the commands. The resulting encoder counts feed the next
   control step, closing the loop. Telemetry can be recorded at each step for
   analysis.

The intended component flow is based on
[`diff_drive_overall_view.puml`](core/doc/diagrams/diff_drive_overall_view.puml).
The diagram describes the target architecture; the C++ controller currently
has TODOs for parts of the end-to-end loop, including odometry integration and
the outer motion controller.

## Example

Suppose `get_setpoint(t)` supplies a speed reference
$v_{\text{ref}}$ and a heading reference $\theta_{\text{ref}}$. If
$\theta_{\text{ref}} = 1.57\,\text{rad}$ while odometry estimates
$\hat{\theta} = 0\,\text{rad}$, the outer heading controller produces an
angular-speed command $\omega_{\text{cmd}}$ to reduce the heading error.

Inverse kinematics converts the commanded linear and angular speeds into wheel
speed references:

$$
v_{L,\text{ref}} = v_{\text{ref}} - \frac{L}{2}\omega_{\text{cmd}},
\qquad
v_{R,\text{ref}} = v_{\text{ref}} + \frac{L}{2}\omega_{\text{cmd}}.
$$

Each inner velocity controller compares its wheel-speed reference with the
measured speed and adjusts that wheel's PWM command. The motor models apply
those commands, generate wheel motion and encoder ticks, and feed the next
odometry update.


## Build

The C++ bridge requires CMake 3.16 or newer and a C++17 compiler. It has no
third-party C++ dependencies.

```sh
cmake -S . -B build
cmake --build build
```

## How to generate libs for simulation

On Linux or macOS:

```sh
g++ -std=c++17 -O3 -shared -fPIC -Icore \
  core/bridge/CBridge.cpp \
  core/controller/CDiffDriveController.cpp \
  core/controller/CPIDController.cpp \
  core/kinematics_models/CReverseKinematics.cpp \
  core/signals/CWheelOdometry.cpp \
  -o libdiffdrive.so
```

On Windows with MinGW:

```sh
g++ -std=c++17 -O3 -shared -Icore \
  core/bridge/CBridge.cpp \
  core/controller/CDiffDriveController.cpp \
  core/controller/CPIDController.cpp \
  core/kinematics_models/CReverseKinematics.cpp \
  core/signals/CWheelOdometry.cpp \
  -o diffdrive.dll
```

## How to run sim

1. Generate `libdiffdrive.so` using the command above.
2. Move the generated library to the `lib` folder.
3. From the `simulation` folder, run:

   ```sh
   python3 -m run_sim
   ```
