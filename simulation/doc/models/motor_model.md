# DC Motor Model

## Role in the control loop

In the cascade PID architecture, each DC motor is the plant controlled by an
inner wheel-velocity loop. The controller sends a normalized PWM command
$u \in [-1, 1]$; the motor model converts it into wheel motion and encoder
ticks:

$$
V_{\text{app}} = u V_{\text{bat}}.
$$

The applied voltage drives armature current, which produces motor torque.
That torque accelerates the geared wheel against mechanical friction. The
encoder converts wheel rotation into integer tick deltas, providing feedback
to odometry and the next control step.

## Why use an inner velocity controller?

PWM duty cycle alone does not determine wheel speed. Carpet friction, battery
voltage changes, and differences between the left and right motors can all
change the response. A closed-loop velocity controller adjusts each motor
command to track its wheel-speed target and compensate for these disturbances.

## Simulation model

[`motor_model.py`](../../models/motor_model.py) replaces the physical motor
and H-bridge in simulation. At each step, it integrates the electrical and
mechanical motor dynamics, updates the wheel angle, and quantizes that angle
into encoder tick deltas. The simulation uses RK4 integration with multiple
substeps per control step.

### Electrical dynamics

The armature circuit is modeled as:

$$
L_a \frac{di_a}{dt}
= V_{\text{app}} - R_a i_a - K_e N \omega_w.
$$

Here, $L_a$ is armature inductance, $R_a$ is armature resistance, $K_e$
is the motor back-EMF constant, $N$ is the gear ratio, $i_a$ is armature
current, and $\omega_w$ is wheel angular velocity.

- **Current rise:** Inductance limits how quickly current—and therefore
  torque—can change after a voltage step.
- **Back-EMF:** The term $K_e N \omega_w$ opposes the applied voltage and
  reduces current as the wheel speeds up.
- **Winding resistance:** The voltage drop $R_a i_a$ limits current,
  including at startup.

### Mechanical dynamics

The wheel's rotational motion is modeled as:

$$
J_{\text{eq}} \frac{d\omega_w}{dt}
= \eta K_t N i_a
- b_{\text{eq}} \omega_w
- \tau_{\text{friction}}.
$$

Here, $J_{\text{eq}}$ is equivalent rotational inertia, $\eta$ is gearbox
efficiency, $K_t$ is the motor torque constant, $b_{\text{eq}}$ is the
viscous damping coefficient, and $\tau_{\text{friction}}$ models Coulomb
friction and stiction.

Away from zero speed, the model uses:

$$
\tau_{\text{friction}}
= b_{\text{eq}} \omega_w
+ \tau_{\text{coulomb}} \operatorname{sgn}(\omega_w).
$$

Near zero speed, static friction holds the wheel still until motor torque
exceeds the breakaway threshold $\tau_{\text{coulomb}}$. This creates a
low-speed dead zone that the controller must overcome.
