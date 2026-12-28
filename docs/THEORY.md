# Theory

Notation: q angle, u command, hats are estimates, dt = 2 ms.

## 1. Robots

**Joint.** J q̈ = η u − m g l sin q − b q̇ − c sign(q̇) + d. Angle 0 hangs straight down. η is the share of the torque that arrives and d everything the model does not contain.

**Inverted pendulum.** With cart mass M, pole mass m, distance l to its centre and inertia I:

    (M + m) ẍ + m l cos θ θ̈ = F − b ẋ − c sign(ẋ) + m l θ̇² sin θ + d
    m l cos θ ẍ + (I + m l²) θ̈ = m g l sin θ − b_θ θ̇ + p

d is an unexplained force on the cart, p an unexplained torque on the pole. A test checks the energy balance of these equations.

**Biped.** The simulation computes the full contact dynamics. The controller uses the positions of all segments and, for prediction, the linear inverted pendulum [2]: c̈ = (g/h)(c − p) + f/m, with centre of mass c, its height h, centre of pressure p and external force f.

## 2. Conventional controllers

These are also the inner controllers of the fault-aware system, with the same gains.

- **Joint:** u = Kp e + Ki ∫e + Kd ė + J q̈_ref + gravity and friction at the reference. The integral stops at the torque limit. `resilientbot info joint` prints the poles.
- **Pendulum:** discrete LQR with the integral of the position error, from the linearised model. The Riccati equation is iterated until it stands still; a test puts the result back into the equation. A moving cart needs a leaning pole, so the reference acceleration enters as θ_ref = ẍ_ref / g.
- **Biped:** the controller asks for a force F = m(g ẑ + Kp(c_ref − c) − Kd ċ) and a moment N that turns the trunk upright, splits both over the two soles with the smallest weighted sum of squares, clips them to friction and sole size, and maps them to joint torques: τ = −Σ aᵀ[(r − o) × f + n + Σ (r_k − o) × m_k g]. This follows the idea of contact force distribution [3], with a closed-form solution and clipping instead of a constrained optimisation. When the limits are active, the result is therefore not optimal.

All estimates come from Kalman filters: 3 states for the joint, 6 for the pendulum, 2 for each joint of the biped and 2 for each tilt axis.

## 3. Finding faulty sensors

For every sensor, z = (value − prediction) / σ, where σ contains the uncertainty of the prediction and the noise of the sensor. The prediction uses the model and all other trusted sensors.

- |z| > 5 excludes a single value (gate). Eight such values more than good ones declare the sensor faulty.
- A slow mean of z² above 6 means too much noise, 15 equal values a frozen sensor, 10 missing values a silent one.
- **If several sensors deviate together, the robot was moved.** Two encoders that are off to the same side, or angle and gyro at once, widen the uncertainty of the state instead of accusing a sensor.
- If two sensors contradict each other and one of them is certainly dead, the other one is reinstated, because the dead one had misled the prediction.
- A sensor without a twin (pendulum, tilt) is measured against the prediction for 50 ms. If the deviation is constant, it is subtracted and the sensor stays in use.

## 4. Finding faults of the plant

The filter estimates d as an additional state. After the alarm (|d| above the spread of healthy robots), one-parameter explanations compete for the samples since then:

| Cause | d = |
| --- | --- |
| weak motor | (η − 1) u |
| friction | −c sign(q̇) |
| external torque | constant |
| payload | −m (g l sin q + l² q̈) |

With mean squared remainder s² of the best fit, floor σ² and n independent samples, each cause gets the weight (s² + σ²)^(−n/2). An additional candidate "none of these" has a fixed remainder of 2.5 σ. The normalised weights are reported as probabilities; below 0.7 the supervisor calls the cause uncertain. They compare these candidates only and are no proof.

**What cannot be told apart.** A weak motor that holds a link slowly gives d ≈ −(1 − η) m g l sin q, which is the shape of a payload. At rest, nearly all causes look the same. For the biped, a lasting push and a load on the chest are both a constant f. In these cases the system says "uncertain" and compensates d, which is right for each of the candidates.

## 5. Detectors in the comparison

- **threshold:** tracking error, tilt or difference of twin sensors above a fixed value.
- **residual:** the findings of sections 3 and 4.
- **statistical:** cumulative sums [5] of |z| and |d|.
- **learned:** softmax regression on 13 to 15 signals of the control engine, their maximum and mean over the last 0.2 s. Trained on development trials; its alarm level lies just above the highest value of any fault-free development sample. It works on recorded trials and does not act on the robot.

## 6. Recovery

    NORMAL ──finding for 4 ms──▶ DEGRADED ──cause clear, or 60 ms──▶ RECOVERY ──0.4 s on target──▶ NORMAL
                                    │ finding gone: back                 │ too weak even for 30 % of the motion for 0.6 s
                                    ▼                                    ▼
                                  NORMAL        fall predicted ──▶ CONTROLLED STOP ──at rest──▶ STOPPED

| Finding | Compensation |
| --- | --- |
| sensor | excluded or corrected; the state comes from the others |
| late or lost messages | the filter works at the time of measurement and predicts to the present with the commands sent since; the biped also lowers its gains |
| dynamics | u − d̂ replaces the integral; the biped divides by the estimated share of each motor, shifts load to the healthy leg and leans against lasting forces |
| saturation | the demanded motion shrinks while the motor is too weak, and grows again |

Compensation continues in NORMAL as long as the finding lasts, and ends 0.5 s after it has gone.

**Controlled stop.** Without torque a link falls and a biped collapses. The joint is therefore led to its lowest point, where nothing has to hold it. The biped sinks 12 cm and keeps balancing. A pendulum has no safe rest: when the pole is lost, only the cart is braked. When a fall of the biped is certain (trunk beyond 0.72 rad, or beyond 0.60 rad with the capture point [4] far outside the soles), the legs only damp.

## References

1. M. Blanke, M. Kinnaert, J. Lunze, M. Staroswiecki: *Diagnosis and Fault-Tolerant Control*, 3rd ed., Springer 2016. [doi:10.1007/978-3-662-47943-8](https://doi.org/10.1007/978-3-662-47943-8). General background.
2. S. Kajita et al.: The 3D linear inverted pendulum mode, IROS 2001. [doi:10.1109/IROS.2001.973365](https://doi.org/10.1109/IROS.2001.973365)
3. C. Ott, M. A. Roa, G. Hirzinger: Posture and balance control for biped robots based on contact force optimization, Humanoids 2011. [doi:10.1109/Humanoids.2011.6100882](https://doi.org/10.1109/Humanoids.2011.6100882)
4. J. Pratt, J. Carff, S. Drakunov, A. Goswami: Capture point: a step toward humanoid push recovery, Humanoids 2006, pp. 200–207. [dblp](https://dblp1.uni-trier.de/rec/conf/humanoids/PrattCDG06.html)
5. E. S. Page: Continuous inspection schemes, Biometrika 41, 1954. [doi:10.1093/biomet/41.1-2.100](https://doi.org/10.1093/biomet/41.1-2.100)
6. E. Todorov, T. Erez, Y. Tassa: MuJoCo: a physics engine for model-based control, IROS 2012. [IEEE Xplore](https://ieeexplore.ieee.org/document/6386109)
