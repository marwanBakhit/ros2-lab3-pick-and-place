# Kinematics of the Lab 3 arm: DH parameters, FK and IK derivation

Code: [`src/lab3_pick_place/lab3_pick_place/kinematics.py`](../src/lab3_pick_place/lab3_pick_place/kinematics.py).
Tests: [`src/lab3_pick_place/test/`](../src/lab3_pick_place/test/).

## 1. The arm

| Symbol | Link | Length |
|---|---|---|
| $B$ | base: working plane → joint1 | 71 mm |
| $L_1$ | joint1 → joint2 (shoulder) | 100 mm |
| $L_2$ | joint2 → joint3 (elbow) | 128 mm |
| $L_3$ | joint3 → joint4 (wrist) | 70 mm |
| $E$ | joint4 → fingertip centre (`ee_tip`) | 110 mm |

Joints (same as the URDF): $q_1$ turns the arm about the vertical axis (base yaw); $q_2, q_3, q_4$ tilt it about
horizontal axes that are all parallel. All zero = arm pointing straight up; a positive $q_2..q_4$ tilts it forward.
Every joint is limited to $\pm 90°$ (the servo range).

Because joints 2–4 are parallel, the arm always lies in a vertical plane that contains the base axis. That plane is
turned by $q_1$; inside it the arm is a planar 3-link chain. This is what makes a closed-form IK possible.

## 2. DH frames and parameters

Standard Denavit–Hartenberg convention, $T_{i-1,i} = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$.

- **Frame 0** (`base_link`): origin on the working plane under the base axis, $z_0$ up, $x_0$ forward.
- **Frame 1**: origin at the shoulder (height $B + L_1$), $z_1$ along the joint2 axis. Getting $z_1$ horizontal
  needs $\alpha_1 = -90°$, which leaves $x_1$ forward and $y_1$ pointing down.
- **Frame 2**: at the elbow, $x_2$ along $L_2$. At $q_2 = 0$ the link points up, i.e. along $-y_1$, which is
  $x_1$ turned by $-90°$; hence the offset $\theta_2 = q_2 - 90°$.
- **Frame 3**: at the wrist, $x_3$ along $L_3$.
- **Frame 4**: at the wrist, $x_4$ along the gripper; the tool transform $T_{4E}$ moves $E$ along $x_4$ to the
  fingertip.

| $i$ | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ |
|---|---|---|---|---|
| 1 | $q_1$ | $B + L_1 = 0.171$ m | 0 | $-90°$ |
| 2 | $q_2 - 90°$ | 0 | $L_2 = 0.128$ m | 0 |
| 3 | $q_3$ | 0 | $L_3 = 0.070$ m | 0 |
| 4 | $q_4$ | 0 | 0 | 0 |
| E | — | — | $E = 0.110$ m (tool, along $x_4$) | — |

$$T_{total} = T_{01}\,T_{12}\,T_{23}\,T_{34}\,T_{4E}$$

The translation column of $T_{total}$ is the fingertip position $(x, y, z)$.

## 3. Forward kinematics in closed form

Multiplying the matrices out gives the same result as plain geometry in the arm plane. With the absolute angles of
the links measured from the vertical,
$\varphi_2 = q_2,\quad \varphi_3 = q_2 + q_3,\quad \varphi_4 = q_2 + q_3 + q_4$ (the gripper pitch):

$$r = L_2 \sin\varphi_2 + L_3 \sin\varphi_3 + E \sin\varphi_4$$
$$z = B + L_1 + L_2 \cos\varphi_2 + L_3 \cos\varphi_3 + E \cos\varphi_4$$
$$x = r \cos q_1,\qquad y = r \sin q_1$$

Checks (all in the unit tests):
- $q = 0$: $(0,\ 0,\ B + L_1 + L_2 + L_3 + E) = (0, 0, 0.479)$ m, the home position, arm straight up.
- $q = (0, 90°, 0, 0)$: $(L_2 + L_3 + E,\ 0,\ B + L_1) = (0.308, 0, 0.171)$ m, arm horizontal.
- 500 random joint vectors: DH product = closed form to $10^{-12}$ m.
- The link lengths equal the joint offsets in `lab3_arm.urdf.xacro`, and in Gazebo the TF of `ee_tip` matched the
  FK result (the demo goal ended at exactly (0.200, 0.100, 0.050)).

## 4. Inverse kinematics

Given a target $(x, y, z)$, find $q_1..q_4$.

**Redundancy.** A position has 3 coordinates but the arm has 4 joints, so one quantity is free. We choose the
**gripper pitch** $\varphi$ (= $\varphi_4$). For pick-and-place the gripper should point down ($\varphi = 180°$), so
the solver tries $\varphi = 180°$ first and then moves away from it in 1° steps ($179°, 181°, 178°, …$) until a
solution within the joint limits exists. A caller may also fix $\varphi$.

**Step 1 — base yaw.** $q_1 = \operatorname{atan2}(y, x)$, $r = \sqrt{x^2 + y^2}$.
If $|q_1| > 90°$ (target behind the base) the base cannot turn that far, so turn the other way and lean back:
$q_1 \leftarrow q_1 \mp 180°$, $r \leftarrow -r$. On the base axis ($r = 0$) $q_1$ is undefined
(a singularity); we take $q_1 = 0$.

**Step 2 — wrist centre.** Remove the gripper, whose direction is now known:

$$r_w = r - E \sin\varphi,\qquad z_w = z - (B + L_1) - E\cos\varphi$$

$(r_w, z_w)$ is the wrist (joint4) relative to the shoulder (joint2).

**Step 3 — elbow (law of cosines).** The triangle shoulder–elbow–wrist has sides $L_2$, $L_3$ and
$d = \sqrt{r_w^2 + z_w^2}$:

$$\cos q_3 = \frac{r_w^2 + z_w^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$

If $|\cos q_3| > 1$ the wrist is out of reach ($d > L_2 + L_3$ or $d < |L_2 - L_3|$) for this pitch.
Otherwise $q_3 = \pm\arccos(\cdot)$: the two signs are the two elbow solutions (elbow on one side or the other).

**Step 4 — shoulder.** Angles are measured from the vertical, positive towards $+r$:

$$q_2 = \operatorname{atan2}(r_w, z_w) - \operatorname{atan2}(L_3 \sin q_3,\ L_2 + L_3 \cos q_3)$$

**Step 5 — wrist.** The pitch is the sum of the three tilt angles, so $q_4 = \varphi - q_2 - q_3$
(wrapped to $(-180°, 180°]$).

**Step 6 — choose.** Drop solutions with any joint outside $\pm 90°$. If both elbow solutions remain, take the one
closest to the home pose (smallest $\sum q_i^2$). If no pitch gives a valid solution, the target is unreachable and
the action goal is aborted with `success = false`.

**Singularities.**
- $r = 0$: the target is on the base axis and $q_1$ is free (handled by fixing $q_1 = 0$).
- $q_3 = 0$ (arm fully stretched, $d = L_2 + L_3$) and $q_3 = \pm 180°$ (folded): the two elbow solutions merge and
  the wrist cannot move along the arm. $q_3 = \pm180°$ is already excluded by the joint limits; at the stretched
  boundary the solver either finds the single solution or moves to another pitch.

**Verification** (unit tests): for 500 random joint vectors $q$, IK with the pitch of $q$ returns $q$ itself among
its solutions, i.e. **IK(FK(q)) = q**; with the free pitch, FK(IK(p)) = p to $10^{-6}$ m; both goals of the
assignment's example are reachable; targets beyond the reach (e.g. 0.5 m away) return no solution.
