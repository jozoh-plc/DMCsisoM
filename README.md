# DMCsisoM – Multi-Instance SISO Model Predictive Control (MPC) Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm with **multi-instance support** for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.

## Overview

- **MPC Algorithm Type:** Dynamic Matrix Control - DMC
- **Cost function:** $$J = Q \sum_{j=1}^{P} \left[ \hat{y}(k+j \mid k) - w(k+j) \right]^2 + R \sum_{i=0}^{M-1} \Delta u(k+i)^2 + W_s \left( \varepsilon_u^2 + \varepsilon_l^2 \right)$$ The last term (slack variables $\varepsilon_u,\varepsilon_l \ge 0$ with the weight $W_s$ = `ActSlackWeight`) is present only if the soft limits of the controlled variable are enabled (`ActConstraintEnable`); with the limits disabled $\varepsilon_u=\varepsilon_l=0$. With active soft limits the request $w$ is clipped to the band `[ActMin, ActMax]` (version 3.1).
- **Control Type:** SISO (1 manipulated variable, 1 controlled variable)
- **Architecture:** Multiple-instance (not restricted)
- **QP solver:** Quadratic Programming (QP) with constraints imposed. Two independent solver methods are used as fallback: If the first fails numerically, a second iterative one is used.
- **Target Platform:** B&R Automation Studio 6
- **Programming language:** ANSI C, CPP

## Function Block

<a href="docs/DMCsisoM_FB.png" target="_blank" rel="noopener noreferrer"><img src="docs/DMCsisoM_FB.png" style="width: 60%;" alt="Function block DMCsisoM" /></a>

`DMCsisoM` is a multi-instance implementation of a single-input single-output (SISO) predictive controller based on Dynamic Matrix Control (DMC). It replaces the unsupported `MTMpcSisoLite` block of B&R. All working memory is stored in the instance variable, so any number of instances can run in different tasks and cyclic classes.

### Interface

| Name | Data type | Direction | Description |
|---|---|---|---|
| `Enable` | `BOOL` | Input | Enables the function block. |
| `Parameter` | `DMCsisoMParameterType` | Input | Access to the controller settings (target settings). |
| `Update` | `BOOL` | Input | Parameter update (rising edge). |
| `SetValue` | `REFERENCE TO LREAL` | Input | Intended sequence of reference values (array of 200 `LREAL`). |
| `ActValue` | `LREAL` | Input | Controlled variable (measured value). |
| `OutReference` | `LREAL` | Input | Manipulated variable acting on the controlled system. |
| `SetDisturbance` | `REFERENCE TO LREAL` | Input | Intended sequence of disturbance values. |
| `ActDisturbance` | `LREAL` | Input | Measured disturbance affecting the system. |
| `DisturbanceEnable` | `BOOL` | Input | Consider the intended sequence of the disturbance. |
| `Active` | `BOOL` | Output | The function block is active. |
| `Error` | `BOOL` | Output | The function block reports an error. |
| `StatusID` | `DINT` | Output | Status information (see Status Codes). |
| `UpdateDone` | `BOOL` | Output | The update is done. |
| `Out` | `LREAL` | Output | Manipulated variable. |
| `OutPredicted` | `ARRAY[0..199] OF LREAL` | Output | Predicted sequence of the manipulated variable. |
| `ActPredicted` | `ARRAY[0..199] OF LREAL` | Output | Predicted sequence of the controlled variable. |
| `Slack` | `LREAL` | Output | Slack variable if the soft constraints are enabled. |
| `ConditionNr` | `LREAL` | Output | L2 condition number of the Hessian (reserved: not calculated in this version, the value stays 0). |
| `BasicAdjustment` | `DMCsisoMParameterType` | Internal | Internal controller settings (limited horizons actually used). |
| `Internal` | `DMCsisoMInternalType` | Internal | Data for internal use (working memory, `Iter`, `ConstrViol`). |

## Installation

1.  Click the green **Code** button above and select **Download ZIP**.
2.  Extract the downloaded `DMCsisoM-main.zip` archive and use the folder **`DMCsisoM`**.
3.  Open your project in **B&R Automation Studio 6**.
4.  In the *Logical View*, select the folder **Libraries** and double-click the item **Existing Library** (Import Library).

[![ADD lib to the folder Libraries in AS6](docs/import_library.png)](docs/import_library.png)  
*Adding the library - unzip and rename folder to DMCsisoM.*

## Using the Library

Implementation in ANSI C.

### Adding a library to a project and using it in a program

The folder of the library `DMCsisoM` is copied to the project (*Logical View*, node **Libraries**) or added via **Add Object / Import Existing Object**. In the source file of the ANSI C task, `#include <DMCsisoM.h>` is added (unless the development environment inserts it automatically).

The instance of the block and the arrays for the model and the reference trajectory are declared in the variable file (`Variables.var`), for example:

``` pascal
VAR
	mpc02 : DMCsisoM;                                    (* instance of the DMC predictive controller *)
	f0y : ARRAY[0..399] OF LREAL;                        (* step response of the process (model of the dynamics) *)
	f0z : ARRAY[0..399] OF LREAL;                        (* step response of the disturbance (optional, here all zero = not used) *)
	SetTrajectory : ARRAY[0..199] OF LREAL;              (* reference over the horizon; [0] = current reference, the first P elements are used *)
	u : LREAL;                                           (* manipulated variable (controller output) *)
	y : LREAL;                                           (* measured / simulated process output *)
	w : LREAL;                                           (* required value (setpoint), set in the watch window *)
	planned_trajectory : BOOL;                           (* TRUE = planned change (anticipation), FALSE = immediate change of the reference *)
	planned_trajectory_old : BOOL;                       (* previous value of planned_trajectory (detects a mode switch) *)
	traj_init : BOOL;                                    (* the reference array has been initialised *)
	i : UINT;                                            (* loop index *)
	a : REAL := 0.92563990;                              (* process model y(k+1) = a*y(k) + b*u(k): pole, Ts = 10 ms -> time constant about 130 ms *)
	b : REAL := 0.07416763;                              (* process model: input coefficient, static gain b/(1-a) is about 1 *)
	s : REAL := 0.0;                                     (* auxiliary variable for building the step response *)
	mpcSolverFail : BOOL;                                (* TRUE = constraint violation above the tolerance (iteration did not converge) *)
	mpcSolverFailCount : UDINT;                          (* number of cycles with mpcSolverFail *)
	no_of_iteration : UDINT;                             (* number of solver iterations in the last cycle *)
	mpcViolMax : LREAL;                                  (* largest constraint violation so far *)
END_VAR

```

### Preparing the Process Model

The model is obtained by identifying the step response of the process (by a step on the input or by estimation from measurements) with the sampling period $T_s$ equal to the controller period. The following rules apply when building it:

- The first element `OutRespAct0[0]` corresponds to $s_0 = 0$ and the second one, $s_1$, is the effect of the control action in the next sample (convention $s_0 = 0$, $s_n = s_{N-1}$ for $n \ge N$); if the process has a transport delay, the first several values are zero.
- After settling ($n \ge N_h \approx 200$) the values should be constant; if possible, fill the rest of the array with the last value.
- The response is expressed in units of the controlled variable per unit of the control action, in the same units as `ActValue`, `Out` and `SetValue`.
- If the impulse response is available, set `FIRModel = TRUE`.

For simulation purposes a first-order model is generated according to $s_n = b\,(1 + a + \dots + a^{n-1}) = b\,\dfrac{1-a^n}{1-a}$, with the gain $K_p = \lim_{n\to\infty} s_n = \dfrac{b}{1-a}$.

``` c
double a = 0.92563990, b = 0.07416763, s = 0.0;
for (i = 0; i < 400; i++) { f0y[i] = s; s = a * s + b; }   /* s0 = 0, s1 = b, ... */
```

### Specifying the Reference Trajectory

The application program builds the array `SetTrajectory` before calling the block. Two modes are used, switched by the variable `planned_trajectory`. When the mode changes and at start-up the array is filled with the current value `w`, so that no stale values remain in it that would otherwise be "shifted" into the controller window:

``` c
/* before calling the block (w is the current setpoint) */
if (!traj_init || planned_trajectory != planned_trajectory_old)
{
    for (i = 0; i < 200; i++) SetTrajectory[i] = w;
    traj_init = 1;
}
planned_trajectory_old = planned_trajectory;

if (!planned_trajectory)           /* immediate change: whole array = w */
{
    for (i = 0; i < 200; i++) SetTrajectory[i] = w;
}

/* ... call DMCsisoM(&mpc02) ... */

if (planned_trajectory)            /* planned change: shift and write to the end of the array */
{
    for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
    SetTrajectory[199] = w;
}
```

The order is important: in the planned mode the array is shifted and refilled **after** the block call, as described by $\text{SetValue}[i](k) = w_{cmd}(k-1-(i_w-i)),\ i = 0,\dots,i_w$. In the immediate mode the array is filled **before** the call. If `CycleFactor > 1` is used, the shift in the planned mode should be performed only in the cycles in which the controller was actually recomputed.

**Choice of the mode:**

- **Immediate change** is simple and has no latency: for the controller a change of the reference is a step at the current instant. For large steps and small rate limits it reaches the target fastest from the instant of the command.
- **Planned change** adds latency between the command and the controller input, but the controller uses it for a smoother rise and for reaching the target at the instant of the reference change, provided the horizons are sufficient. It is suitable for profiles known in advance (ramps, positioning, synchronization). Writing to an index $i_w < 199$ shortens the latency; $i_w$ is then chosen from the interval $[P - 1, 199]$.

**Immediate and Planned Change**

Fig. 1 compares the two modes of specifying the reference with the basic setting.

[![Setpoint step: immediate and planned change](docs/planned_vs_immediate%20operations.png)](docs/planned_vs_immediate%20operations.png)  
*Figure 1. Setpoint step: immediate and planned change of the reference (values in controller cycles).*

### Controller tuning

A good starting point is setting $P$ to roughly two to three times the dominant time constant of the process in samples, a small $M$ (3 to 5), and an $R/Q$ ratio in the range of 1 to 3. A prerequisite for good behavior is an accurate model of the controlled system. When there is a larger model–process mismatch, it is advisable to increase $R$ and decrease $M$ so the controller is less sensitive. The same applies to a noisy measurement: in the DC-motor example below, increasing $R$ from 0.8 to 5 halves the fluctuation of the control action at the cost of a 40 ms longer rise.

### Complete Calling Example

The essential part of a Main program (ANSI C / C++ task):

``` c
void _INIT ProgramInit(void)
{
    /* Set the MPC parameters and initialise the controller matrices */
    mpc02.Enable = 1; /* enable the function block */
    mpc02.Update = 1; /* request the update of the matrices */
    //mpc02.SetValue = SetTrajectory; /* link the reference trajectory to the reference input of the block */
    //mpc02.OutReference = 0.0;
        
    for (i = 0; i < 400; i++) {
        f0y[i] = s; s = a * s + b; 
    }   /* s0 = 0, s1 = b, ... */
    
    mpc02.Parameter.OutRespAct0 = f0y; /* link to the dynamic model (step response) */
    mpc02.Parameter.DistRespAct0 = f0z; /* link to the disturbance model (step response) */

    mpc02.Parameter.CycleFactor = 1;           /* integer; 1 = the controller runs in the same cyclic class in which the step response was measured */
    mpc02.Parameter.OutSamplesMerge = 1;     /* 1 = do not merge samples in the control horizon */

    mpc02.Parameter.FIRModel = 0; /* 0 = step response model */
    mpc02.Parameter.PredictionHorizon = 30;    /* prediction horizon P (samples) */
    mpc02.Parameter.ControlHorizon  = 5;       /* control horizon M (number of free control increments) */
    mpc02.Parameter.OutMoveSuppression = 0.8;  /* R: weight of the control increments (larger = smoother, slower) */
    mpc02.Parameter.WeightError        = 0.5;  /* Q: weight of the control error */
    mpc02.Parameter.OutMax = 32700.0;          /* upper limit of the manipulated variable u */
    mpc02.Parameter.OutMin = -32700.0;         /* lower limit of the manipulated variable u */
    mpc02.Parameter.OutDeltaMax = 400.0;       /* max. increase of u per cycle (rate limit, magnitude >= 0) */
    mpc02.Parameter.OutDeltaMin = 400.0;       /* max. decrease of u per cycle (rate limit, entered as a positive number) */

    mpc02.SetValue     = SetTrajectory;    /* array of references */
    mpc02.ActValue     = y;                /* measured variable */
    mpc02.OutReference = u;                /* actual control action from the previous cycle */
    DMCsisoM(&mpc02);                          /* first call: the controller matrices are built */
    mpc02.Update = 0;                          /* the update request is a rising edge, clear it */
    u = mpc02.Out;                             /* manipulated variable for the process */
}

void _CYCLIC ProgramCyclic(void)
{

    /* reference over the horizon */
    if (!traj_init || planned_trajectory != planned_trajectory_old)
    {
        for (i = 0; i < 200; i++) SetTrajectory[i] = w;
        traj_init = 1;
    }
    planned_trajectory_old = planned_trajectory;
    if (!planned_trajectory)
        for (i = 0; i < 200; i++) SetTrajectory[i] = w;
    
    /* planned change: shift and write to the end of the array */
    if (planned_trajectory)
    {
        for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
        SetTrajectory[199] = w;
    }

    /* controller */
    mpc02.ActValue     = y;
    mpc02.OutReference = u;
    DMCsisoM(&mpc02);
    //mpc02.Update = 0;
    u = mpc02.Out;


    /* simulated process */
    y = a * y + b * u;

}

void _EXIT ProgramExit(void)
{
    // Insert code here 
    mpc02.Enable = 0;
    DMCsisoM(&mpc02);
}
```

**Result**

[![Setpoint step: planned change](docs/AS6_trace.png)](docs/AS6_trace.png)  
*Figure 2. Setpoint step: planned change of the reference (values in controller cycles).*

Settings: $P$ = 30, $M$ = 5, $R$ = 0.8, $Q$ = 0.5, `OutDeltaMax/Min` = 400

<a id="example-dc-motor"></a>
### Example 2: DC motor with a tachometer (simplified model)

The second example controls the speed of a small DC motor. The process was identified from a recorded step of the PWM value 0 → 27000 (trace with $T_s$ = 10 ms). The rising edge is a first-order response with a short dead time:

| Parameter | Value |
|---|---|
| Gain $K$ | 0.9766 tacho units per unit of PWM |
| Time constant $\tau$ | 0.1144 s (≈ 11 samples) |
| Effective dead time $\theta'$ | 5.1 ms (≈ 0.5 sample) |
| Tachometer offset at rest | ≈ 4 units |
| Measurement noise | σ ≈ 62 units (0.23 % of the range), mostly white |

The model for the controller is filled directly from the identified parameters:

$$s_0 = 0,\qquad s_n = K\left(1 - e^{-(nT_s-\theta')/\tau}\right),\quad n = 1,\dots,399 .$$

```c
#include <math.h>
f0y[0] = 0.0;
for (i = 1; i < 400; i++) {
    t = i * TS - TH_M;                                   /* TS = 0.01, TH_M = 0.0051 */
    f0y[i] = (t > 0.0) ? K_M * (1.0 - exp(-t / TAU_M)) : 0.0;   /* K_M = 0.9766, TAU_M = 0.1144 */
}
```

For simulation (ArSim) the process is described only by the difference equation of the same model, discretised for a dead time shorter than the sampling period:

$$y(k+1) = a\,y(k) + b_1\,u(k) + b_2\,u(k-1),\quad a = e^{-T_s/\tau},\; b_1 = K\left(1-e^{-(T_s-\theta')/\tau}\right),\; b_2 = K\left(e^{-(T_s-\theta')/\tau}-a\right)$$

with $a = 0.91630$, $b_1 = 0.04095$, $b_2 = 0.04080$. Its step response is identical to $s_n$ above.

```c
a  = exp(-TS / TAU_M);   e1 = exp(-(TS - TH_M) / TAU_M);
b1 = K_M * (1.0 - e1);   b2 = K_M * (e1 - a);
y = a * y + b1 * u + b2 * u_old;   u_old = u;            /* simulated process */
```

The complete program is `Main_motor.cpp` with `Variables_motor.var` (example folder). Settings: $P$ = 40, $M$ = 5, $Q$ = 0.5, 0 ≤ `Out` ≤ 32700 (PWM is not negative), reference 0 → 20000 → 8000 → 0. The program must run in a task class with the cycle equal to the sampling period of the model (here $T_s$ = 10 ms, Cyclic #1); in a slower class (e.g. 100 ms) the whole response is correspondingly slower.

**Fast setting.** The rate limit `OutDeltaMax/Min` is what slows the rise down most. With `OutDeltaMax = OutDeltaMin = 32700` (practically no rate limit) and $R$ = 0.2, the output reaches 90 % of the step 0 → 20000 about 110 ms after the reference change, with 1.7 % overshoot (simulation and the ArSim trace agree). This is close to what the motor can do with the maximum PWM of 32700. The table below was obtained with a rate limit of 2000 per cycle (`OutDeltaMax/Min = 2000`):

| Case | $R$ | Rise 10–90 % | Overshoot | σ(Out) on the plateau |
|---|---:|---:|---:|---:|
| nominal | 0.8 | 150 ms | 1.1 % | 0 |
| nominal | 2 | 160 ms | 0.4 % | 0 |
| nominal | 5 | 190 ms | 0.06 % | 0 |
| noise σ = 62 | 0.8 | 150 ms | 1.3 % | 50.6 |
| noise σ = 62 | 5 | 190 ms | 0.26 % | 25.4 |
| plant K ×1.15, τ ×1.3 | 2 | 160 ms | 5.5 % | 0 |

<a href="docs/DC_motor.png" target="_blank" rel="noopener noreferrer"><img src="docs/DC_motor.png" style="max-width: 100%;" alt="DC motor: identification and closed-loop response" /></a>  
*Figure 3. DC motor: measured rise and the model (a); response to the reference steps (b); control action with the noisy measurement (c).*

On the real motor, subtract the tachometer offset from `ActValue` (or accept it as a small constant error). The falling edge (PWM → 0) of the real motor is not exponential (friction: the motor decelerates almost linearly and stops abruptly), the simplified model does not include it, and the output cannot decrease faster than the free run-out if PWM cannot be negative. Friction, the elastic coupling and the shaft misalignment were **not** simulated.

<a href="docs/DCmotor_trace_brake.png" target="_blank" rel="noopener noreferrer"><img src="docs/DCmotor_trace_brake.png" style="width: 70%;" alt="Simulated DC motor: closed-loop response" /></a> 

*Figure 4. DC motor in ArSim with a planned reference trajectory and a full-bridge drive (negative PWM brakes): reference* $w(t)$ *and output* $y(t)$ *(a), control input* $u(t)$ *(b). The reference steps 0 → 20000 at 1 s and 20000 → 0 at 4 s.*

Settings: $P$ = 20, $M$ = 3, $R$ = 0.2, $Q$ = 0.5, $T_s$ = 10 ms, `OutMax` = 32767, `OutMin` = −32767, planned trajectory (`planned_trajectory` = TRUE).

Results (ArSim trace): the output reaches 98 % of the step 80 ms after the reference step with 0.5 % overshoot. After the step down it falls below 2 % of the range in 80 ms (about 370 ms when the PWM cannot be negative), with a single undershoot of 0.5 %. The minimum control input is −13898, so the limit `OutMin` is not reached. The time axis of the figure is shifted so that the steps are at 1 s and 4 s (steady-state samples between the steps were removed).

<a href="docs/DCmotor01_trace__real.png" target="_blank" rel="noopener noreferrer"><img src="docs/DCmotor01_trace__real.png" style="width: 70%;" alt="Real DC motor: closed-loop response" /></a> 

*Figure 5. Real DC motor (tacho-generator feedback, full-bridge drive, negative PWM brakes) with a planned reference trajectory and the stand-still logic: reference* $w(t)$ *and output* $y(t)$ *(a), control input* $u(t)$ *(b). The reference steps 0 → 20000 at 1 s and 20000 → 0 at 4 s.*

Settings: $P$ = 20, $M$ = 3, $R$ = 2, $Q$ = 0.5, $T_s$ = 10 ms, `OutMax` = 32767, `OutMin` = −32767, planned trajectory (`planned_trajectory` = TRUE), stand-still logic enabled (`Y_STOP` = 100, `Y_RUN` = 300, `N_STOP` = 10).

Results (trace recorded on the real motor): because of the planned trajectory the controller starts to act 200 ms before the reference step. The output reaches 98 % of the step 60 ms after the reference step with 7.3 % overshoot and stays within ±2 % from 340 ms after the step. The maximum control input is 32572 (close to `OutMax`), the steady-state control input is about 24060 and the steady-state output noise is σ ≈ 39. After the step down the output falls below 2 % of the range in 170 ms with a single undershoot of 0.7 %. The minimum control input is −8536, so the limit `OutMin` is not reached. Braking is slower than the start-up (maximum slope −79100 versus +191700 units/s): the identical control effort (about 32600 in both directions) has roughly half the effect for negative PWM, an asymmetry that the linear model does not contain. At standstill the stand-still logic switches the output off 340 ms after the step down; from then on $u(t)$ = 0 (PWM off, no whistling at the PWM frequency) and $y(t)$ stays at the real offset of 4.0 ± 0.4. 

## Diagnostics and Error Codes

### Status Codes (`StatusID`)

The status codes match standard B&R codes (`MTMpcSiso`, `mtPAT_ERR_*`; see Automation Studio Help for further details):

- When an error occurs, `Error = 1`, `Active = 0`, and `Out` remains unchanged (holds the last valid value).
- Errors are evaluated in every cycle and clear automatically once the underlying cause is resolved (`Error = 0`, `StatusID = 0`).
- When `Enable = FALSE`, both `Error` and `StatusID` are reset to `0`.

<table>
<thead>
<tr>
<th align="left">StatusID (Dec / Hex)</th>
<th align="left">Constant</th>
<th align="left">Description</th>
<th align="left">Causes</th>
<th align="left">Solution</th>
</tr>
</thead>
<tbody>
<tr>
<td align="left"><code>-1058004099</code><br>(<code>0xC0F0237D</code>)</td>
<td align="left"><code>mtPAT_ERR_FALSE_INTERFACE_ALLOC</code></td>
<td align="left">Invalid block setup / connection</td>
<td align="left">• Unconnected pointer <code>SetValue</code> or <code>Parameter.OutRespAct0</code> (address <code>0</code>)<br>• <code>WeightError &lt; 0</code> or <code>OutMoveSuppression &lt; 0</code><br>• <code>WeightError = 0</code> and <code>OutMoveSuppression = 0</code> simultaneously<br>• <code>OutMin &gt;= OutMax</code><br>• <code>OutDeltaMax &lt; 0</code> or <code>OutDeltaMin &lt; 0</code><br>• With <code>ActConstraintEnable = TRUE</code>, both bounds are valid and <code>ActMax &lt;= ActMin</code></td>
<td align="left">• Assign array addresses (<code>SetValue := ADR(w)</code>, <code>Parameter.OutRespAct0 := ADR(ModelResponse)</code>, <code>LREAL</code> array with min. 400 elements) before setting <code>Enable = TRUE</code><br>• Set <code>Q</code> and <code>R &gt;= 0</code> (at least one <code>&gt; 0</code>)<br>• Ensure <code>OutMin &lt; OutMax</code><br>• Enter <code>OutDeltaMin</code> and <code>OutDeltaMax</code> as magnitudes <code>&gt;= 0</code><br>• Ensure <code>ActMin &lt; ActMax</code> (disable an unused bound using <code>|x| &gt;= 1e29</code>)</td>
</tr>
<tr>
<td align="left"><code>-1058004096</code><br>(<code>0xC0F02380</code>)</td>
<td align="left"><code>mtPAT_ERR_NAN_INF_ON_INTERFACE</code></td>
<td align="left"><code>NaN</code> or <code>±Inf</code> on input</td>
<td align="left">• <code>ActValue</code>, <code>OutReference</code>, <code>ActDisturbance</code> (only when <code>DisturbanceEnable = TRUE</code>), or the first element <code>SetValue[0]</code> contains <code>NaN</code> or <code>±Inf</code> (faulty sensor, division by zero in application, uninitialized variable)</td>
<td align="left">• Validate and sanitize inputs in the application (provide valid measurements or a fallback value on sensor fault)</td>
</tr>
<tr>
<td align="left"><code>-1058004088</code><br>(<code>0xC0F02388</code>)</td>
<td align="left"><code>mtPAT_ERR_PROBLEM_INFEASIBLE</code></td>
<td align="left">Problem cannot be solved (singular Hessian)</td>
<td align="left">• Matrix <code>H</code> could not be inverted (Gauss-Jordan: <code>pivot &lt; 1e-12</code>)<br>• All model values are (nearly) zero (<code>OutRespAct0</code> contains no response, e.g., unpopulated array) with <code>R = 0</code><br>• Extremely small or vastly different weights <code>Q</code> and <code>R</code> (ratio <code>&gt; 1e9</code>)<br>• <code>P</code> is smaller than transport delay + <code>M</code><br>• Very large <code>ActSlackWeight</code><br>• <code>NaN</code> / <code>Inf</code> in the model</td>
<td align="left">• Check the model (<code>g[n]</code> non-zero, without <code>NaN</code>/<code>Inf</code>)<br>• Increase <code>R</code> (<code>OutMoveSuppression</code>) to at least <code>~0.01</code> to <code>0.1</code> (recommended <code>R, Q ∈ &lt;0; 10&gt;</code>)<br>• Increase <code>PredictionHorizon</code> (<code>P &gt;</code> transport delay + <code>M</code>)<br>• Decrease <code>ControlHorizon</code> (<code>3</code> to <code>5</code>)<br>• Leave <code>ActSlackWeight</code> at <code>0</code> (automatic weight)</td>
</tr>
<tr>
<td align="left"><code>-1058004086</code><br>(<code>0xC0F0238A</code>)</td>
<td align="left"><code>mtPAT_ERR_SOLUTION_CONTAIN_NAN</code></td>
<td align="left">QP solution contains <code>NaN</code></td>
<td align="left">• Unsuitable model or controller parameterization (e.g., <code>NaN</code> / <code>Inf</code> in trajectory <code>SetValue</code> or <code>SetDisturbance</code> past the first element, in responses <code>OutRespAct0</code> / <code>DistRespAct0</code>, or in parameters)</td>
<td align="left">• Check trajectories, models, and parameters<br>• Control output is held unchanged during this step and warm start (<code>lambda</code>) is reset<br>• After fixing, the block resumes automatically; if the error is in the matrix (<code>NaN</code> in model), trigger an <code>Update</code></td>
</tr>
<tr>
<td align="left"><code>-1058004085</code><br>(<code>0xC0F0238B</code>)</td>
<td align="left"><code>mtPAT_ERR_SOLUTION_CONTAIN_INF</code></td>
<td align="left">QP solution contains <code>±Inf</code></td>
<td align="left">• Same causes as <code>-1058004086</code> (<code>mtPAT_ERR_SOLUTION_CONTAIN_NAN</code>)</td>
<td align="left">• Same solution as <code>-1058004086</code> (<code>mtPAT_ERR_SOLUTION_CONTAIN_NAN</code>)</td>
</tr>
</tbody>
</table>

**Program for tuning and monitoring the actual state of the solver** It is possible to monitor the quality, iteration counts and solver switches.

``` c
 /* Monitoring QP solution quality: constraint violation after iteration.  */
    #define VIOL_TOL 1e-3   /* Constraint violation tolerance - set according to the scale of u and y. */

    mpcSolverFail = (mpc02.Internal.ConstrViol > VIOL_TOL);   /* BOOL: Iteration did not converge */
    if (mpcSolverFail) {
        mpcSolverFailCount++;                                  /* UDINT: Number of steps with error. */
    }
    if (mpc02.Internal.ConstrViol > mpcViolMax) {
        mpcViolMax = mpc02.Internal.ConstrViol;                /* LREAL: largest violation */
    }
```

### Additional Notes on Diagnostics & Error Handling

- **Evaluation Order:** Checks are performed in the following sequence:
  1.  Pointers and parameters (`-1058004099`)
  2.  `NaN` / `Inf` on inputs (`-1058004096`)
  3.  Singular Hessian (`-1058004088`)
  4.  `NaN` / `Inf` in the QP solution (`-1058004086` / `-1058004085`)
- **Disturbance Model Pointer:** `DistRespAct0` is not checked for `0`—if set to `0`, disturbance compensation is not used. When `DisturbanceEnable = TRUE`, it must point to an array with at least 400 elements.
- **Horizon Clamping:** Out-of-range horizons do not trigger an error; the block automatically clamps them ($P$ to `1 .. MAX_HOR`, $M$ to `1 .. MAX_CTRL`, and $M \le P$). The actual applied values can be inspected in `inst.BasicAdjustment`. *(Difference vs. standard B&R: B&R strictly requires $R > 0$.)*
- **Solver Convergence:** Failure of the QP to converge is **not** reported as an error, as output clamping always keeps the control action within limits. Solution quality can be monitored via `Internal.ConstrViol` and `Internal.Iter`.

## Main features

- **Independent controllers.** Each instance is an independent variable; different instances can have different models, horizons, and limits.
- **Ensuring correct functionality:** Two independent solver methods are used. The code (optimization task) will not crash or throw an error; instead, it takes the current best approximation of the vector W-\>x (the optimiser's decision vector. `W` points to the instance's private work area (`Internal.Work`), and `x` is the vector of unknowns of the quadratic program solved in every cycle.), and a subsequent function strictly clips it to safe limits—defined by OutMin/Max and OutDeltaMin/Max—ensuring that any control action applied to the process remains safe at all times.
- **Planned trajectory:** Support for planned reference trajectory (200 samples).
- **Performance.** $\color{green}{\textbf{The algorithm is fast and precise}}$, with a measured execution time of 30 µs on the target platform 5PPC3100.KBU3 (Online → Profiler) under baseline settings ($P$ = 30, $M$ = 5, $R$ = 0.8, $Q$ = 0.5, steps 0 / 16000 / 20000, `OutDeltaMax` = 400). *(Measured with version 3.0; version 3.1 adds only operations of order $P$ per cycle and was not re-measured on the PLC.)*

## Changes in version 3.1

Three corrections of the multi-instance block (the interface `Types.typ` and `DMCsisoM.fun` is unchanged; the results of the version 3.0 are reproduced bit-for-bit whenever the soft limits are not active, or are active and the reference lies inside the band of the limits):

1. **Override beyond the amplitude limit.** If the value passed through `OutReference` lies outside `[OutMin, OutMax]`, it is clipped immediately after the bumpless tracking and the difference (`jump`) is taken into account in the free response ($f_j \mathrel{+}= s_{\min(j,N-1)}\,\delta_k$) and in the increment history, so that the history always sums to the remembered output. Before, the history kept the unclipped value (override to 1.5 with `OutMax = 1`: the sum of the history exceeded `Out` by 5.0 and the output after the release fell to 0.16 instead of staying at the set point 0.5; now the difference is $10^{-16}$ and the minimum is 0.49).
2. **Soft limits and dead time.** The `npts ≤ 10` points at which the soft limit of the controlled variable is checked are distributed from the first sample at which the model reacts (`j0`, the first `n ≥ 1` with `g[n] ≠ 0`) to `P`, not from 1. For a plant with a dead time of 5 samples and `ActMax = 1.0`, reference 1.2: steady output 1.1934 (slack 0.1938) before, 1.0002 (slack 0.0038) after this correction.
3. **Request beyond the soft limit.** With active soft limits (`ActConstraintEnable`), the requested trajectory is clipped to the band `[ActMin, ActMax]` in the error vector. The output then settles at the limit and not beyond it for every `ActSlackWeight` (before: 19342 for `ActSlackWeight = 3`, `ActMax = 16000`, reference 20000; now 16000.00). `ActSlackWeight` then decides only how much the limit may be exceeded during transients and disturbances. If the reference is inside the band, the output is the same as before.

<a href="docs/fix1_override.png" target="_blank" rel="noopener noreferrer"><img src="docs/fix1_override.png" style="max-width: 100%;" alt="Override beyond OutMax: before and after correction 1" /></a>  
*Figure 5. Override of the action to 1.5 above `OutMax` = 1 in the samples 50–59 (before and after correction 1).*

<a href="docs/fix2_deadtime_softlimit.png" target="_blank" rel="noopener noreferrer"><img src="docs/fix2_deadtime_softlimit.png" style="max-width: 100%;" alt="Soft limit with a dead time of five samples" /></a>  
*Figure 6. Plant with a dead time of five samples, `ActMax` = 1.0, reference 1.2: output and slack for the version 3.0 and with the corrections 1+2 and 1+2+3.*

## Changes in version 3.2
The function and structures were renamed from “MTMpcSisoMulti” to the new name “DMCsisoM”. The comments in the source files and the documentation were corrected; the algorithm is unchanged.

## Limitations of the Implementation

- **Memory.** Memory usage scales linearly with the number of instances; for a large number of instances, it is recommended to choose a small `MAX_CTRL`.
- **Reserved items.** The output `ConditionNr` is not calculated (it stays 0) and the parameter `OutSlackWeight` is not used. Both are kept only for the compatibility of the interface with the B&R block `MTMpcSiso`.
- **Maximum horizons.** The control horizon is limited by the constant `MAX_CTRL` (default `20`); the prediction horizon $P \le 200$ and the model length of `400` samples remain unchanged.

## Related Libraries

- **[MPCmimo](https://github.com/jozoh-plc/MPCmimo)** – Multi-Instance MIMO MPC library
