# DMCsisoM – Multi-Instance SISO MPC Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the Dynamic Matrix Control (DMC) algorithm for Single-Input, Single-Output (SISO) systems in B&R Automation Studio 6. Every function block instance keeps all of its working memory in its own variable, so any number of instances can run side by side. The block `MTMpcSisoMulti` is a replacement for the unsupported `MTMpcSiso`.

## Overview

| | |
|---|---|
| **Algorithm** | Dynamic Matrix Control (DMC) with a non-parametric step-response (or impulse-response, FIR) model of 400 samples |
| **Control type** | SISO (1 manipulated variable, 1 controlled variable), optional measured disturbance |
| **Architecture** | Multi-instance, no global or static state, no heap allocation (`malloc`) |
| **QP solver** | Dual active-set method (Goldfarb–Idnani) as the default; Hildreth's dual iteration is kept as a fallback and for comparison (`MPC_QP_GI`) |
| **Target platform** | B&R Automation Studio 6 / Automation Runtime 6 (tested on 5PPC3100.KBU3) |
| **Language** | ANSI C (library); the example task is written in C++ |

Cost function minimised at every sample (P = prediction horizon, M = control horizon):

$$J = Q \sum_{j=1}^{P} \left[ \hat{y}(k+j \mid k) - w(k+j) \right]^2 + R \sum_{i=0}^{M-1} \Delta u(k+i)^2 + W_s \left( \varepsilon_u^2 + \varepsilon_l^2 \right)$$

subject to limits on the control action and its rate of change. The last term is present only when soft constraints of the controlled variable are enabled ($\varepsilon_u$, $\varepsilon_l$ are slack variables, $W_s$ = `ActSlackWeight`).

## Main features

- **Independent controllers.** Each instance is an independent variable; different instances can have different models, horizons, limits and cycle factors.
- **Hard constraints** on the control action: `OutMin` / `OutMax` and the rate limits `OutDeltaMin` / `OutDeltaMax` (given as magnitudes, `>= 0`).
- **Soft constraints** on the controlled variable: `ActMin` / `ActMax` with slack variables, enabled by `ActConstraintEnable` (applied by `Update`). Weight `ActSlackWeight`; `0` selects an automatic large weight 1000·(Q+R)·P. A bound with `|value| >= 1e29` is ignored, so one-sided constraints are possible. The output `Slack` shows the predicted violation.
- **Planned reference trajectory** (preview, 200 samples) or immediate change of the setpoint.
- **Measured disturbance** feed-forward (`DisturbanceEnable`, `DistRespAct0`, `SetDisturbance`).
- **`OutSamplesMerge`** – merging of samples in the control horizon (free increments only at samples 0, n, 2n, …), which enlarges the effective control horizon without increasing the computation.
- **`CycleFactor`** – the controller runs every n-th call of the block.
- **Bumpless start / tracking** through `OutReference`.
- **Safe output.** The result of the QP is always clipped to `OutMin`/`OutMax` and `OutDeltaMin`/`OutDeltaMax`, so the control action applied to the process stays within the limits even if the solver ends with an inexact solution.
- **Diagnostics** with B&R-compatible status codes (see below) and solution-quality monitoring.

## Installation

1. Click the green **Code** button above and select **Download ZIP**.
2. Extract the downloaded `DMCsisoM-main.zip` archive and rename the inner folder from `DMCsisoM-main` to `DMCsisoM`.
3. Open your project in B&R Automation Studio 6.
4. In the Logical View, right-click **Libraries** and select **Import Library (Existing Library)**.

![ADD lib to the folder Libraries in AS6](docs/import_library.png)

*Adding the library – unzip and rename the folder to `DMCsisoM`.*

## Using the library

### Adding the library to a program

The folder `DMCsisoM` is copied into the project (Logical View, node *Libraries*) or added via *Add Object / Import Existing Object*. In the source file of the ANSI C task `#include <DMCsisoM.h>` is added (unless the development environment inserts it automatically).

The block instance and the arrays for the model and the reference trajectory are declared in `Variables.var`, for example:

```
VAR
	mpc02 : MTMpcSisoMulti;
	f0y : ARRAY[0..399] OF LREAL; (* step response *)
	f0z : ARRAY[0..399] OF LREAL; (* disturbance response (optional) *)
	SetTrajectory : ARRAY[0..199] OF LREAL; (* reference over the horizon *)
	u : LREAL;
	y : LREAL;
	w : LREAL;
	planned_trajectory : BOOL;
	planned_trajectory_old : BOOL;
	traj_init : BOOL;
	i : UINT;
	a : REAL := 0.92563990;
	b : REAL := 0.07416763;
	s : REAL := 0.0;
	mpcSolverFail : BOOL;
	mpcSolverFailCount : UDINT;
	mpcViolMax : LREAL;
END_VAR
```

### Block interface

| Input | Meaning |
|---|---|
| `Enable` | Enables the block. `FALSE` resets outputs and internal data. |
| `Parameter` | Controller settings (`MTMpcSisoMultiParameterType`). |
| `Update` | Rising edge applies a changed `Parameter` (horizons, weights, limits, model) and recomputes the matrices. |
| `SetValue` | Pointer to the reference sequence (at least P values; 200 in the example). |
| `ActValue` | Measured controlled variable. |
| `OutReference` | Actual control action applied to the process (feedback of the previous `Out`, used for bumpless operation). |
| `SetDisturbance`, `ActDisturbance`, `DisturbanceEnable` | Planned and measured disturbance. |

| Output | Meaning |
|---|---|
| `Active`, `Error`, `StatusID`, `UpdateDone` | Block state, status code, confirmation of `Update`. |
| `Out` | New control action. |
| `OutPredicted[0..199]`, `ActPredicted[0..199]` | Predicted control action and controlled variable. |
| `Slack` | Predicted violation of `ActMin` / `ActMax` (0 = constraints respected). |
| `ConditionNr` | Reserved for compatibility with `MTMpcSisoLite`, currently not computed (always 0). |

Main parameters: `OutRespAct0`, `DistRespAct0` (pointers to the models), `PredictionHorizon`, `ControlHorizon`, `OutSamplesMerge`, `CycleFactor`, `OutMoveSuppression` (R), `WeightError` (Q), `OutMax`, `OutMin`, `OutDeltaMax`, `OutDeltaMin`, `ActConstraintEnable`, `ActMax`, `ActMin`, `ActSlackWeight`, `FIRModel`. (`OutSlackWeight` is present in the type for compatibility and is not used.)

### Preparing the process model

The model is obtained by identifying the step response of the process (a step on the input or an estimate from measurements) with a sampling period $T_s$ equal to the period of the task in which the controller runs. The following rules apply:

- The first element `OutRespAct0[0]` is $s_0 = 0$; the second one, $s_1$, is the effect of the control action in the next sample. If the process has a transport delay, the first several values are zero.
- After settling the values should be constant; if possible, fill the rest of the array with the last value.
- The response is expressed in units of the controlled variable per unit of the control action, i.e. in the units of `ActValue`, `Out` and `SetValue`.
- If the impulse response is available, set `FIRModel = TRUE` (it is converted to a step response by cumulative summation).

For simulation purposes a first-order model is generated according to

$$s_n = b\,(1 + a + \dots + a^{n-1}) = b\,\frac{1-a^n}{1-a}, \qquad K_p = \lim_{n\to\infty} s_n = \frac{b}{1-a}.$$

```c
double a = 0.92563990, b = 0.07416763, s = 0.0;
for (i = 0; i < 400; i++) { f0y[i] = s; s = a * s + b; }   /* s0 = 0, s1 = b, ... */
```

### Specifying the reference trajectory

The application program builds the array `SetTrajectory` before calling the block. Two modes are available, switched by the variable `planned_trajectory`. When the mode changes and at start-up the array is filled with the current value `w`, so that no stale values remain in it:

```c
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

/* ... call MTMpcSisoMulti(&mpc02) ... */

if (planned_trajectory)            /* planned change: shift and write to the end of the array */
{
    for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
    SetTrajectory[199] = w;
}
```

In the planned mode the array is shifted and refilled **after** the block call; in the immediate mode it is filled **before** the call. (The example in the next section shifts the array before the call, which has the same effect except for one sample of additional latency.) If `CycleFactor > 1` is used, the shift in the planned mode should be performed only in the cycles in which the controller was actually recomputed.

Choice of the mode:

- **Immediate change** is simple and has no latency: for the controller a change of the reference is a step at the current instant. For large steps and small rate limits it reaches the target fastest from the instant of the command.
- **Planned change** adds latency between the command and the controller input, but the controller uses the preview for a smoother rise and for reaching the target at the instant of the reference change, provided the horizons are sufficient. It is suitable for profiles known in advance (ramps, positioning, synchronisation). Writing the new value to an index $i_w < 199$ shortens the latency; $i_w$ is then chosen from the interval $[P-1,\ 199]$.

Fig. 1 compares the two modes with the basic setting.

![Setpoint step: immediate and planned change](docs/planned_vs_immediate%20operations.png)

*Figure 1. Setpoint step: immediate and planned change of the reference (values in controller cycles).*

### Controller tuning

A good starting point is P of roughly two to three times the dominant time constant of the process (in samples), a small M (3 to 5) and an R/Q ratio in the range 1 to 3. A prerequisite for good behaviour is an accurate model of the controlled system. When the model–process mismatch is larger, increase R and decrease M so the controller is less sensitive. Recommended ranges: R, Q ∈ ⟨0; 10⟩.

### Complete calling example

The essential part of the main program (the process is simulated by a first-order lag):

```c
void _INIT ProgramInit(void)
{
	/* Parameters of the MPC and initial computation of the controller matrices */
	mpc02.Enable = 1;                 /* enable the function block */
	mpc02.Update = 1;                 /* request an update of the matrices */

	for (i = 0; i < 400; i++) {
		f0y[i] = s; s = a * s + b;
	}                                 /* s0 = 0, s1 = b, ... */

	mpc02.Parameter.OutRespAct0 = f0y;    /* link to the process model (step response) */
	mpc02.Parameter.DistRespAct0 = f0z;   /* link to the disturbance model (optional) */

	mpc02.Parameter.CycleFactor = 1;      /* 1 = controller runs in the same task class in which the step response was measured */
	mpc02.Parameter.OutSamplesMerge = 1;  /* 1 = do not merge samples in the control horizon */

	mpc02.Parameter.FIRModel = 0;         /* 0 = step response */
	mpc02.Parameter.PredictionHorizon = 30;
	mpc02.Parameter.ControlHorizon  = 5;
	mpc02.Parameter.OutMoveSuppression = 0.8;
	mpc02.Parameter.WeightError        = 0.5;
	mpc02.Parameter.OutMax = 32700.0;
	mpc02.Parameter.OutMin = -32700.0;
	mpc02.Parameter.OutDeltaMax = 400.0;
	mpc02.Parameter.OutDeltaMin = 400.0;  /* magnitude of the maximal decrease per sample */

	mpc02.SetValue     = SetTrajectory;   /* array of references */
	mpc02.ActValue     = y;               /* measured variable */
	mpc02.OutReference = u;               /* actual control action from the previous cycle */
	MTMpcSisoMulti(&mpc02);
	mpc02.Update = 0;
	u = mpc02.Out;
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
	MTMpcSisoMulti(&mpc02);
	u = mpc02.Out;

	/* simulated process */
	y = a * y + b * u;
}

void _EXIT ProgramExit(void)
{
	mpc02.Enable = 0;
	MTMpcSisoMulti(&mpc02);
}
```

### Result

![Setpoint step: planned change](docs/AS6_trace.png)

*Figure 2. Setpoint step: planned change of the reference (values in controller cycles).*

Settings: P = 30, M = 5, R = 0.8, Q = 0.5, OutDeltaMax/Min = 400.

## Diagnostics and error codes

### Status codes (StatusID)

The status codes match the standard B&R codes of `MTMpcSiso` (`mtPAT_ERR_*`; see the Automation Studio Help for further details). The matching is exact for -1058004099, and the other codes are used for the same kind of situation:

- When an error occurs, `Error = 1`, `Active = 0` and `Out` remains unchanged (holds the last valid value).
- Errors are evaluated in every cycle and clear automatically once the cause is removed (`Error = 0`, `StatusID = 0`).
- When `Enable = FALSE`, both `Error` and `StatusID` are reset to 0.

| StatusID (Dec / Hex) | Constant | Description | Causes | Solution |
|---|---|---|---|---|
| -1058004099<br>(0xC0F0237D) | `mtPAT_ERR_FALSE_INTERFACE_ALLOC` | Invalid block setup / connection | • Unconnected pointer `SetValue` or `Parameter.OutRespAct0` (address 0)<br>• `WeightError < 0` or `OutMoveSuppression < 0`<br>• `WeightError = 0` and `OutMoveSuppression = 0` simultaneously<br>• `OutMin >= OutMax`<br>• `OutDeltaMax < 0` or `OutDeltaMin < 0`<br>• With `ActConstraintEnable = TRUE`, both bounds are valid and `ActMax <= ActMin` | • Assign array addresses (`SetValue := ADR(w)`, `Parameter.OutRespAct0 := ADR(ModelResponse)`, LREAL array with min. 400 elements) before setting `Enable = TRUE`<br>• Set Q and R >= 0 (at least one > 0)<br>• Ensure `OutMin < OutMax`<br>• Enter `OutDeltaMin` and `OutDeltaMax` as magnitudes >= 0<br>• Ensure `ActMin < ActMax` (disable an unused bound with \|x\| >= 1e29) |
| -1058004096<br>(0xC0F02380) | `mtPAT_ERR_NAN_INF_ON_INTERFACE` | NaN or ±Inf on an input | • `ActValue`, `OutReference`, `ActDisturbance` (only when `DisturbanceEnable = TRUE`) or the first element `SetValue[0]` contains NaN or ±Inf (faulty sensor, division by zero in the application, uninitialised variable) | • Validate and sanitise the inputs in the application (valid measurement or a fallback value on sensor fault) |
| -1058004088<br>(0xC0F02388) | `mtPAT_ERR_PROBLEM_INFEASIBLE` | Problem cannot be solved (singular Hessian) | • Matrix H could not be inverted (Gauss-Jordan: pivot < 1e-12)<br>• All model values are (nearly) zero (e.g. unpopulated `OutRespAct0`) with R = 0<br>• Extremely small or very different weights Q and R (ratio > 1e9)<br>• P smaller than transport delay + M<br>• Very large `ActSlackWeight`<br>• NaN / Inf in the model | • Check the model (g[n] non-zero, no NaN/Inf)<br>• Increase R to at least ~0.01 to 0.1 (recommended R, Q ∈ ⟨0; 10⟩)<br>• Increase `PredictionHorizon` (P > transport delay + M)<br>• Decrease `ControlHorizon` (3 to 5)<br>• Leave `ActSlackWeight` at 0 (automatic weight) |
| -1058004086<br>(0xC0F0238A) | `mtPAT_ERR_SOLUTION_CONTAIN_NAN` | QP solution contains NaN | • Unsuitable model or parameters, e.g. NaN / Inf in `SetValue` or `SetDisturbance` after the first element, in `OutRespAct0` / `DistRespAct0`, or in parameters | • Check trajectories, models and parameters<br>• The control output is held in this step and the warm start (lambda) is reset<br>• After the fix the block resumes automatically; if the error is in the matrices (NaN in the model), trigger an `Update` |
| -1058004085<br>(0xC0F0238B) | `mtPAT_ERR_SOLUTION_CONTAIN_INF` | QP solution contains ±Inf | • Same causes as -1058004086 | • Same solution as -1058004086 |

Order of evaluation: pointers and parameters (-1058004099) → NaN / Inf on inputs (-1058004096) → singular Hessian (-1058004088) → NaN / Inf in the QP solution (-1058004086 / -1058004085).

Other B&R codes of `MTMpcSiso` (memory allocation, sample time, maximum iterations, conflicting constraints, …) are not used: the memory is static and the solver is the library's own.

### Additional notes

- **Disturbance model pointer.** `DistRespAct0` is not checked for 0 – if it is 0, disturbance compensation is not used. When `DisturbanceEnable = TRUE`, it must point to an array with at least 400 elements.
- **Horizon clamping.** Out-of-range horizons do not raise an error; the block clamps them (P to 1 .. `MAX_HOR`, M to 1 .. `MAX_CTRL`, M <= P). The values actually applied can be inspected in `inst.BasicAdjustment`. (Difference vs. B&R: B&R strictly requires R > 0, this library accepts R = 0 with Q > 0.)
- **Solver convergence.** The default active-set solver finishes in a finite number of steps (typically 5 – 20) and satisfies the optimality conditions to about 1e-9. A failure to converge is not reported as an error: the control action is always clipped to the limits. Solution quality can be monitored via `Internal.ConstrViol` (maximal violation of the QP constraints before clipping, 0 = OK) and `Internal.Iter` (number of solver steps in the last cycle).
- **`Internal.Iter`.** It is the number of steps of the solver that produced the result of the last cycle: `0` means the unconstrained solution was feasible and no solver ran; a value `> 0` is the number of add / drop steps of the active-set solver (typically 1 – 20, roughly the number of active constraints), or, if the fallback was used, the number of Hildreth sweeps (up to 120 / 150). A value of a few units therefore does not mean an error. The value is rewritten every controller cycle, so a slow Watch or Trace shows only a few of the values of a setpoint step (for example 5, 5, 3).

### Monitoring for tuning and commissioning

```c
/* Monitoring of the QP solution quality: constraint violation after the solver */
#define VIOL_TOL 1e-3   /* tolerance of the constraint violation - set according to the scale of u and y */

mpcSolverFail = (mpc02.Internal.ConstrViol > VIOL_TOL);   /* BOOL: solution violates the constraints */
if (mpcSolverFail) {
	mpcSolverFailCount++;                                  /* UDINT: number of steps with a violation */
}
if (mpc02.Internal.ConstrViol > mpcViolMax) {
	mpcViolMax = mpc02.Internal.ConstrViol;                /* LREAL: largest violation */
}
```

## QP solver

| | Dual active set (Goldfarb–Idnani) – default | Hildreth's dual iteration (`MPC_QP_GI 0`) |
|---|---|---|
| Result | exact in a finite number of steps | approximate, limited to 120 / 150 sweeps |
| Typical effort | 5 – 20 steps | up to the sweep limit in most steps with active constraints |
| Behaviour in aggressive tuning (small R, large M) | optimality conditions satisfied (~1e-9) | frequently does not converge, a violated constraint is clipped afterwards |

Both variants first test whether the unconstrained solution already satisfies all constraints and skip the solver in that case.

**Fallback.** The active-set method is always the first solver. If it fails numerically (rare: lost dependence of constraints, step limit exceeded, no solution found), the block discards its result and automatically solves the same step with Hildreth's iteration, even with `MPC_QP_GI 1`. In the tests carried out (setpoint steps, soft constraints, random references, M up to 20) the fallback was never used. With `MPC_QP_GI 0` only Hildreth's iteration is compiled in. Measurements on a PC (virtual Xeon 2.1 GHz, P = 30, M = 5 … 20, constraints active) gave 5 – 20 µs per step for the active-set method and 20 – 700 µs for Hildreth's iteration.

## Performance

Measured on the target PLC **5PPC3100.KBU3** (Online → Profiler, Cyclic #1, Ts = 10 ms; the whole task including the controller), setpoint steps 0 / 16000 / 20000, `OutDeltaMax = 400`:

| Settings | Average | Maximum | CPU load |
|---|---|---|---|
| P = 30, M = 5, R = 0.8, Q = 0.5 | 29.07 µs | 29.37 µs | 0.293 % |
| P = 30, M = 10, R = 2, Q = 1 | 32.32 µs | 32.89 µs | 0.312 % |

The time is dominated by the free response (about P × 200 multiplications); increasing M from 5 to 10 adds about 3 µs. The matrices are computed only on the first call and at `Update` (tens of microseconds, once).

## Limitations

- **Memory.** The memory of one instance is about 140 kB for `MAX_CTRL = 20` and `MAX_ACON = 10`, plus about 6.4 kB of other internal data, and it scales linearly with the number of instances. It grows roughly quadratically with `MAX_CTRL` and `MAX_ACON` (about 0.67 MB for `MAX_CTRL = 50`); for a large number of instances choose a small `MAX_CTRL`. The array sizes in `Types.typ` (`MTMpcSisoMultiWorkType`) must match the constants in `DMCsisoMulti.c`; a mismatch is detected at compile time.
- **Maximum horizons.** The control horizon is limited by `MAX_CTRL` (default 20); the prediction horizon P ≤ 200 and the model length of 400 samples are fixed.
- **Soft constraints** of the controlled variable are checked at up to `MAX_ACON` (default 10) points of the prediction horizon.
- **Not available:** `ConditionNr` (always 0) and the B&R-specific separate error codes for iteration limit and conflicting constraints.


## Related Libraries

* **[DMCsiso](https://github.com/jozoh-plc/DMCsiso)** – Single-Instance SISO DMC library
* **[DMCmimoM](https://github.com/jozoh-plc/DMCmimoM)** – Multi-Instance MIMO DMC library

