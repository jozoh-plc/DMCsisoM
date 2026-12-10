# DMCsisoM – Multi-Instance SISO $\color{green}{\textbf{DMC}}$ Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm with **multi-instance support** for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.


## Overview

* **MPC Algorithm Type:** Dynamic Matrix Control - DMC
* **Cost functon:**  $$J(\mathbf{x}) = Q \sum_{j=1}^{P} \left[ \hat{y}(k+j \mid k) - w(k+j) \right]^2 + R \sum_{i=0}^{M-1} \Delta u(k+i)^2$$
* **Control Type:** SISO (1 manipulated variable, 1 controlled variable)
* **Architecture:** Multiple-instance (not restricted)
* **QP solver:**  Quadratic Programming (QP) with constraints imposed. Two independent solver methods are used as fallback: If the first fails numerically, a second iterative one is used.
* **Target Platform:** B&R Automation Studio 6
*  **Programming language:** ANSI C, CPP

## Installation

1. Click the green **Code** button above and select **Download ZIP**.
2. Extract the downloaded `DMCsisoM-main.zip` archive and rename the inner folder from `DMCsisoM-main` to **`DMCsisoM`**.
3. Open your project in **B&R Automation Studio 6**.
4. In the *Logical View*, right-click on **Libraries** and select **Import Library** (Existing Library).

<p align="center">
  <img src="docs/import_library.png" alt="ADD lib to the folder Libraries in AS6" width="691"><br>
  <em>Adding the library - unzip and rename folder to DMCsisoM.</em>
</p>

## Using the Library
Implementation in ANSI C.

### Adding a library to a project and using it in a program

The folder of the library `DMCsisoM` is copied to the project (*Logical View*, node **Libraries**) or added via **Add Object / Import Existing Object**. In the source file of the ANSI C task, `#include <DMCsisoM.h>` is added (unless the development environment inserts it automatically). 

The instance of the block and the arrays for the model and the reference trajectory are declared in the variable file (`Variables.var`), for example:

```iecst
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

### Preparing the Process Model

The model is obtained by identifying the step response of the process (by a step on the input or by estimation from measurements) with the sampling period $T_s$ equal to the controller period. The following rules apply when building it:

* The first element `OutRespAct0[0]` corresponds to $s_0 = 0$ and the second one, $s_1$, is the effect of the control action in the next sample (convention Eq. ```c s_0=0,  s_n=s_(N-1)  "for" n≥N ```); if the process has a transport delay, the first several values are zero.
* After settling ($n \ge N_h \approx 200$) the values should be constant; if possible, fill the rest of the array with the last value.
* The response is expressed in units of the controlled variable per unit of the control action, in the same units as `ActValue`, `Out` and `SetValue`.
* If the impulse response is available, set `FIRModel = TRUE`.

For simulation purposes a first-order model is generated according to Eq.: ```c s_n=b (1+a+⋯+a^(n-1) )=b (1-a^n)/(1-a),  K_p=(lim)┬(n→∞) s_n=b/(1-a)``` .

```c
double a = 0.92563990, b = 0.07416763, s = 0.0;
for (i = 0; i < 400; i++) { f0y[i] = s; s = a * s + b; }   /* s0 = 0, s1 = b, ... */
```

### Specifying the Reference Trajectory

The application program builds the array `SetTrajectory` before calling the block. In accordance with Section 2.8 two modes are used, switched by the variable `planned_trajectory`. When the mode changes and at start-up the array is filled with the current value `w`, so that no stale values remain in it that would otherwise be "shifted" into the controller window:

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

/* ... call MTMpcSisoLite(&mpc01) ... */

if (planned_trajectory)            /* planned change: shift and write to the end of the array */
{
    for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
    SetTrajectory[199] = w;
}
```

The order is important: in the planned mode the array is shifted and refilled **after** the block call, as described by Eq. ```c "SetValue" [i](k)=w_cmd (k-1-(i_w-i)),  i=0,…,i_w ```. In the immediate mode the array is filled **before** the call. If `CycleFactor > 1` is used, the shift in the planned mode should be performed only in the cycles in which the controller was actually recomputed.

**Choice of the mode:**

* **Immediate change** is simple and has no latency: for the controller a change of the reference is a step at the current instant. For large steps and small rate limits it reaches the target fastest from the instant of the command.
* **Planned change** adds latency between the command and the controller input, but the controller uses it for a smoother rise and for reaching the target at the instant of the reference change, provided the horizons are sufficient. It is suitable for profiles known in advance (ramps, positioning, synchronization). Writing to an index $i_w < 199$ shortens the latency; $i_w$ is then chosen from the interval $[P - 1, 199]$.

**Immediate and Planned Change**

Fig. 1 compares the two modes of specifying the reference with the basic setting.

<p align="center">
  <img src="docs/planned_vs_immediate operations.png" alt="Setpoint step: immediate and planned change" width="604"><br>
  <em>Figure 1. Setpoint step: immediate and planned change of the reference (values in controller cycles).</em>
</p>

### Controller tunning
A good starting point is setting P to roughly two to three times the dominant time constant of the process in samples, a small M (3 to 5), and an R/Q ratio in the range of 1 to 3. A prerequisite for good behavior is an accurate model of the controlled system. When there is a larger model–process mismatch, it is advisable to increase R and decrease M so the controller is less sensitive. 

### Complete Calling Example

Appendix A contains a complete example of the task. The essential part of the Main program:

```c
void _INIT ProgramInit(void)
{
	/* Nastavenie parametrov MPC a úvodná inicializácia matíc regulátora */
	mpc02.Enable = 1; /* povolenie funkčného bloku */
	mpc02.Update = 1; /* povoliť žiadosť o aktualizáciu matíc*/
	//mpc02.SetValue = SetTrajectory; /* prepojenie trajektórie požadovanej hodnoty so zodpovedajúcim referenčným vstupom MTMpcSisoLite */
	//mpc02.OutReference = 0.0;
		
	for (i = 0; i < 400; i++) {
		f0y[i] = s; s = a * s + b; 
	}   /* s0 = 0, s1 = b, ... */
	
	mpc02.Parameter.OutRespAct0 = f0y; /* link na model dynamiky (prechodová charakteristika) */
	mpc02.Parameter.DistRespAct0 = f0z; /* link na model dynamiky rušenia(prechodová charakteristika) */

	mpc02.Parameter.CycleFactor = 1;           /* celé číslo, 1 = regulátor beží v rovnakej cyklickej triede, v akej bola nameraná PCH */
	mpc02.Parameter.OutSamplesMerge = 1; 	/* 1 = nezlučovať vzorky v riadiacom horizonte */

	mpc02.Parameter.FIRModel = 0; /* 0 = Prechodova charakteristika */
	mpc02.Parameter.PredictionHorizon = 30;
	mpc02.Parameter.ControlHorizon  = 5;
	mpc02.Parameter.OutMoveSuppression = 0.8;
	mpc02.Parameter.WeightError        = 0.5;
	mpc02.Parameter.OutMax = 32700.0;  
	mpc02.Parameter.OutMin = -32700.0;
	mpc02.Parameter.OutDeltaMax = 400.0; 
	mpc02.Parameter.OutDeltaMin = 400.0;

	mpc02.SetValue     = SetTrajectory;    /* array of references */
	mpc02.ActValue     = y;                /* measured variable */
	mpc02.OutReference = u;                /* actual control action from the previous cycle */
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
	//mpc02.Update = 0;
	u = mpc02.Out;


	/* simulated process */
	y = a * y + b * u;

	
	/* Sledovanie kvality riesenia QP: porusenie obmedzeni po iteracii */
#define VIOL_TOL 1e-3   /* tolerancia porusenia obmedzeni - nastav podla mierky u a y */

	mpcSolverFail = (mpc02.Internal.ConstrViol > VIOL_TOL);   /* BOOL: iteracia neskonvergovala */
	if (mpcSolverFail) {
		mpcSolverFailCount++;                                  /* UDINT: pocet krokov s chybou */
	}
	if (mpc02.Internal.ConstrViol > mpcViolMax) {
		mpcViolMax = mpc02.Internal.ConstrViol;                /* LREAL: najvacsie porusenie */
	}
	
	
}

void _EXIT ProgramExit(void)
{
	// Insert code here 
	mpc02.Enable = 0;
	MTMpcSisoMulti(&mpc02);
}
```

**Result**
<p align="center">
  <img src="docs/AS6_trace.png" alt="Setpoint step: planned change" width="523"><br>
  <em>Figure 2. Setpoint step: planned change of the reference (values in controller cycles).</em>
</p>
Settings: P = 30, M = 5, R = 0,8, Q = 0,5, OutDeltaMax/Min = 400

## Diagnostics and Error Codes

### Status Codes (`StatusID`)
The status codes match standard B&R codes (`MTMpcSiso`, `mtPAT_ERR_*`; see Automation Studio Help for further details):

* When an error occurs, `Error = 1`, `Active = 0`, and `Out` remains unchanged (holds the last valid value).
* Errors are evaluated in every cycle and clear automatically once the underlying cause is resolved (`Error = 0`, `StatusID = 0`).
* When `Enable = FALSE`, both `Error` and `StatusID` are reset to `0`.

| StatusID (Dec / Hex) | Constant | Description | Causes | Solution |
| :--- | :--- | :--- | :--- | :--- |
| `-1058004099`<br>(`0xC0F0237D`) | `mtPAT_ERR_FALSE_INTERFACE_ALLOC` | Invalid block setup / connection | • Unconnected pointer `SetValue` or `Parameter.OutRespAct0` (address `0`)<br>• `WeightError < 0` or `OutMoveSuppression < 0`<br>• `WeightError = 0` and `OutMoveSuppression = 0` simultaneously<br>• `OutMin >= OutMax`<br>• `OutDeltaMax < 0` or `OutDeltaMin < 0`<br>• With `ActConstraintEnable = TRUE`, both bounds are valid and `ActMax <= ActMin` | • Assign array addresses (`SetValue := ADR(w)`, `Parameter.OutRespAct0 := ADR(ModelResponse)`, `LREAL` array with min. 400 elements) before setting `Enable = TRUE`<br>• Set `Q` and `R >= 0` (at least one `> 0`)<br>• Ensure `OutMin < OutMax`<br>• Enter `OutDeltaMin` and `OutDeltaMax` as magnitudes `>= 0`<br>• Ensure `ActMin < ActMax` (disable an unused bound using `\|x\| >= 1e29`) |
| `-1058004096`<br>(`0xC0F02380`) | `mtPAT_ERR_NAN_INF_ON_INTERFACE` | `NaN` or `±Inf` on input | • `ActValue`, `OutReference`, `ActDisturbance` (only when `DisturbanceEnable = TRUE`), or the first element `SetValue[0]` contains `NaN` or `±Inf` (faulty sensor, division by zero in application, uninitialized variable) | • Validate and sanitize inputs in the application (provide valid measurements or a fallback value on sensor fault) |
| `-1058004088`<br>(`0xC0F02388`) | `mtPAT_ERR_PROBLEM_INFEASIBLE` | Problem cannot be solved (singular Hessian) | • Matrix `H` could not be inverted (Gauss-Jordan: `pivot < 1e-12`)<br>• All model values are (nearly) zero (`OutRespAct0` contains no response, e.g., unpopulated array) with `R = 0`<br>• Extremely small or vastly different weights `Q` and `R` (ratio `> 1e9`)<br>• `P` is smaller than transport delay + `M`<br>• Very large `ActSlackWeight`<br>• `NaN` / `Inf` in the model | • Check the model (`g[n]` non-zero, without `NaN`/`Inf`)<br>• Increase `R` (`OutMoveSuppression`) to at least `~0.01` to `0.1` (recommended `R, Q ∈ <0; 10>`)<br>• Increase `PredictionHorizon` (`P >` transport delay + `M`)<br>• Decrease `ControlHorizon` (`3` to `5`)<br>• Leave `ActSlackWeight` at `0` (automatic weight) |
| `-1058004086`<br>(`0xC0F0238A`) | `mtPAT_ERR_SOLUTION_CONTAIN_NAN` | QP solution contains `NaN` | • Unsuitable model or controller parameterization (e.g., `NaN` / `Inf` in trajectory `SetValue` or `SetDisturbance` past the first element, in responses `OutRespAct0` / `DistRespAct0`, or in parameters) | • Check trajectories, models, and parameters<br>• Control output is held unchanged during this step and warm start (`lambda`) is reset<br>• After fixing, the block resumes automatically; if the error is in the matrix (`NaN` in model), trigger an `Update` |
| `-1058004085`<br>(`0xC0F0238B`) | `mtPAT_ERR_SOLUTION_CONTAIN_INF` | QP solution contains `±Inf` | • Same causes as `-1058004086` (`mtPAT_ERR_SOLUTION_CONTAIN_NAN`) | • Same solution as `-1058004086` (`mtPAT_ERR_SOLUTION_CONTAIN_NAN`) |

**Program for tunning and monitoring the actual state of the solver**
It is possible to monitor the quality,  iteration counts and solver switches.
```c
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

* **Evaluation Order:** Checks are performed in the following sequence:
  1. Pointers and parameters (`-1058004099`)
  2. `NaN` / `Inf` on inputs (`-1058004096`)
  3. Singular Hessian (`-1058004088`)
  4. `NaN` / `Inf` in the QP solution (`-1058004086` / `-1058004085`)
* **Disturbance Model Pointer:** `DistRespAct0` is not checked for `0`—if set to `0`, disturbance compensation is not used. When `DisturbanceEnable = TRUE`, it must point to an array with at least 400 elements.
* **Horizon Clamping:** Out-of-range horizons do not trigger an error; the block automatically clamps them (`P` to `1 .. MAX_HOR`, `M` to `1 .. MAX_CTRL`, and `M <= P`). The actual applied values can be inspected in `inst.BasicAdjustment`. *(Difference vs. standard B&R: B&R strictly requires `R > 0`.)*
* **Solver Convergence:** Failure of the QP to converge is **not** reported as an error, as output clamping always keeps the control action within limits. Solution quality can be monitored via `Internal.ConstrViol` and `Internal.Iter`.


## Main features 

* **Independent controllers.** Each instance is an independent variable; different instances can have different models, horizons, and limits.
* **Ensuring correct functionality:** Two independent solver methods are used. The code (optimization task) will not crash or throw an error; instead, it takes the current best approximation of the vector W->x, and a subsequent function strictly clips it to safe limits—defined by OutMin/Max and OutDeltaMin/Max—ensuring that any control action applied to the process remains safe at all times.
* **Planned trajectory:** Support for planned reference trajectory (200 samples).
* **Performance.** $\color{green}{\textbf{The algorithm is fast and precise}}$, with a measured execution time of 30 µs on the target platform 5PPC3100.KBU3 (Online → Profiler) under baseline settings (P = 30, M = 5, R = 0.8, Q = 0.5, steps 0 / 16000 / 20000, OutDeltaMax = 400).

## Limitations of the Implementation

* **Memory.** Memory usage scales linearly with the number of instances; for a large number of instances, it is recommended to choose a small `MAX_CTRL`.
* **Maximum horizons.** The control horizon is limited by the constant `MAX_CTRL` (default `20`); the prediction horizon $P \le 200$ and the model length of `400` samples remain unchanged.


## Related Libraries

* **[DMCsiso](https://github.com/jozoh-plc/DMCsiso)** – Single-Instance SISO DMC library
* **[DMCmimoM](https://github.com/jozoh-plc/DMCmimoM)** – Multi-Instance MIMO DMC library

