
#include <bur/plctypes.h>

#ifdef _DEFAULT_INCLUDES
	#include <AsDefault.h>
#endif

/* ----------------------------------------------------------------------------
   Minimal example of using the DMCsisoM function block (SISO DMC predictive
   controller). The controlled process is simulated by a first-order difference
   equation, so the example runs in ArSim without any hardware.
   Set the required value w (and planned_trajectory) in the watch window.
   ---------------------------------------------------------------------------- */

/* Amount of memory to be allocated for heap storage; must be specified for every ANSI C++ program (not needed here) */
//unsigned long bur_heap_size = 0xFFFF;

void _INIT ProgramInit(void)
{
	/* Controller set-up and the initial build of the controller matrices */
	mpc02.Enable = 1;                          /* enable the function block */
	mpc02.Update = 1;                          /* request the update (build) of the controller matrices */

	/* Step response of the process: s(0) = 0, s(1) = b, s(2) = a*b + b, ...
	   (here the step response of the same first-order model that simulates the process below) */
	for (i = 0; i < 400; i++) {
		f0y[i] = s;
		s = a * s + b;
	}

	mpc02.Parameter.OutRespAct0 = f0y;         /* link to the process model (step response, 400 samples) */
	mpc02.Parameter.DistRespAct0 = f0z;        /* link to the disturbance model (step response); f0z stays all zero = not used */

	mpc02.Parameter.CycleFactor = 1;           /* integer; 1 = the controller runs in the same cyclic class in which the step response was measured */
	mpc02.Parameter.OutSamplesMerge = 1;       /* 1 = do not merge samples in the control horizon */
	mpc02.Parameter.FIRModel = 0;              /* 0 = step response model */

	mpc02.Parameter.PredictionHorizon = 30;    /* P: prediction horizon (samples) */
	mpc02.Parameter.ControlHorizon = 5;        /* M: control horizon (number of free control increments) */
	mpc02.Parameter.OutMoveSuppression = 0.8;  /* R: weight of the control increments (larger = smoother, slower) */
	mpc02.Parameter.WeightError = 0.5;         /* Q: weight of the control error */
	mpc02.Parameter.OutMax = 32700.0;          /* upper limit of the manipulated variable u */
	mpc02.Parameter.OutMin = -32700.0;         /* lower limit of the manipulated variable u */
	mpc02.Parameter.OutDeltaMax = 400.0;       /* max. increase of u per cycle (rate limit, magnitude >= 0) */
	mpc02.Parameter.OutDeltaMin = 400.0;       /* max. decrease of u per cycle (rate limit, entered as a positive number) */

	mpc02.SetValue     = SetTrajectory;        /* array of references over the horizon (pointer, linked once) */
	mpc02.ActValue     = y;                    /* measured variable */
	mpc02.OutReference = u;                    /* actual control action from the previous cycle */
	DMCsisoM(&mpc02);                          /* first call: the controller matrices are built */
	mpc02.Update = 0;                          /* the update request is a rising edge, clear it */
	u = mpc02.Out;                             /* manipulated variable for the process */
}

void _CYCLIC ProgramCyclic(void)
{
	/* Reference over the horizon. SetTrajectory[0] is the current reference,
	   the block uses the first P elements (PredictionHorizon) of the array. */
	if (!traj_init || planned_trajectory != planned_trajectory_old)
	{
		for (i = 0; i < 200; i++) SetTrajectory[i] = w;   /* (re)initialise the whole array with w, also when the mode is switched */
		traj_init = 1;
	}
	planned_trajectory_old = planned_trajectory;

	if (!planned_trajectory)                   /* immediate change: the whole array = w */
	{
		for (i = 0; i < 200; i++) SetTrajectory[i] = w;
	}
	else                                       /* planned change: shift and write the new value to the end of the array */
	{
		/* A new w reaches SetTrajectory[0] after 199 cycles, but the controller
		   sees it already P-1 cycles earlier and prepares for it (anticipation). */
		for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
		SetTrajectory[199] = w;
	}

	/* Controller */
	mpc02.ActValue     = y;                    /* measured variable */
	mpc02.OutReference = u;                    /* control action actually applied in the previous cycle (bumpless tracking) */
	DMCsisoM(&mpc02);
	u = mpc02.Out;                             /* new manipulated variable */

	/* Simulated process: first-order system y(k+1) = a*y(k) + b*u(k) */
	y = a * y + b * u;


	
	/* DIAGNOSTICS: Monitoring the quality of the QP solution: constraint violation after a fallback QP solver iteration */
	#define VIOL_TOL 1e-3                      /* constraint violation tolerance - set according to the scale of u and y */
	mpcSolverFail = (mpc02.Internal.ConstrViol > VIOL_TOL);   /* BOOL: the iteration did not converge */
	if (mpcSolverFail) {
		mpcSolverFailCount++;                  /* UDINT: number of steps with a failure */
	}
	if (mpc02.Internal.ConstrViol > mpcViolMax) {
		mpcViolMax = mpc02.Internal.ConstrViol;   /* LREAL: the largest violation so far */
	}
	no_of_iteration = mpc02.Internal.Iter;     /* UDINT: number of solver iterations in the last cycle */
}

void _EXIT ProgramExit(void)
{
	mpc02.Enable = 0;                          /* disable the function block */
	DMCsisoM(&mpc02);
}
