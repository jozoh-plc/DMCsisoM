/*****************************************************************************************
 * Multi-Instance SISO DMC Library for B&R Automation Studio 6
 * Library:       DMCsisoM (function block MTMpcSisoMulti, replacement for unsupported MTMpcSiso)
 * Platform:      B&R Automation Studio 6 / Automation Runtime 6 (tested on 5PPC3100.KBU3),
 *                ANSI C, no dynamic memory allocation (malloc) and no static variables
 * Description:   Single-Input Single-Output (SISO) Dynamic Matrix Control (DMC) predictive controller
 * Author:        Jozef Hrbcek (c) 
 *
 * Key features:
 *   - Non-parametric model based on step or impulse (FIR) response,
 *     400 samples (MAX_RESP), prediction horizon up to 200 samples (MAX_HOR).
 *   - Model correction from measurement (integral action against unmeasured disturbances) and optional
 *     feedforward compensation of measured disturbance (DisturbanceEnable).
 *   - Immediate setpoint change or planned trajectory (SetTrajectory, preview).
 *   - Bumpless transfer: OutReference, Out and increment history are taken over from the process
 *     upon enable / Update.
 *   - Quadratic Programming (QP) with constraints imposed. 
 *     Two solver methods are used as fallback: If the first fails numerically, a second iterative one is used.
 *   - Hard control action constraints: OutMin / OutMax (amplitude) and OutDeltaMin / OutDeltaMax
 *     (rate of change) for each element of the control horizon.
 *   - Soft constraints on the controlled variable ActMin / ActMax using slack variables
 *     (weight ActSlackWeight, 0 = automatic large weight; output Slack = violation magnitude).
 *     Enabling constraints is done via parameter ActConstraintEnable (applied via Update).
 *     Bounds with |value| >= 1e29 are ignored.
 *   - OutSamplesMerge: merging control action samples (free increments only at steps 0, nm,
 *     2nm, ...), increasing the effective control horizon without increased computation.
 *   - Re-entrancy / multi-instance support: all working memory is in the instance variable (Internal.Work),
 *     no global state - any number of instances in different tasks / cyclic classes.
 *
 * Design (tuning):
 *   - P (PredictionHorizon) should cover the dominant part of the step response, M (ControlHorizon)
 *     typically 3 to 5; small M removes overshoot, large M speeds up response.
 *   - R (OutMoveSuppression) damps control moves (typically range 0.1 to 10); Q (WeightError) control error weight (typically range 0.5 to 2).
 *
 * Memory footprint (per 1 instance, MAX_CTRL = 20, MAX_ACON = 10):
 *   - Working memory Internal.Work is static and its size does NOT depend on enabled constraints:
 *     17,880 LREAL values = 143,040 B (approx. 140 kB), of which matrix P_dual (MAX_CON^2) is 80 kB.
 *   - Remainder of Internal (ActPrd, OutDeltaOpt, OutDeltaScdOld, DistDeltaScdOld) approx. 6.4 kB.
 *   - Memory grows approximately quadratically with MAX_CTRL and MAX_ACON: for MAX_CTRL = 50, Work
 *     is approx. 0.67 MB. The instance does not burden the task stack (it is a data variable in memory).
 *   - Input/output arrays (OutRespAct0, DistRespAct0, SetTrajectory...) are additional.
 *
 * Computational load and timing:
 *   - Verified in cyclic class with Ts = 10 ms.
 *   - Matrices (H^-1, C, E, P) are computed only on first call, parameter change and on Update;
 *     in a normal cycle it is only free response, gradient and (if needed) solving QP via dual active-set
 *     method (Goldfarb-Idnani, typically 5 - 20 steps). Hildreth iteration (MPC_QP_GI = 0)
 *     is kept only as a fallback on G-I numerical fault and for comparison.
 *   - MEASUREMENT on PC (virtual Xeon 2.1 GHz, -O2, P = 30; not a measurement on 5PPC3100):
 *       * without active constraints (free response + gradient): ~ 5 us,
 *       * constraints active, M = 5:  ~ 5 - 8 us (max. ~ 30 us),
 *       * constraints active, M = 10: ~ 7 us; M = 20 with soft output constraints: ~ 19 us (max. ~ 77 us).
 *     Hildreth iteration on the same tasks: 21 - 700 us (max. ~ 1 ms at M = 20), hence not default.
 *     On 5PPC3100 (i7-7600U) expect the same order of magnitude; Update (recalculation of H, H^-1, E, P) ~ 20 - 100 us.
 *     Grows approximately linearly with P and history length, and slightly with increasing number of active constraints.
 *   - Actual time on target can be measured in Automation Studio: Profiler (Online -> Profiler)
 *     or Cycle time / Max. execution time values in Task Class #1.
 *
 * Status codes (StatusID) - matching B&R codes (MTMpcSiso, mtPAT_ERR_*), details in AS Help:
 *   On error, Error = 1, Active = 0 and Out does not change (remains last valid value).
 *   Error is evaluated in every cycle and disappears automatically once causes are removed (Error = 0, StatusID = 0).
 *
 *   -1058004099 (0xC0F0237D)  mtPAT_ERR_FALSE_INTERFACE_ALLOC - invalid block setup / connection
 *       Causes:   unconnected pointer SetValue or Parameter.OutRespAct0 (address 0); WeightError < 0
 *                 or OutMoveSuppression < 0; simultaneously WeightError = 0 and OutMoveSuppression = 0;
 *                 OutMin >= OutMax; OutDeltaMax < 0 or OutDeltaMin < 0; with ActConstraintEnable = TRUE
 *                 both bounds are valid and ActMax <= ActMin.
 *       Solution: assign array addresses (SetValue := ADR(w); Parameter.OutRespAct0 := ADR(ModelResponse),
 *                 LREAL array with min. 400 elements) before Enable = TRUE; Q and R >= 0 (at least one > 0);
 *                 OutMin < OutMax; enter OutDeltaMin and OutDeltaMax as magnitudes >= 0; ActMin < ActMax
 *                 (disable unused bound with value |x| >= 1e29).
 *       Note:     DistRespAct0 is not checked for 0 - if 0, disturbance is not used. With
 *                 DisturbanceEnable = TRUE it must point to an array with min. 400 elements.
 *                 Out-of-range horizons are not reported, the block clamps them (P 1 .. MAX_HOR, M 1 .. MAX_CTRL,
 *                 M <= P); used values are in inst.BasicAdjustment. Difference vs B&R: B&R requires R > 0.
 *   -1058004096 (0xC0F02380)  mtPAT_ERR_NAN_INF_ON_INTERFACE - NaN or +-Inf on input
 *       Causes:   ActValue, OutReference, ActDisturbance (only if DisturbanceEnable = TRUE) or
 *                 first element SetValue[0] has value NaN or +-Inf (faulty sensor, division by zero
 *                 in application, uninitialized variable).
 *       Solution: handle inputs in application (valid measurement, fallback value on sensor fault).
 *   -1058004088 (0xC0F02388)  mtPAT_ERR_PROBLEM_INFEASIBLE - problem cannot be solved (singular Hessian)
 *       Causes:   matrix H could not be inverted (Gauss-Jordan: pivot < 1e-12): all model values are
 *                 (nearly) zero (OutRespAct0 contains no response, e.g. unpopulated array) with R = 0; extremely
 *                 small or very different weights Q and R (ratio > 1e9); P smaller than transport delay + M;
 *                 very large ActSlackWeight; NaN / Inf in model.
 *       Solution: check model (g[n] non-zero, without NaN/Inf); increase R (OutMoveSuppression) at least to
 *                 ~0.01 to 0.1 (recommended R, Q = <0; 10>); increase PredictionHorizon (P > transport
 *                 delay + M); decrease ControlHorizon (3 to 5); leave ActSlackWeight at 0 (automatic weight).
 *   -1058004086 (0xC0F0238A)  mtPAT_ERR_SOLUTION_CONTAIN_NAN - QP solution contains NaN
 *   -1058004085 (0xC0F0238B)  mtPAT_ERR_SOLUTION_CONTAIN_INF - QP solution contains +-Inf
 *       Causes:   unsuitable model or controller parameterization (e.g. NaN / Inf in trajectory SetValue
 *                 or SetDisturbance past first element, in responses OutRespAct0 / DistRespAct0, or
 *                 in parameters). Control output is not changed in this step and warm start (lambda) is reset.
 *       Solution: check trajectories, models and parameters; after fix block continues on its own, on error
 *                 in matrix (NaN in model) Update is needed.
 *   Failure of Hildreth iteration to converge is NOT reported as an error (clamping always keeps output within
 *   limits); solution quality is shown by Internal.ConstrViol and Internal.Iter.
 *   Check order: pointers and parameters (-1058004099), NaN / Inf of inputs (-1058004096),
 *   singular Hessian (-1058004088), NaN / Inf in solution (-1058004086 / -1058004085).
 *   With Enable = FALSE both Error and StatusID are reset to zero. B&R codes -1058004100 .. -1058004097, -1058004094,
 *   -1058004093 .. -1058004089 and -1058004087 are not used here (memory is static, solver is custom).
 *
 * Note:         Array dimensions in Types.typ (MTMpcSisoMultiWorkType) must match
 *                constants MAX_RESP, MAX_HOR, MAX_CTRL and MAX_ACON (verified by macro MPC_CHECK).
 *                File encoding is cp1250 (CRLF).
 * Last modified:  8.12.2026
 *****************************************************************************************/

#include <bur/plctypes.h>
#include <math.h>
#include <string.h>
#include <float.h>

#ifdef __cplusplus
	extern "C"
	{
#endif
#include "DMCsisoM.h"
#ifdef __cplusplus
	};
#endif

/* Stavove kody (zhodne s B&R MTMpcSiso) */
#define MPC_ERR_FALSE_INTERFACE_ALLOC  (-1058004099)   /* 0xC0F0237D neplatne parametre / nulovy smernik */
#define MPC_ERR_NAN_INF_ON_INTERFACE   (-1058004096)   /* 0xC0F02380 NaN / Inf na vstupe */
#define MPC_ERR_PROBLEM_INFEASIBLE     (-1058004088)   /* 0xC0F02388 singularny Hessian */
#define MPC_ERR_SOLUTION_CONTAIN_NAN   (-1058004086)   /* 0xC0F0238A NaN v rieseni */
#define MPC_ERR_SOLUTION_CONTAIN_INF   (-1058004085)   /* 0xC0F0238B Inf v rieseni */
#define MPC_IS_NAN(v)  ((v) != (v))
#define MPC_IS_BAD(v)  (((v) != (v)) || ((v) > DBL_MAX) || ((v) < -DBL_MAX))   /* NaN alebo +-Inf */

#define MAX_RESP 400
#define MAX_HOR  200
#ifndef MAX_CTRL
#define MAX_CTRL 20            /* max. riadiaci horizont M (pamat Work na instanciu ~140 kB; pre 50 je to ~0.67 MB) */
#endif
#ifndef MAX_ACON
#define MAX_ACON 10            /* max. pocet bodov horizontu, v ktorych sa kontroluje ActMax / ActMin (pre kazdu hranicu) */
#endif
#define MAX_VAR  (MAX_CTRL + 2)                 /* nezname QP: M prirastkov + 2 slack premenne (ActMax, ActMin) */
#define MAX_CON  (4 * MAX_CTRL + 2 * MAX_ACON)  /* nerovnosti: 4*M (du/dt, u) + body ActMax a ActMin */

/* ----------------------------------------------------------------------------------------
   VIACERO INSTANCII
   Vsetka pracovna pamat bloku (model, matice H, H^-1, C, E, P, pracovne vektory) je ulozena
   priamo v premennej instancie (Internal.Work, typ MTMpcSisoMultiWorkType v Types.typ).
   Funkcia nema ziadny staticky ani globalny stav, preto je bezpecna pre lubovolny pocet instancii
   aj pre volanie z viacerych taskov.

   POZOR: rozmery poli v Types.typ (MTMpcSisoMultiWorkType) musia zodpovedat konstantam nizsie.
   Pri zmene MAX_CTRL alebo MAX_ACON treba upravit aj Types.typ - nezhodu zachyti MPC_CHECK pri preklade.
   Rozmery: MAX_VAR = MAX_CTRL + 2, MAX_CON = 4*MAX_CTRL + 2*MAX_ACON.
   ---------------------------------------------------------------------------------------- */
typedef MTMpcSisoMultiWorkType MtmpcWork;

#define MPC_CHECK(name, count) typedef char mpc_chk_##name[(sizeof(((struct MTMpcSisoMulti*)0)->Internal.Work.name) == (count) * sizeof(double)) ? 1 : -1]
MPC_CHECK(g, MAX_RESP);
MPC_CHECK(gd, MAX_RESP);
MPC_CHECK(y_free, MAX_HOR);
MPC_CHECK(err_free, MAX_HOR);
MPC_CHECK(q, MAX_VAR);
MPC_CHECK(x, MAX_VAR);
MPC_CHECK(H, MAX_VAR * MAX_VAR);
MPC_CHECK(H_inv, MAX_VAR * MAX_VAR);
MPC_CHECK(M_con, MAX_CON * MAX_VAR);
MPC_CHECK(E_mat, MAX_CON * MAX_VAR);
MPC_CHECK(P_dual, MAX_CON * MAX_CON);
MPC_CHECK(gamma_vec, MAX_CON);
MPC_CHECK(k_vec, MAX_CON);
MPC_CHECK(lambda, MAX_CON);
MPC_CHECK(aug, MAX_VAR * 2 * MAX_VAR);

/* Inverzia symetrickej pozitivne definitnej matice H (M x M) Gauss-Jordanovou metodou */
static int invert_matrix(double H[][MAX_VAR], double H_inv[][MAX_VAR], double aug[][2 * MAX_VAR], int M)
{

	for (int i = 0; i < M; ++i) {
		for (int j = 0; j < M; ++j) {
			aug[i][j] = H[i][j];
			aug[i][j + M] = (i == j) ? 1.0 : 0.0;
		}
	}

	for (int i = 0; i < M; ++i) {
		/* Ciastocna pivotacia */
		int pivot = i;
		double max_val = fabs(aug[i][i]);
		for (int r = i + 1; r < M; ++r) {
			if (fabs(aug[r][i]) > max_val) {
				max_val = fabs(aug[r][i]);
				pivot = r;
			}
		}

		if (max_val < 1e-12) {
			return 0; /* Singularna matica */
		}

		if (pivot != i) {
			for (int c = 0; c < 2 * M; ++c) {
				double tmp = aug[i][c];
				aug[i][c] = aug[pivot][c];
				aug[pivot][c] = tmp;
			}
		}

		double diag = aug[i][i];
		for (int c = 0; c < 2 * M; ++c) {
			aug[i][c] /= diag;
		}

		for (int r = 0; r < M; ++r) {
			if (r != i) {
				double factor = aug[r][i];
				for (int c = 0; c < 2 * M; ++c) {
					aug[r][c] -= factor * aug[i][c];
				}
			}
		}
	}

	for (int i = 0; i < M; ++i) {
		for (int j = 0; j < M; ++j) {
			H_inv[i][j] = aug[i][j + M];
		}
	}
	return 1;
}

/* Koeficient dynamickej matice: ucinok prirastku c (aplikovaneho vo vzorke c*nm) na vystup vo vzorke r+1.
   OutSamplesMerge nm >= 1: volne prirastky su len vo vzorkach 0, nm, 2*nm, ... (medzi nimi je zasah konstantny). */
static double a_coef(const double* g, int r, int c, int nm)
{
	int lag = r - c * nm + 1;
	if (lag < 1) return 0.0;
	if (lag >= MAX_RESP) lag = MAX_RESP - 1;
	return g[lag];
}

/* Rozlozenie obmedzeni vystupu: cu/cl = je aktivna horna/dolna hranica, npts = pocet kontrolovanych bodov.
   Obmedzenia vystupu su aktivne len ak je Parameter.ActConstraintEnable = TRUE (prenasa sa pri Update, hodnoty
   ActMax a ActMin sa potom pouzivaju obe). Hranica s |hodnota| >= 1e29 sa nepouzije (jednostranne obmedzenie). */
static void out_layout(const MTMpcSisoMultiParameterType* p, int P, int* cu, int* cl, int* npts)
{
	*cu = 0; *cl = 0; *npts = 0;
	if (p->ActConstraintEnable) {
		*cu = (p->ActMax <  1e29) ? 1 : 0;
		*cl = (p->ActMin > -1e29) ? 1 : 0;
	}
	if (*cu || *cl) *npts = (P < MAX_ACON) ? P : MAX_ACON;
}

/* Index kontrolovaneho bodu t (0..npts-1) -> krok predikcie j = 1..P: rovnomerne rozlozene body,
   prvy je j = 1 a posledny j = P (ak je bodov menej nez P) */
static int out_point(int P, int npts, int t)
{
	if (npts >= P) return t + 1;
	if (npts <= 1) return P;
	return 1 + (int)(((long)t * (P - 1)) / (npts - 1));
}

/* Vaha slack premennej: ActSlackWeight, ak je > 0, inak 1000 * (Q + R) * P */
static double out_slack_weight(const MTMpcSisoMultiParameterType* p, int P)
{
	if (p->ActSlackWeight > 0.0) return p->ActSlackWeight;
	return 1000.0 * (p->WeightError + p->OutMoveSuppression) * (double)P;
}

/* Volba riesica QP: 1 = dualna metoda aktivnej mnoziny (Goldfarb-Idnani, presna), 0 = Hildrethova iteracia */
#ifndef MPC_QP_GI
#define MPC_QP_GI 1
#endif

#if MPC_QP_GI
/* Dualna metoda aktivnej mnoziny (princip Goldfarb-Idnani) v tvare so Schurovym doplnkom.
   Riesi dualnu ulohu  min 1/2 lam' P lam + lam' d,  lam >= 0   (P = C H^-1 C', d = gamma + C H^-1 q = gamma - C x_unc),
   cize pôvodnu QP  min 1/2 x'Hx + q'x  pri  C x <= gamma.  Slack obmedzenia s = d + P lam >= 0.
   Algoritmus: lam = 0, aktivna mnozina A prazdna. Opakuj: vyber najviac porusene obmedzenie p (s_p < 0);
   dualnym krokom (r = P_AA^-1 P_Ap, w = P_pp - P_pA r) zvysuj lam_p a zaroven upravuj lam_A tak, aby ostali aktivne
   obmedzenia splnene s rovnoscou; krok je obmedzeny buď splnenim p (t2 = -s_p / w -> p sa prida do A),
   alebo vynulovanim niektoreho lam_k (t1 -> k sa z A vyradi). Inverzia P_AA sa udrzuje rank-1 aktualizaciami.
   Zavislé obmedzenie (w ~ 0) sa nikdy nepridava (je mozny len dualny krok).
   Vystup: lam[0..n-1] (0 pre neaktivne). Navrat: pocet krokov (>= 0), alebo zaporne cislo pri poruche. */
static int qp_dual_active_set(double (*Pd)[MAX_CON], const double* d, int n, int vmax, double* lam)
{
double Ai[MAX_VAR][MAX_VAR];      /* inverzia P_AA (q x q) */
double r[MAX_VAR], b[MAX_VAR];
int act[MAX_VAR];                 /* indexy aktivnych obmedzeni */
char inA[MAX_CON];
int q = 0, iters = 0;
int cap = 20 * vmax + 50;         /* ochrana proti cyklenju */

for (int i = 0; i < n; ++i) { lam[i] = 0.0; inA[i] = 0; }

	for (;;) {
		/* najviac porusene neaktivne obmedzenie: s_i = d_i + sum_{j in A} P_ij lam_j */
int p = -1;
double sp = 0.0;
for (int i = 0; i < n; ++i) {
if (inA[i]) continue;
double s = d[i];
for (int k = 0; k < q; ++k) s += Pd[i][act[k]] * lam[act[k]];
			if (s < -1e-9 * (1.0 + fabs(d[i])) && s < sp) { sp = s; p = i; }
		}
if (p < 0) return iters;                       /* vsetky obmedzenia splnene -> optimum */

double lam_p = 0.0;
		for (;;) {
			if (++iters > cap) return -1;
for (int k = 0; k < q; ++k) b[k] = Pd[act[k]][p];
for (int k = 0; k < q; ++k) {
double s = 0.0;
for (int j = 0; j < q; ++j) s += Ai[k][j] * b[j];
r[k] = s;
			}
double w = Pd[p][p];
for (int k = 0; k < q; ++k) w -= r[k] * b[k];

double t2 = (w > 1e-12 * Pd[p][p]) ? (-sp / w) : DBL_MAX;   /* plny krok: s_p -> 0 */
double t1 = DBL_MAX;                                        /* dualny krok: niektore lam_k -> 0 */
int kmin = -1;
for (int k = 0; k < q; ++k) {
if (r[k] > 1e-12) {
double tk = lam[act[k]] / r[k];
if (tk < t1) { t1 = tk; kmin = k; }
				}
			}
double t = (t2 < t1) ? t2 : t1;
			if (t >= DBL_MAX) return -2;               /* uloha nema riesenie (obmedzenia protirecia) */

for (int k = 0; k < q; ++k) {
lam[act[k]] -= t * r[k];
if (lam[act[k]] < 0.0) lam[act[k]] = 0.0;
			}
lam_p += t;
sp += t * w;

			if (t2 <= t1) {                            /* p sa pridava do aktivnej mnoziny */
				if (q >= vmax) return -3;
double iw = 1.0 / w;
for (int i = 0; i < q; ++i)
for (int j = 0; j < q; ++j) Ai[i][j] += r[i] * r[j] * iw;
for (int i = 0; i < q; ++i) { Ai[i][q] = -r[i] * iw; Ai[q][i] = -r[i] * iw; }
Ai[q][q] = iw;
act[q] = p; inA[p] = 1; lam[p] = lam_p; ++q;
				break;
			} else {                                   /* vyradenie obmedzenia kmin z aktivnej mnoziny */
int k0 = kmin;
lam[act[k0]] = 0.0; inA[act[k0]] = 0;
double akk = Ai[k0][k0];
for (int i = 0; i < q; ++i) {
					if (i == k0) continue;
for (int j = 0; j < q; ++j) {
						if (j == k0) continue;
Ai[i][j] -= Ai[i][k0] * Ai[k0][j] / akk;
					}
				}
for (int i = 0, ii = 0; i < q; ++i) {  /* odstranenie riadku a stlpca k0 */
					if (i == k0) continue;
for (int j = 0, jj = 0; j < q; ++j) {
						if (j == k0) continue;
Ai[ii][jj++] = Ai[i][j];
					}
++ii;
				}
for (int i = k0; i < q - 1; ++i) act[i] = act[i + 1];
--q;
			}
		}
	}
}
#endif

/* DMC Multi instance implementation s Hildrethovym dualnym QP riesicom */
void MTMpcSisoMulti(struct MTMpcSisoMulti* inst)
{
	MtmpcWork* W = &inst->Internal.Work;   /* pracovna pamat tejto instancie */

	/* 1. Reset pri Enable = FALSE */
	if (!inst->Enable) {
		inst->Active = 0;
		inst->Error = 0;
		inst->StatusID = 0;
		inst->UpdateDone = 0;
		inst->Out = 0.0;
		inst->Slack = 0.0;
		inst->ConditionNr = 0.0;
		if (inst->Internal.Bootkey == 1) {          /* vynulovanie len raz po vypnuti (Internal je velky) */
			memset(&inst->Internal, 0, sizeof(inst->Internal));
			memset(inst->OutPredicted, 0, sizeof(inst->OutPredicted));
			memset(inst->ActPredicted, 0, sizeof(inst->ActPredicted));
		}
		return;
	}

	/* Kontrola platnosti vstupnych smernikov */
	if (inst->SetValue == 0 || inst->Parameter.OutRespAct0 == 0) {
		inst->Error = 1;
		inst->Active = 0;
		inst->StatusID = MPC_ERR_FALSE_INTERFACE_ALLOC;   /* nulovy smernik */
		return;
	}

	/* Kontrola platnosti parametrov (OutRespAct0 musi mat min. 400 prvkov,
	   DistRespAct0 tiez, ak je DisturbanceEnable = TRUE) */
	if (inst->Parameter.WeightError < 0.0 || inst->Parameter.OutMoveSuppression < 0.0 ||
		(inst->Parameter.WeightError == 0.0 && inst->Parameter.OutMoveSuppression == 0.0) ||
		inst->Parameter.OutMin >= inst->Parameter.OutMax ||
		inst->Parameter.OutDeltaMax < 0.0 || inst->Parameter.OutDeltaMin < 0.0 ||
		(inst->Parameter.ActConstraintEnable &&
		inst->Parameter.ActMax <  1e29 && inst->Parameter.ActMin > -1e29 &&
	inst->Parameter.ActMax <= inst->Parameter.ActMin)) {
		inst->Error = 1;
		inst->Active = 0;
		inst->StatusID = MPC_ERR_FALSE_INTERFACE_ALLOC;   /* neplatne parametre */
		return;
	}

	/* Kontrola NaN / Inf na vstupoch */
	if (MPC_IS_BAD(inst->ActValue) || MPC_IS_BAD(inst->OutReference) || MPC_IS_BAD(inst->SetValue[0]) ||
	(inst->DisturbanceEnable && MPC_IS_BAD(inst->ActDisturbance))) {
		inst->Error = 1;
		inst->Active = 0;
		inst->StatusID = MPC_ERR_NAN_INF_ON_INTERFACE;
		return;
	}

	double* g         = W->g;
	double* gd        = W->gd;
	double* y_free    = W->y_free;
	double* err_free  = W->err_free;
	double* q         = W->q;
	double* x         = W->x;
	double (*H)[MAX_VAR]       = (double (*)[MAX_VAR])W->H;
	double (*H_inv)[MAX_VAR]   = (double (*)[MAX_VAR])W->H_inv;
	double (*M_con)[MAX_VAR]   = (double (*)[MAX_VAR])W->M_con;
	double (*E_mat)[MAX_VAR]   = (double (*)[MAX_VAR])W->E_mat;
	double (*P_dual)[MAX_CON]  = (double (*)[MAX_CON])W->P_dual;
	double* gamma_vec = W->gamma_vec;
	double* k_vec     = W->k_vec;
	double* lambda    = W->lambda;

	/* 2. Inicializacia a aktualizacia parametrov (Bootkey != 1 alebo nabezna hrana Update) */
	BOOL update_edge = (inst->Update && !inst->Internal.UpdateOld);
	inst->Internal.UpdateOld = inst->Update;

	if (inst->Internal.Bootkey != 1 || update_edge || !W->matrices_ready) {
		memcpy(&inst->BasicAdjustment, &inst->Parameter, sizeof(inst->Parameter));

		if (inst->BasicAdjustment.PredictionHorizon == 0) inst->BasicAdjustment.PredictionHorizon = 10;
		if (inst->BasicAdjustment.PredictionHorizon > MAX_HOR) inst->BasicAdjustment.PredictionHorizon = MAX_HOR;
		if (inst->BasicAdjustment.ControlHorizon == 0) inst->BasicAdjustment.ControlHorizon = 1;
		if (inst->BasicAdjustment.ControlHorizon > inst->BasicAdjustment.PredictionHorizon) {
			inst->BasicAdjustment.ControlHorizon = inst->BasicAdjustment.PredictionHorizon;
		}
		if (inst->BasicAdjustment.ControlHorizon > MAX_CTRL) inst->BasicAdjustment.ControlHorizon = MAX_CTRL;
		/* OutSamplesMerge: volne prirastky su vo vzorkach 0, n, 2n, ...; posledny musi byt v horizonte P (0 sa berie ako 1) */
		if (inst->BasicAdjustment.OutSamplesMerge == 0) inst->BasicAdjustment.OutSamplesMerge = 1;
		{
			UINT Mmax = (UINT)((inst->BasicAdjustment.PredictionHorizon - 1) / inst->BasicAdjustment.OutSamplesMerge + 1);
			if (inst->BasicAdjustment.ControlHorizon > Mmax) inst->BasicAdjustment.ControlHorizon = Mmax;
		}
		if (inst->BasicAdjustment.CycleFactor == 0) inst->BasicAdjustment.CycleFactor = 1;

		int P = (int)inst->BasicAdjustment.PredictionHorizon;
		int M = (int)inst->BasicAdjustment.ControlHorizon;
		int nm = (int)inst->BasicAdjustment.OutSamplesMerge;
		double Q = inst->BasicAdjustment.WeightError;
		double R = inst->BasicAdjustment.OutMoveSuppression;

		/* Obmedzenia vystupu: pocet slack premennych ns = cu + cl, pocet neznamych V = M + ns */
		int cu, cl, npts;
		out_layout(&inst->BasicAdjustment, P, &cu, &cl, &npts);
		int ns = cu + cl;
		int V  = M + ns;
		int su = M;            /* stlpec slack premennej pre ActMax */
		int sl = M + cu;       /* stlpec slack premennej pre ActMin */

		/* Priprava prechodovej charakteristiky g[0..399] */
		double* resp_in = inst->BasicAdjustment.OutRespAct0;
		if (inst->BasicAdjustment.FIRModel) {
			double acc = 0.0;
			for (int i = 0; i < MAX_RESP; ++i) {
				acc += resp_in[i];
				g[i] = acc;
			}
		} else {
			memcpy(g, resp_in, MAX_RESP * sizeof(double));
		}

		/* Zostavenie Hesianu H = 2 * (A^T * Q * A + R * I), A[r][i] = g[r - i*nm + 1] pre r >= i*nm */
		memset(W->H, 0, sizeof(W->H));
		for (int i = 0; i < M; ++i) {
			for (int j = i; j < M; ++j) {
				double dot = 0.0;
				for (int k = j * nm; k < P; ++k) {
					dot += a_coef(g, k, i, nm) * a_coef(g, k, j, nm);
				}
				double val = 2.0 * Q * dot + ((i == j) ? (2.0 * R) : 0.0);
				H[i][j] = val;
				H[j][i] = val;
			}
		}
		/* slack premenne: kvadraticka pokuta ActSlackWeight * eps^2 (H[eps][eps] = 2 * vaha) */
		if (ns > 0) {
			double Ws = out_slack_weight(&inst->BasicAdjustment, P);
			if (cu) H[su][su] = 2.0 * Ws;
			if (cl) H[sl][sl] = 2.0 * Ws;
		}

		/* Vypocet inverznej matice H_inv (V x V) */
		if (!invert_matrix(H, H_inv, (double (*)[2 * MAX_VAR])W->aug, V)) {
			inst->Error = 1;
			inst->Active = 0;
			inst->StatusID = MPC_ERR_PROBLEM_INFEASIBLE;   /* singularny Hessian (skuste zvysit OutMoveSuppression) */
			return;
		}

		/* Zostavenie matice obmedzeni M_con (n_con x V) pre M_con * x <= gamma, x = [dU(0..M-1), eps_u, eps_l] */
		/* Riadky 0 .. M-1:        dU <= OutDeltaMax */
		/* Riadky M .. 2*M-1:     -dU <= OutDeltaMin */
		/* Riadky 2*M .. 3*M-1:    C_tri * dU <= OutMax - u_prev */
		/* Riadky 3*M .. 4*M-1:   -C_tri * dU <= u_prev - OutMin */
		/* Dalej (ak su aktivne): npts riadkov  A_j * dU - eps_u <= ActMax - f_j   (horna hranica vystupu) */
		/*                        npts riadkov -A_j * dU - eps_l <= f_j - ActMin   (dolna hranica vystupu) */
		int n_con = 4 * M + (cu + cl) * npts;
		memset(W->M_con, 0, sizeof(W->M_con));
		for (int i = 0; i < M; ++i) {
			M_con[i][i] = 1.0;
			M_con[M + i][i] = -1.0;
			for (int j = 0; j <= i; ++j) {
				M_con[2 * M + i][j] = 1.0;
				M_con[3 * M + i][j] = -1.0;
			}
		}
		for (int t = 0; t < npts; ++t) {
			int r = out_point(P, npts, t) - 1;          /* 0-based riadok dynamickej matice */
			if (cu) {
				int row = 4 * M + t;
				for (int i = 0; i < M; ++i) M_con[row][i] = a_coef(g, r, i, nm);
				M_con[row][su] = -1.0;
			}
			if (cl) {
				int row = 4 * M + cu * npts + t;
				for (int i = 0; i < M; ++i) M_con[row][i] = -a_coef(g, r, i, nm);
				M_con[row][sl] = -1.0;
			}
		}

		/* Predpocet E_mat = M_con * H_inv */
		for (int r = 0; r < n_con; ++r) {
			for (int c = 0; c < V; ++c) {
				double sum = 0.0;
				for (int k = 0; k < V; ++k) {
					sum += M_con[r][k] * H_inv[k][c];
				}
				E_mat[r][c] = sum;
			}
		}

		/* Predpocet dualnej matice P_dual = E_mat * M_con^T */
		for (int r = 0; r < n_con; ++r) {
			for (int c = r; c < n_con; ++c) {
				double sum = 0.0;
				for (int k = 0; k < V; ++k) {
					sum += E_mat[r][k] * M_con[c][k];
				}
				P_dual[r][c] = sum;
				P_dual[c][r] = sum;
			}
		}

		//inicializácia  po reštarte
		memset(W->lambda, 0, sizeof(W->lambda));
		inst->Internal.CycleCount = inst->BasicAdjustment.CycleFactor;
		inst->Internal.OutOld = inst->OutReference;
		inst->Out = inst->OutReference;     
		inst->Internal.ActOld = inst->ActValue;
		inst->Internal.DistOld = inst->ActDisturbance;
		inst->Internal.Bootkey = 1;
		W->matrices_ready = 1;
		inst->UpdateDone = 1;
	} else if (!inst->Update) {
		inst->UpdateDone = 0;
	}

	inst->Active = 1;
	inst->Error = 0;
	inst->StatusID = 0;

	/* 3. Casovanie vzorkovania regulatora pomocou CycleFactor */
	if (inst->Internal.CycleCount < inst->BasicAdjustment.CycleFactor) {
		inst->Internal.CycleCount++;
		return;
	}
	inst->Internal.CycleCount = 1;

	int P = (int)inst->BasicAdjustment.PredictionHorizon;
	int M = (int)inst->BasicAdjustment.ControlHorizon;
	int nm = (int)inst->BasicAdjustment.OutSamplesMerge;
	double Q = inst->BasicAdjustment.WeightError;
	int cu, cl, npts;
	out_layout(&inst->BasicAdjustment, P, &cu, &cl, &npts);
	int V = M + cu + cl;                     /* pocet neznamych QP (M prirastkov + slack premenne) */
	int n_con = 4 * M + (cu + cl) * npts;    /* pocet nerovnosti */

	/* 4. Aktualizacia odozvy z OutRespAct0 a DistRespAct0 */
	double* resp_in = inst->BasicAdjustment.OutRespAct0;
	if (inst->BasicAdjustment.FIRModel) {
		double acc = 0.0;
		for (int i = 0; i < MAX_RESP; ++i) {
			acc += resp_in[i];
			g[i] = acc;
		}
	} else {
		memcpy(g, resp_in, MAX_RESP * sizeof(double));
	}

	BOOL use_dist = (inst->DisturbanceEnable && inst->BasicAdjustment.DistRespAct0 != 0);
	if (use_dist) {
		double* d_in = inst->BasicAdjustment.DistRespAct0;
		if (inst->BasicAdjustment.FIRModel) {
			double acc = 0.0;
			for (int i = 0; i < MAX_RESP; ++i) {
				acc += d_in[i];
				gd[i] = acc;
			}
		} else {
			memcpy(gd, d_in, MAX_RESP * sizeof(double));
		}
	}

	/* Bumpless tracking */
	if (fabs(inst->Out - inst->OutReference) > 1e-6) {
		inst->Internal.OutDeltaScdOld[0] += inst->OutReference - inst->Out;
		inst->Internal.OutOld = inst->OutReference;
	}

	/* 5. Odhad nemeranej poruchy d(k) = y_meas(k) - y_model(k) */
	double y_model = 0.0;
	for (int i = 0; i < 199; ++i) {
		y_model += g[i + 1] * inst->Internal.OutDeltaScdOld[i];
	}
	y_model += g[399] * inst->Internal.OutDeltaScdOld[199];

	if (use_dist) {
		for (int i = 0; i < 199; ++i) {
			y_model += gd[i + 1] * inst->Internal.DistDeltaScdOld[i];
		}
		y_model += gd[399] * inst->Internal.DistDeltaScdOld[199];
	}

	double d_k = inst->ActValue - y_model;
	(void)d_k;

	/* 6. Vypocet volnej odozvy y_free[0..P-1] a odchylky od trajektorie SetValue */
	double* w_traj = inst->SetValue;
	double* d_traj = inst->SetDisturbance;

	for (int j = 1; j <= P; ++j) {
		double yf = inst->ActValue;
		for (int i = 0; i < 199; ++i) {
			int idx_fut = (j + i + 1 < MAX_RESP) ? (j + i + 1) : (MAX_RESP - 1);
			yf += (g[idx_fut] - g[i + 1]) * inst->Internal.OutDeltaScdOld[i];
		}

		if (use_dist) {
			for (int i = 0; i < 199; ++i) {
				int idx_fut = (j + i + 1 < MAX_RESP) ? (j + i + 1) : (MAX_RESP - 1);
				yf += (gd[idx_fut] - gd[i + 1]) * inst->Internal.DistDeltaScdOld[i];
			}
			if (d_traj != 0) {
				double d_prev = inst->ActDisturbance;
				for (int m = 0; m < j; ++m) {
					double dd = d_traj[m] - d_prev;
					int idx_g = (j - m < MAX_RESP) ? (j - m) : (MAX_RESP - 1);
					yf += gd[idx_g] * dd;
					d_prev = d_traj[m];
				}
			}
		}

		y_free[j - 1] = yf;
		err_free[j - 1] = yf - w_traj[j - 1];
	}

	/* 7. Vypocet gradientu q = 2 * Q * A^T * err_free (A[k][i] = g[k - i*nm + 1]); slack premenne nemaju linearny clen */
	for (int i = 0; i < M; ++i) {
		double sum_q = 0.0;
		for (int k = i * nm; k < P; ++k) {
			sum_q += a_coef(g, k, i, nm) * err_free[k];
		}
		q[i] = 2.0 * Q * sum_q;
	}
	for (int i = M; i < V; ++i) q[i] = 0.0;

	/* 8. Riesenie QP ulohy Hildrethovou dualnou metodou */
	/* Najprv vypocitame neobmedzene optimum: dU_unc = -H_inv * q */
	double dU_unc[MAX_VAR];
	for (int i = 0; i < V; ++i) {
		double sum = 0.0;
		for (int j = 0; j < V; ++j) {
			sum += H_inv[i][j] * q[j];
		}
		dU_unc[i] = -sum;
	}

	/* Aktualizacia vektora pravej strany obmedzeni gamma */
	/* Zasah sa pred riesenim zrezava na limity (OutReference mimo limitov nesmie robit ulohu neriesitelnou) */
	double u_prev = inst->Internal.OutOld;
	if (u_prev > inst->BasicAdjustment.OutMax) u_prev = inst->BasicAdjustment.OutMax;
	if (u_prev < inst->BasicAdjustment.OutMin) u_prev = inst->BasicAdjustment.OutMin;
	inst->Internal.OutOld = u_prev;
	for (int i = 0; i < M; ++i) {
		gamma_vec[i] = inst->BasicAdjustment.OutDeltaMax;
		gamma_vec[M + i] = inst->BasicAdjustment.OutDeltaMin;
		gamma_vec[2 * M + i] = inst->BasicAdjustment.OutMax - u_prev;
		gamma_vec[3 * M + i] = u_prev - inst->BasicAdjustment.OutMin;
	}
	/* obmedzenia vystupu: pravé strany zavisia od aktualnej volnej odozvy f_j */
	for (int t = 0; t < npts; ++t) {
		double fj = y_free[out_point(P, npts, t) - 1];
		if (cu) gamma_vec[4 * M + t] = inst->BasicAdjustment.ActMax - fj;
		if (cl) gamma_vec[4 * M + cu * npts + t] = fj - inst->BasicAdjustment.ActMin;
	}

	/* Vypocet k_vec = gamma + E_mat * q (= gamma - M_con * dU_unc) a kontrola porusenia obmedzeni */
	int violated = 0;
	for (int r = 0; r < n_con; ++r) {
		double sum = 0.0;
		for (int c = 0; c < V; ++c) {
			sum += E_mat[r][c] * q[c];
		}
		k_vec[r] = gamma_vec[r] + sum;
		if (k_vec[r] < -1e-9) {
			violated = 1;
		}
	}

	if (!violated) {
		/* Neobmedzene riesenie splna vsetky limity -> okamzity presny vysledok bez iteracii */
		memcpy(x, dU_unc, V * sizeof(double));
		memset(lambda, 0, n_con * sizeof(double));
		inst->Internal.Iter = 0;
		inst->Internal.ConstrViol = 0.0;
	} else {
		/* Iterativne hladanie Lagrangeovych multiplikatorov lambda >= 0 */
		int iter = 0;
		int solved = 0;
#if MPC_QP_GI
		/* Dualna metoda aktivnej mnoziny (Goldfarb-Idnani): presne riesenie v konecnom pocte krokov */
		iter = qp_dual_active_set(P_dual, k_vec, n_con, V, lambda);
		if (iter >= 0) {
		solved = 1;
		} else {                                  /* zriedkava numericka porucha -> zaloha: Hildrethova iteracia */
		memset(lambda, 0, n_con * sizeof(double));
		iter = 0;
		}
#endif
		if (!solved) {
			/* Hildrethova iteracia (suradnicovy zostup) */
			int max_sweeps = (cu || cl) ? 150 : 120;  //60; zmenená na 120   /* obmedzenia vystupu su silne previazane -> viac priechodov */
			for (iter = 0; iter < max_sweeps; ++iter) {
				double max_diff = 0.0;
				for (int i = 0; i < n_con; ++i) {
					if (P_dual[i][i] > 1e-12) {
						double w_val = k_vec[i];
						for (int j = 0; j < n_con; ++j) {
							if (j != i) {
								w_val += P_dual[i][j] * lambda[j];
							}
						}
						double lam_new = -w_val / P_dual[i][i];
						if (lam_new < 0.0) lam_new = 0.0;

						double diff = fabs(lam_new - lambda[i]);
						if (diff > max_diff) max_diff = diff;
						lambda[i] = lam_new;
					}
				}
				if (max_diff < 1e-6) {
					iter++;
					break;
				}
			}
		}
		inst->Internal.Iter = (UDINT)iter;

		/* Rekonstrukcia optimalneho dU = dU_unc - H_inv * M_con^T * lambda (= dU_unc - E_mat^T * lambda) */
		for (int i = 0; i < V; ++i) {
			double corr = 0.0;
			for (int r = 0; r < n_con; ++r) {
				if (lambda[r] > 0.0) {
					corr += E_mat[r][i] * lambda[r];
				}
			}
			x[i] = dU_unc[i] - corr;
		}

		/* Diagnostika: max. porusenie obmedzeni C*x - gamma pred projekciou (0 = riesenie je pripustne).
		   Ak je zretelne > 0, Hildrethova iteracia neskonvergovala (Iter sam o chybe nehovori). */
		double cviol = 0.0;
		for (int r = 0; r < n_con; ++r) {
			double s = -gamma_vec[r];
			for (int c = 0; c < V; ++c) s += M_con[r][c] * x[c];
			if (s > cviol) cviol = s;
		}
		inst->Internal.ConstrViol = cviol;
	}
	
	/* Kontrola riesenia: NaN / Inf -> zasah sa nemeni (ostava posledna platna hodnota Out) a warm start sa zahodi */
	for (int i = 0; i < V; ++i) {
		if (MPC_IS_BAD(x[i])) {
			memset(lambda, 0, sizeof(W->lambda));
			inst->Error = 1;
			inst->Active = 0;
			inst->StatusID = MPC_IS_NAN(x[i]) ? MPC_ERR_SOLUTION_CONTAIN_NAN : MPC_ERR_SOLUTION_CONTAIN_INF;
			return;
		}
	}

	//projekcia
	double cum = 0.0;
	for (int i = 0; i < M; ++i) {
		if (x[i] >  inst->BasicAdjustment.OutDeltaMax) x[i] =  inst->BasicAdjustment.OutDeltaMax;
		if (x[i] < -inst->BasicAdjustment.OutDeltaMin) x[i] = -inst->BasicAdjustment.OutDeltaMin;
		if (u_prev + cum + x[i] > inst->BasicAdjustment.OutMax) x[i] = inst->BasicAdjustment.OutMax - u_prev - cum;
		if (u_prev + cum + x[i] < inst->BasicAdjustment.OutMin) x[i] = inst->BasicAdjustment.OutMin - u_prev - cum;
		cum += x[i];
	}

	memcpy(inst->Internal.OutDeltaOpt, x, M * sizeof(double));

	/* 9. Vypocet noveho akcneho zasahu u(k) a naplnenie predikovanych poli */
	double du_now = x[0];
	inst->Internal.OutOld += du_now;
	inst->Out = inst->Internal.OutOld;

	double u_pred_acc = inst->Internal.OutOld;
	for (int j = 0; j < MAX_HOR; ++j) {
		if (j > 0 && (j % nm) == 0 && (j / nm) < M) {      /* dalsi volny prirastok vo vzorke c*nm */
			u_pred_acc += x[j / nm];
		}
		inst->OutPredicted[j] = u_pred_acc;

		if (j < P) {
			double y_forced = 0.0;
			for (int c = 0; c < M && c * nm <= j; ++c) {
				y_forced += a_coef(g, j, c, nm) * x[c];
			}
			inst->ActPredicted[j] = y_free[j] + y_forced;
		} else {
			inst->ActPredicted[j] = (P > 0) ? inst->ActPredicted[P - 1] : 0.0;
		}
	}

	/* Slack: najvacsie predikovane porusenie ActMax / ActMin na horizonte P (0 = obmedzenia dodrzane) */
	double viol = 0.0;
	if (cu || cl) {
		for (int j = 0; j < P; ++j) {
			if (cu && inst->ActPredicted[j] - inst->BasicAdjustment.ActMax > viol) viol = inst->ActPredicted[j] - inst->BasicAdjustment.ActMax;
			if (cl && inst->BasicAdjustment.ActMin - inst->ActPredicted[j] > viol) viol = inst->BasicAdjustment.ActMin - inst->ActPredicted[j];
		}
	}
	inst->Slack = viol;

	/* 10. Posun historie prirastkov akcneho zasahu a meranej poruchy */
	inst->Internal.OutDeltaScdOld[199] += inst->Internal.OutDeltaScdOld[198];
	for (int i = 198; i > 0; --i) {
		inst->Internal.OutDeltaScdOld[i] = inst->Internal.OutDeltaScdOld[i - 1];
	}
	inst->Internal.OutDeltaScdOld[0] = du_now;

	if (use_dist) {
		double dd_now = inst->ActDisturbance - inst->Internal.DistOld;
		inst->Internal.DistOld = inst->ActDisturbance;
		inst->Internal.DistDeltaScdOld[199] += inst->Internal.DistDeltaScdOld[198];
		for (int i = 198; i > 0; --i) {
			inst->Internal.DistDeltaScdOld[i] = inst->Internal.DistDeltaScdOld[i - 1];
		}
		inst->Internal.DistDeltaScdOld[0] = dd_now;
	}
}

