#include <bur/plctypes.h>
#include <math.h>
#include <string.h>

#ifdef __cplusplus
	extern "C"
	{
#endif
#include "DMCsisoM.h"
#ifdef __cplusplus
	};
#endif

#define MAX_RESP 400
#define MAX_HOR  200
#ifndef MAX_CTRL
#define MAX_CTRL 20            /* max. riadiaci horizont M (pamat na instanciu ~100 kB; pre 50 je to ~0.56 MB) */
#endif
#define MAX_CON  (4 * MAX_CTRL) /* 4*M nerovnosti pre du/dt a u */

/* ----------------------------------------------------------------------------------------
   VIACERO INSTANCII
   Vsetka pracovna pamat bloku (model, matice H, H^-1, C, E, P, pracovne vektory) je ulozena
   priamo v premennej instancie (Internal.Work, typ MTMpcSisoMultiWorkType v Types.typ).
   Funkcia nema ziadny staticky ani globalny stav, preto je bezpecna pre lubovolny pocet instancii
   aj pre volanie z viacerych taskov.

   POZOR: rozmery poli v Types.typ (MTMpcSisoMultiWorkType) musia zodpovedat konstantam nizsie.
   Pri zmene MAX_CTRL treba upravit aj Types.typ - nezhodu zachyti MPC_CHECK pri preklade.
   ---------------------------------------------------------------------------------------- */
typedef MTMpcSisoMultiWorkType MtmpcWork;

#define MPC_CHECK(name, count) typedef char mpc_chk_##name[(sizeof(((struct MTMpcSisoMulti*)0)->Internal.Work.name) == (count) * sizeof(double)) ? 1 : -1]
MPC_CHECK(g, MAX_RESP);
MPC_CHECK(gd, MAX_RESP);
MPC_CHECK(y_free, MAX_HOR);
MPC_CHECK(err_free, MAX_HOR);
MPC_CHECK(q, MAX_CTRL);
MPC_CHECK(x, MAX_CTRL);
MPC_CHECK(H, MAX_CTRL * MAX_CTRL);
MPC_CHECK(H_inv, MAX_CTRL * MAX_CTRL);
MPC_CHECK(M_con, MAX_CON * MAX_CTRL);
MPC_CHECK(E_mat, MAX_CON * MAX_CTRL);
MPC_CHECK(P_dual, MAX_CON * MAX_CON);
MPC_CHECK(gamma_vec, MAX_CON);
MPC_CHECK(k_vec, MAX_CON);
MPC_CHECK(lambda, MAX_CON);
MPC_CHECK(aug, MAX_CTRL * 2 * MAX_CTRL);

/* Inverzia symetrickej pozitivne definitnej matice H (M x M) Gauss-Jordanovou metodou */
static int invert_matrix(double H[][MAX_CTRL], double H_inv[][MAX_CTRL], double aug[][2 * MAX_CTRL], int M)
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
		inst->StatusID = -1083179008;
		return;
	}

	/* Kontrola platnosti parametrov (OutRespAct0 musi mat min. 400 prvkov,
	   DistRespAct0 tiez, ak je DisturbanceEnable = TRUE) */
	if (inst->Parameter.WeightError < 0.0 || inst->Parameter.OutMoveSuppression < 0.0 ||
		(inst->Parameter.WeightError == 0.0 && inst->Parameter.OutMoveSuppression == 0.0) ||
		inst->Parameter.OutMin >= inst->Parameter.OutMax ||
	inst->Parameter.OutDeltaMax < 0.0 || inst->Parameter.OutDeltaMin < 0.0) {
		inst->Error = 1;
		inst->Active = 0;
		inst->StatusID = -1083179006; /* neplatne parametre */
		return;
	}

	double* g         = W->g;
	double* gd        = W->gd;
	double* y_free    = W->y_free;
	double* err_free  = W->err_free;
	double* q         = W->q;
	double* x         = W->x;
	double (*H)[MAX_CTRL]      = (double (*)[MAX_CTRL])W->H;
	double (*H_inv)[MAX_CTRL]  = (double (*)[MAX_CTRL])W->H_inv;
	double (*M_con)[MAX_CTRL]  = (double (*)[MAX_CTRL])W->M_con;
	double (*E_mat)[MAX_CTRL]  = (double (*)[MAX_CTRL])W->E_mat;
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
		if (inst->BasicAdjustment.CycleFactor == 0) inst->BasicAdjustment.CycleFactor = 1;

		int P = (int)inst->BasicAdjustment.PredictionHorizon;
		int M = (int)inst->BasicAdjustment.ControlHorizon;
		double Q = inst->BasicAdjustment.WeightError;
		double R = inst->BasicAdjustment.OutMoveSuppression;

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

		/* Zostavenie Hesianu H = 2 * (A^T * Q * A + R * I) s posunom o 1 vzorku g[k - i + 1] */
		for (int i = 0; i < M; ++i) {
			for (int j = i; j < M; ++j) {
				double dot = 0.0;
				for (int k = j; k < P; ++k) {
					int idx1 = (k - i + 1 < MAX_RESP) ? (k - i + 1) : (MAX_RESP - 1);
					int idx2 = (k - j + 1 < MAX_RESP) ? (k - j + 1) : (MAX_RESP - 1);
					dot += g[idx1] * g[idx2];
				}
				double val = 2.0 * Q * dot + ((i == j) ? (2.0 * R) : 0.0);
				H[i][j] = val;
				H[j][i] = val;
			}
		}

		/* Vypocet inverznej matice H_inv */
		if (!invert_matrix(H, H_inv, (double (*)[2 * MAX_CTRL])W->aug, M)) {
			inst->Error = 1;
			inst->Active = 0;
			inst->StatusID = -1083179007; /* Singularny Hesian (skuste zvysit OutMoveSuppression) */
			return;
		}

		/* Zostavenie matice obmedzeni M_con (4*M x M) pre M_con * dU <= gamma */
		/* Riadky 0 .. M-1:        dU <= OutDeltaMax */
		/* Riadky M .. 2*M-1:     -dU <= OutDeltaMin */
		/* Riadky 2*M .. 3*M-1:    C_tri * dU <= OutMax - u_prev */
		/* Riadky 3*M .. 4*M-1:   -C_tri * dU <= u_prev - OutMin */
		int n_con = 4 * M;
		memset(W->M_con, 0, sizeof(W->M_con));
		for (int i = 0; i < M; ++i) {
			M_con[i][i] = 1.0;
			M_con[M + i][i] = -1.0;
			for (int j = 0; j <= i; ++j) {
				M_con[2 * M + i][j] = 1.0;
				M_con[3 * M + i][j] = -1.0;
			}
		}

		/* Predpocet E_mat = M_con * H_inv */
		for (int r = 0; r < n_con; ++r) {
			for (int c = 0; c < M; ++c) {
				double sum = 0.0;
				for (int k = 0; k < M; ++k) {
					sum += M_con[r][k] * H_inv[k][c];
				}
				E_mat[r][c] = sum;
			}
		}

		/* Predpocet dualnej matice P_dual = E_mat * M_con^T */
		for (int r = 0; r < n_con; ++r) {
			for (int c = r; c < n_con; ++c) {
				double sum = 0.0;
				for (int k = 0; k < M; ++k) {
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
	int n_con = 4 * M;
	double Q = inst->BasicAdjustment.WeightError;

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

	/* 7. Vypocet gradientu q = 2 * Q * A^T * err_free (s indexom g[k - i + 1]) */
	for (int i = 0; i < M; ++i) {
		double sum_q = 0.0;
		for (int k = i; k < P; ++k) {
			int idx_g = (k - i + 1 < MAX_RESP) ? (k - i + 1) : (MAX_RESP - 1);
			sum_q += g[idx_g] * err_free[k];
		}
		q[i] = 2.0 * Q * sum_q;
	}

	/* 8. Riesenie QP ulohy Hildrethovou dualnou metodou */
	/* Najprv vypocitame neobmedzene optimum: dU_unc = -H_inv * q */
	double dU_unc[MAX_CTRL];
	for (int i = 0; i < M; ++i) {
		double sum = 0.0;
		for (int j = 0; j < M; ++j) {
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

	/* Vypocet k_vec = gamma + E_mat * q (= gamma - M_con * dU_unc) a kontrola porusenia obmedzeni */
	int violated = 0;
	for (int r = 0; r < n_con; ++r) {
		double sum = 0.0;
		for (int c = 0; c < M; ++c) {
			sum += E_mat[r][c] * q[c];
		}
		k_vec[r] = gamma_vec[r] + sum;
		if (k_vec[r] < -1e-9) {
			violated = 1;
		}
	}

	if (!violated) {
		/* Neobmedzene riesenie splna vsetky limity -> okamzity presny vysledok bez iteracii */
		memcpy(x, dU_unc, M * sizeof(double));
		memset(lambda, 0, n_con * sizeof(double));
		inst->Internal.Iter = 0;
	} else {
		/* Iterativne hladanie Lagrangeovych multiplikatorov lambda >= 0 */
		int iter = 0;
		for (iter = 0; iter < 60; ++iter) {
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
		inst->Internal.Iter = (UDINT)iter;

		/* Rekonstrukcia optimalneho dU = dU_unc - H_inv * M_con^T * lambda (= dU_unc - E_mat^T * lambda) */
		for (int i = 0; i < M; ++i) {
			double corr = 0.0;
			for (int r = 0; r < n_con; ++r) {
				if (lambda[r] > 0.0) {
					corr += E_mat[r][i] * lambda[r];
				}
			}
			x[i] = dU_unc[i] - corr;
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
		if (j > 0 && j < M) {
			u_pred_acc += x[j];
		}
		inst->OutPredicted[j] = u_pred_acc;

		if (j < P) {
			double y_forced = 0.0;
			int max_c = (j < M) ? j : (M - 1);
			for (int c = 0; c <= max_c; ++c) {
				int idx_g = (j - c + 1 < MAX_RESP) ? (j - c + 1) : (MAX_RESP - 1);
				y_forced += g[idx_g] * x[c];
			}
			inst->ActPredicted[j] = y_free[j] + y_forced;
		} else {
			inst->ActPredicted[j] = (P > 0) ? inst->ActPredicted[P - 1] : 0.0;
		}
	}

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
