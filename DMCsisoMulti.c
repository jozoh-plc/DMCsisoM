/*****************************************************************************************
 * Multi-Instance SISO DMC Library for B&R Automation Studio 6
 * Kniznica:      DMCsisoM (funkcny blok MTMpcSisoMulti, nahrada nepodporovaneho MTMpcSiso)
 * Platforma:     B&R Automation Studio 6 / Automation Runtime 6 (testovane na 5PPC3100.KBU3),
 *                ANSI C, bez dynamickej alokacie pamate (malloc) a bez statickych premennych
 * Popis:         Jednorozmerny (SISO) prediktivny regulator s dynamickou maticou (DMC)
 * Autor:         Jozef Hrbcek (c) 
 *
 * Klucove vlastnosti:
 *   - Neparametricky model na baze prechodovej (step) alebo impulznej (FIR) odozvy,
 *     400 vzoriek (MAX_RESP), horizont predikcie az 200 vzoriek (MAX_HOR).
 *   - Korekcia modelu z merania (integracna zlozka voci nemeranym poruchy) a volitelna
 *     dopredna kompenzacia meranej poruchy (DisturbanceEnable).
 *   - Okamzita zmena ziadanej hodnoty alebo planovana trajektoria (SetTrajectory, preview).
 *   - Beznarazove prepnutie (bumpless): OutReference, Out a historia prirastkov sa pri
 *     zapnuti / Update prevezmu z procesu.
 *   - Kvadraticke programovanie (QP) so zavedenymi obmedzeniami. Riesic sa vybera makrom MPC_QP_GI:
 *       1 (predvolene) = dualna metoda aktivnej mnoziny (princip Goldfarb-Idnani): presne riesenie v
 *                        konecnom pocte krokov (typicky 5 - 20), bez tolerancie a bez limitu iteracii;
 *       0              = duálna Hildrethova iteracia (Hildreth's dual coordinate ascent), priblizna,
 *                        max. 120 / 150 prechodov, lambda sa pouziva ako warm start.
 *     Obe maju rychlu vetvu: ak je neobmedzene riesenie pripustne (d >= 0), iteracie sa preskocia.
 *     Meranie na PC (virtualny Xeon 2,1 GHz, P = 30, M = 5 az 20, obmedzenia aktivne): G-I 5 - 20 us na krok
 *     (max. ~ 77 us), Hildreth 20 - 700 us (max. ~ 1 ms pri M = 20 s obmedzeniami vystupu). Hildreth pri
 *     agresivnom ladeni (male R, velke M) casto nezbehne a zasah moze byt aj opacneho znamienka;
 *     G-I splna podmienky optimality (KKT) na ~1e-9. Internal.Iter = pocet krokov riesica, ConstrViol ~ 0.
 *   - Tvrde obmedzenia akcneho zasahu: OutMin / OutMax (amplitudy) a OutDeltaMin / OutDeltaMax
 *     (rychlost zmeny) pre kazdy prvok riadiaceho horizontu.
 *   - Mekke obmedzenia regulovanej veliciny ActMin / ActMax pomocou slack premennych
 *     (vaha ActSlackWeight, 0 = automaticka velka vaha; vystup Slack = velkost poruzenia).
 *     Zapnutie obmedzeni sa vykonava parametrom ActConstraintEnable (uplatni sa cez Update).
 *     Hranice s |hodnota| >= 1e29 sa ignoruju.
 *   - OutSamplesMerge: spojenie vzoriek akcneho zasahu (volne prirastky len v krokoch 0, nm,
 *     2nm, ...), cim sa zvacsi efektivny riadiaci horizont bez narastu vypoctu.
 *   - Viacnasobne pouzitie: vsetka pracovna pamat je v premennej instancie (Internal.Work),
 *     bez globalneho stavu - lubovolny pocet instancii v roznych taskoch / cyklickych triedach.
 *
 * Navrh (ladenie):
 *   - P (PredictionHorizon) ma pokryt dominantnu cast prechodovej odozvy, M (ControlHorizon)
 *     typicky 3 az 5; maly M odstrani preregulovanie, velky M zrychli odozvu.
 *   - R (OutMoveSuppression) tlmi zasahy (typicky rozsah 0.1 az 10); Q (WeightError) vaha regulacnej odchylky (typicky rozsah 0.5 az 2).
 *
 * Pamatova narocnost (na 1 instanciu, MAX_CTRL = 20, MAX_ACON = 10):
 *   - Pracovna pamat Internal.Work je staticka a velkost od zapnutych obmedzeni NEZAVISI:
 *     17 880 hodnot LREAL = 143 040 B (cca 140 kB), z toho matica P_dual (MAX_CON^2) 80 kB.
 *   - Zvysok Internal (ActPrd, OutDeltaOpt, OutDeltaScdOld, DistDeltaScdOld) cca 6,4 kB.
 *   - Pamat rastie priblizne kvadraticky s MAX_CTRL a MAX_ACON: pre MAX_CTRL = 50 je Work
 *     cca 0,67 MB. Instancia nezatazuje stack tasku (je to datova premenna v pamati).
 *   - Vstupno-vystupne polia (OutRespAct0, DistRespAct0, SetTrajectory...) su navyse.
 *
 * Vypoctova narocnost a casovanie:
 *   - Overene v cyklickej triede s Ts = 10 ms.
 *   - Matice (H^-1, C, E, P) sa pocitaju len pri prvom volani, zmene parametrov a pri Update;
 *     v beznom cykle je to len volna odozva, gradient a (ak treba) riesenie QP dualnou metodou
 *     aktivnej mnoziny (Goldfarb-Idnani, typicky 5 - 20 krokov). Hildrethova iteracia (MPC_QP_GI = 0)
 *     je ponechana len ako zaloha pri numerickej poruche G-I a na porovnanie.
 *
 *   - MERANIE na PLC 5PPC3100.KBU3 (Profiler, Cyclic #1, Ts = 10 ms; cely task vratane vypoctu blokov):
 *     Podmienky: DC motor, skoky ziadanych otacok 0 / 16000 / 20000, OutDeltaMax = 400 (pocas nabehu aktivne),
 *     OutMax / OutMin = +-32700; teda mereny cas zahrnuje aj kroky s aktivnymi obmedzeniami (G-I).
 *       * P = 30, M = 5,  R = 0,8, Q = 0,5: priemer 29,07 us, max. 29,37 us (CPU 0,293 %),
 *       * P = 30, M = 10, R = 2,   Q = 1:   priemer 32,32 us, max. 32,89 us.
 *     Zvysenie M z 5 na 10 pridalo asi 3 us (~ 11 %); dominuje volna odozva (~ P x 200 nasobeni).
 *   - MERANIE na PC (virtualny Xeon 2,1 GHz, -O2, P = 30; nie je to meranie na 5PPC3100):
 *       * bez aktivnych obmedzeni (volna odozva + gradient): ~ 5 us,
 *       * obmedzenia aktivne, M = 5:  ~ 5 - 8 us (max. ~ 30 us),
 *       * obmedzenia aktivne, M = 10: ~ 7 us; M = 20 s mekkymi obmedzeniami vystupu: ~ 19 us (max. ~ 77 us).
 *     Hildrethova iteracia na tych istych ulohach: 21 - 700 us (max. ~ 1 ms pri M = 20), preto nie je predvolena.
 *     Na 5PPC3100 (i7-7600U) ocakavajte rovnaky rad velkosti; Update (prepocet H, H^-1, E, P) ~ 20 - 100 us.
 *     Rastie priblizne linearne s P a dlzkou historie, a mierne so zvysujucim sa poctom aktivnych obmedzeni.
 *   - Skutocny cas na cieli zmerate v Automation Studio: Profiler (Online -> Profiler)
 *     alebo hodnoty Cycle time / Max. execution time v Task Class #1.
 *
 * Stavove kody (StatusID) - zhodne s kodmi B&R (MTMpcSiso, mtPAT_ERR_*), podrobnosti v pomocnikovi AS:
 *   Pri chybe je Error = 1, Active = 0 a Out sa nemeni (ostava posledna platna hodnota).
 *   Chyba sa vyhodnocuje v kazdom cykle a po odstraneni pricin zmizne sama (Error = 0, StatusID = 0).
 *
 *   -1058004099 (0xC0F0237D)  mtPAT_ERR_FALSE_INTERFACE_ALLOC - neplatne nastavenie / prepojenie bloku
 *       Priciny:  nepripojeny smernik SetValue alebo Parameter.OutRespAct0 (adresa 0); WeightError < 0
 *                 alebo OutMoveSuppression < 0; sucasne WeightError = 0 a OutMoveSuppression = 0;
 *                 OutMin >= OutMax; OutDeltaMax < 0 alebo OutDeltaMin < 0; pri ActConstraintEnable = TRUE
 *                 su obe hranice platne a ActMax <= ActMin.
 *       Riesenie: priradit adresy poli (SetValue := ADR(w); Parameter.OutRespAct0 := ADR(OdozvaModelu),
 *                 pole LREAL s min. 400 prvkami) pred Enable = TRUE; Q a R >= 0 (aspon jedno > 0);
 *                 OutMin < OutMax; OutDeltaMin a OutDeltaMax zadat ako velkosti >= 0; ActMin < ActMax
 *                 (nepouzitu hranicu vypnut hodnotou |x| >= 1e29).
 *       Pozn.:    DistRespAct0 sa na 0 nekontroluje - ak je 0, porucha sa nepouzije. Pri
 *                 DisturbanceEnable = TRUE musi ukazovat na pole s min. 400 prvkami.
 *                 Horizonty mimo rozsahu sa nehlasia, blok ich obmedzi (P 1 .. MAX_HOR, M 1 .. MAX_CTRL,
 *                 M <= P); pouzite hodnoty su v inst.BasicAdjustment. Rozdiel oproti B&R: B&R vyzaduje R > 0.
 *   -1058004096 (0xC0F02380)  mtPAT_ERR_NAN_INF_ON_INTERFACE - NaN alebo +-Inf na vstupe
 *       Priciny:  ActValue, OutReference, ActDisturbance (len ak DisturbanceEnable = TRUE) alebo
 *                 prvy prvok SetValue[0] ma hodnotu NaN alebo +-Inf (chybny snimac, delenie nulou
 *                 v aplikacii, neinicializovana premenna).
 *       Riesenie: osetrit vstupy v aplikacii (platne meranie, nahradna hodnota pri poruche snimaca).
 *   -1058004088 (0xC0F02388)  mtPAT_ERR_PROBLEM_INFEASIBLE - uloha sa neda riesit (singularny Hessian)
 *       Priciny:  matica H sa nedala invertovat (Gauss-Jordan: pivot < 1e-12): vsetky hodnoty modelu su
 *                 (takmer) nulove (OutRespAct0 neobsahuje odozvu, napr. nenaplnene pole) pri R = 0; extremne
 *                 male alebo velmi rozne vahy Q a R (pomer > 1e9); P mensie nez dopravne oneskorenie + M;
 *                 velmi velky ActSlackWeight; NaN / Inf v modeli.
 *       Riesenie: skontrolovat model (g[n] nenulove, bez NaN/Inf); zvysit R (OutMoveSuppression) aspon na
 *                 ~0,01 az 0,1 (odporucane R, Q = <0; 10>); zvacsit PredictionHorizon (P > dopravne
 *                 oneskorenie + M); zmensit ControlHorizon (3 az 5); ActSlackWeight nechat 0 (automaticka vaha).
 *   -1058004086 (0xC0F0238A)  mtPAT_ERR_SOLUTION_CONTAIN_NAN - riesenie QP obsahuje NaN
 *   -1058004085 (0xC0F0238B)  mtPAT_ERR_SOLUTION_CONTAIN_INF - riesenie QP obsahuje +-Inf
 *       Priciny:  nevhodny model alebo parametrizacia regulatora (napr. NaN / Inf v trajektorii SetValue
 *                 alebo SetDisturbance za prvym prvkom, v odozvach OutRespAct0 / DistRespAct0, alebo
 *                 v parametroch). Zasah sa v tomto kroku nemeni a warm start (lambda) sa vynuluje.
 *       Riesenie: skontrolovat trajektorie, modely a parametre; po oprave blok pokracuje sam, pri chybe
 *                 v matici (NaN v modeli) treba Update.
 *   Nedosiahnutie konvergencie Hildrethovej iteracie sa NEHLASI ako chyba (zasah sa orezom vzdy udrzi v
 *   limitoch); kvalitu riesenia ukazuje Internal.ConstrViol a Internal.Iter.
 *   Kontrola poradia: smerniky a parametre (-1058004099), NaN / Inf vstupov (-1058004096),
 *   singularny Hessian (-1058004088), NaN / Inf v rieseni (-1058004086 / -1058004085).
 *   Pri Enable = FALSE sa Error aj StatusID nuluju. B&R kody -1058004100 .. -1058004097, -1058004094,
 *   -1058004093 .. -1058004089 a -1058004087 sa tu nepouzivaju (pamat je staticka, riesic je vlastny).
 *
 * Poznamka:      Rozmery poli v Types.typ (MTMpcSisoMultiWorkType) musia zodpovedat
 *                konstantam MAX_RESP, MAX_HOR, MAX_CTRL a MAX_ACON (overuje makro MPC_CHECK).
 *                Subor je v kodovani cp1250 (CRLF).
 * Datum poslednej upravy:  12.12.2026 (oprava 1: orezanie OutReference mimo limitov sa zapisuje do historie
 *                a voľnej odozvy; oprava 2: body mekkych obmedzeni vystupu zacinaju od prveho ovplyvnitelneho
 *                kroku pri dopravnom oneskoreni; oprava 3: poziadavka sa pri mekkych obmedzeniach oreze do pasma)
 *****************************************************************************************/


/* ====================================================================================
 MATEMATICKA FORMULACIA (SISO DMC)

 Oznacenie: k = aktualny krok, P = PredictionHorizon, M = ControlHorizon, nm = OutSamplesMerge,
            u = Out (akcny zasah), y = Act (regulovana velicina), w = SetValue / SetTrajectory,
            dU(i) = prirastok akcneho zasahu (i = 0..M-1), x = [dU(0..M-1), eps_u, eps_l].

 0. Model (neparametricky, prechodova odozva g[n] = s_n, g[0] = 0, n = 0..399)
     y(k+j) = y_free(j) + sum_{i=0..M-1} g[j - i*nm + 1] * dU(i),   j = 1..P
     Prvok dU(i) posobi od vzorky i*nm (pre nm = 1 od kroku i); g[n] = 0 pre n <= 0.
     Dynamicka matica:  A[j-1][i] = g[j - i*nm + 1]   (rozmer P x M).
     y_free(j) = volna odozva = ucinok minulych prirastkov OutDeltaScdOld (a meranej poruchy,
     ak DisturbanceEnable), posunuta o korekciu modelu (rozdiel nameranej Act a predikovanej
     hodnoty z predchadzajuceho kroku - integracna korekcia nemeranych poruch).
     FIR model (FIRModel = TRUE) sa najprv kumulativnym suctom prevedie na prechodovu odozvu.
     Predchadzajuci zasah sa pred vypoctom oreze na <OutMin, OutMax> (u_prev); skok jump = u_prev - OutOld
     (OutReference mimo limitov) je pohyb v kroku k, ktory ovplyvni y(k+j) hodnotou g[j]:
         y_free(j) += g[j] * jump,   a do historie sa zapise OutDeltaScdOld[0] = dU(0) + jump.

 1. Ucelova funkcia (minimalizuje sa cez dU):
     J = sum_{j=1..P} Q * ( y(k+j) - w(k+j) )^2  +  sum_{i=0..M-1} R * dU(i)^2
         + Ws * ( eps_u^2 + eps_l^2 )
   Pri aktivnych mekkych obmedzeniach sa poziadavka w(k+j) v ucelovej funkcii oreze na pasmo
   [ActMin, ActMax] (len pre platnu hranicu), t.j. e_free(j) = y_free(j) - clip(w(k+j)).
   kde:
     Q   = Parameter.WeightError         (vaha regulacnej odchylky)
     R   = Parameter.OutMoveSuppression  (vaha potlacenia zmien akcneho zasahu)
     Ws  = Parameter.ActSlackWeight      (vaha poruseniu mekkych obmedzeni vystupu;
                                          0 = automaticky 1000 * (Q + R) * P)
     eps_u, eps_l >= 0 = slack premenne (porusenie ActMax / ActMin); su zaradene len ak
                         ActConstraintEnable = TRUE a prislusna hranica je platna (|x| < 1e29).
   Po dosadeni modelu a oznaceni e_free(j) = y_free(j) - w(k+j):
     J = 1/2 x' H x + q' x + konst.
     H = 2 * ( Q * A'A + R * I )        (blok M x M), H[eps][eps] = 2 * Ws
     q = 2 * Q * A' * e_free            (slack premenne nemaju linearny clen)
   Pouzije sa len prvy prirastok (kĺzavy horizont, receding horizon):
     Out(k) = Out(k-1) + dU(0)

 2. Kvadraticke programovanie (QP)
     min  1/2 x' H x + q' x     pri     C x <= gamma
   H je symetricka pozitivne definitna (pre R > 0 alebo Q > 0 a nenulovy model), preto existuje
   jedine riesenie. Neobmedzene riesenie:  x_unc = - H^-1 q.
   Riesenie s obmedzeniami pomocou duality (Hildrethova metoda; G-I riesi tu istu dualnu ulohu presne):
     P_d = C H^-1 C'      (matica n_con x n_con, pocita sa pri Update)
     d   = gamma + C H^-1 q
     dualna uloha:  min_{lambda >= 0}  1/2 lambda' P_d lambda + lambda' d
     x = x_unc - H^-1 C' lambda = x_unc - E' lambda,   E = C H^-1 (symetria H)
   Hildrethova iteracia (suradnicovy zostup, jeden prechod = jedno prejdenie vsetkych riadkov):
     lambda_i <- max( 0,  - ( d_i + sum_{j != i} P_d[i][j] * lambda_j ) / P_d[i][i] )
   Rychla vetva (Fast-Path): ak je d >= 0, su vsetky obmedzenia splnene pri x_unc a lambda = 0
   (iteracie sa preskocia). Lambda z predchadzajuceho kroku sa pouziva ako pociatocna hodnota
   (warm start). Max. 120 prechodov (150 pri obmedzeniach vystupu). Pri vycerpani poctu
   prechodov sa vysledok este oreze na limity (sekvencna projekcia).

 3. Sustava obmedzeni  C x <= gamma   (n_con = 4*M + pocet bodov obmedzeni vystupu)
   a) Rychlost zmeny:    dU(i) <=  OutDeltaMax            (riadky 0 .. M-1)
                        -dU(i) <=  OutDeltaMin            (riadky M .. 2M-1)
   b) Amplituda u:       u(k-1) + sum_{l<=i} dU(l) <= OutMax    (riadky 2M .. 3M-1)
                       -( u(k-1) + sum_{l<=i} dU(l) ) <= -OutMin (riadky 3M .. 4M-1)
      (C je tu dolna trojuholnikova matica jednotiek; u(k-1) = predchadzajuci Out.)
   c) Mekke obmedzenia vystupu (len ak ActConstraintEnable), v npts <= MAX_ACON bodoch
      j_t rozlozenych po horizonte P:
         A_j * dU - eps_u <=  ActMax - y_free(j)
        -A_j * dU - eps_l <=  y_free(j) - ActMin
      kde A_j je j-ty riadok dynamickej matice. Slack premenne sa trestaju kvadraticky (Ws),
      takze obmedzenie sa porusi len vtedy, ak je jeho dodrzanie nemozne alebo velmi drahe
      voci Q * (y - w)^2. Minimum J automaticky drzi eps >= 0 (zaporne eps by obmedzenie
      sprisnilo a zvysilo cenu). Vystup Slack = max(eps_u, eps_l) [velkost poruesenia].
      Body j_t su rozlozene rovnomerne na intervale j0 .. P, kde j0 je prvy krok, ktory prirastok dU(0)
      ovplyvni (j0 = min{ n >= 1 : g[n] != 0 }, pri dopravnom oneskoreni d je j0 = d + 1); posledny bod je P.
      Pocet bodov npts = min(P, MAX_ACON) sa nemeni.
   Hranice s |hodnota| >= 1e29 sa ignoruju; Ws velke => obmedzenie sa blizi k tvrdemu.
 ==================================================================================== */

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

/* Prvy krok predikcie j (1..P), ktory aktualny prirastok dU(0) ovplyvni (riadok j dynamickej matice je
   A[j-1][0] = g[j]). Pri dopravnom oneskoreni d je g[1..d] = 0, takze vystup y(k+1) .. y(k+d) sa
   aktualnym prirastkom neda ovplyvnit a obmedzenie v tychto bodoch by nutilo slack premennu pokryt
   nevyhnutne porusenie (ostatne body by potom mohli limit prekrocit "zadarmo").
   Pozor: g sa cita z aktualnej kopie odozvy; ak sa model zmeni bez Update, riadky M_con (zostavene pri
   Update) a pravé strany gamma_vec (v cykle) by nesedeli - platilo uz doteraz pre M_con. */
static int first_point(const double* g, int P)
{
	for (int n = 1; n < MAX_RESP && n < P; ++n) {
		if (g[n] != 0.0) return n;
	}
	return P;
}

/* Index kontrolovaneho bodu t (0..npts-1) -> krok predikcie j: rovnomerne rozlozene body na intervale
   j0 .. P (prvy bod je j0 = first_point(), posledny je P). Ak je interval kratsi nez npts, posledny bod sa
   opakuje (zavisle riadky G-I nepridava, Hildreth ich zvlada). Pocet bodov npts sa nemeni. */
static int out_point(int j0, int P, int npts, int t)
{
	int span = P - j0;
	if (span <= 0 || npts <= 1) return P;
	if (npts - 1 >= span) {
		int j = j0 + t;
		return (j <= P) ? j : P;
	}
	return j0 + (int)(((long)t * span) / (npts - 1));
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
		int j0 = first_point(g, P);                      /* prvy ovplyvnitelny krok predikcie */
		for (int t = 0; t < npts; ++t) {
			int r = out_point(j0, P, npts, t) - 1;      /* 0-based riadok dynamickej matice */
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

	/* Orezanie predchadzajuceho zasahu na limity (OutReference mimo limitov nesmie robit ulohu neriesitelnou).
	   Skok jump = u_prev - OutOld je znamy pohyb v kroku k: ovplyvni y(k+j) hodnotou g[j] (voľna odozva,
	   krok 6) a zapise sa do historie prirastkov (krok 10), takze model ostava v zhode s procesom. */
	double u_prev = inst->Internal.OutOld;
	if (u_prev > inst->BasicAdjustment.OutMax) u_prev = inst->BasicAdjustment.OutMax;
	if (u_prev < inst->BasicAdjustment.OutMin) u_prev = inst->BasicAdjustment.OutMin;
	double jump = u_prev - inst->Internal.OutOld;
	inst->Internal.OutOld = u_prev;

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

		yf += g[(j < MAX_RESP) ? j : (MAX_RESP - 1)] * jump;   /* skok z orezania OutReference v kroku k */

		y_free[j - 1] = yf;
		/* Poziadavka mimo pasma [ActMin, ActMax] sa pri aktivnych mekkych obmedzeniach oreze na hranicu */
		double wr = w_traj[j - 1];
		if (cu && wr > inst->BasicAdjustment.ActMax) wr = inst->BasicAdjustment.ActMax;
		if (cl && wr < inst->BasicAdjustment.ActMin) wr = inst->BasicAdjustment.ActMin;
		err_free[j - 1] = yf - wr;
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
	/* (u_prev je uz orezane na limity - viz za bumpless tracking) */
	for (int i = 0; i < M; ++i) {
		gamma_vec[i] = inst->BasicAdjustment.OutDeltaMax;
		gamma_vec[M + i] = inst->BasicAdjustment.OutDeltaMin;
		gamma_vec[2 * M + i] = inst->BasicAdjustment.OutMax - u_prev;
		gamma_vec[3 * M + i] = u_prev - inst->BasicAdjustment.OutMin;
	}
	/* obmedzenia vystupu: pravé strany zavisia od aktualnej volnej odozvy f_j */
	int j0 = first_point(g, P);                          /* rovnaky j0 ako pri zostaveni M_con (Update) */
	for (int t = 0; t < npts; ++t) {
		double fj = y_free[out_point(j0, P, npts, t) - 1];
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
	inst->Internal.OutDeltaScdOld[0] = du_now + jump;     /* cely pohyb kroku k (vratane skoku z orezania) */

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
