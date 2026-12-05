
TYPE
	MTMpcSisoMultiParameterType : 	STRUCT  (*Parameters of MTMpcSiso*)
		OutRespAct0 : REFERENCE TO LREAL; (*Step response of controlled variable to change of manipulated variable*)
		DistRespAct0 : REFERENCE TO LREAL; (*Step response of controlled variable to change of disturbance variable*)
		PredictionHorizon : UINT; (*Prediction horizon*)
		ControlHorizon : UINT; (*Control horizon*)
		OutSamplesMerge : UINT; (*Number of samples merged in control horizon*)
		CycleFactor : UINT; (*Cycle factor*)
		OutMoveSuppression : LREAL; (*Move suppression factor of manipulated variable*)
		WeightError : LREAL; (*Weighting factor of control error*)
		OutMax : LREAL; (*Upper limit of manipulated variable*)
		OutMin : LREAL; (*Lower limit of manipulated variable*)
		OutDeltaMax : LREAL; (*Upper limit of manipulated variable rate*)
		OutDeltaMin : LREAL; (*Lower limit of manipulated variable rate*)
		ActMax : LREAL; (*Upper limit of controlled variable*)
		ActMin : LREAL; (*Lower limit of controlled variable*)
		ActSlackWeight : LREAL; (*Weighting factor of slack variable for controlled variable*)
		OutSlackWeight : LREAL; (*Weighting factor of slack variable for manipulated variable*)
		FIRModel : BOOL; (*Use finite impulse response model instead of step response model*)
	END_STRUCT;
	MTMpcSisoMultiWorkType : 	STRUCT  (*Variables for Multi instace*)
		g : ARRAY[0..399]OF LREAL;
		gd : ARRAY[0..399]OF LREAL;
		y_free : ARRAY[0..199]OF LREAL;
		err_free : ARRAY[0..199]OF LREAL;
		q : ARRAY[0..19]OF LREAL;
		x : ARRAY[0..19]OF LREAL;
		H : ARRAY[0..399]OF LREAL;
		H_inv : ARRAY[0..399]OF LREAL;
		M_con : ARRAY[0..1599]OF LREAL;
		E_mat : ARRAY[0..1599]OF LREAL;
		P_dual : ARRAY[0..6399]OF LREAL;
		gamma_vec : ARRAY[0..79]OF LREAL;
		k_vec : ARRAY[0..79]OF LREAL;
		lambda : ARRAY[0..79]OF LREAL;
		aug : ARRAY[0..799]OF LREAL;
		matrices_ready : DINT;
	END_STRUCT;
	MTMpcSisoMultiInternalType : 	STRUCT  (*Internal data of MTMpcSisoLite*)
		CycleTime : LREAL; (*Task cycle time*)
		UpdateOld : BOOL; (*Temp. mem.*)
		EnableOld : BOOL; (*Temp. mem.*)
		CycleCount : UINT; (*Cycle counter*)
		ActOld : LREAL; (*Old controlled variable*)
		OutOld : LREAL; (*Old manipulated variable*)
		DistOld : LREAL; (*Old disturbance variable*)
		ActPrd : ARRAY[0..199]OF LREAL; (*Predicted controlled variable*)
		OutDeltaOpt : ARRAY[0..200]OF LREAL; (*Optimal change of manipulated variable*)
		OutDeltaScdOld : ARRAY[0..199]OF LREAL; (*Past changes of manipulated variable*)
		DistDeltaScdOld : ARRAY[0..199]OF LREAL; (*Past changes of disturbance variable*)
		Iter : UDINT; (*Number of iterations*)
		Bootkey : USINT; (*Bootkey*)
		Work : MTMpcSisoMultiWorkType; (*Pracovn· pam‰ù pre multi-inötanciu*)
	END_STRUCT;
END_TYPE
