(*FUNCTION_BLOCK MTMpcSisoMulti*) (*DMC Multi instance implementation, if error - delete next line and uncomment this one*)
{REDUND_ERROR} {REDUND_UNREPLICABLE} FUNCTION_BLOCK MTMpcSisoMulti (*DMC Multi instance implementation*) (*$GROUP=User,$CAT=User,$GROUPICON=User.png,$CATICON=User.png*)
	VAR_INPUT
		Enable : BOOL; (*Enable function block*)
		Parameter : MTMpcSisoMultiParameterType; (*Access to controller settings (target settings)*)
		Update : BOOL; (*Parameter update (rising edge)*)
		SetValue : REFERENCE TO LREAL; (*Intended sequence of reference values*)
		ActValue : LREAL; (*Controlled variables*)
		OutReference : LREAL; (*Manipulating variables acting on controlled system*)
		SetDisturbance : REFERENCE TO LREAL; (*Intended sequence of disturbance values*)
		ActDisturbance : LREAL; (*Measured disturbance take affect on the system*)
		DisturbanceEnable : BOOL; (*Consider intended sequence of disturbance*)
	END_VAR
	VAR_OUTPUT
		Active : BOOL; (*Function block is active*)
		Error : BOOL; (*Function block error active*)
		StatusID : DINT; (*Status information*)
		UpdateDone : BOOL; (*Update is done*)
		Out : LREAL; (*Manipulating variables*)
		OutPredicted : ARRAY[0..199] OF LREAL; (*Predicted sequence of manipulating variables*)
		ActPredicted : ARRAY[0..199] OF LREAL; (*Predicted sequence of controlled variables*)
		Slack : LREAL; (*Slack variables if soft constraints are enabled*)
		ConditionNr : LREAL; (*L2 condition number of Hessian*)
	END_VAR
	VAR
		BasicAdjustment : MTMpcSisoMultiParameterType; (*Internal controller settings*)
		Internal : MTMpcSisoMultiInternalType; (*Data for internal use*)
	END_VAR
END_FUNCTION_BLOCK
