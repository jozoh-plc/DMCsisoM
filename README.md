# DMCsisoM – Multi-Instance SISO DMC Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm with **multi-instance support** for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.

## Features and Limitations of the Implementation

* **Independent controllers.** Each instance is an independent variable; different instances can have different models, horizons, and limits.
* **Memory.** Memory usage scales linearly with the number of instances; for a large number of instances, it is recommended to choose a small `MAX_CTRL`.
* **Maximum horizons.** The control horizon is limited by the constant `MAX_CTRL` (default `20`); the prediction horizon $P \le 200$ and the model length of `400` samples remain unchanged.
* **Library name.** It require usage of provided library $\color{green}{\textbf{DMCsisoM}}$.
* **Modified `Types.typ`.** It require usage of provided data types from library.
* **Performance.** The execution time is a few microseconds higher than that of the original block (DMCsiso); it should be measured on the target platform.

## Overview

The general description and usage from **[DMCsiso](https://github.com/jozoh-plc/DMCsiso)** also apply to this library, with the following differences and additions:
* **Control Type:** SISO (1 manipulated variable, 1 controlled variable per instance)
* **Architecture:** Multi-instance (allows running multiple independent SISO DMC controllers simultaneously without memory conflicts)
* **Target Platform:** B&R Automation Studio 6

## Installation

The general description and usage from **[DMCsiso](https://github.com/jozoh-plc/DMCsiso)** also apply to this library, with the following differences and additions:
**Name of function block** - $\color{green}{\textbf{MTMpcSisoMulti}}$ and **used data type** - $\color{green}{\textbf{MTMpcSisoMultiParameterType}}$.

## Related Libraries

* **[DMCsiso](https://github.com/jozoh-plc/DMCsiso)** – Single-Instance SISO DMC library
* **[DMCmimoM](https://github.com/jozoh-plc/DMCmimoM)** – Multi-Instance MIMO DMC library

