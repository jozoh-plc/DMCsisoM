coming soon ...

# DMCsisoM – Multi-Instance SISO DMC Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm with **multi-instance support** for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.

## Features and Limitations of the Implementation

* **Independent controllers.** Multiple instances do not form a MIMO controller; cross-channel couplings are not taken into account, nor are constraints jointly optimized.
* **Memory.** Memory usage scales linearly with the number of instances; for a large number of instances, it is recommended to choose a small `MAX_CTRL`.
* **Maximum horizons.** The control horizon is limited by the constant `MAX_CTRL` (default `20`); the prediction horizon $P \le 200$ and the model length of `400` samples remain unchanged.
* **Modified `Types.typ`.** It require usage of provided data types from library.
* **Performance.** The execution time is a few microseconds higher than that of the original block (DMCsiso); it should be measured on the target platform.

## Overview

* **Control Type:** SISO (1 manipulated variable, 1 controlled variable per instance)
* **Architecture:** Multi-instance (allows running multiple independent SISO DMC controllers simultaneously without memory conflicts)
* **Target Platform:** B&R Automation Studio 6

## Installation

1. Click the green **Code** button above and select **Download ZIP**.
2. Extract the downloaded `DMCsisoM-main.zip` archive and rename the inner folder from `DMCsisoM-main` to **`DMCsisoM`** (or re-zip it as `DMCsisoM.zip`).
3. Open your project in **B&R Automation Studio 6**.
4. In the *Logical View*, right-click on **Libraries** and select **Import Library** (from folder or `.zip`).

## Related Libraries

* **[DMCsiso](https://github.com/jozoh-plc/DMCsiso)** – Single-Instance SISO DMC library
* **[DMCmimoM](https://github.com/jozoh-plc/DMCmimoM)** – Multi-Instance MIMO DMC library

