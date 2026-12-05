coming soon ...

# DMCsisoM – Multi-Instance SISO DMC Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm with **multi-instance support** for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.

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

