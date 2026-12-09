# Windows Development Environment Setup

## 1. Overview

This document describes how to install, configure, and validate the Windows development environment for the Cube ADCS project.

Its purpose is to ensure that all team members can reproduce a consistent development environment for:

- Version control and collaborative development.
- Python-based simulation and numerical processing.
- Ground Station graphical interface development.
- Embedded firmware development for the ESP32-S3.

The procedures are based on an environment successfully configured and tested on Windows.

**Reference environment:** Python 3.14.8 and ESP-IDF v6.1.0.

Hardware-specific testing and software development are outside the scope of this initial setup procedure.

## 2. Required Software

The following tools are required:

| Software | Purpose |
|---|---|
| Git for Windows | Version control |
| GitHub Desktop | Repository management and collaboration |
| Visual Studio Code | Integrated development environment |
| Python 3.14 | Simulation and Ground Station development |
| ESP-IDF v6.1 | Firmware development for the ESP32-S3 |
| ESP-IDF Installation Manager | ESP-IDF installation and toolchain management |

### 2.1 VS Code Extensions

Install the following extensions:

- **Python** — Microsoft (`ms-python.python`)
- **C/C++** — Microsoft (`ms-vscode.cpptools`)
- **ESP-IDF** — Espressif Systems (`espressif.esp-idf-extension`)

The ESP-IDF extension was successfully configured and validated using version 2.3.0.

### 2.2 Recommended Directory Structure

To avoid build issues caused by spaces or special characters in project paths, the recommended local directory is:

`C:\Dev\cube-adcs-2026`

The ESP-IDF toolchain should be installed separately from the repository.

The validated installation uses:

- ESP-IDF framework: `C:\esp\v6.1\esp-idf`
- ESP-IDF tools: `C:\Espressif\tools`

These are reference paths from the tested computer. Other installations may use different paths.

## 3. Clone the Repository

Before cloning, ensure that you have access to the private GitHub repository.

1. Open GitHub Desktop.
2. Sign in to your GitHub account.
3. Accept the repository invitation, if applicable.
4. Select **File → Clone Repository**.
5. Select `cube-adcs-2026`.
6. Choose a local destination so the resulting repository is located at `C:\Dev\cube-adcs-2026`.
7. Click **Clone**.

Avoid OneDrive-synchronized directories and paths containing spaces or special characters.

Open the repository in Visual Studio Code using **Repository → Open in Visual Studio Code**.

## 4. Verify Git Installation

Open a terminal in VS Code, with the repository as the current directory.

Execute:

`git --version`

`git status`

Both commands should execute successfully.

After synchronizing the `main` branch, the expected status is:

`nothing to commit, working tree clean`

The validated reference environment used Git for Windows version `2.56.0.windows.2`.

## 5. Verify Python Installation

Open a PowerShell terminal and execute:

`py -3.14 --version`

`py list`

The validated Python version is **3.14.8**.

If Python 3.14 is not installed, download and install it from the official Python website:

https://www.python.org/downloads/

Ensure that the Python launcher can locate the installed version before continuing.

## 6. Create the Python Virtual Environment

Navigate to the repository root directory:

`C:\Dev\cube-adcs-2026`

Execute:

`py -3.14 -m venv .venv`

This creates a project-specific Python virtual environment.

The `.venv` directory is excluded from Git through `.gitignore` and should not be committed to the repository.

Each team member must create their own local virtual environment.

**Important:** This Python environment is independent of the environment used internally by ESP-IDF.

## 7. Install Python Dependencies

From the repository root, execute:

`.\.venv\Scripts\python.exe -m pip install --upgrade pip`

Then execute:

`.\.venv\Scripts\python.exe -m pip install -r requirements.txt`

The initial project environment includes:

- NumPy — numerical processing and simulation.
- PyQt5 — graphical user interface development.
- PyQtGraph — graphical visualization and real-time plotting.

The `requirements.txt` file defines the Python package dependencies required to reproduce the project environment.

Any changes to shared dependencies should be documented and committed through the repository workflow.

## 8. Configure the VS Code Python Interpreter

1. Open the repository in VS Code.
2. Press `Ctrl + Shift + P`.
3. Search for **Python: Select Interpreter**.
4. Select the interpreter located at:

`.venv\Scripts\python.exe`

The selected interpreter should belong to the project's virtual environment, rather than the global Python installation or the ESP-IDF environment.

## 9. Validate the Python Environment

### 9.1 Dependency Verification

Execute:

`.\.venv\Scripts\python.exe -m pip list`

Confirm that the required dependencies are installed.

### 9.2 Python Library Import Test

From the repository root, execute:

`.\.venv\Scripts\python.exe -c "import numpy; import pyqtgraph; from PyQt5 import QtCore; print('Python environment: OK'); print('NumPy:', numpy.__version__); print('PyQt5:', QtCore.PYQT_VERSION_STR); print('PyQtGraph:', pyqtgraph.__version__)"`

The command should display:

- `Python environment: OK`
- The installed NumPy version.
- The installed PyQt5 version.
- The installed PyQtGraph version.

### 9.3 Graphical Interface Test

A graphical test can also be performed to verify that PyQt5 and PyQtGraph can create and display a plotting window.

Execute:

`.\.venv\Scripts\python.exe -c "import numpy as np; import pyqtgraph as pg; from PyQt5.QtWidgets import QApplication; app=QApplication([]); x=np.linspace(0, 6.28, 100); w=pg.PlotWidget(title='Cube ADCS - GUI Test'); w.plot(x, np.sin(x)); w.resize(700, 450); w.show(); app.exec_()"`

A window displaying a sinusoidal plot should appear.

Close the window to finish the test.

This test does not create or modify project files.

## 10. Repository Workflow

All development should follow the collaboration guidelines defined in `CONTRIBUTING.md`.

Before starting a new task:

1. Switch to `main` in GitHub Desktop.
2. Fetch and pull the latest changes.
3. Create a new branch from the updated `main`.
4. Implement and test the changes.
5. Commit changes using descriptive commit messages.
6. Publish or push the branch to GitHub.
7. Create a Pull Request for review.
8. Merge the Pull Request after validation.
9. Synchronize the local `main` branch.
10. Delete completed branches when they are no longer required.

Avoid committing generated files, virtual environments, credentials, or machine-specific configurations.

### 10.1 Local VS Code Configuration

The ESP-IDF extension may create local workspace configuration files.

In the reference installation, `.vscode/settings.json` contains a machine-specific ESP-IDF installation path.

This file is excluded from version control through `.gitignore`.

Each developer can therefore maintain their own local configuration without affecting the other team members.

## 11. ESP32-S3 Firmware Development Environment

### 11.1 Installing ESP-IDF

Install the official ESP-IDF VS Code extension and open the **ESP-IDF Installation Manager (EIM)**.

The official installer is available at:

https://dl.espressif.com/dl/eim/index.html

The validated reference environment was installed using:

- Installation mode: Easy Installation.
- ESP-IDF version: 6.1.0.
- Framework directory: `C:\esp\v6.1\esp-idf`
- Tools directory: `C:\Espressif\tools`

For consistent development, team members should use the validated ESP-IDF version unless the project configuration is deliberately updated.

### 11.2 Configuring VS Code

After installation:

1. Open VS Code.
2. Ensure that the ESP-IDF extension is enabled.
3. Execute **ESP-IDF: Select Current ESP-IDF Version** from the Command Palette.
4. Select the installed ESP-IDF v6.1 environment.

The extension should recognize the framework and the required development tools.

For the Cube ADCS hardware, the target microcontroller is **ESP32-S3**, identified in ESP-IDF as `esp32s3`.

Target selection is performed within an ESP-IDF project.

### 11.3 Verifying ESP-IDF

Open the ESP-IDF PowerShell terminal provided by the Installation Manager.

Execute:

`idf.py --version`

The expected result for the reference environment is:

`ESP-IDF v6.1`

This confirms that the ESP-IDF command-line tools are accessible.

### 11.4 Firmware Compilation Test

A compilation test was successfully completed using the official ESP-IDF `hello_world` example.

To avoid affecting the main repository, the test was performed in a temporary directory:

`C:\Dev\esp32s3-sandbox`

To reproduce the test in a new environment, open an ESP-IDF PowerShell terminal and execute the following commands, one at a time:

1. `New-Item -ItemType Directory -Path "C:\Dev\esp32s3-sandbox"`
2. `Copy-Item -Path "$env:IDF_PATH\examples\get-started\hello_world\*" -Destination "C:\Dev\esp32s3-sandbox" -Recurse`
3. `cd C:\Dev\esp32s3-sandbox`
4. `idf.py set-target esp32s3`
5. `idf.py build`

The `set-target` command configures the example for the ESP32-S3 microcontroller.

The `build` command compiles the example and generates the firmware binaries.

The expected successful completion message is:

**Project build complete.**

The temporary sandbox is not part of the Cube ADCS repository and should not be committed.

### 11.5 Hardware Testing

The successful compilation verifies the software toolchain but does not confirm execution on physical hardware.

The following activities remain outside the scope of the initial workspace validation:

- Connecting the XIAO ESP32-S3 Sense.
- Flashing firmware to the microcontroller.
- Monitoring serial output from the physical board.
- Testing onboard peripherals and communication interfaces.
- Validating real-time application behavior.

These tests will be performed during subsequent project development.

## 12. Project Status

The initial Windows development environment has been configured and validated successfully on the reference computer.

The following areas are operational:

- Git and GitHub repository management.
- Collaborative branch and Pull Request workflow.
- Python virtual environment and dependency installation.
- Numerical processing with NumPy.
- Graphical interface creation with PyQt5.
- Data visualization with PyQtGraph.
- ESP-IDF command-line tools and cross-compilation for ESP32-S3.

The Ground Station, simulator, and embedded firmware applications have not yet been implemented.

Development and integration of those applications will follow the project's software architecture and engineering planning activities.

The environment has not yet been reproduced and tested on the remaining team members' computers.

## 13. Development Environment Validation Record

### 13.1 Reference Software Versions

The initial environment was validated on 12 October 2026.

| Software | Validated Version |
|---|---|
| Git for Windows | 2.56.0.windows.2 |
| Visual Studio Code | 1.141.0 |
| Python | 3.14.8 |
| NumPy | 2.5.3 |
| PyQt5 | 5.15.11 |
| PyQtGraph | 0.14.0 |
| ESP-IDF | 6.1.0 |
| ESP-IDF VS Code Extension | 2.3.0 |

These values represent the tested configuration rather than a guarantee that they are the latest available software versions.

### 13.2 Validation Results

| Test | Result |
|---|---|
| Git repository synchronization | PASS |
| Branch creation and management | PASS |
| Commits and Pull Requests | PASS |
| Python package imports | PASS |
| PyQt5 graphical interface execution | PASS |
| PyQtGraph sinusoidal plotting | PASS |
| ESP-IDF environment initialization | PASS |
| ESP32-S3 target configuration | PASS |
| ESP-IDF `hello_world` compilation | PASS |
| Flashing firmware to physical hardware | NOT TESTED |
| Executing firmware on physical hardware | NOT TESTED |
| Reproducing setup on other team computers | NOT TESTED |

### 13.3 Known Warnings and Observations

The ESP-IDF extension diagnostic reported one warning concerning spaces in the Windows system `PATH` variable.

The diagnostic summary showed:

**0 errors, 1 warning**

The installed framework, Python environment, required packages, CMake, Ninja, and cross-compilation tools were detected successfully.

The extension also generated diagnostic errors when activated from the root of the repository, where no standard ESP-IDF application configuration files existed.

These messages did not prevent the successful compilation of the official `hello_world` example in a separate directory.

The ESP-IDF toolchain was subsequently validated by a complete build targeting `esp32s3`.

### 13.4 Validation Conclusion

The reference Windows development environment is **configured and functionally validated** for the initial software development requirements of Cube ADCS.

The Git workflow, Python numerical and graphical environment, and ESP32-S3 firmware compilation toolchain have all passed their respective validation tests.

This provides a reproducible reference setup for the remaining team members.

Hardware execution, subsystem implementation, and software integration will be validated separately during the subsequent project phases.