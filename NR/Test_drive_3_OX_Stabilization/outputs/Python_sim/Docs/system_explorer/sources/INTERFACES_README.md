# Application launchers (Windows)

Double-click the relevant `.cmd` file in this folder:

- **Simulator.cmd** starts the three-wheel `webcam3d` demonstration and opens
  <http://127.0.0.1:8002/>. Keep its terminal open; press **Ctrl+C** to stop.
  On the page, choose **Start synthetic replay** or **Start webcam**.
- **System Explorer.cmd** opens the offline architecture and project planner
  in your default browser. No installation or server is required.

Keep this folder inside the repository. The launchers work independently of
the current terminal directory and do not contain machine-specific paths.
After downloading or updating the repository, teammates can use the same files.

The simulator requires Python 3.10 or later, using the project's `.venv` when
available, then `py -3`, then `python`. No additional packages are required
for this demonstration. TCP uses port 5002 and the browser uses port 8002.
Starting a second instance on the same ports reports an error in its terminal.
Advanced users can append simulator options when invoking the launcher from
a terminal, for example `Simulator.cmd --no-browser`.

The Ground Station currently has no executable application. Add its launcher
here when that application is implemented.
