# Connect the Cube through the Windows PC hotspot

## Objective and network layout

Use the PC's existing Wi-Fi connection for internet access while the PC also
hosts a Wi-Fi hotspot for the Cube. The Cube joins that hotspot as a Wi-Fi
station; the PC remains the Ground Station host and internet gateway:

```text
Internet / upstream Wi-Fi
          │
          ▼
Windows PC (upstream Wi-Fi client + Mobile Hotspot / Internet Connection Sharing)
          │  local hotspot subnet; Windows is commonly 192.168.137.1
          ├── Ground Station on Windows → Cube DHCP address : TCP 5000
          └── WSL Ground Station → 127.0.0.1:15000 → existing PS relay → Cube:5000
```

The PC and Cube stay on Wi-Fi. This does not require Ethernet and does not
require the Cube to advertise its own access point. Windows shares its upstream
internet connection with hotspot clients when its Wi-Fi adapter/driver supports
the concurrent client and hotspot roles.

## Evidence from the project and GitHub

- The [published 2026-12-06 snapshot's recovered Wi-Fi report](https://github.com/Simons-3/cube-adcs-2026/blob/3-axis-motor-manual-control-2026-12-06/Docs/integration/RECOVERED_WIFI_MOTOR_FIRMWARE.md)
  records a Cube running as a station at `192.168.137.136`, reachable from the
  Windows hotspot-side address `192.168.137.1`. This confirms that the Cube and
  PC have used this network arrangement before. That report describes older
  recovered/colleague firmware; it does not prove the current project image
  already has the matching station credentials or mode enabled.
- The same snapshot documents `tools/wsl_cube_wifi_relay.ps1`. It listens only
  on Windows loopback and forwards TCP bytes to the Cube. It is for the case
  where Windows can reach the Cube but WSL cannot route to the hotspot subnet;
  it does not configure Windows Mobile Hotspot or change the Cube's Wi-Fi mode.
- Current project firmware source supports AP and station modes. In station
  mode, `wifi_access_point=false`; `ADCS_WIFI_SSID` / `ADCS_WIFI_PASSWORD`
  build settings take precedence, otherwise the runtime reads the saved
  station configuration from NVS. It switches Wi-Fi storage to RAM before
  runtime changes, so the connection procedure need not write credentials to
  NVS. The firmware does not log the SSID or password.

## Windows hotspot setup

1. Keep Windows connected to the internet-providing Wi-Fi network.
2. Open **Settings → Network & internet → Mobile hotspot**.
3. Set **Share my internet connection from** to the upstream Wi-Fi network and
   **Share over** to Wi-Fi.
4. Open **Properties → Edit**. Choose a private network name and password. Use
   the **2.4 GHz** band so the ESP32-S3 can join. Save the settings, then turn
   Mobile hotspot on.
5. Confirm the PC still has internet access and that the hotspot reports an
   attached device after the Cube joins. Microsoft documents these controls in
   [Use your Windows device as a mobile hotspot](https://support.microsoft.com/en-gb/windows/experience/connectivity-networking/use-your-windows-device-as-a-mobile-hotspot).

Do not put the hotspot password in Git, a shared commissioning log, command
output, or chat. Use a private local configuration route on the Cube.

## Cube firmware configuration

Before changing the active Cube image, identify and preserve its complete
hardware board profile. Keep the existing motor, sensor, battery, watchdog,
stop, and safety settings unchanged; only change the Wi-Fi mode/credentials.
Do not substitute `board_profile.example.hpp` or the sensor-capture profile
for the assembled Cube profile.

The current runtime supports two station-credential sources:

1. A locally configured station SSID/password (`ADCS_WIFI_SSID` and
   `ADCS_WIFI_PASSWORD`) in the ignored/private ESP-IDF build configuration.
   This is the deterministic route when the Cube has no saved profile for the
   Windows hotspot. Keep the generated `sdkconfig`, profile header, build
   directory, and image local and private.
2. A station profile already saved in the Cube's Wi-Fi NVS namespace. This
   works only if its SSID/password match the Windows hotspot. Do not erase or
   overwrite NVS merely to change networks.

The local board profile must select station mode (`wifi_access_point=false`).
When build-time station credentials are empty, the firmware requires a valid
saved station profile or reports Wi-Fi startup unavailable. The project Cube
TCP server uses port `5000`; its IP in station mode comes from DHCP, so do not
assume the AP-mode address `192.168.4.1`.

The original reviewed hardware profile for the assembled Cube is not in the
repository or the supplied local build artifacts. A reconstructed profile has
since been supplied and used to build a private station-mode candidate. Its
reconstruction notes list unresolved hardware assumptions, so it is not proof
of the profile installed on the Cube and is not cleared for flashing. The
candidate and build evidence are in ignored
`chat_outputs/recovery/station-candidate/`; see `BUILD_MANIFEST.md` there.
Before flashing any modified image:

- take a fresh full-flash backup and separately record NVS state/hash;
- confirm the exact application offset and that the operation writes only the
  app partition, preserving NVS;
- verify a tested rollback image/procedure;
- keep all actuator verification and stop interlocks intact; this network
  change alone must not enable motors.

## Find the Cube and connect Ground Station

After the Cube associates, find its DHCP lease by the Cube's known Wi-Fi MAC in
Windows' neighbor/lease table. The project's previous Windows hotspot record
used Cube MAC `1C-DB-D4-5C-4B-A4`, but confirm the identity against the assembled
unit before relying on it. The hotspot-side network is often `192.168.137.0/24`
with the PC at `.1`; inspect the active adapter and lease instead of assuming
those addresses.

From Windows PowerShell, test the discovered address without sending control
commands:

```powershell
Test-NetConnection <cube-ip> -Port 5000
```

Launch the Ground Station on Windows using the discovered IP:

```powershell
python -m Ground_Station.ground_station --transport tcp `
  --host <cube-ip> --port 5000 --auto-connect
```

If the Ground Station runs inside WSL and WSL cannot route to the Windows
hotspot subnet, keep the existing relay open in PowerShell:

```powershell
powershell.exe -ExecutionPolicy Bypass -File .\tools\wsl_cube_wifi_relay.ps1 `
  -CubeAddress <cube-ip>
```

Then point WSL's Ground Station to the loopback listener:

```bash
python -m Ground_Station.ground_station --transport tcp \
  --host 127.0.0.1 --port 15000 --auto-connect
```

The relay binds to loopback only. It forwards the TCP stream and provides no
application-level validation or encryption; use it only on the trusted PC.

## Verification sequence and rollback

Keep this network check separate from motor/stabilization testing:

1. Confirm Windows internet works before and after enabling Mobile Hotspot.
2. Confirm Cube Wi-Fi reports associated and has a non-null DHCP IPv4 address
   in `LINK_STATUS`/diagnostics.
3. Confirm Windows can open TCP port 5000 at that DHCP address. If using WSL,
   confirm only the loopback relay path is needed and then test that route.
4. Launch exactly one Ground Station; require `CONNECTED`, successful
   capabilities/status, and fresh telemetry.
5. Leave every wheel target at zero. Do not use manual control as a network
   test.
6. If the Cube does not associate, stop the test. Restore its saved AP-mode
   image/configuration using the verified rollback plan; do not erase NVS.

Record the Windows hotspot band/subnet, Cube DHCP address and MAC, active
firmware/profile identifiers, TCP reachability, GS telemetry freshness, and
whether the WSL relay was used. Redact network names/passwords from shared logs.

## Current status

The Windows/ICS-to-Cube-station method has now been exercised with the private
station candidate. Windows reports the Cube on the hotspot, TCP/5000 is
reachable, and one read-only Ground Station session is connected through the
WSL loopback relay. This verifies the network path; it does not validate the
reconstructed hardware profile or motor-control path.

### Initial Windows check — 2026-12-07, before the station flash

- Mobile Hotspot was enabled and remained operational on the 2.4 GHz band.
  The hotspot interface was `192.168.137.1/24`; its private SSID is recorded
  only in Windows and is intentionally omitted here.
- On a later follow-up check the hotspot had stopped; it was restarted through
  Windows' tethering API and is currently `On` at the same interface/address.
  The API reported zero attached clients. Windows' no-connection timeout was
  enabled and causing the idle shutdown; it is now disabled so the hotspot can
  remain available while the Cube is not yet associated.
- The upstream Wi-Fi adapter remained connected (`192.168.46.83`), and a
  TCP/443 connection to `1.1.1.1` succeeded after enabling the hotspot;
  `https://www.microsoft.com` returned HTTP 200.
- Windows services `icssvc`, `SharedAccess`, and `WlanSvc` were running.
- No client DHCP neighbor/lease was visible on the hotspot interface, and the
  tethering API reported zero clients. The Cube's association to the PC
  hotspot is not confirmed.
- Read-only serial access is now available through Windows COM7. The Cube
  boot log reports ESP-IDF 6.1, factory app offset `0x20000`, and
  `LINK_STATUS` state 3 with IPv4 `192.168.4.1`, consistent with its own AP
  mode. Sensor and motor telemetry are being emitted on serial, but no Ground
  Station session or TCP/5000 listener was present on Windows. The Cube's
  hotspot association, DHCP address, TCP/5000 reachability, and fresh GS
  telemetry had not been verified at that pre-flash stage.
- The WSL USB/IP attachment had a sysfs `ttyACM0` entry but no `/dev` node;
  the device was returned to Windows and is visible as COM7. The local
  `chat_outputs/idf-build/runtime-example` cache has an empty
  `ADCS_RUNTIME_PROFILE_HEADER`, so it is only a profileless example build.
  No reviewed deployable hardware profile or verified rollback image was
  found. Do not flash or change NVS under these conditions.
- A later local check found the ignored `Cube_Firmware/sdkconfig` has empty
  station SSID/password fields. Windows' saved hotspot configuration has both
  fields set; an in-memory comparison reports neither matches. No credential
  values were printed. The stated original `Projetos/Motor control` directory
  is absent, and no original local Cube build cache/profile was found. The user
  supplied a reconstructed profile, now kept privately in
  `chat_outputs/recovery/profile-input/`; its notes state that several
  hardware values are assumptions. It is not the missing reviewed profile.
- A separate clean Windows clone contains only the public profile interface,
  generic example, and `sdkconfig.defaults`; it has no ignored generated config,
  private profile, or build image. The authenticated latest GitHub release has
  zero binary assets.
- A private, ignored readback script is staged at
  `chat_outputs/recovery/read_cube_flash_backup.ps1`. It reads exactly 8 MiB
  (`0x0`–`0x7fffff`) from COM7, checks the output length, hashes the full dump
  and NVS region, and extracts the factory-app slice from `0x20000` for
  rollback. It requires the operator confirmation phrase because esptool resets
  the Cube into ROM download mode and resets it back to its existing app after
  reading.
- After operator approval, the readback completed on 2026-12-07. The private
  dump is `chat_outputs/recovery/backups/cube-full-flash-20261207-113632.bin`
  (8,388,608 bytes). Its SHA-256 and the NVS/factory-app hashes are in the
  ignored `.sha256` sidecar. The dump's partition table confirms NVS at
  `0x9000+0x6000` and factory app at `0x20000+0x280000`; the extracted factory
  app slice byte-matches the dump. Files are mode `600` in a mode `700`
  directory. Esptool reported a hard reset after the read; no flash or NVS
  write command was issued.
- `image-info` validates the factory-app slice as ESP32-S3 `cube_adcs`
  version `0.3.0-control`, built with ESP-IDF 6.1.1 on 2026-12-06. The image
  checksum and validation hash are valid. This identifies the installed app;
  it does not reconstruct the missing private board-profile header.
- The user supplied a reconstructed profile at
  `Cube_ADCS_Persistent/All_Axis_Profile_Reconstruction_2026-12-07/`. Its
  notes explicitly identify unresolved SPI, scale, acceleration, and stop
  timing assumptions. No original CMake cache or build manifest accompanied
  it. A private station candidate was built with ESP-IDF 6.1.1 by changing
  only `wifi_access_point` from `true` to `false`; its private build
  configuration contains the locally matched Windows hotspot credentials.
  No credential values are recorded in this guide.
- The candidate `cube_adcs.bin` is 1,200,608 bytes, SHA-256
  `32E25C533FB23581564AACCAA62310D4BFF4D6F88B6C4504F1A5EEBEA59B16DA`,
  and fits the verified factory app partition (`0x20000`, size `0x280000`).
  The candidate partition table byte-matches the full-flash backup. The full
  backup SHA-256 remains
  `85AAE3EA0C2745EE27528B951F84F429C54AD944EE128C70E1BB4F148E89604A`;
  NVS is preserved in that backup and its hash is recorded in the private
  sidecar. These checks establish recoverability and image placement, not
  equivalence of the reconstructed profile to the assembled hardware.
- After the user's explicit authorization, esptool 5.7.0 wrote only the
  station candidate at app offset `0x20000` (1,200,608 bytes). It erased the
  app image's sector range only (`0x20000`–`0x145fff`) and verified the
  written image hash. The NVS partition (`0x9000+0x6000`) was not written.
- After boot, Windows showed the Cube's known MAC on the hotspot with DHCP
  address `192.168.137.108`. A follow-up read-only Cube status query confirmed
  `LINK_STATUS state=3`, the same IPv4 address, RSSI `-34 dBm`, and no startup
  error. Windows TCP/5000 and upstream TCP/443 checks succeeded. WSL could not
  route directly to the Cube, so the existing
  loopback-only relay forwards `127.0.0.1:15000` to
  `192.168.137.108:5000`. Exactly one WSL Ground Station is running in
  `--read-only` mode on that relay. Its TCP connection and the Windows relay's
  TCP connection to the Cube are established.
- A post-flash, 15-second read-only USB probe received fresh capabilities,
  system status, IMU, magnetometer, battery, link, camera, and motor-speed
  messages. System mode was `STANDBY`. **Motor speeds were invalid for all
  three wheels in 130/130 samples, and no MOTOR_DIAGNOSTICS message arrived.**
  The pre-flash probe had valid X/Y speed feedback and intermittent Z
  feedback. No motor command was sent. Keep motor targets at zero and do not
  use this reconstructed-profile image for motor checks until the hardware
  profile and missing motor telemetry are resolved.
- The detailed backup, exact app image, test probe, and deployment results are
  kept in the private
  `Cube_ADCS_Persistent/Project_State_2026-12-07_PC_Hotspot_Station_Test/`
  bundle. The profile remains a reconstruction with unresolved hardware
  assumptions; recover/review the original profile before treating this image
  as a validated hardware build.

The host-side hotspot, upstream internet, serial observability, private backup,
and station-candidate build are recorded above. The source selects AP or
station mode from the board profile at startup; no runtime Wi-Fi mode-switch
command was found. Network commissioning succeeded with the reconstructed
profile, but the missing original profile and post-flash motor-feedback loss
remain blockers for any motor check. Keep motor targets at zero and do not
send motor commands until the hardware profile and feedback are validated.
