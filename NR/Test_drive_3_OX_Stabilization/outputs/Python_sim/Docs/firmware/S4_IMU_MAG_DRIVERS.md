# S4 — Physical I2C IMU / magnetometer adapters

Owner: Sensing developer. Consumers: the S2 acquisition stage (and through it
S3), the team member who records data on the cube.

Roadmap evidence for S4: *"verified readings/scales/signs and consistent adapter
behaviour. Can start when hardware arrives, alongside simulated algorithm work."*

**Status:** portable register-level fake-bus regression. A local bench variant
recorded MPU-6500 identity and raw samples on 23 November 2026; the corresponding
explicit model option is now incorporated in the official driver. The integrated
image has not been commissioned on the cube. Scales, mounting and calibration
still require physical acceptance (procedure below).

## Files

| Path | Purpose |
|---|---|
| `adcs_core/include/adcs/i2c_bus.hpp` | Portable `I2cBus` interface (write, write-read, start-up delay), register helpers, `DeviceInitResult`, 16-bit decoding. |
| `adcs_core/include/adcs/mpu6050.hpp` | MPU-6050 / explicit MPU-6500 driver: initialization, data-ready read, decoding, saturation levels. |
| `adcs_core/include/adcs/lis3mdl.hpp` | LIS3MDL driver: same structure. |
| `sensing_drivers/include/…/esp_i2c_bus.hpp`, `src/esp_i2c_bus.cpp` | ESP-IDF `i2c_master` implementation of `I2cBus` (default D4 = GPIO5 SDA, D5 = GPIO6 SCL, 400 kHz). |
| `sensing_drivers/include/…/raw_log_printer.hpp`, `src/raw_log_printer.cpp` | Raw readings as `adcs-sensor-log v1` lines. |
| `Cube_Firmware/tools/sensing_recorder/` | Separate ESP-IDF project: records raw data on the cube to the USB console. |
| `Tests/firmware/sensing/support/fake_i2c.hpp`, `test_imu_mag_drivers.cpp`, `header_*.cpp` | Tests. |

The drivers deliver **raw readings in the sensor's own axes and SI units**. The
S2 acquisition stage does the rest: rejection, gaps, mounting rotation `q_BS`
and S1 metadata. Simulated and physical data therefore follow exactly the same
path.

## Register facts used (with sources)

**MPU-6050.** InvenSense Product Specification Rev 3.4 and Register Map Rev 4.2.

- Address 0x68 (AD0 low) or 0x69.
- `WHO_AM_I` (0x75) = 0x68.
- `PWR_MGMT_1` (0x6B): `DEVICE_RESET` b7, `SLEEP` b6, `CLKSEL` b2:0 (1 = PLL with
  the X gyro).
- `SMPLRT_DIV` 0x19; `CONFIG` 0x1A (`DLPF_CFG` b2:0); `GYRO_CONFIG` 0x1B
  (`FS_SEL` b4:3); `ACCEL_CONFIG` 0x1C (`AFS_SEL` b4:3).
- `INT_ENABLE` 0x38 (`DATA_RDY_EN` b0); `INT_STATUS` 0x3A (`DATA_RDY_INT` b0,
  cleared on read).
- Burst from 0x3B: 14 bytes big-endian (ax, ay, az, temperature, gx, gy, gz).
- Scales: 131 / 65.5 / 32.8 / 16.4 LSB per °/s; 16384 / 8192 / 4096 / 2048 LSB
  per g.
- Temperature = raw/340 + 36.53 °C.
- Sample rate = 1 kHz/(1 + `SMPLRT_DIV`) with the DLPF on.

**MPU-6500 alternative.** InvenSense RM-MPU-6500A-00 rev 2.1 and
PS-MPU-6500A-01 rev 1.1. Select `MpuModel::Mpu6500` explicitly; the default
still checks MPU-6050 identity. The 6500 path checks WHO_AM_I = 0x70, configures
and reads back the additional accelerometer filter and axis power registers,
and uses the model-specific temperature conversion. The previously recorded
bench address/range is local evidence, not a new default configuration.

**LIS3MDL.** ST datasheet DocID024204.

- Address 0x1C (SDO/SA1 to GND) or 0x1E.
- `WHO_AM_I` (0x0F) = 0x3D.
- `CTRL_REG1` 0x20: `TEMP_EN` b7, `OM` b6:5, `DO` b4:2, `FAST_ODR` b1.
- `CTRL_REG2` 0x21: `FS` b6:5, `SOFT_RST` b2.
- `CTRL_REG3` 0x22: `MD` b1:0 (00 = continuous).
- `CTRL_REG4` 0x23: `OMZ` b3:2, `BLE` b1.
- `CTRL_REG5` 0x24: `BDU` b6.
- `STATUS` 0x27: `ZYXOR` b7, `ZYXDA` b3.
- Output from 0x28: little-endian. The register address MSB enables
  auto-increment.
- Scales: 6842 / 3421 / 2281 / 1711 LSB per gauss; 1 gauss = 10⁻⁴ T.

**Defaults.**

- MPU-6050: ±250 °/s, ±2 g, `DLPF_CFG` 3 (about 44 Hz), 200 Hz.
- LIS3MDL: ±4 gauss, ultra-high-performance on all axes, 80 Hz, continuous,
  block data update. Its temperature sensor stays off because its offset is not
  used.

These ranges match the S2 datasheet profiles and the S3 starting configuration.

## Behaviour

**Initialization** returns `Ok / InvalidConfig / BusError / WrongIdentity /
ConfigReadbackMismatch`. Every configuration register is **read back**.

- MPU-6050 sequence: reset, 100 ms, `WHO_AM_I`, wake on the X-gyro PLL, 50 ms
  (gyro start-up), sample divider, DLPF, ranges, data-ready enable, read-back.
- LIS3MDL sequence: `WHO_AM_I`, soft reset, 10 ms, `CTRL1`, `CTRL2`, `CTRL4`,
  `CTRL5`, then `CTRL3` last (it starts the continuous conversion), read-back.

**Read.**

- With data-ready clear → `NotReady`. The S2 stage turns it into Unavailable,
  never a zero.
- A failed transfer, or a read before initialization → `BusError`.
- LIS3MDL overruns (`ZYXOR`) are counted.

**Saturation levels** for `ImuAcquisitionConfig` / `MagAcquisitionConfig` come
from the drivers:

- MPU-6050: the code 32767 in SI. Codes ±32767 and −32768 are reported
  `Saturated`; ±32766 is accepted.
- LIS3MDL: the nominal full scale.

**Bus.** Both chips share the bus (0x68 and 0x1C), which the tests check. The
ESP-IDF bus:

- maps a NACK (`ESP_ERR_INVALID_RESPONSE`) to `Nack` and a timeout to `Timeout`;
- rounds start-up delays **up** to whole scheduler ticks.

## Recording on the cube (for S3 calibration and analysis)

`Cube_Firmware/tools/sensing_recorder` is a separate ESP-IDF project. It does not use
the Control-owned `Cube_Firmware/main` and has its own `sdkconfig.defaults` and
recorder configuration menu. The **ADCS sensing recorder** Kconfig options
select the MPU model (MPU-6050 or MPU-6500) and its 7-bit I2C address (0x68 or
0x69). Defaults match the cube already verified by its installed firmware:
MPU-6500 at 0x69 (WHO_AM_I 0x70). There is no automatic model/address
detection: confirm the fitted chip and AD0 wiring before changing these
settings. These settings do not change the LIS3MDL address.

- a 1 ms scheduler tick;
- the USB Serial/JTAG port (the XIAO's USB-C connector) as the primary console.
  The default UART0 console at 115200 baud (about 11.5 kB/s) could not carry the
  roughly 30 kB/s of log lines.

It:

- initializes both chips;
- prints the selected MPU model and address in both the status line and log
  header, for example `# recorder: MPU-6500 @0x69 ok, LIS3MDL ok`, or the reason
  for a failure (wiring, address, pull-ups, identity);
- polls both data-ready flags every 1 ms and prints every new reading as an
  `adcs-sensor-log v1` line.

Timestamps are `esp_timer` at the poll (Monotonic, this boot). They can lag the
true sample by about 1 ms plus the transfer.

```
idf.py -C Cube_Firmware/tools/sensing_recorder -B chat_outputs/recorder/build \
  -DSDKCONFIG=chat_outputs/recorder/sdkconfig menuconfig
```

In **ADCS sensing recorder**, select the MPU model and address identified on
the board, then save and exit. Build/flash/monitor with the same `-B` and
`-DSDKCONFIG` paths so the selection is retained:

```text
idf.py -C Cube_Firmware/tools/sensing_recorder -B chat_outputs/recorder/build \
  -DSDKCONFIG=chat_outputs/recorder/sdkconfig build flash monitor
```

The second command flashes the separate recorder application to the ESP32-S3;
it is not the normal Control firmware. Confirm the board and chosen settings
before running it.

This recorder also initializes the board camera and streams actual QQVGA
(160×120) JPEG frames as `IMAGE` records over USB. It does not access CAN or
motor voltage, and it does not emit camera target-detection metadata. The
Ground Station performs the optional black-point detection locally on each
received frame. The image viewer preserves the full frame aspect ratio; the
user-entered horizontal FOV is used to derive angular offsets, and vertical FOV
is estimated from the frame ratio (assuming square pixels). Camera mounting
alignment still needs calibration before those offsets can be treated as
body-frame errors.

To save the log, in the ESP-IDF monitor:

1. Press `Ctrl+T` then `Ctrl+L` to start saving. The monitor writes
   `log.sensing_recorder.<date>.txt` in the current folder.
2. Press `Ctrl+T` then `Ctrl+R` to reset the chip, so the log header is saved
   too.
3. Record.
4. Press `Ctrl+T` then `Ctrl+L` again to close the file.

In the file, delete every line before `# adcs-sensor-log v1`, then:

```
sensing_tool acquire sensors=rec.csv           # counters: gaps, bus errors, saturation
sensing_tool calibrate-accel xup=… … out=cal.txt
sensing_tool calibrate-mag sensors=… cal=cal.txt out=cal.txt
sensing_tool replay sensors=… cal=cal.txt out=attitude.csv
```

The recorder's line format is tested on the host against the reader: the 16-bit
codes come back exactly.

## Verification on the cube (to do, in this order)

1. **Bus.** Both chips answer (recorder header line); `acquire` shows no bus
   errors over a few minutes.
2. **Sensor axes and signs.** Lay the cube still on each face: the accelerometer
   axis that points up reads about +9.8 m/s². Turn the cube by hand about each
   body axis: the gyro sign follows the right-hand rule. Point a known direction
   of the field (or a small magnet) along each axis. Write the measured
   chip-to-body rotations as `imu_mount_rotation_vector_rad` /
   `mag_mount_rotation_vector_rad`.
3. **Scales.** At rest |f| ≈ 9.8 m/s² after the six-face calibration. One full
   turn by hand integrates to about 360°.
4. **Rates.** `acquire` reports about 200 IMU and 80 magnetometer samples per
   second with few gaps.
5. **Motors.** Record again with the wheels spinning to see magnetic and
   vibration effects (S9).

## Decisions for the reviewer

1. **Portable drivers on an `I2cBus` interface.** The same driver code is
   tested on the host with a datasheet-based fake and compiled for the ESP32-S3.
2. **Every configuration register is read back.** A wrong address, chip or
   wiring is reported, not hidden.
3. **Data-ready polling.** No interrupt line is free in the pinout (D3 is the
   CAN controller's INT).
4. **The recorder is a separate tool project**, so Control's firmware stays
   untouched. The final firmware will call the same drivers through Control's
   scheduler.
5. **`sensing_drivers`** gains the I2C bus and the log printer. Still not
   required by `Cube_Firmware/main` until Control adds it.

## Tests and evidence

`sensing.imu_mag_drivers` covers:

- 16-bit decoding;
- MPU-6050 datasheet anchors (131 LSB = 1 °/s, 16384 LSB = 1 g, −521 LSB = 35 °C)
  for all ranges;
- the initialization sequence and the exact register values written;
- data-ready (`NotReady`, clear-on-read), the burst read, temperature;
- refusals: no device, wrong identity, configuration not sticking, wrong
  address, invalid configuration, every initialization transaction failing in
  turn, read failure;
- saturation through the real acquisition stage;
- LIS3MDL register values for the default and another configuration;
- little-endian decoding (6842 LSB = 100 µT), continuous mode written last,
  overrun counting, the auto-increment bit;
- the shared bus;
- recorder line round trip with exact codes.

Also: `sensing.header_*` for the three new headers.

Cross-compiled for the ESP32-S3 (ESP-IDF 6.1, GCC 15.2): the I2C adapter, the
printer, the recorder project, and the unchanged C1 firmware with the component
present.

**Not executed:**

- any transfer on a real I2C bus, any reading from the chips;
- the axis and sign checks;
- the real sample timing and the console throughput.

Not in QEMU either. An application linking `sensing_drivers` stopped at start-up
in the Espressif QEMU (ESP-IDF 6.1), right after the ADC calibration-version
message. The C1 firmware, which does not link `esp_adc`, boots there.

`esp_adc` runs the SAR ADC hardware self-calibration from a global constructor.
QEMU most likely does not emulate this. Real chips run this calibration at every
boot.
