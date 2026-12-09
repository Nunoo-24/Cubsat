# Local workspace files excluded from the snapshot

The `Snapshot_1.12.26` commit was assembled from the current `stash@{0}` source tree and its untracked-file parent. Relevant project documentation, screenshots, and the stationary USB sensor capture were included.

## Local-only files copied into the snapshot

- `chat_outputs/board_profile_cube_sensor_capture.hpp` is the current sensor-only board profile. It contains pin/sensor settings and explicitly does not configure motor output. It is included at `Cube_Firmware/runtime/board_profile_cube_sensor_capture.hpp` so the observed Cube configuration is reproducible.
- `chat_outputs/usb_tmtc_probe.py` is a read-only USB TMTC smoke probe. It is included at `tools/usb_tmtc_probe.py`.
- `chat_outputs/xwd_to_png.py` is a standard-library image conversion utility. It is included at `tools/xwd_to_png.py`.
- `Cube_Firmware/tools/sensing_recorder/dependencies.lock` pins the recorder's ESP-IDF component dependencies and is included beside its component manifest.

## Local-only files not copied

- `chat_outputs/` occupied about 8 GB. Its ESP-IDF toolchain installation, generated build trees, ELF/map/BIN outputs, flash backups/readbacks, local `sdkconfig` files, and generated logs were excluded. These are build artifacts or machine/hardware-specific configuration; some configuration and backups may contain provisioning or device data. They remain in the original workspace until the clean-clone gate is complete.
- `Cube_Firmware/chat_outputs/` contains generated firmware build logs and was excluded.
- `Cube_Firmware/sdkconfig`, `Cube_Firmware/sdkconfig.old`, and `Cube_Firmware/tools/sensing_recorder/sdkconfig` are ignored, machine-local ESP-IDF configuration and were excluded. Tracked `sdkconfig.defaults` files remain included.
- `Cube_Firmware/managed_components/` and `Cube_Firmware/tools/sensing_recorder/managed_components/` are downloaded ESP-IDF components. They were excluded because the project manifests and lockfiles describe how to restore them.
- Python `__pycache__` directories and `.pyc` files were excluded as generated caches.

No local Wi-Fi credentials, private keys, firmware build outputs, flash dumps, or SDK configuration files were added to the snapshot. The original stash was retained.
