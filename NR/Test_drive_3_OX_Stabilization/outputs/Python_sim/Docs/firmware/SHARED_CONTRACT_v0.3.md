# Shared firmware contract 0.3: C6 effective modes

5 November 2026. Additive successor to [0.2](SHARED_CONTRACT_v0.2.md). The actual
S1 definitions in `adcs/data_types.hpp` remain canonical. Quaternion, frame,
units, wheel ordering, metadata/epoch/validity precedence and snapshot layout are
unchanged. This revision appends WheelSpeed, BodyRate and Attitude to the existing
uint8 OperatingMode enum; Standby retains its value. Explicit ABI mappings avoid
depending on the C++ enum's numeric representation.

A Control application starts unarmed in Standby. A selected reference is separate
from the effective snapshot mode. An explicit Arm action must pass configured
data/source/time/feedback checks. A mode change disarms; a same-mode reference
change is atomic and resets wheel integrals. An identical newer reference renews
the lease without resetting the integrals. Invalid/replayed references leave the
previous accepted reference and lease unchanged. A control fault disables torque,
clears the reference and latches until explicitly acknowledged with healthy data;
acknowledgment alone cannot rearm. Broken control time requires a new epoch reset.

C6's application arming is simulation-only. Hardware source configuration cannot
be armed by this delivery. Physical acceptance/authorization and runtime timing
are future adapter responsibilities. Default ESP-IDF startup remains Standby.

The application uses canonical S1 attitude and wheel feedback, the actual C4/C5
controllers, and the shared snapshot builder. Local fault/action diagnostics stay
outside the wire schema. [ICD 0.4](../TMTC_ICD_v0.4.md) defines effective-mode
reporting in the existing SYSTEM_STATUS payload. No new wire command is implied.
