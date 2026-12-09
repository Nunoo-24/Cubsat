# J1: native C ABI bridge

The root host build produces `adcs_bridge` (DLL/shared library). Its initial
operation calls the real C3 allocator/actuator source from `adcs_core`, which is
also registered in ESP-IDF. It does not reimplement the algorithm in Python.
The host ABI adapter itself is not an ESP-IDF component.

`Native_Bridge/include/adcs_bridge.h` is the normative C interface. ABI v1
declares fixed-width integers, IEEE binary64 numbers, C calling convention,
explicit structure version/size and opaque instance ownership. Native layout
is checked in C++ and against `ctypes.sizeof` at load. No packing, STL,
exceptions, C++ references or owned input/output buffers cross the ABI.
The caller supplies valid live pointers to the declared buffers; a size field
cannot make an arbitrary invalid pointer safe. Destroy each handle once, after
its last call; do not share an instance concurrently.

`Simulator/native_bridge.py` loads only an explicitly supplied absolute library
file, declares every argtype/restype and checks ABI/layout before creating an
instance. On Windows a portable compiler's runtime DLL directory may be passed
explicitly as `runtime_directory`. It is added for that binding's lifetime;
there is no DLL search/download or build at import. The binding follows the
[Python ctypes C calling convention and signature rules](https://docs.python.org/3.14/library/ctypes.html).

## Time, input and reset

- Python supplies the start instant `now_us` and a positive `dt_us`; time must
  match the instance's next instant, initially zero, without uint64 overflow.
- The adapter maps declared simulation measurements to the canonical S1 types,
  computes the C3 torque output, and returns `next_us=now_us+dt_us`. **It never
  advances a plant.** The owner applies that torque during precisely that interval
  and advances the independent coupled plant once.
- Enabled body-reaction demand is allocated to wheel torque and guarded against
  explicit limits, stale/unavailable speed and device faults. A successful ABI
  call can legitimately return disabled/fault state; success is not actuation.
- Nonzero ABI results leave output and instance time unchanged. Invalid clocks,
  sizes, versions, enum/boolean values or active non-finite demand are rejected.
  Canonical unavailable-sample precedence remains in the core.
- Reset requires a strictly greater caller-chosen epoch and returns the instance clock
  to zero. A previous epoch is rejected. The caller must use a new epoch for
  each new run; uint32 exhaustion requires a new instance. The bridge does not
  manage a global epoch registry.
- Each instance owns its configuration and clock. Creation allocates one small
  host object via nothrow allocation; step/reset allocate nothing. Explicit
  `close()` or the Python context manager releases it.

## Reproduction and scope

Run [BUILDING](BUILDING.md)'s host recipe with a fresh output root. The bridge
is built automatically. Python requires only the standard library. CTest adds
`control.bridge_direct` (same inputs against direct C++ calls) and
`control.bridge_python` (layout/binding, independent instances, atomic rejection,
reset replay and the coupled plant).
On GCC/Clang, `control.bridge_c_header` also compiles the public header as C17.
The integrated suite has 58 CTest entries with Python and this compiler check.

The coupled-plant test applies native commands for 1 s at 10 ms opportunities
to the **hypothetical** orthogonal plant. It checks the independent constant-input
solution: +0.001 N m body demand produces -0.001 N m on W1, body X rate +0.05
rad/s and relative wheel rate -1.05 rad/s at 1 s, with zero world momentum.
Reset reproduces the quaternion/rates exactly for this deterministic fixture.
Encoder feedback is explicitly ideal plant truth in this test; it is not an
attitude estimate or evidence for an S3-controlled loop.

J1 establishes native-source reuse and deterministic actuator/plant coupling.
It does not yet implement wheel-speed, attitude or visual control, feed truth to
an estimator, measure real time, or claim PIL/HIL/hardware. Later features extend
the bridge with versioned operations when their algorithms exist.
