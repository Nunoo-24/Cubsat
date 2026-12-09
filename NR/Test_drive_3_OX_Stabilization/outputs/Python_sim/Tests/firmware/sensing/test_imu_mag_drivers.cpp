// S4 MPU-6050 / LIS3MDL drivers against a register-level fake bus: datasheet
// scale factors and byte orders, initialization sequence and refusals,
// data-ready handling, bus errors, auto-increment rules, saturation levels and
// the hand-over to the S2 acquisition stage. The fake follows the datasheets;
// this is NOT a test on real chips.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>

#include "adcs/i2c_bus.hpp"
#include "adcs/lis3mdl.hpp"
#include "adcs/mpu6050.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "check.hpp"
#include "sensing_drivers/diagnostics/raw_log_printer.hpp"
#include "support/fake_i2c.hpp"
#include "support/sensor_log.hpp"

using namespace adcs;
using sensing_support::FakeI2cBus;

namespace {
constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double g0 = 9.80665;

void put_be(std::array<std::uint8_t, 256>& regs, std::uint8_t reg, std::int16_t v) {
    const auto u = static_cast<std::uint16_t>(v);
    regs[reg] = static_cast<std::uint8_t>(u >> 8u);
    regs[static_cast<std::uint8_t>(reg + 1u)] = static_cast<std::uint8_t>(u & 0xFFu);
}

void put_le(std::array<std::uint8_t, 256>& regs, std::uint8_t reg, std::int16_t v) {
    const auto u = static_cast<std::uint16_t>(v);
    regs[reg] = static_cast<std::uint8_t>(u & 0xFFu);
    regs[static_cast<std::uint8_t>(reg + 1u)] = static_cast<std::uint8_t>(u >> 8u);
}

void test_int16_helpers() {
    CHECK(int16_big_endian(0x7F, 0xFF) == 32767);
    CHECK(int16_big_endian(0x80, 0x00) == -32768);
    CHECK(int16_big_endian(0xFF, 0xFF) == -1);
    CHECK(int16_little_endian(0x34, 0x12) == 0x1234);
}

void test_mpu6050_decode_scales() {
    // Datasheet anchors: 131 LSB = 1 deg/s (+-250), 16384 LSB = 1 g (+-2 g),
    // temperature -521 LSB = 35 deg C.
    std::uint8_t b[14] = {};
    auto set = [&](int index, std::int16_t v) {
        const auto u = static_cast<std::uint16_t>(v);
        b[2 * index] = static_cast<std::uint8_t>(u >> 8u);
        b[2 * index + 1] = static_cast<std::uint8_t>(u & 0xFFu);
    };
    set(0, 16384);   // ax = +1 g
    set(1, -8192);   // ay = -0.5 g
    set(2, 0);
    set(3, -521);    // temperature
    set(4, 131);     // gx = 1 deg/s
    set(5, -262);    // gy = -2 deg/s
    set(6, 32767);
    Mpu6050Config c;
    const Mpu6050Measurement m = decode_mpu6050_burst(b, c);
    CHECK(std::fabs(m.specific_force_m_s2.x - g0) < 1e-12 && std::fabs(m.specific_force_m_s2.y + 0.5 * g0) < 1e-12);
    CHECK(std::fabs(m.temperature_c - 35.0) < 0.01);
    CHECK(std::fabs(m.gyro_rad_s.x - 1.0 * kDeg) < 1e-15 && std::fabs(m.gyro_rad_s.y + 2.0 * kDeg) < 1e-15);
    c.gyro_range = Mpu6050GyroRange::Dps2000;
    c.accel_range = Mpu6050AccelRange::G16;
    const Mpu6050Measurement w = decode_mpu6050_burst(b, c);
    CHECK(std::fabs(w.gyro_rad_s.x - 131.0 / 16.4 * kDeg) < 1e-12);
    CHECK(std::fabs(w.specific_force_m_s2.x - 8.0 * g0) < 1e-12);
    CHECK(mpu6050_gyro_lsb_per_dps(Mpu6050GyroRange::Dps500) == 65.5);
    CHECK(mpu6050_gyro_lsb_per_dps(Mpu6050GyroRange::Dps1000) == 32.8);
    CHECK(mpu6050_accel_lsb_per_g(Mpu6050AccelRange::G4) == 8192.0 && mpu6050_accel_lsb_per_g(Mpu6050AccelRange::G8) == 4096.0);
}

void test_mpu6050_initialize_and_read() {
    FakeI2cBus bus;
    sensing_support::install_mpu6050(bus);
    Mpu6050 imu(bus, Mpu6050Config{});
    CHECK(imu.read(1).status == RawReadStatus::BusError);  // before initialization
    CHECK(imu.initialize() == DeviceInitResult::Ok && imu.initialized());
    CHECK(bus.resets() == 1);
    CHECK(bus.delayed_ms() >= 130);  // reset wait + gyro start-up
    // Configuration actually written (datasheet register values).
    auto& regs = bus.device(0x68).regs;
    CHECK(regs[0x6B] == 0x01 && regs[0x19] == 4 && regs[0x1A] == 3 && regs[0x1B] == 0x00 && regs[0x1C] == 0x00 &&
          regs[0x38] == 0x01);
    // No new data: NotReady (never a zero reading).
    CHECK(imu.read(1000).status == RawReadStatus::NotReady);
    // New data: big-endian burst at 0x3B.
    put_be(regs, 0x3B, 0);
    put_be(regs, 0x3D, 0);
    put_be(regs, 0x3F, 16384);
    put_be(regs, 0x41, 3400);  // 46.53 deg C
    put_be(regs, 0x43, -131);
    put_be(regs, 0x45, 0);
    put_be(regs, 0x47, 655);
    regs[0x3A] = 0x01;
    double temperature = 0.0;
    const RawImuReading r = imu.read(5000, &temperature);
    CHECK(r.status == RawReadStatus::Ok && r.timestamp_us == 5000);
    CHECK(std::fabs(r.specific_force_m_s2.z - g0) < 1e-12);
    CHECK(std::fabs(r.gyro_rad_s.x + 1.0 * kDeg) < 1e-15 && std::fabs(r.gyro_rad_s.z - 5.0 * kDeg) < 1e-15);
    CHECK(std::fabs(temperature - 46.53) < 1e-9);
    CHECK(regs[0x3A] == 0x00);  // INT_STATUS cleared by the read
    CHECK(imu.read(6000).status == RawReadStatus::NotReady);
    // Without the data-ready check the burst is read every time.
    Mpu6050Config nc;
    nc.check_data_ready = false;
    Mpu6050 free_running(bus, nc);
    CHECK(free_running.initialize() == DeviceInitResult::Ok);
    CHECK(free_running.read(7000).status == RawReadStatus::Ok);
    // Non-default ranges: FS_SEL / AFS_SEL in bits 4:3 (datasheet register map).
    const std::uint8_t expected[4] = {0x00, 0x08, 0x10, 0x18};
    for (unsigned k = 0; k < 4; ++k) {
        FakeI2cBus b;
        sensing_support::install_mpu6050(b);
        Mpu6050Config rc;
        rc.gyro_range = static_cast<Mpu6050GyroRange>(k);
        rc.accel_range = static_cast<Mpu6050AccelRange>(3u - k);
        rc.dlpf_cfg = 6;
        rc.sample_rate_divider = 9;
        CHECK(Mpu6050(b, rc).initialize() == DeviceInitResult::Ok);
        auto& rr = b.device(0x68).regs;
        CHECK(rr[0x1B] == expected[k] && rr[0x1C] == expected[3u - k] && rr[0x1A] == 6 && rr[0x19] == 9);
    }
}

void test_mpu6050_refusals() {
    {
        FakeI2cBus bus;  // no device
        Mpu6050 imu(bus, Mpu6050Config{});
        CHECK(imu.initialize() == DeviceInitResult::BusError && !imu.initialized());
    }
    {
        FakeI2cBus bus;
        sensing_support::install_mpu6050(bus);
        bus.device(0x68).regs[0x75] = 0x70;  // MPU-6500 must be selected explicitly
        CHECK(Mpu6050(bus, Mpu6050Config{}).initialize() == DeviceInitResult::WrongIdentity);
    }
    {
        FakeI2cBus bus;
        sensing_support::install_mpu6050(bus);
        bus.device(0x68).read_only.push_back(0x1B);  // gyro config does not stick
        Mpu6050Config c;
        c.gyro_range = Mpu6050GyroRange::Dps2000;  // 0x18 differs from the power-on 0x00
        CHECK(Mpu6050(bus, c).initialize() == DeviceInitResult::ConfigReadbackMismatch);
    }
    {
        FakeI2cBus bus;
        sensing_support::install_mpu6050(bus, 0x69);  // AD0 high
        Mpu6050Config c;
        CHECK(Mpu6050(bus, c).initialize() == DeviceInitResult::BusError);  // wrong address -> NACK
        c.address = 0x69;
        CHECK(Mpu6050(bus, c).initialize() == DeviceInitResult::Ok);
    }
    Mpu6050Config bad;
    bad.dlpf_cfg = 7;
    CHECK(!mpu6050_config_ok(bad));
    bad = Mpu6050Config{};
    bad.address = 0x1C;
    CHECK(!mpu6050_config_ok(bad));
    bad = Mpu6050Config{};
    bad.gyro_range = static_cast<Mpu6050GyroRange>(4);
    FakeI2cBus bus;
    sensing_support::install_mpu6050(bus);
    CHECK(Mpu6050(bus, bad).initialize() == DeviceInitResult::InvalidConfig);
    // Every initialization transaction failing in turn gives BusError, never Ok.
    for (std::uint32_t n = 1; n <= 14; ++n) {
        FakeI2cBus b;
        sensing_support::install_mpu6050(b);
        b.fail_transaction(n);
        CHECK(Mpu6050(b, Mpu6050Config{}).initialize() == DeviceInitResult::BusError);
    }
    // A failing read is a BusError reading.
    FakeI2cBus rb;
    sensing_support::install_mpu6050(rb);
    Mpu6050 imu(rb, Mpu6050Config{});
    CHECK(imu.initialize() == DeviceInitResult::Ok);
    rb.device(0x68).regs[0x3A] = 0x01;
    rb.fail_transaction(rb.transactions() + 2);  // the burst read
    CHECK(imu.read(1).status == RawReadStatus::BusError);
}

void test_mpu6500_explicit_model() {
    FakeI2cBus bus;
    sensing_support::install_mpu6050(bus, 0x69);
    auto& regs = bus.device(0x69).regs;
    regs[0x75] = 0x70;
    Mpu6050Config c;
    c.address = 0x69;
    CHECK(Mpu6050(bus, c).initialize() == DeviceInitResult::WrongIdentity);
    c.model = MpuModel::Mpu6500;
    Mpu6050 imu(bus, c);
    CHECK(imu.initialize() == DeviceInitResult::Ok);
    CHECK(regs[0x1D] == 3 && regs[0x6C] == 0);
    put_be(regs, 0x3B, 16384);
    put_be(regs, 0x43, 131);
    put_be(regs, 0x41, 334);
    regs[0x3A] = 1;
    double temperature = 0;
    const auto reading = imu.read(123, &temperature);
    CHECK(reading.status == RawReadStatus::Ok && reading.timestamp_us == 123);
    CHECK(std::fabs(reading.specific_force_m_s2.x - g0) < 1e-12);
    CHECK(std::fabs(reading.gyro_rad_s.x - kDeg) < 1e-12);
    CHECK(std::fabs(temperature - 22.00038937) < 1e-5);
    CHECK(imu.read(124).status == RawReadStatus::NotReady);
    regs[0x75] = 0x68;
    CHECK(imu.initialize() == DeviceInitResult::WrongIdentity && !imu.initialized());
    regs[0x75] = 0x70;
    regs[0x1D] = 0;
    bus.device(0x69).read_only.push_back(0x1D);
    CHECK(imu.initialize() == DeviceInitResult::ConfigReadbackMismatch && !imu.initialized());
    for (unsigned n = 15; n <= 18; ++n) {
        FakeI2cBus b;
        sensing_support::install_mpu6050(b, 0x69);
        b.device(0x69).regs[0x75] = 0x70;
        b.fail_transaction(n);
        CHECK(Mpu6050(b, c).initialize() == DeviceInitResult::BusError);
    }
    c.model = static_cast<MpuModel>(99);
    CHECK(!mpu6050_config_ok(c));
}

void test_mpu6050_saturation_with_acquisition() {
    FakeI2cBus bus;
    sensing_support::install_mpu6050(bus);
    Mpu6050 imu(bus, Mpu6050Config{});
    CHECK(imu.initialize() == DeviceInitResult::Ok);
    ImuAcquisitionConfig ac;
    ac.timing = {DataSource::Hardware, ClockDomain::Monotonic, 0, 5000, 0};
    ac.gyro_saturation_rad_s = imu.gyro_saturation_rad_s();
    ac.accel_saturation_m_s2 = imu.accel_saturation_m_s2();
    ImuAcquisition acq(ac);
    CHECK(acq.configured());
    auto& regs = bus.device(0x68).regs;
    auto read_with_gx = [&](std::int16_t gx, std::uint64_t t) {
        put_be(regs, 0x43, gx);
        put_be(regs, 0x3F, 16384);
        regs[0x3A] = 0x01;
        return acq.process(imu.read(t)).event;
    };
    CHECK(read_with_gx(32766, 5000) == AcquisitionEvent::Accepted);
    CHECK(read_with_gx(32767, 10000) == AcquisitionEvent::Saturated);
    CHECK(read_with_gx(-32768, 15000) == AcquisitionEvent::Saturated);
    CHECK(read_with_gx(-32767, 20000) == AcquisitionEvent::Saturated);
    CHECK(read_with_gx(-32766, 25000) == AcquisitionEvent::Accepted);
    CHECK(std::fabs(imu.gyro_saturation_rad_s().x - 32767.0 / 131.0 * kDeg) < 1e-12);
}

void test_lis3mdl_registers_and_decode() {
    const Lis3mdlRegisters r = lis3mdl_registers(Lis3mdlConfig{});
    // UHP (OM = 11), 80 Hz (DO = 111), FAST_ODR 0, TEMP_EN 0 -> 0x7C; FS +-4 -> 0x00;
    // continuous -> 0x00; OMZ = 11 -> 0x0C; BDU -> 0x40.
    CHECK(r.ctrl1 == 0x7C && r.ctrl2 == 0x00 && r.ctrl3 == 0x00 && r.ctrl4 == 0x0C && r.ctrl5 == 0x40);
    Lis3mdlConfig c;
    c.range = Lis3mdlRange::Gauss16;
    c.mode = Lis3mdlMode::LowPower;
    c.rate = Lis3mdlRate::Hz10;
    c.fast_odr = true;
    const Lis3mdlRegisters r2 = lis3mdl_registers(c);
    CHECK(r2.ctrl1 == 0x12 && r2.ctrl2 == 0x60 && r2.ctrl4 == 0x00);
    // 6842 LSB = 1 gauss = 100 uT (little-endian X, Y, Z).
    const std::uint8_t b[6] = {0xBA, 0x1A, 0x46, 0xE5, 0x00, 0x00};  // 6842, -6842, 0
    const Vector3 f = decode_lis3mdl_burst(b, Lis3mdlConfig{});
    CHECK(std::fabs(f.x - 1e-4) < 1e-18 && std::fabs(f.y + 1e-4) < 1e-18 && f.z == 0.0);
    CHECK(lis3mdl_lsb_per_gauss(Lis3mdlRange::Gauss8) == 3421.0 && lis3mdl_lsb_per_gauss(Lis3mdlRange::Gauss12) == 2281.0);
}

void test_lis3mdl_initialize_and_read() {
    FakeI2cBus bus;
    sensing_support::install_lis3mdl(bus);
    Lis3mdl mag(bus, Lis3mdlConfig{});
    CHECK(mag.read(1).status == RawReadStatus::BusError);
    CHECK(mag.initialize() == DeviceInitResult::Ok && mag.initialized());
    CHECK(bus.resets() == 1 && bus.delayed_ms() >= 10);
    auto& regs = bus.device(0x1C).regs;
    CHECK(regs[0x20] == 0x7C && regs[0x21] == 0x00 && regs[0x22] == 0x00 && regs[0x23] == 0x0C && regs[0x24] == 0x40);
    // The continuous mode (CTRL_REG3) is written last.
    CHECK(!bus.writes().empty() && bus.writes().back().reg == 0x22);
    CHECK(mag.read(100).status == RawReadStatus::NotReady);
    put_le(regs, 0x28, 1368);   // +20 uT
    put_le(regs, 0x2A, -684);   // -10 uT
    put_le(regs, 0x2C, 2737);   // 40 uT (2736.8)
    regs[0x27] = 0x08;          // ZYXDA
    const RawMagReading r = mag.read(12500);
    CHECK(r.status == RawReadStatus::Ok && r.timestamp_us == 12500);
    CHECK(std::fabs(r.field_T.x - 1368.0 / 6842.0 * 1e-4) < 1e-18);
    CHECK(std::fabs(r.field_T.y - (-684.0 / 6842.0 * 1e-4)) < 1e-18);
    CHECK(mag.overruns() == 0);
    regs[0x27] = 0x88;  // ZYXDA + ZYXOR
    CHECK(mag.read(25000).status == RawReadStatus::Ok && mag.overruns() == 1);
    // Without the auto-increment bit the chip would return X_L six times: the
    // driver must set it (checked through the fake's rule).
    regs[0x27] = 0x08;
    put_le(regs, 0x28, 100);
    put_le(regs, 0x2A, 200);
    const RawMagReading r2 = mag.read(37500);
    CHECK(std::fabs(r2.field_T.y - 200.0 / 6842.0 * 1e-4) < 1e-18);
    CHECK(std::fabs(mag.field_saturation_T().x - 4e-4) < 1e-18);
}

void test_lis3mdl_refusals() {
    {
        FakeI2cBus bus;
        CHECK(Lis3mdl(bus, Lis3mdlConfig{}).initialize() == DeviceInitResult::BusError);
    }
    {
        FakeI2cBus bus;
        sensing_support::install_lis3mdl(bus);
        bus.device(0x1C).regs[0x0F] = 0x3E;
        CHECK(Lis3mdl(bus, Lis3mdlConfig{}).initialize() == DeviceInitResult::WrongIdentity);
    }
    {
        FakeI2cBus bus;
        sensing_support::install_lis3mdl(bus, 0x1E);
        Lis3mdlConfig c;
        c.address = 0x1E;
        CHECK(Lis3mdl(bus, c).initialize() == DeviceInitResult::Ok);
    }
    {
        FakeI2cBus bus;
        sensing_support::install_lis3mdl(bus);
        bus.device(0x1C).read_only.push_back(0x24);
        CHECK(Lis3mdl(bus, Lis3mdlConfig{}).initialize() == DeviceInitResult::ConfigReadbackMismatch);
    }
    for (std::uint32_t n = 1; n <= 12; ++n) {
        FakeI2cBus b;
        sensing_support::install_lis3mdl(b);
        b.fail_transaction(n);
        CHECK(Lis3mdl(b, Lis3mdlConfig{}).initialize() == DeviceInitResult::BusError);
    }
    Lis3mdlConfig bad;
    bad.address = 0x68;
    CHECK(!lis3mdl_config_ok(bad));
    bad = Lis3mdlConfig{};
    bad.rate = static_cast<Lis3mdlRate>(8);
    CHECK(!lis3mdl_config_ok(bad));
    // Both chips share the bus (0x68 and 0x1C): no interference.
    FakeI2cBus shared;
    sensing_support::install_mpu6050(shared);
    sensing_support::install_lis3mdl(shared);
    Mpu6050 imu(shared, Mpu6050Config{});
    Lis3mdl mag(shared, Lis3mdlConfig{});
    CHECK(imu.initialize() == DeviceInitResult::Ok && mag.initialize() == DeviceInitResult::Ok);
    CHECK(shared.device(0x68).regs[0x6B] == 0x01 && shared.device(0x1C).regs[0x23] == 0x0C);
}
// The recorder's lines (sensing_drivers/raw_log_printer) are read back by the
// host log reader and give the 16-bit codes back exactly.
void test_recorder_lines_round_trip() {
    FakeI2cBus bus;
    sensing_support::install_mpu6050(bus);
    sensing_support::install_lis3mdl(bus);
    Mpu6050 imu(bus, Mpu6050Config{});
    Lis3mdl mag(bus, Lis3mdlConfig{});
    CHECK(imu.initialize() == DeviceInitResult::Ok && mag.initialize() == DeviceInitResult::Ok);
    auto& ir = bus.device(0x68).regs;
    auto& mr = bus.device(0x1C).regs;
    const std::int16_t codes[6] = {-32768, 32767, -1, 12345, -23456, 7};
    for (int k = 0; k < 3; ++k) {
        put_be(ir, static_cast<std::uint8_t>(0x43 + 2 * k), codes[k]);
        put_be(ir, static_cast<std::uint8_t>(0x3B + 2 * k), codes[3 + k]);
        put_le(mr, static_cast<std::uint8_t>(0x28 + 2 * k), codes[k + 3]);
    }
    ir[0x3A] = 0x01;
    mr[0x27] = 0x08;
    const RawImuReading r = imu.read(123456789012ull);
    const RawMagReading m = mag.read(123456789999ull);
    char buffer[512];
    std::string text;
    CHECK(sensing_drivers::format_sensor_log_header(buffer, sizeof(buffer), 3, "unit test") > 0);
    text += buffer;
    CHECK(sensing_drivers::format_imu_line(buffer, sizeof(buffer), r) > 0);
    text += buffer;
    CHECK(sensing_drivers::format_mag_line(buffer, sizeof(buffer), m) > 0);
    text += buffer;
    CHECK(sensing_drivers::format_imu_line(buffer, sizeof(buffer), {5, RawReadStatus::BusError, {}, {}}) > 0);
    text += buffer;
    CHECK(sensing_drivers::format_mag_line(buffer, sizeof(buffer), {6, RawReadStatus::NotReady, {}}) > 0);
    text += buffer;
    std::ofstream("sensing_recorder_lines.csv") << text;
    sensing_support::SensorLog log;
    std::string error;
    CHECK(sensing_support::read_sensor_log("sensing_recorder_lines.csv", log, error));
    std::remove("sensing_recorder_lines.csv");
    CHECK(log.meta.source == DataSource::Hardware && log.meta.clock_domain == ClockDomain::Monotonic && log.meta.epoch == 3);
    CHECK(log.records.size() == 4);
    if (log.records.size() == 4) {
        const RawImuReading& back = log.records[0].imu;
        CHECK(back.timestamp_us == 123456789012ull);
        const double gs = kDeg / 131.0;
        const double as = g0 / 16384.0;
        CHECK(std::lround(back.gyro_rad_s.x / gs) == codes[0] && std::lround(back.gyro_rad_s.y / gs) == codes[1] &&
              std::lround(back.gyro_rad_s.z / gs) == codes[2]);
        CHECK(std::lround(back.specific_force_m_s2.x / as) == codes[3] &&
              std::lround(back.specific_force_m_s2.z / as) == codes[5]);
        CHECK(std::fabs(back.gyro_rad_s.x / gs - codes[0]) < 1e-4);
        const double ms = 1e-4 / 6842.0;
        CHECK(std::lround(log.records[1].mag.field_T.y / ms) == codes[4]);
        CHECK(log.records[2].imu.status == RawReadStatus::BusError);
        CHECK(log.records[3].mag.status == RawReadStatus::NotReady);
    }
}
}  // namespace

int main() {
    test_int16_helpers();
    test_mpu6050_decode_scales();
    test_mpu6050_initialize_and_read();
    test_mpu6050_refusals();
    test_mpu6500_explicit_model();
    test_mpu6050_saturation_with_acquisition();
    test_lis3mdl_registers_and_decode();
    test_lis3mdl_initialize_and_read();
    test_lis3mdl_refusals();
    test_recorder_lines_round_trip();
    return finish("sensing.imu_mag_drivers");
}
