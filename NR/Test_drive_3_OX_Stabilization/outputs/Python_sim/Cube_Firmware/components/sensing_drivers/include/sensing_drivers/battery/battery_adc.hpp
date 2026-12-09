#pragma once

// ESP-IDF battery ADC adapter (S5 hardware step, Sensing-owned).
// Reads the divider node on D0 (GPIO1, ADC1_CH0) with the oneshot driver at
// 12 dB attenuation, converts with the curve-fitting calibration (ESP32-S3) and
// averages `samples` conversions. Hands a BatteryReading (pin millivolts) to
// the portable adcs::BatteryMonitor. NOT EXECUTED ON HARDWARE YET.

#include <cstdint>

#include "adcs/battery_monitor.hpp"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

namespace sensing_drivers {

class BatteryAdc {
public:
    BatteryAdc() = default;
    BatteryAdc(const BatteryAdc&) = delete;
    BatteryAdc& operator=(const BatteryAdc&) = delete;
    ~BatteryAdc();

    // gpio: 1 for D0 on the XIAO ESP32-S3. samples: conversions averaged per read (1..64).
    esp_err_t init(int gpio = 1, int samples = 16);

    // One averaged, calibrated reading stamped with esp_timer (Monotonic, us).
    // On failure reading.ok == false (never a zero voltage that looks valid).
    adcs::BatteryReading read();

private:
    adc_oneshot_unit_handle_t unit_ = nullptr;
    adc_cali_handle_t cali_ = nullptr;
    adc_channel_t channel_ = ADC_CHANNEL_0;
    int samples_ = 16;
};

}  // namespace sensing_drivers
