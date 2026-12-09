// ESP-IDF battery ADC adapter (S5 hardware step). See battery_adc.hpp.
#include "sensing_drivers/battery/battery_adc.hpp"

#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"

namespace sensing_drivers {

BatteryAdc::~BatteryAdc() {
    if (cali_ != nullptr) {
        (void)adc_cali_delete_scheme_curve_fitting(cali_);
    }
    if (unit_ != nullptr) {
        (void)adc_oneshot_del_unit(unit_);
    }
}

esp_err_t BatteryAdc::init(int gpio, int samples) {
    if (unit_ != nullptr || samples < 1 || samples > 64) {
        return ESP_ERR_INVALID_STATE;
    }
    samples_ = samples;
    adc_unit_t unit = ADC_UNIT_1;
    esp_err_t err = adc_oneshot_io_to_channel(gpio, &unit, &channel_);
    if (err != ESP_OK) {
        return err;
    }
    if (unit != ADC_UNIT_1) {
        return ESP_ERR_NOT_SUPPORTED;  // ADC2 conflicts with Wi-Fi on the ESP32-S3
    }
    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id = ADC_UNIT_1;
    unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    err = adc_oneshot_new_unit(&unit_cfg, &unit_);
    if (err != ESP_OK) {
        return err;
    }
    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten = ADC_ATTEN_DB_12;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    err = adc_oneshot_config_channel(unit_, channel_, &chan_cfg);
    if (err != ESP_OK) {
        return err;
    }
    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id = ADC_UNIT_1;
    cali_cfg.chan = channel_;
    cali_cfg.atten = ADC_ATTEN_DB_12;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    return adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_);
}

adcs::BatteryReading BatteryAdc::read() {
    adcs::BatteryReading r;
    r.timestamp_us = static_cast<std::uint64_t>(esp_timer_get_time());
    if (unit_ == nullptr || cali_ == nullptr) {
        return r;  // ok == false
    }
    long sum = 0;
    for (int i = 0; i < samples_; ++i) {
        int mv = 0;
        if (adc_oneshot_get_calibrated_result(unit_, cali_, channel_, &mv) != ESP_OK) {
            return r;  // ok == false
        }
        sum += mv;
    }
    r.pin_mV = static_cast<double>(sum) / static_cast<double>(samples_);
    r.ok = true;
    return r;
}

}  // namespace sensing_drivers
