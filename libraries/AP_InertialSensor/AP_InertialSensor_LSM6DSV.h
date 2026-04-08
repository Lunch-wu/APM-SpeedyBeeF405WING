#pragma once
/*
  driver for the LSM6DSV IMU
  STMicroelectronics 6-axis IMU
 */

#include <stdint.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/OwnPtr.h>
#include <AP_Math/AP_Math.h>
#include <Filter/LowPassFilter2p.h>

#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

class AP_InertialSensor_LSM6DSV : public AP_InertialSensor_Backend
{
public:
    virtual ~AP_InertialSensor_LSM6DSV();

    static AP_InertialSensor_Backend *probe(AP_InertialSensor &imu,
                                            AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                            enum Rotation rotation);

    /* update accel and gyro state */
    bool update() override;
    void accumulate() override;

    void start() override;

    // get a startup banner to output to the GCS
    bool get_output_banner(char* banner, uint8_t banner_len) override;

    // get the gyro backend rate in Hz
    uint16_t get_gyro_backend_rate_hz() const override {
        return backend_rate_hz;
    }

private:
    AP_InertialSensor_LSM6DSV(AP_InertialSensor &imu,
                              AP_HAL::OwnPtr<AP_HAL::Device> dev,
                              enum Rotation rotation);

    /* Initialize sensor*/
    bool hardware_init();
    bool check_whoami();

    /* Read samples from sensor */
    void read_sensor();

    bool block_read(uint8_t reg, uint8_t *buf, uint32_t size);
    uint8_t register_read(uint8_t reg);
    void register_write(uint8_t reg, uint8_t val, bool checked=false);

    static constexpr float SCALE_RANGE_16BIT = 32768.0f; // 2^15

    /*
      gyro scale factor for 2000dps
      Datasheet: 1 LSB = 70 mdps at ±2000 dps full scale
      => 0.07 dps/LSB = 0.0012217 rad/s/LSB
    */
    static constexpr float GYRO_SCALE_2000DPS = radians(0.07f);
    
    /*
      Accel scale factor for 16g
      16g / 32768 = 0.000488 g/LSB
    */
    static constexpr float ACCEL_SCALE_16G = (16.0f * GRAVITY_MSS) / SCALE_RANGE_16BIT;

    float accel_scale = ACCEL_SCALE_16G;
    float gyro_scale = GYRO_SCALE_2000DPS;

    // multiplier for accel to fit into int16
    const uint16_t multiplier_accel = INT16_MAX / (16 * GRAVITY_MSS);

    // backend rate
    uint16_t backend_rate_hz = 960;
    uint32_t backend_period_us = 1042;

    AP_HAL::OwnPtr<AP_HAL::Device> dev;
    AP_HAL::Device::PeriodicHandle periodic_handle;

    float temp_filtered = 25.0f;
    LowPassFilter2pFloat temp_filter;
    
    const enum Rotation rotation;
    
    // temp scaling
    float temp_sensitivity;
    const float temp_zero = 25.0f; // degC
    
    uint8_t accel_instance = 0;
    uint8_t gyro_instance = 0;

    bool is_dsv32x = false;
};
