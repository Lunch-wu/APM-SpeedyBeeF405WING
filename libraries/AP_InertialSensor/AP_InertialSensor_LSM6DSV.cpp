/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   driver for LSM6DSV IMU
   Author: ArduPilot
*/

#include <AP_HAL/AP_HAL.h>
#include <stdio.h>
#include "AP_InertialSensor_LSM6DSV.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_BoardConfig/AP_BoardConfig.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
extern const AP_HAL::HAL &hal;
#endif

#define BIT_READ_FLAG 0x80

// LSM6DSV register addresses
#define LSM6DSV_REG_WHO_AM_I                    0x0F
#define LSM6DSV_WHO_AM_I_VALUE                  0x70
#define LSM6DSV32X_WHO_AM_I_VALUE               0x75

#define LSM6DSV_REG_CTRL1                      0x10  // Accelerometer ODR and mode
#define LSM6DSV_REG_CTRL2                      0x11  // Gyroscope ODR and mode
#define LSM6DSV_REG_CTRL3                      0x12  // Control register 3
#define LSM6DSV_REG_CTRL4                      0x13  // Control register 4
#define LSM6DSV_REG_CTRL6                      0x15  // Gyroscope full-scale and LPF
#define LSM6DSV_REG_CTRL7                      0x16  // Control register 7 (LPF1 enable)
#define LSM6DSV_REG_CTRL8                      0x17  // Accelerometer full-scale

#define LSM6DSV_REG_STATUS                     0x1E  // Status register

#define LSM6DSV_REG_OUT_TEMP_L                 0x20  // Temperature LSB
#define LSM6DSV_REG_OUTX_L_G                   0x22  // Gyro X LSB
#define LSM6DSV_REG_OUTX_L_A                   0x28  // Accel X LSB

// CTRL1 (0x10) - Accelerometer ODR (bits 3:0) and OP_MODE (bits 6:4)
// ODR values for accelerometer (bits 3:0)
#define LSM6DSV_ODR_XL_OFF                     0x00
#define LSM6DSV_ODR_XL_1_875HZ                 0x01
#define LSM6DSV_ODR_XL_7_5HZ                   0x02
#define LSM6DSV_ODR_XL_15HZ                    0x03
#define LSM6DSV_ODR_XL_30HZ                    0x04
#define LSM6DSV_ODR_XL_60HZ                    0x05
#define LSM6DSV_ODR_XL_120HZ                   0x06
#define LSM6DSV_ODR_XL_240HZ                   0x07
#define LSM6DSV_ODR_XL_480HZ                   0x08
#define LSM6DSV_ODR_XL_960HZ                   0x09
#define LSM6DSV_ODR_XL_1920HZ                  0x0A
#define LSM6DSV_ODR_XL_3840HZ                  0x0B
#define LSM6DSV_ODR_XL_7680HZ                  0x0C

// OP_MODE_XL values (bits 6:4 of CTRL1)
#define LSM6DSV_OP_MODE_XL_HIGH_PERF           0x00  // High-performance mode
#define LSM6DSV_OP_MODE_XL_HIGH_ACCURACY       0x10  // High-accuracy mode

// CTRL8 (0x17) - Accelerometer full-scale (bits 1:0)
#define LSM6DSV_FS_XL_2G                       0x00
#define LSM6DSV_FS_XL_4G                       0x01
#define LSM6DSV_FS_XL_8G                       0x02
#define LSM6DSV_FS_XL_16G                      0x03

// CTRL2 (0x11) - Gyroscope ODR (bits 3:0) and OP_MODE (bits 6:4)
// ODR values for gyroscope (bits 3:0)
#define LSM6DSV_ODR_G_OFF                      0x00
#define LSM6DSV_ODR_G_7_5HZ                    0x02
#define LSM6DSV_ODR_G_15HZ                     0x03
#define LSM6DSV_ODR_G_30HZ                     0x04
#define LSM6DSV_ODR_G_60HZ                     0x05
#define LSM6DSV_ODR_G_120HZ                    0x06
#define LSM6DSV_ODR_G_240HZ                    0x07
#define LSM6DSV_ODR_G_480HZ                    0x08
#define LSM6DSV_ODR_G_960HZ                    0x09
#define LSM6DSV_ODR_G_1920HZ                   0x0A
#define LSM6DSV_ODR_G_3840HZ                   0x0B
#define LSM6DSV_ODR_G_7680HZ                   0x0C

// OP_MODE_G values (bits 6:4 of CTRL2)
#define LSM6DSV_OP_MODE_G_HIGH_PERF            0x00  // High-performance mode
#define LSM6DSV_OP_MODE_G_HIGH_ACCURACY        0x10  // High-accuracy mode

// CTRL6 (0x15) - Gyroscope full-scale (bits 3:0) and LPF1 bandwidth (bits 6:4)
#define LSM6DSV_FS_G_125DPS                    0x00
#define LSM6DSV_FS_G_250DPS                    0x01
#define LSM6DSV_FS_G_500DPS                    0x02
#define LSM6DSV_FS_G_1000DPS                   0x03
#define LSM6DSV_FS_G_2000DPS                   0x04
#define LSM6DSV_FS_G_4000DPS                   0x0C

// CTRL7 (0x16) - LPF1 enable
#define LSM6DSV_CTRL7_LPF1_G_EN                0x01

// CTRL3 (0x12) values
#define LSM6DSV_CTRL3_SW_RESET                 0x01
#define LSM6DSV_CTRL3_IF_INC                   0x04
#define LSM6DSV_CTRL3_BDU                      0x40

AP_InertialSensor_LSM6DSV::AP_InertialSensor_LSM6DSV(AP_InertialSensor &imu,
                                                     AP_HAL::OwnPtr<AP_HAL::Device> _dev,
                                                     enum Rotation _rotation)
    : AP_InertialSensor_Backend(imu)
    , rotation(_rotation)
    , dev(std::move(_dev))
    , temp_sensitivity(1.0f / 256.0f)  // LSM6DSV: 256 LSB/°C
{
}

AP_InertialSensor_LSM6DSV::~AP_InertialSensor_LSM6DSV()
{
}

AP_InertialSensor_Backend *AP_InertialSensor_LSM6DSV::probe(AP_InertialSensor &imu,
                                                           AP_HAL::OwnPtr<AP_HAL::Device> _dev,
                                                           enum Rotation rotation)
{
    if (!_dev) {
        return nullptr;
    }

    if (_dev->bus_type() == AP_HAL::Device::BUS_TYPE_SPI) {
        _dev->set_read_flag(BIT_READ_FLAG);
    }

    AP_InertialSensor_LSM6DSV *sensor =
        NEW_NOTHROW AP_InertialSensor_LSM6DSV(imu, std::move(_dev), rotation);
    if (!sensor) {
        return nullptr;
    }
    
    if (!sensor->hardware_init()) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

bool AP_InertialSensor_LSM6DSV::check_whoami(void)
{
    uint8_t whoami = register_read(LSM6DSV_REG_WHO_AM_I);
    if (whoami == LSM6DSV_WHO_AM_I_VALUE) {
        is_dsv32x = false;
        return true;
    }
    if (whoami == LSM6DSV32X_WHO_AM_I_VALUE) {
        is_dsv32x = true;
        return true;
    }
    return false;
}

bool AP_InertialSensor_LSM6DSV::hardware_init(void)
{
    WITH_SEMAPHORE(dev->get_semaphore());

    dev->setup_checked_registers(6, dev->bus_type() == AP_HAL::Device::BUS_TYPE_I2C ? 200 : 20);

    // initially run the bus at low speed
    dev->set_speed(AP_HAL::Device::SPEED_LOW);

    // Give sensor time to power up
    hal.scheduler->delay(25);

    // Try reading WHO_AM_I multiple times
    bool whoami_ok = false;
    for (uint8_t i = 0; i < 5; i++) {
        if (check_whoami()) {
            whoami_ok = true;
            break;
        }
        hal.scheduler->delay(10);
    }

    if (!whoami_ok) {
        return false;
    }

    // Soft reset
    register_write(LSM6DSV_REG_CTRL3, LSM6DSV_CTRL3_SW_RESET);
    
    // Wait for reset to complete
    uint8_t reset_attempts = 0;
    while ((register_read(LSM6DSV_REG_CTRL3) & LSM6DSV_CTRL3_SW_RESET) && reset_attempts < 100) {
        hal.scheduler->delay(2);
        reset_attempts++;
    }
    
    if (reset_attempts >= 100) {
        return false;
    }

    // Wait for device to stabilize after reset (datasheet says gyro needs 30ms turn-on time)
    hal.scheduler->delay(50);

    // Enable register address auto-increment and block data update (BDU)
    register_write(LSM6DSV_REG_CTRL3, LSM6DSV_CTRL3_IF_INC | LSM6DSV_CTRL3_BDU, true);

    // Set high speed for normal operation
    dev->set_speed(AP_HAL::Device::SPEED_HIGH);

    _clip_limit = (16.0f - 0.5f) * GRAVITY_MSS;

    return true;
}

void AP_InertialSensor_LSM6DSV::start()
{
    WITH_SEMAPHORE(dev->get_semaphore());

    // Set sample rate to 960Hz
    backend_rate_hz = 960;
    backend_period_us = 1000000UL / backend_rate_hz;

    // Configure accelerometer full-scale in CTRL8: 16g (bits 1:0)
    register_write(LSM6DSV_REG_CTRL8, LSM6DSV_FS_XL_16G, true);

    // Configure accelerometer ODR and mode in CTRL1: 960Hz ODR, High-Performance mode
    // CTRL1 = OP_MODE_XL[6:4] | ODR_XL[3:0]
    register_write(LSM6DSV_REG_CTRL1, LSM6DSV_OP_MODE_XL_HIGH_PERF | LSM6DSV_ODR_XL_960HZ, true);

    // Configure gyroscope full-scale in CTRL6: 2000dps (bits 3:0)
    register_write(LSM6DSV_REG_CTRL6, LSM6DSV_FS_G_2000DPS, true);

    // Configure gyroscope ODR and mode in CTRL2: 960Hz ODR, High-Performance mode
    // CTRL2 = OP_MODE_G[6:4] | ODR_G[3:0]
    register_write(LSM6DSV_REG_CTRL2, LSM6DSV_OP_MODE_G_HIGH_PERF | LSM6DSV_ODR_G_960HZ, true);

    // Enable gyroscope LPF1 filter
    register_write(LSM6DSV_REG_CTRL7, LSM6DSV_CTRL7_LPF1_G_EN, true);

    // Wait for sensor to start outputting data
    hal.scheduler->delay(20);

    // Read and discard first samples to flush stale data
    for (uint8_t i = 0; i < 10; i++) {
        uint8_t dummy[6];
        block_read(LSM6DSV_REG_OUTX_L_G, dummy, 6);
        block_read(LSM6DSV_REG_OUTX_L_A, dummy, 6);
        hal.scheduler->delay(2);
    }

    // Register sensor instances with the frontend
    if (!_imu.register_gyro(gyro_instance, backend_rate_hz, dev->get_bus_id_devtype(DEVTYPE_INS_LSM6DSV)) ||
        !_imu.register_accel(accel_instance, backend_rate_hz, dev->get_bus_id_devtype(DEVTYPE_INS_LSM6DSV))) {
        return;
    }

    // Set multiplier for accel readings
    _set_raw_sample_accel_multiplier(accel_instance, multiplier_accel);

    // Setup sensor rotations
    set_gyro_orientation(gyro_instance, rotation);
    set_accel_orientation(accel_instance, rotation);

    // Setup temperature filter
    temp_filter.set_cutoff_frequency(backend_rate_hz, 2.0f);

    // Notify frontend of sensor initialization (important for EKF)
    notify_accel_fifo_reset(accel_instance);
    notify_gyro_fifo_reset(gyro_instance);

    // Register periodic callback
    periodic_handle = dev->register_periodic_callback(backend_period_us, FUNCTOR_BIND_MEMBER(&AP_InertialSensor_LSM6DSV::read_sensor, void));
}

// Helper function to decode 16-bit little-endian sample (same as Betaflight)
static inline int16_t decode_sample(const uint8_t *buf)
{
    return (int16_t)((((uint16_t)buf[1]) << 8) | buf[0]);
}

void AP_InertialSensor_LSM6DSV::read_sensor()
{
    bool need_reset = false;
    
    // Read all sensor data - we use FIFO-style fixed rate processing
    // The periodic callback is synchronized with the sensor ODR (960Hz)
    // Register layout: 0x22-0x27 = Gyro XYZ, 0x28-0x2D = Accel XYZ (12 bytes total)
    uint8_t data[12];
    uint8_t temp_data[2];

    // Read gyroscope and accelerometer data in one transaction (better sync)
    if (!block_read(LSM6DSV_REG_OUTX_L_G, data, 12)) {
        _inc_gyro_error_count(gyro_instance);
        _inc_accel_error_count(accel_instance);
        need_reset = true;
        goto check_registers;
    }

    // Read temperature
    if (!block_read(LSM6DSV_REG_OUT_TEMP_L, temp_data, 2)) {
        _inc_accel_error_count(accel_instance);
        goto check_registers;
    }

    {
        // Parse gyroscope data (little-endian, bytes 0-5)
        int16_t gx = decode_sample(&data[0]);
        int16_t gy = decode_sample(&data[2]);
        int16_t gz = decode_sample(&data[4]);

        // Parse accelerometer data (little-endian, bytes 6-11)
        int16_t ax = decode_sample(&data[6]);
        int16_t ay = decode_sample(&data[8]);
        int16_t az = decode_sample(&data[10]);

        // Data sanity check: reject if all zeros or all 0xFFFF (communication error)
        if ((gx == 0 && gy == 0 && gz == 0 && ax == 0 && ay == 0 && az == 0) ||
            (gx == -1 && gy == -1 && gz == -1 && ax == -1 && ay == -1 && az == -1)) {
            _inc_gyro_error_count(gyro_instance);
            _inc_accel_error_count(accel_instance);
            need_reset = true;
            goto check_registers;
        }

        // Parse temperature
        int16_t temp_raw = decode_sample(temp_data);

        // Convert to SI units
        Vector3f accel{float(ax) * accel_scale, float(ay) * accel_scale, float(az) * accel_scale};
        Vector3f gyro{float(gx) * gyro_scale, float(gy) * gyro_scale, float(gz) * gyro_scale};

        // Check for NaN or Inf (should not happen with integer math, but be safe)
        if (accel.is_nan() || accel.is_inf() || gyro.is_nan() || gyro.is_inf()) {
            _inc_gyro_error_count(gyro_instance);
            _inc_accel_error_count(accel_instance);
            need_reset = true;
            goto check_registers;
        }

        // Temperature: 256 LSB/°C, 25°C offset
        float temp = temp_raw * temp_sensitivity + temp_zero;
        temp_filtered = temp_filter.apply(temp);

        // Apply corrections and notify frontend
        _rotate_and_correct_accel(accel_instance, accel);
        _rotate_and_correct_gyro(gyro_instance, gyro);

        // Use sample_us=0 for FIFO-style fixed rate processing (same as ICM42688P)
        // The backend will calculate dt based on the registered sample rate (960Hz)
        _notify_new_accel_raw_sample(accel_instance, accel, 0);
        _notify_new_gyro_raw_sample(gyro_instance, gyro);
    }

check_registers:
    // If we had a data error, notify EKF of reset (similar to FIFO reset in ICM42688P)
    if (need_reset) {
        notify_accel_fifo_reset(accel_instance);
        notify_gyro_fifo_reset(gyro_instance);
    }
    
    // Check registers periodically with proper error handling
    dev->set_speed(AP_HAL::Device::SPEED_LOW);
    AP_HAL::Device::checkreg reg;
    if (!dev->check_next_register(reg)) {
        log_register_change(dev->get_bus_id(), reg);
        _inc_gyro_error_count(gyro_instance);
        _inc_accel_error_count(accel_instance);
    }
    dev->set_speed(AP_HAL::Device::SPEED_HIGH);
}

bool AP_InertialSensor_LSM6DSV::update()
{
    update_accel(accel_instance);
    update_gyro(gyro_instance);
    _publish_temperature(accel_instance, temp_filtered);

    return true;
}

void AP_InertialSensor_LSM6DSV::accumulate()
{
    // nothing to do - data is read in periodic callback
}

bool AP_InertialSensor_LSM6DSV::block_read(uint8_t reg, uint8_t *buf, uint32_t size)
{
    return dev->read_registers(reg, buf, size);
}

uint8_t AP_InertialSensor_LSM6DSV::register_read(uint8_t reg)
{
    uint8_t val = 0;
    dev->read_registers(reg, &val, 1);
    return val;
}

void AP_InertialSensor_LSM6DSV::register_write(uint8_t reg, uint8_t val, bool checked)
{
    dev->write_register(reg, val, checked);
}

bool AP_InertialSensor_LSM6DSV::get_output_banner(char* banner, uint8_t banner_len)
{
    snprintf(banner, banner_len, "%s[%u]: %uHz 16g/2000dps",
             is_dsv32x ? "LSM6DSV32X" : "LSM6DSV16X",
             accel_instance, backend_rate_hz);
    return true;
}
