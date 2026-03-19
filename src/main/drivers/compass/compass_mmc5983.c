/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_MAG_MMC5983

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/sensor.h"
#include "drivers/time.h"

#include "compass.h"
#include "compass_mmc5983.h"

// MMC5983MA I2C Address
#define MMC5983_I2C_ADDRESS         0x30

// Register map
#define MMC5983_REG_X_OUT_0         0x00    // X axis MSB
#define MMC5983_REG_X_OUT_1         0x01    // X axis LSB (upper 8 of lower 10)
#define MMC5983_REG_Y_OUT_0         0x02    // Y axis MSB
#define MMC5983_REG_Y_OUT_1         0x03    // Y axis LSB
#define MMC5983_REG_Z_OUT_0         0x04    // Z axis MSB
#define MMC5983_REG_Z_OUT_1         0x05    // Z axis LSB
#define MMC5983_REG_XYZ_OUT_2       0x06    // Lowest 2 bits of X, Y, Z
#define MMC5983_REG_T_OUT           0x07    // Temperature output
#define MMC5983_REG_STATUS          0x08    // Status register
#define MMC5983_REG_INT_CTRL_0      0x09    // Internal control 0
#define MMC5983_REG_INT_CTRL_1      0x0A    // Internal control 1
#define MMC5983_REG_INT_CTRL_2      0x0B    // Internal control 2
#define MMC5983_REG_INT_CTRL_3      0x0C    // Internal control 3
#define MMC5983_REG_PRODUCT_ID      0x2F    // Product ID register

// Product ID
#define MMC5983_PRODUCT_ID          0x30

// Status register bits
#define MMC5983_STATUS_MEAS_M_DONE  (1 << 0)
#define MMC5983_STATUS_MEAS_T_DONE  (1 << 1)
#define MMC5983_STATUS_OTP_RD_DONE  (1 << 4)

// Internal control 0 register bits
#define MMC5983_CTRL0_TM_M          (1 << 0)    // Take measurement (magnetic)
#define MMC5983_CTRL0_TM_T          (1 << 1)    // Take measurement (temperature)
#define MMC5983_CTRL0_INT_DONE_EN   (1 << 2)    // Interrupt on measurement done
#define MMC5983_CTRL0_SET           (1 << 3)    // SET operation
#define MMC5983_CTRL0_RESET         (1 << 4)    // RESET operation
#define MMC5983_CTRL0_AUTO_SR_EN    (1 << 5)    // Automatic SET/RESET enable

// Internal control 1 register bits
#define MMC5983_CTRL1_BW_MASK       0x03        // Bandwidth selection
#define MMC5983_CTRL1_BW_100HZ      0x00        // 6.6 ms measurement time
#define MMC5983_CTRL1_BW_200HZ      0x01        // 3.5 ms
#define MMC5983_CTRL1_BW_400HZ      0x02        // 2.0 ms
#define MMC5983_CTRL1_BW_800HZ      0x03        // 1.2 ms
#define MMC5983_CTRL1_SW_RST        (1 << 7)    // Software reset

// Internal control 2 register bits
#define MMC5983_CTRL2_CM_FREQ_MASK  0x07        // Continuous mode frequency
#define MMC5983_CTRL2_CM_FREQ_OFF   0x00        // Continuous mode off
#define MMC5983_CTRL2_CM_FREQ_1HZ   0x01
#define MMC5983_CTRL2_CM_FREQ_10HZ  0x02
#define MMC5983_CTRL2_CM_FREQ_20HZ  0x03
#define MMC5983_CTRL2_CM_FREQ_50HZ  0x04
#define MMC5983_CTRL2_CM_FREQ_100HZ 0x05
#define MMC5983_CTRL2_CM_FREQ_200HZ 0x06
#define MMC5983_CTRL2_CM_FREQ_1000HZ 0x07
#define MMC5983_CTRL2_CMM_EN        (1 << 3)    // Continuous measurement mode enable
#define MMC5983_CTRL2_PRD_SET_MASK  (0x07 << 4) // Periodic SET frequency
#define MMC5983_CTRL2_EN_PRD_SET    (1 << 7)    // Enable periodic SET

// 16-bit unsigned midpoint for converting to signed
#define MMC5983_16BIT_OFFSET        32768

static bool mmc5983Init(magDev_t *magDev)
{
    bool ack = true;
    extDevice_t *dev = &magDev->dev;

    busDeviceRegister(dev);

    // Software reset
    ack = ack && busWriteRegister(dev, MMC5983_REG_INT_CTRL_1, MMC5983_CTRL1_SW_RST);
    delay(15); // Wait for reset to complete (>10ms per datasheet)

    // Enable automatic SET/RESET for degaussing and offset compensation
    ack = ack && busWriteRegister(dev, MMC5983_REG_INT_CTRL_0, MMC5983_CTRL0_AUTO_SR_EN);

    // Set bandwidth to 100Hz
    ack = ack && busWriteRegister(dev, MMC5983_REG_INT_CTRL_1, MMC5983_CTRL1_BW_100HZ);

    // Enable continuous measurement mode at 100Hz with periodic SET
    ack = ack && busWriteRegister(dev, MMC5983_REG_INT_CTRL_2,
        MMC5983_CTRL2_CMM_EN | MMC5983_CTRL2_CM_FREQ_100HZ | MMC5983_CTRL2_EN_PRD_SET | (0x01 << 4));

    if (!ack) {
        return false;
    }

    magDev->magOdrHz = 100;
    return true;
}

static bool mmc5983Read(magDev_t *magDev, int16_t *magData)
{
    static uint8_t buf[6];
    static uint8_t status = 0;
    static enum {
        STATE_WAIT_DRDY,
        STATE_READ,
    } state = STATE_WAIT_DRDY;

    extDevice_t *dev = &magDev->dev;

    switch (state) {
        default:
        case STATE_WAIT_DRDY:
            if (status & MMC5983_STATUS_MEAS_M_DONE) {
                // Data ready, start reading 6 bytes (X_OUT_0 through Z_OUT_1)
                if (busReadRegisterBufferStart(dev, MMC5983_REG_X_OUT_0, buf, sizeof(buf))) {
                    state = STATE_READ;
                }
            } else {
                // Poll status register
                busReadRegisterBufferStart(dev, MMC5983_REG_STATUS, &status, sizeof(status));
            }
            return false;

        case STATE_READ:
        {
            // Data format: MSB first (big-endian) for each axis, unsigned 16-bit
            // Registers: X_OUT_0 (MSB), X_OUT_1 (LSB), Y_OUT_0, Y_OUT_1, Z_OUT_0, Z_OUT_1
            // We read the upper 16 bits of the 18-bit output
            uint16_t rawX = (uint16_t)(buf[0] << 8 | buf[1]);
            uint16_t rawY = (uint16_t)(buf[2] << 8 | buf[3]);
            uint16_t rawZ = (uint16_t)(buf[4] << 8 | buf[5]);

            // Convert from unsigned (0–65535, midpoint 32768) to signed int16_t
            magData[X] = (int16_t)(rawX - MMC5983_16BIT_OFFSET);
            magData[Y] = (int16_t)(rawY - MMC5983_16BIT_OFFSET);
            magData[Z] = (int16_t)(rawZ - MMC5983_16BIT_OFFSET);

            state = STATE_WAIT_DRDY;
            status = 0;
            return true;
        }
    }

    return false;
}

bool mmc5983Detect(magDev_t *magDev)
{
    extDevice_t *dev = &magDev->dev;

    if (dev->bus->busType == BUS_TYPE_I2C && dev->busType_u.i2c.address == 0) {
        dev->busType_u.i2c.address = MMC5983_I2C_ADDRESS;
    }

    // Read Product ID register
    uint8_t productId = 0;
    bool ack = busReadRegisterBuffer(dev, MMC5983_REG_PRODUCT_ID, &productId, 1);

    if (!ack || productId != MMC5983_PRODUCT_ID) {
        return false;
    }

    // Sensor detected, assign function pointers
    magDev->init = mmc5983Init;
    magDev->read = mmc5983Read;
    return true;
}

#endif // USE_MAG_MMC5983
