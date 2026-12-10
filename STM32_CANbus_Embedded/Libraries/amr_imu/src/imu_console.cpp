#include "imu_console.h"

#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "imu_hw.h"

namespace {

constexpr float DEG_PER_RAD = 57.29578f;

void vecLine(imuConsole::Reply reply, const char *name, const imu::Vec3 &v, float scale, int decimals,
             const char *unit) {
    char x[16], y[16], z[16];
    imu::formatFixed(x, sizeof x, v.x * scale, decimals);
    imu::formatFixed(y, sizeof y, v.y * scale, decimals);
    imu::formatFixed(z, sizeof z, v.z * scale, decimals);
    reply("  %-14s x %8s  y %8s  z %8s %s\r\n", name, x, y, z, unit);
}

void printImu(imuConsole::Reply reply) {
#if !IMU_ENABLED
    reply("IMU disabled (IMU_ENABLED 0 in config.h)\r\n");
#else
    const imuHw::Info &i = imuHw::info();
    if (!i.present) {
        reply("IMU: not found on " IMU_BUS_NAME ", address 0x%02X\r\n", IMU_I2C_ADDRESS);
        if (i.sdaStuck || i.sclStuck)
            reply("  %s held low: a short to GND, a wire on the wrong pin, or no pull-up\r\n",
                  i.sdaStuck ? (i.sclStuck ? "SDA and SCL" : "SDA") : "SCL");
        else if (i.whoAmI == 0xFF)
            reply("  something answers with 0xFF: a loose SDA wire, or the sensor needs a power cycle\r\n");
        else if (i.whoAmI) reply("  WHO_AM_I 0x%02X is not an MPU9250 family chip\r\n", i.whoAmI);
        else reply("  nothing answers: check 3.3 V, GND and the two wires\r\n");
        return;
    }
    reply("IMU: WHO_AM_I 0x%02X, magnetometer %s, gyro bias %s, magnetometer %s\r\n", i.whoAmI,
          i.magPresent ? "yes" : "NO", i.gyroCalibrated ? "measured" : "MEASURING (keep still)",
          i.magCalRunning ? "CALIBRATING" : (i.magCalibrated ? "calibrated" : "not calibrated"));
    float roll, pitch, yaw;
    imu::toEuler(i.q, roll, pitch, yaw);
    imu::Vec3 rpy;
    rpy.x = roll;
    rpy.y = pitch;
    rpy.z = yaw;
    vecLine(reply, "roll/pitch/yaw", rpy, DEG_PER_RAD, 1, "deg");
    vecLine(reply, "gyro", i.gyro, DEG_PER_RAD, 2, "deg/s");
    vecLine(reply, "accel", i.accel, 1.0f, 2, "m/s2");
    if (i.magPresent) vecLine(reply, "mag", i.mag, 1.0f, 1, "uT");
    if (i.gyroCalibrated) {
        vecLine(reply, "gyro bias", i.gyroBias, DEG_PER_RAD, 3, "deg/s");
        reply("  bias kept up to date while the wheels stand: %lu updates, wheels %s\r\n",
              (unsigned long)i.biasUpdates, i.stationary ? "still" : "moving or no hoverboard");
    } else if (i.samples > IMU_GYRO_CAL_SAMPLES) {
        // Why it is still waiting: the last block was too noisy or turning.
        vecLine(reply, "last block std", imuHw::calibrationNoise(), DEG_PER_RAD, 2, "deg/s");
        vecLine(reply, "last block mean", imuHw::calibrationMean(), DEG_PER_RAD, 2, "deg/s");
        char maxStd[12], maxMean[12];
        imu::formatFixed(maxStd, sizeof maxStd, IMU_GYRO_MAX_STD * DEG_PER_RAD, 1);
        imu::formatFixed(maxMean, sizeof maxMean, IMU_GYRO_MAX_BIAS * DEG_PER_RAD, 1);
        reply("  accepted when every axis is below %s deg/s std and %s deg/s mean\r\n", maxStd, maxMean);
    }
    reply("  samples %lu (%s), read errors %lu, frames dropped %lu\r\n", (unsigned long)i.samples,
          i.dataReady ? "on the INT pin" : "on a timer", (unsigned long)i.errors, (unsigned long)i.dropped);
#endif
}

}  // namespace

namespace imuConsole {

void help(Reply reply) {
    reply("  imu                 IMU state: roll, pitch, yaw, rates, acceleration, magnetometer\r\n");
    reply("  imu cal             measure the gyro bias again (keep still ~1 s; yaw restarts at 0)\r\n");
    reply("  imu magcal [s]      magnetometer calibration: turn through every direction for s seconds (default 30)\r\n");
}

void command(char **argv, int argc, uint32_t nowMs, Reply reply) {
    const char *a = argc > 1 ? argv[1] : "";
    if (!*a) printImu(reply);
    else if (!strcmp(a, "cal")) {
        imuHw::recalibrateGyro();
        reply("measuring the gyro bias: keep the robot still for about a second\r\n");
    } else if (!strcmp(a, "magcal")) {
        if (!imuHw::info().magPresent) { reply("no magnetometer found\r\n"); return; }
        const int sec = argc > 2 ? atoi(argv[2]) : 30;
        if (sec < 5 || sec > 300) { reply("usage: imu magcal [5..300 s]\r\n"); return; }
        imuHw::startMagCalibration(nowMs, (uint32_t)sec * 1000);
        reply("turn the sensor through every direction for %d s, upside down too, away from steel and motors\r\n", sec);
    } else reply("usage: imu [cal|magcal [s]]\r\n");
}

}  // namespace imuConsole
