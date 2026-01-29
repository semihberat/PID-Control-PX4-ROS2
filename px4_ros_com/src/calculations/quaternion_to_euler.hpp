#pragma once
#ifndef QUATERNION_TO_EULER_HPP
#define QUATERNION_TO_EULER_HPP
#include <cmath>

/**
 * @brief Quaternion representation (w, x, y, z)
 * PX4 uses quaternions to avoid gimbal lock
 */
struct Quaternion
{
    double w, x, y, z;
};

/**
 * @brief Euler angles (roll, pitch, yaw) in radians
 * More intuitive for control algorithms
 */
struct EulerAngles
{
    double roll, pitch, yaw; // All in radians
};

/**
 * @brief Convert quaternion to Euler angles (roll, pitch, yaw)
 * @param q Normalized quaternion from PX4
 * @return EulerAngles in radians
 *
 * Uses 3-2-1 (ZYX) Euler sequence.
 * This is the standard aerospace convention.
 */
EulerAngles ToEulerAngles(Quaternion q)
{
    EulerAngles angles;

    // roll (x-axis rotation) - lateral tilt
    double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    angles.roll = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation) - forward/backward tilt
    double sinp = std::sqrt(1 + 2 * (q.w * q.y - q.x * q.z));
    double cosp = std::sqrt(1 - 2 * (q.w * q.y - q.x * q.z));
    angles.pitch = 2 * std::atan2(sinp, cosp) - M_PI / 2;

    // yaw (z-axis rotation) - compass heading
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    angles.yaw = std::atan2(siny_cosp, cosy_cosp);

    return angles;
}

#endif /* QUATERNION_TO_EULER_HPP */