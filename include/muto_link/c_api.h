#pragma once

/**
 * @file c_api.h
 * @brief Stable C ABI for the MUTO Link library (for FFI: Python, Rust, Go, ...).
 *
 * This flat, `extern "C"` surface wraps the C++ Sensor class behind an opaque
 * handle so it can be called from any language that speaks the C calling
 * convention. See the Language bindings guide (docs/bindings.md) for full
 * examples (a Python ctypes client lives in `examples/imu_raw_loop_py.py`).
 *
 * ## Conventions
 * - Every function that returns `int` returns `0` on success and `-1` on
 *   failure. After a failure, call ::muto_last_error to get a message.
 * - A ::muto_handle owns a serial connection. Create it with ::muto_create_usb,
 *   always release it with ::muto_destroy (call ::muto_close first).
 * - All calls are guarded: passing a null handle (or null out-pointer) returns
 *   `-1` instead of crashing.
 *
 * ## Typical lifecycle
 * @code
 * muto_handle* h = muto_create_usb("/dev/ttyUSB0", 115200);
 * if (!h) return 1;
 * if (muto_open(h) != 0) { muto_destroy(h); return 1; }
 *
 * muto_torque_on(h);
 * muto_servo_move(h, 5, 90, 1000);
 *
 * muto_imu_angles a;
 * if (muto_get_imu_angles(h, &a) != 0)
 *     fprintf(stderr, "%s\n", muto_last_error(h));
 *
 * muto_close(h);
 * muto_destroy(h);
 * @endcode
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Opaque handle to a MUTO connection.
 *
 * Created by ::muto_create_usb and freed by ::muto_destroy. Internally it owns
 * a C++ Sensor (and therefore a serial transport). Treat it as a black box.
 */
typedef struct muto_handle muto_handle;

/**
 * @brief Fused IMU orientation, in physical units.
 * @see muto_get_imu_angles
 */
typedef struct muto_imu_angles {
    float roll;             ///< Roll angle in degrees.
    float pitch;            ///< Pitch angle in degrees.
    float yaw;              ///< Yaw angle in degrees.
    uint8_t temperature_c;  ///< Sensor temperature in °C.
} muto_imu_angles;

/**
 * @brief Raw 9-axis IMU data (sensor counts, interpret as signed 16-bit).
 * @see muto_get_raw_imu_data
 */
typedef struct muto_raw_imu_data {
    uint16_t accel_x;       ///< Accelerometer X, raw (LSB).
    uint16_t accel_y;       ///< Accelerometer Y, raw (LSB).
    uint16_t accel_z;       ///< Accelerometer Z, raw (LSB).
    uint16_t gyro_x;        ///< Gyroscope X, raw (LSB).
    uint16_t gyro_y;        ///< Gyroscope Y, raw (LSB).
    uint16_t gyro_z;        ///< Gyroscope Z, raw (LSB).
    uint16_t mag_x;         ///< Magnetometer X, raw (LSB).
    uint16_t mag_y;         ///< Magnetometer Y, raw (LSB).
    uint16_t mag_z;         ///< Magnetometer Z, raw (LSB).
} muto_raw_imu_data;

/**
 * @brief Create a handle bound to a USB/UART serial port.
 *
 * Does not open the port yet — call ::muto_open next. Internally configures a
 * short read timeout and a small retry count for startup resilience.
 *
 * @param port Serial port path (e.g. "/dev/ttyUSB0"). Must not be null.
 * @param baud Baud rate (e.g. 115200).
 * @return A new handle, or `NULL` on failure (e.g. bad arguments).
 */
muto_handle* muto_create_usb(const char* port, int baud);

/**
 * @brief Open the serial connection.
 * @param handle A handle from ::muto_create_usb.
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_open(muto_handle* handle);

/**
 * @brief Close the serial connection (the handle stays valid).
 * @param handle A valid handle.
 * @return `0` on success, `-1` on failure.
 */
int muto_close(muto_handle* handle);

/**
 * @brief Enable torque on all servos.
 * @param handle A valid, open handle.
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_torque_on(muto_handle* handle);

/**
 * @brief Disable torque on all servos.
 * @param handle A valid, open handle.
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_torque_off(muto_handle* handle);

/**
 * @brief Move a servo to a target angle at a given speed.
 * @param handle A valid, open handle.
 * @param id Servo id (1-18).
 * @param angle Target angle in degrees (clamped to [-90, +90]).
 * @param speed Movement speed (0 = fastest, 65535 = slowest).
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_servo_move(muto_handle* handle, uint8_t id, int16_t angle, uint16_t speed);

/**
 * @brief Read one servo's angle in degrees.
 * @param handle A valid, open handle.
 * @param id Servo id (1-18).
 * @param out_angle_deg Out-parameter receiving the angle. Must not be null.
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_read_servo_angle_deg(muto_handle* handle, uint8_t id, int16_t* out_angle_deg);

/**
 * @brief Read the fused IMU orientation (degrees + temperature).
 * @param handle A valid, open handle.
 * @param out Out-parameter receiving the angles. Must not be null.
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_get_imu_angles(muto_handle* handle, muto_imu_angles* out);

/**
 * @brief Read the raw 9-axis IMU data.
 * @param handle A valid, open handle.
 * @param out Out-parameter receiving the raw data. Must not be null.
 * @return `0` on success, `-1` on failure (see ::muto_last_error).
 */
int muto_get_raw_imu_data(muto_handle* handle, muto_raw_imu_data* out);

/**
 * @brief Return the message of the last error on this handle.
 * @param handle A handle (may be null).
 * @return A NUL-terminated, human-readable string. Never null: returns
 *         "null handle" if @p handle is null, or an empty string if no error
 *         has been recorded. The pointer is owned by the handle; do not free.
 */
const char* muto_last_error(muto_handle* handle);

/**
 * @brief Destroy a handle and free all its resources.
 *
 * Safe to call with `NULL`. After this call the handle must not be used again.
 * Call ::muto_close first for a clean shutdown.
 *
 * @param handle The handle to destroy (may be null).
 */
void muto_destroy(muto_handle* handle);

#ifdef __cplusplus
}
#endif
