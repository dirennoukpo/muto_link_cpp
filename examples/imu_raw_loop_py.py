#!/usr/bin/env python3
"""IMU telemetry client for the MUTO Link C++ library, via the C API (ctypes).

Loads the shared library, opens a serial connection, and prints the fused Euler
angles and the raw 9-axis IMU data until Ctrl+C is pressed.

Usage:
    python3 imu_raw_loop_py.py [library_path] [serial_port]
    # defaults: ./build/libmuto_link_cpp_lib.so  /dev/ttyUSB0
"""

import ctypes
import signal
import sys
import time


GRAVITY_MS2 = 9.80665
ACCEL_SCALE = 8192.0
GYRO_SCALE = 16.4
ANGLE_SCALE = 100.0


def to_degrees(raw: int) -> float:
    raw = ctypes.c_int16(raw).value
    return raw / ANGLE_SCALE


def to_g(raw: int) -> float:
    raw = ctypes.c_int16(raw).value
    return raw / ACCEL_SCALE


def to_ms2(raw: int) -> float:
    return to_g(raw) * GRAVITY_MS2


def to_deg_per_sec(raw: int) -> float:
    raw = ctypes.c_int16(raw).value
    return raw / GYRO_SCALE


class MutoImuAngles(ctypes.Structure):
    _fields_ = [
        ("roll", ctypes.c_float),
        ("pitch", ctypes.c_float),
        ("yaw", ctypes.c_float),
        ("temperature_c", ctypes.c_uint8),
    ]


class MutoRawImuData(ctypes.Structure):
    _fields_ = [
        ("accel_x", ctypes.c_uint16),
        ("accel_y", ctypes.c_uint16),
        ("accel_z", ctypes.c_uint16),
        ("gyro_x", ctypes.c_uint16),
        ("gyro_y", ctypes.c_uint16),
        ("gyro_z", ctypes.c_uint16),
        ("mag_x", ctypes.c_uint16),
        ("mag_y", ctypes.c_uint16),
        ("mag_z", ctypes.c_uint16),
    ]


def load_library(library_path: str):
    lib = ctypes.CDLL(library_path)
    lib.muto_create_usb.argtypes = [ctypes.c_char_p, ctypes.c_int]
    lib.muto_create_usb.restype = ctypes.c_void_p
    lib.muto_open.argtypes = [ctypes.c_void_p]
    lib.muto_open.restype = ctypes.c_int
    lib.muto_close.argtypes = [ctypes.c_void_p]
    lib.muto_close.restype = ctypes.c_int
    lib.muto_get_imu_angles.argtypes = [ctypes.c_void_p, ctypes.POINTER(MutoImuAngles)]
    lib.muto_get_imu_angles.restype = ctypes.c_int
    lib.muto_get_raw_imu_data.argtypes = [ctypes.c_void_p, ctypes.POINTER(MutoRawImuData)]
    lib.muto_get_raw_imu_data.restype = ctypes.c_int
    lib.muto_last_error.argtypes = [ctypes.c_void_p]
    lib.muto_last_error.restype = ctypes.c_char_p
    lib.muto_destroy.argtypes = [ctypes.c_void_p]
    lib.muto_destroy.restype = None
    return lib


running = True


def handle_sigint(signum, frame):
    global running
    running = False


def fail_with_last_error(lib, handle, default_message):
    message = lib.muto_last_error(handle)
    if message:
        raise RuntimeError(message.decode("utf-8", errors="replace"))
    raise RuntimeError(default_message)


def main():
    library_path = sys.argv[1] if len(sys.argv) > 1 else "./build/libmuto_link_cpp_lib.so"
    port = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyUSB0"

    signal.signal(signal.SIGINT, handle_sigint)
    lib = load_library(library_path)

    handle = lib.muto_create_usb(port.encode("utf-8"), 115200)
    if not handle:
        raise RuntimeError("muto_create_usb failed")

    try:
        if lib.muto_open(handle) != 0:
            fail_with_last_error(lib, handle, "muto_open failed")

        print("--- MUTO RS : IMU TELEMETRY STARTED ---")
        print(f"Library: {library_path}")
        print(f"Port: {port} | Ctrl+C to stop")
        sample = 0

        while running:
            sample += 1
            angles = MutoImuAngles()
            raw = MutoRawImuData()

            if lib.muto_get_imu_angles(handle, ctypes.byref(angles)) != 0:
                fail_with_last_error(lib, handle, "muto_get_imu_angles failed")
            if lib.muto_get_raw_imu_data(handle, ctypes.byref(raw)) != 0:
                fail_with_last_error(lib, handle, "muto_get_raw_imu_data failed")

            print(f"\n[Sample #{sample}]")
            print(
                "ORIENTATION (°) | Roll: "
                f"{angles.roll:7.2f} | Pitch: {angles.pitch:7.2f} | Yaw: {angles.yaw:7.2f}"
            )
            print(
                "ACCEL (m/s²)    | X: "
                f"{to_ms2(raw.accel_x):7.2f} | Y: {to_ms2(raw.accel_y):7.2f} | Z: {to_ms2(raw.accel_z):7.2f}"
            )
            print(
                "GYRO (°/s)      | X: "
                f"{to_deg_per_sec(raw.gyro_x):7.2f} | Y: {to_deg_per_sec(raw.gyro_y):7.2f} | Z: {to_deg_per_sec(raw.gyro_z):7.2f}"
            )
            print(f"TEMPÉRATURE     | {angles.temperature_c}°C")
            print("-------------------------------------------------------")

            time.sleep(0.5)

        print("\nTelemetry stopped.")
    finally:
        lib.muto_close(handle)
        lib.muto_destroy(handle)


if __name__ == "__main__":
    main()
