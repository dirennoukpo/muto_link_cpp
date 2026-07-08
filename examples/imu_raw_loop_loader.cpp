/**
 * @file imu_raw_loop_loader.cpp
 * @brief Example: IMU telemetry via the C API, loading the shared library at
 *        runtime with dlopen()/dlsym() instead of link-time binding.
 *
 * This shows the pure-FFI path: nothing but the C header is needed at compile
 * time; the .so is resolved dynamically. RAII (LibraryApi) guarantees the
 * library handle is dlclose()'d on exit.
 *
 * Usage:
 * @code
 * ./muto_link_cpp_imu_raw_loop_loader [library_path] [serial_port]
 * # defaults: ./build/libmuto_link_cpp_lib.so  /dev/ttyUSB0
 * @endcode
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <stdexcept>
#include <thread>

#include "muto_link/c_api.h"

namespace {

std::atomic<bool> g_running{true};

void handleSigInt(int) {
    g_running = false;
}

constexpr float kGravityMs2 = 9.80665f;
constexpr float kAccelScale = 8192.0f;
constexpr float kGyroScale = 16.4f;
constexpr float kAngleScale = 100.0f;

float toDegrees(uint16_t raw) {
    return static_cast<int16_t>(raw) / kAngleScale;
}

float toG(uint16_t raw) {
    return static_cast<int16_t>(raw) / kAccelScale;
}

float toMs2(uint16_t raw) {
    return toG(raw) * kGravityMs2;
}

float toDegPerSec(uint16_t raw) {
    return static_cast<int16_t>(raw) / kGyroScale;
}

using CreateUsbFn = muto_handle* (*)(const char*, int);
using OpenFn = int (*)(muto_handle*);
using CloseFn = int (*)(muto_handle*);
using GetAnglesFn = int (*)(muto_handle*, muto_imu_angles*);
using GetRawFn = int (*)(muto_handle*, muto_raw_imu_data*);
using LastErrorFn = const char* (*)(muto_handle*);
using DestroyFn = void (*)(muto_handle*);

struct LibraryApi {
    void* handle{nullptr};
    CreateUsbFn create_usb{nullptr};
    OpenFn open{nullptr};
    CloseFn close{nullptr};
    GetAnglesFn get_angles{nullptr};
    GetRawFn get_raw{nullptr};
    LastErrorFn last_error{nullptr};
    DestroyFn destroy{nullptr};

    LibraryApi() = default;
    LibraryApi(const LibraryApi&) = delete;
    LibraryApi& operator=(const LibraryApi&) = delete;

    LibraryApi(LibraryApi&& other) noexcept
        : handle(other.handle),
          create_usb(other.create_usb),
          open(other.open),
          close(other.close),
          get_angles(other.get_angles),
          get_raw(other.get_raw),
          last_error(other.last_error),
          destroy(other.destroy) {
        other.handle = nullptr;
    }

    LibraryApi& operator=(LibraryApi&& other) noexcept {
        if (this != &other) {
            if (handle) {
                dlclose(handle);
            }
            handle = other.handle;
            create_usb = other.create_usb;
            open = other.open;
            close = other.close;
            get_angles = other.get_angles;
            get_raw = other.get_raw;
            last_error = other.last_error;
            destroy = other.destroy;
            other.handle = nullptr;
        }
        return *this;
    }

    ~LibraryApi() {
        if (handle) {
            dlclose(handle);
        }
    }
};

void* loadSymbol(void* handle, const char* name) {
    dlerror();
    void* symbol = dlsym(handle, name);
    const char* error = dlerror();
    if (error != nullptr) {
        throw std::runtime_error(std::string("dlsym failed for ") + name + ": " + error);
    }
    return symbol;
}

LibraryApi loadApi(const std::string& libraryPath) {
    LibraryApi api;
    api.handle = dlopen(libraryPath.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!api.handle) {
        throw std::runtime_error(dlerror());
    }

    api.create_usb = reinterpret_cast<CreateUsbFn>(loadSymbol(api.handle, "muto_create_usb"));
    api.open = reinterpret_cast<OpenFn>(loadSymbol(api.handle, "muto_open"));
    api.close = reinterpret_cast<CloseFn>(loadSymbol(api.handle, "muto_close"));
    api.get_angles = reinterpret_cast<GetAnglesFn>(loadSymbol(api.handle, "muto_get_imu_angles"));
    api.get_raw = reinterpret_cast<GetRawFn>(loadSymbol(api.handle, "muto_get_raw_imu_data"));
    api.last_error = reinterpret_cast<LastErrorFn>(loadSymbol(api.handle, "muto_last_error"));
    api.destroy = reinterpret_cast<DestroyFn>(loadSymbol(api.handle, "muto_destroy"));

    return api;
}

} // namespace

int main(int argc, char** argv) {
    const std::string library_path = (argc > 1) ? argv[1] : "./build/libmuto_link_cpp_lib.so";
    const std::string port = (argc > 2) ? argv[2] : "/dev/ttyUSB0";

    std::signal(SIGINT, handleSigInt);

    try {
        auto api = loadApi(library_path);
        muto_handle* sensor = api.create_usb(port.c_str(), 115200);
        if (!sensor) {
            throw std::runtime_error("muto_create_usb failed");
        }

        if (api.open(sensor) != 0) {
            const char* error = api.last_error(sensor);
            std::string message = (error && *error) ? error : "muto_open failed";
            api.destroy(sensor);
            throw std::runtime_error(message);
        }

        std::cout << "--- MUTO RS : IMU TELEMETRY STARTED ---" << std::endl;
        std::cout << "Library: " << library_path << std::endl;
        std::cout << "Port: " << port << " | Ctrl+C to stop" << std::endl;
        std::cout << std::fixed << std::setprecision(2);

        std::size_t sample = 0;
        while (g_running) {
            ++sample;

            muto_imu_angles angles {};
            muto_raw_imu_data raw {};

            if (api.get_angles(sensor, &angles) != 0) {
                throw std::runtime_error(api.last_error(sensor));
            }
            if (api.get_raw(sensor, &raw) != 0) {
                throw std::runtime_error(api.last_error(sensor));
            }

            std::cout << "\n[Sample #" << sample << "]" << std::endl;
            std::cout << "ORIENTATION (°) | Roll: " << std::setw(7) << angles.roll
                      << " | Pitch: " << std::setw(7) << angles.pitch
                      << " | Yaw: " << std::setw(7) << angles.yaw << std::endl;
            std::cout << "ACCEL (m/s²)    | X: " << std::setw(7) << toMs2(raw.accel_x)
                      << " | Y: " << std::setw(7) << toMs2(raw.accel_y)
                      << " | Z: " << std::setw(7) << toMs2(raw.accel_z) << std::endl;
            std::cout << "GYRO (°/s)      | X: " << std::setw(7) << toDegPerSec(raw.gyro_x)
                      << " | Y: " << std::setw(7) << toDegPerSec(raw.gyro_y)
                      << " | Z: " << std::setw(7) << toDegPerSec(raw.gyro_z) << std::endl;
            std::cout << "TEMPERATURE     | " << static_cast<int>(angles.temperature_c) << "°C" << std::endl;
            std::cout << "-------------------------------------------------------" << std::endl;
            std::cout << std::flush;

            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        api.close(sensor);
        api.destroy(sensor);
        std::cout << "\nTelemetry stopped." << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Critical error: " << error.what() << std::endl;
        return 1;
    }
}
