#include <iostream>
#include <memory>

#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

int main() {
    try {
        auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0");
        muto_link::Sensor sensor(std::move(transport));

        sensor.open();
        sensor.torqueOn();
        sensor.servoMove(1, 90, 1000);

        const auto imu = sensor.getImuAngle();
        std::cout << "IMU roll=" << imu.roll << " pitch=" << imu.pitch
                  << " yaw=" << imu.yaw << " temp=" << static_cast<int>(imu.temperature)
                  << "\n";

        sensor.torqueOff();
        sensor.close();
        std::cout << "muto_link_cpp example completed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
