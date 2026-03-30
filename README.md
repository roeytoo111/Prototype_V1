# Wearable Posture Monitor (Prototype V1)

This project is a high-fidelity posture monitoring system designed for real-time back orientation analysis. Using an ESP32-S3 and dual MPU6050 IMU sensors, the system calculates the relative angular deviation of the spine using Madgwick AHRS sensor fusion and quaternion math.

-----

## System Architecture

The software is built as a robust Finite State Machine (FSM) to handle initialization, smart calibration, and real-time monitoring.

### 1\. Sensor Fusion & Orientation

  * **Madgwick Filter**: Each MPU6050 has its own filter state to track orientation independently in 3D space.
  * **Quaternion Math**: The system uses quaternions to avoid "Gimbal Lock" and efficiently compute the relative rotation between the upper and lower back sensors.
  * **Interrupt-Driven**: Data collection is tied to the MPU6050 hardware interrupts (DRDY), ensuring high-frequency updates and stable time-steps ($dt$) for the filter.

### 2\. Finite State Machine (FSM)

  * **STATE\_INIT**: Verifies I2C communication with both sensors.
  * **STATE\_CALIBRATION**: Captures a "good posture" baseline by averaging 100 relative quaternion snapshots while the user stands straight.
  * **STATE\_GOOD\_POSTURE**: The default monitoring state where current deviation is calculated.
  * **STATE\_WARNING**: Triggered when deviation exceeds **15.0°**. Includes a **10-second** debounce timer to prevent false positives from brief movements.
  * **STATE\_VIOLATION**: A logging state entered when poor posture is sustained beyond the duration limit.

-----

## Electrical Schematic

The prototype utilizes an **ESP32-S3** development board. The two MPU6050 sensors share the same I2C bus but are distinguished by their `AD0` pin configuration.

### Pin Mapping

| Component | ESP32-S3 Pin | Description |
| :--- | :--- | :--- |
| **I2C SDA** | GPIO 8 | Shared Data Line |
| **I2C SCL** | GPIO 9 | Shared Clock Line |
| **Button** | GPIO 6 | Calibration Trigger (Pull-up) |
| **INT\_UPPER** | GPIO 4 | MPU6050 Upper Interrupt |
| **INT\_LOWER** | GPIO 5 | MPU6050 Lower Interrupt |

-----

## Core Files & Modules

  * **`config.hpp`**: Central source of truth for pin definitions, FSM states, and tuning thresholds (e.g., `MADGWICK_BETA`, `UPPER_LIMIT_DEG`).
  * **`imu_manager.cpp/hpp`**: Handles hardware-level I2C communication and interrupt flag processing.
  * **`quaternion.cpp/hpp`**: Portable library for Hamilton products, conjugates, and normalization.
  * **`madgwick_filter.cpp/hpp`**: Implementation of the 6-DOF gradient-descent AHRS algorithm.
  * **`posture_monitor.cpp/hpp`**: High-level logic for averaging calibration samples and calculating angular deviation in degrees.
  * **`prototype_v1.ino`**: The main entry point managing the FSM transitions and hardware setup.

-----

## Getting Started

1.  **Wiring**: Follow the provided diagram. Ensure the "Lower" MPU6050 has its `AD0` pin connected to **3.3V** to set its I2C address to `0x69`.
2.  **Calibration**: On startup, wait for the Serial Monitor prompt. Stand in your ideal "Good Posture" and press the button on GPIO 6.
3.  **Monitoring**: The system will output the deviation angle. If you lean further than **15°** for more than **10 seconds**, a violation event is logged.
