# Arduino serial-bridge firmware

Add the Arduino sketch that acts as the sensor/actuator interface here.
It should:

- read the MPU6050 via the DMP FIFO,
- stream the processed pitch angle to LabVIEW over serial (VISA),
- receive motor commands from LabVIEW and drive the L298N (DC motors).
