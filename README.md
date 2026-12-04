# meshmerize-line-follower

Firmware, wiring diagrams and track tests for our Meshmerize line-following robot, built around a Raspberry Pi Pico and TECHGEEKS ARC16 sensor array.

## Line sensor

The ARC16 measures infrared reflectance across 16 channels. The channels share one analog output, so the controller reads them one at a time.

[Official TECHGEEKS ARC16 Arduino library and documentation](https://github.com/Techgeeks-store/ARC16-Sensor-Library)
