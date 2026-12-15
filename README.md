# Wearable Obstacle-Detection Aid (Arduino UNO R3)

This is my APT4900 project! It is a chest-worn helper made with an Arduino UNO R3 that uses two ultrasonic sensors (one for low ground things, one for chest and head things), two vibration motors, and a buzzer to help people walking with a white cane.

## What is inside
- **Arduino UNO R3** with C++ firmware (`v2.1`)
- **Two HC-SR04 ultrasonic sensors** (low zone: pins `D2` & `D3`, high zone: pins `D4` & `D5`)
- **Two vibration motors** (pins `D9` and `D6`) + **one buzzer** (pin `D8`)
- **10,000 mAh power bank** for portable power

## How to use the code
1. Open the `.ino` file in **Arduino IDE** (`2.3.10`).
2. Plug in your **Arduino UNO R3** with a USB cable.
3. Click **Upload** (the arrow button) to send the code to the board.
