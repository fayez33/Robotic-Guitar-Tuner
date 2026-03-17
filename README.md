# Robotic Guitar Tuner

## Overview
This project presents an automated robotic guitar tuner powered by an Arduino Uno R3. The system is designed to streamline the tuning process by detecting the sound frequency of a plucked guitar string and automatically adjusting its tension using a stepper motor. It provides an efficient, consistent, and user-friendly alternative to manual tuning.

## Features
* **Automated Tuning:** Capable of tuning standard six-string guitar notes (E2, A2, D3, G3, B3, E4).
* **High Precision:** Achieves tuning accuracy within a margin of ±8 cents.
* **Fast Fourier Transform (FFT):** Utilizes the `arduinoFFT` library to process audio signals and accurately isolate the dominant frequency.
* **PID Motor Control:** Implements a Proportional-Integral-Derivative (PID) algorithm to calculate tuning errors and dynamically adjust the stepper motor, minimizing overshoot and oscillation.
* **Interactive Interface:** Features a 16x2 LCD and pushbuttons allowing users to select target strings and monitor real-time frequency data.

## Hardware Components
* Arduino Uno R3
* KY-038 Microphone Module
* Nema 17 Stepper Motor
* A4988 Stepper Motor Driver
* 16x2 LCD Display (I2C)
* Pushbuttons (x3)
* External Power Supply (12V for motor, 5V for logic)

## System Architecture
1. **Input:** The user selects the target string via pushbuttons. The KY-038 microphone captures the audio waveform when the string is plucked.
2. **Processing:** The Arduino samples the audio and applies the FFT algorithm to determine the actual frequency.
3. **Control Logic:** A PID controller compares the measured frequency to the target frequency and outputs a step command.
4. **Actuation:** The A4988 driver rotates the Nema 17 stepper motor to adjust the tuning peg.

## Getting Started

### Prerequisites
* [Arduino IDE](https://www.arduino.cc/en/software)
* `arduinoFFT` library
* `PID_v1` library
* `LiquidCrystal_I2C` library

### Installation & Setup
1. Clone the repository to your local machine.
2. Open the `.ino` file in the Arduino IDE.
3. Install the required libraries via the Arduino Library Manager (`Sketch` -> `Include Library` -> `Manage Libraries`).
4. Connect your hardware according to the schematic provided in the `/docs` folder.
5. Compile and upload the code to your Arduino Uno R3.

## Usage
1. Power on the system. The LCD will display the default string.
2. Use the **Up/Down** buttons to select the string you wish to tune (E2, A2, D3, G3, B3, or E4).
3. Press the **Start** button.
4. Pluck the selected string. The LCD will display the detected frequency and the motor will automatically adjust the tuning peg.
5. Repeat the pluck as prompted until the LCD indicates the string is "In Tune". 
6. To cancel tuning at any point, press and hold the **Start** button.

## Acknowledgments
Developed by Fayez Slika and Jad Bou Nassif for the Lebanese University, Faculty of Engineering III. Supervised by Dr. Abed Ellatif Samhat and Dr. Rida El-Chall.
