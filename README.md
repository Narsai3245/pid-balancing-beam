# PID-Controlled Balancing Beam System

A closed-loop PID controller for a center-pivot balancing beam, built on a Freescale MC9S12DG256 (HCS12) microcontroller. Built for ECE 3720 (Microprocessors) at Oakland University by Narsai Ibrahim, Aariv Sonigra, Aiden Bizze, and Connor Sitarski.

## Overview

A 12V DC gearmotor with an integrated encoder is mounted at one end of a rigid, center-pivoted beam. The motor drives beam angle through an L298N H-bridge, while an interrupt-driven quadrature encoder feeds position back to the HCS12. A PID loop reads the encoder, computes a corrective PWM command, and drives the motor to bring the beam back to level — recovering automatically from manual disturbances.

Three design goals shaped the firmware:
- Configuring the HCS12 PWM module to drive the L298N correctly
- Implementing a Timer Channel 0 input-capture ISR for encoder tracking
- Writing the entire PID algorithm in scaled integer arithmetic to avoid CodeWarrior's floating-point linker issues

Two supporting subsystems round it out: a multiplexed 7-segment display for live monitoring, and four push-buttons for tuning PID gains at runtime without reflashing.

## Hardware

| Signal | Pin |
|---|---|
| Motor IN1 (direction) | PT2 |
| Motor IN2 (direction) | PT3 |
| Motor ENA (PWM speed) | PP0 — PWM CH0 |
| Encoder Channel A | PT0 — Input Capture |
| Encoder Channel B | PT1 — GPIO |
| 7-Seg segments | PORTB (all 8 bits) |
| 7-Seg digit select | PP1–PP3 |
| Buttons | PH0–PH3 |
| Display mode switch | PH7 |

- **Board:** Dragon12-Light Rev D (MC9S12DG256)
- **Motor:** Bemonoc 12V 300RPM DC gearmotor with integrated encoder
- **Motor driver:** external L298N dual H-bridge (the Dragon12's built-in H-bridge was found to be faulty and was bypassed)
- **Power:** 5V logic domain from USB via the Dragon12 board; 12V motor domain from a separate regulated supply, sharing a common ground
- **Mechanical:** 3D-printed motor mount, stand, and beam, pivoted at the center

## Software

Firmware is C, built in CodeWarrior, targeting the MC9S12DG256 and running from RAM. It's organized into six functional pieces: initialization, encoder ISR, PID computation, motor output, 7-segment display, and switch input handling.

- **PWM:** Clock A via `PWMCLK`/`PWMPRCLK`, active-high polarity, 8-bit period (`PWMPER0 = 255`), duty cycle (`PWMDTY0`) updated every PID cycle and output on PP0.
- **Encoder ISR:** Timer Channel 0 input capture on both edges (`TCTL4 = 0x03`). On each edge, PT0/PT1 are sampled and normalized; matching states increment `encoder_position`, differing states decrement it.
- **PID:** All arithmetic is integer (`int`/`long`), with gains scaled by 100 for sub-integer precision. Error is the negative of the encoder count (target is always 0), integral is clamped to ±2000 to limit overshoot, derivative is the change in error between iterations, and the combined output is divided by 100 and passed to `set_motor()`. Default tuned gains: `P = 300`, `I = 1`, `D = 1000`.
- **Motor output:** `set_motor()` maps signed PID output to direction bits (PT2/PT3) and PWM duty cycle, with a minimum duty cycle of 25 to overcome static friction and output bounded to ±255.
- **7-segment display:** driven via a lookup table on Port B, multiplexed across PP1–PP3. A dip switch (PH7) selects between showing live encoder position or the current P/I/D gains (displayed as P×100, I×1, D×1000 due to single-digit-per-value display limits).
- **Live tuning:** SW5 (PH0) toggles increment/decrement mode; SW2/SW3/SW4 (PH3/PH2/PH1) adjust P/I/D respectively, each debounced with wait-for-release logic and bounded to a safe range.

## Results

The system holds the beam level at its calibrated horizontal position and recovers from manual disturbances. During tuning, high P alone caused oscillation; adding D damped it significantly, and a small I term eliminated steady-state error.

## Known limitations / future work

- Limited Port P pins meant the encoder display range is capped at ±99, and the leftmost 7-segment digit (which shares a connection with the PWM output) produces incoherent output and is masked.
- Possible extensions: a controlled ramp-up on motor start to reduce overshoot, an accelerometer as a supplemental angle sensor, and an LCD in place of the 7-segment display for richer status output.
