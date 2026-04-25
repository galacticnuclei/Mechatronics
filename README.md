# Mechatronics
Mechatronics Course Final Project
This project implements an autonomous differential-drive robot designed for a competitive arena task involving object discrimination, navigation, and interaction under uncertainty.

The robot uses:

Wheel encoder–based odometry for precise motion control
Ultrasonic sensing for target (pin) detection
Infrared sensing for surface classification (white vs black base)

The system is structured as a finite state machine (FSM) that executes a deterministic search-and-act strategy.

Competition Context

The robot was deployed in a head-to-head arena competition with the following scoring rules:

White pin knocked down: +10 points
Black pin knocked down: −5 points
Falling off arena: −10 points
Knocking opponent robot off arena: +20 points
Final Result: achieved a total score of 45 points

Strategy Implemented

The robot follows a scripted initialization + reactive search strategy:

1. Initialization Phase
Moves forward a fixed distance
Rotates 90°
Moves forward again to enter the arena interior

This ensures consistent starting conditions before search begins.

2. Search Phase
Performs a slow continuous rotation
Uses ultrasonic sensor to detect objects within a threshold distance
3. Target Approach
Once a potential pin is detected:
Robot transitions to forward motion
Gradually approaches the object
4. Verification Phase
At approximately 20 cm distance, the robot evaluates:
IR sensor readings
Determines whether the base is white or black
5. Decision Logic
If white (valid target):
Move forward aggressively
Knock the pin
If black (penalty object):
Abort interaction
Reverse away from object
Resume search
