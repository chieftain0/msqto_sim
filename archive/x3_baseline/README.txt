Working X3 simulation baseline
Saved: 2026-09-28

World: controlled_flight.sdf
Altitude test: altitude_hold.py
Full flight sequence: flight_sequence.py

Control:
Python sends velocity commands over Gazebo Transport.
Gazebo MulticopterVelocityControl calculates rotor commands.
Gazebo motor models generate simulated forces and torques.
Betaflight and PX4 are not running.

Successful sequence:
Take off 1 metre above the initial position.
Hold within 5 cm of the target for 20 seconds.
Descend, detect landing, and request motor shutdown.
Observe ground stability for 2 seconds.

Keep this baseline unchanged. Make experiments in separate copies.
