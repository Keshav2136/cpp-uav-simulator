# C++ UAV Simulator

A dependency-free C++17 quadcopter flight simulation: A* route planning
around buildings, PID position control, point-mass dynamics with gravity,
drag and wind, battery drain, a geofence, and a low-battery
return-to-home failsafe. The demo plans a route across a city-block map,
takes off, and flies it while printing once-per-second telemetry.

Everything is simulated in-process. There is no ROS, no PX4, no hardware
interface, and nothing here can fly a real drone.

## What it demonstrates

- **A\* mission planning** over an ASCII no-fly map (`#` = building),
  with collinear points dropped so the UAV flies straight legs between
  turn waypoints at cruise altitude.
- **PID position control** (one controller per axis, integral
  anti-windup, derivative on measurement velocity to avoid setpoint
  kick), with horizontal/vertical acceleration limits.
- **Dynamics**: thrust acceleration minus gravity, quadratic-free linear
  drag, steady wind disturbance, semi-implicit Euler integration at
  50 Hz, ground collision clamp.
- **Battery model**: hover baseline power plus a term growing with the
  square of thrust ratio; percent remaining drives the failsafe.
- **Failsafe**: below 25% battery the mission is abandoned, the UAV
  returns above home and lands (`Mode::ReturnToHome` -> `Mode::Landed`).
- **Geofence**: commanded targets are clamped into an allowed box.

## Build and run

With CMake:

```sh
cmake -S . -B build
cmake --build build
./build/uav_sim
```

Or directly with g++:

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Isrc src/Uav.cc src/main.cc -o uav_sim
./uav_sim
```

## Tests

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
# or
g++ -std=c++17 -O2 -Wall -Wextra -Isrc src/Uav.cc tests/test_uav.cc -o test_uav
./test_uav
```

Tests cover hover stability and battery drain, PID altitude step
response and overshoot, A* routing / sealed goal / waypoint
simplification, a three-waypoint mission in wind, the low-battery
return-to-home landing, and geofence clamping.

## Example output

```
A* route: 27 cells (cost 26), simplified to 5 waypoints at 12 m cruise altitude
t=  1.0s  wp=0  pos=(  6.1,  41.9,  2.5)  speed= 4.8 m/s  battery= 99.8%
...
Reached final waypoint: yes
Flight time: 34.4 s   distance flown: 114.9 m   final error: 0.35 m
Battery remaining: 96.1%   waypoints reached: 6/6
```

## Layout

```
src/Uav.h / src/Uav.cc   Vec3, PID, quadcopter dynamics/failsafe, A*, mission runner
src/main.cc              city map, A* route, takeoff + waypoint flight, telemetry
tests/test_uav.cc        self-contained checks, no test framework needed
```

## Limitations (read before trusting the flight model)

- Point-mass model only: no attitude dynamics, motor mixing, rotor
  inertia, or thrust saturation per motor. Real quadcopters tilt to
  accelerate, which couples the axes; here horizontal acceleration is
  commanded directly.
- Perfect state knowledge: no GPS/IMU noise, no estimator (no EKF), no
  sensor latency. The PID sees exact position and velocity.
- Wind is a constant acceleration, not turbulence or gusts; drag is
  linear in velocity, not quadratic.
- Battery/power numbers are invented round figures, not measured from
  any airframe. Do not use them for flight planning.
- A* is 2D at a fixed cruise altitude: building heights, climb/descent
  clearance, and dynamic obstacles are not modelled. The geofence is a
  simple box clamp, not airspace awareness.
- The failsafe is a toy version of return-to-home: no obstacle avoidance
  on the way back, no landing detection beyond altitude, no manual
  override.
