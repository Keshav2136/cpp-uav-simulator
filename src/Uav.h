#pragma once
#include <string>
#include <utility>
#include <vector>

namespace uav {

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    double length() const;
    double horizontalLength() const;
};

// Classic PID controller with integral anti-windup clamping.
// Derivative acts on the measurement velocity supplied by the caller,
// which avoids derivative kick when the setpoint changes.
class Pid {
public:
    Pid(double kp, double ki, double kd, double integralLimit);
    double update(double setpoint, double measurement, double measurementVelocity,
                  double dt);
    void reset();

private:
    double kp_, ki_, kd_, integralLimit_;
    double integral_ = 0.0;
};

enum class Mode { Mission, ReturnToHome, Landed };

// Point-mass quadcopter. The controller commands a thrust acceleration
// vector (specific force); the simulator subtracts gravity and drag and
// adds wind. Hover therefore needs thrustAccel.z == gravity.
class Quadcopter {
public:
    struct Config {
        double massKg = 1.5;
        double gravity = 9.81;
        double dragCoeff = 0.12;       // accel = -dragCoeff * velocity
        double maxHorizontalAccel = 6.0;
        double maxVerticalAccel = 5.0;
        double batteryCapacityWh = 60.0;
        double lowBatteryPercent = 25.0;
        Vec3 geofenceMin{-5.0, -5.0, 0.0};
        Vec3 geofenceMax{100.0, 100.0, 50.0};
    };

    Quadcopter();
    explicit Quadcopter(Config config);

    void setHome(Vec3 home) { home_ = home; position_ = home; }
    void setBatteryPercent(double percent);
    // Clamps the target into the geofence and stores it.
    Vec3 setTarget(Vec3 target);
    Vec3 target() const { return target_; }
    Vec3 position() const { return position_; }
    Vec3 velocity() const { return velocity_; }
    double batteryPercent() const;
    Mode mode() const { return mode_; }
    double time() const { return time_; }
    // Wind acceleration (m/s^2) applied on top of thrust/gravity/drag.
    void setWind(Vec3 wind) { wind_ = wind; }

    // One simulation step: PID position control -> thrust -> dynamics ->
    // battery drain -> failsafe checks. dt in seconds.
    void step(double dt);

private:
    Config config_;
    Vec3 position_{}, velocity_{}, target_{}, home_{}, wind_{};
    Pid pidX_{0.8, 0.05, 1.4, 4.0};
    Pid pidY_{0.8, 0.05, 1.4, 4.0};
    Pid pidZ_{1.6, 0.10, 2.0, 3.0};
    double batteryWh_;
    double time_ = 0.0;
    Mode mode_ = Mode::Mission;
};

struct GridPath {
    bool found = false;
    std::vector<std::pair<int, int>> cells;
    double cost = 0.0;
};

// A* over an ASCII map ('#' = building / no-fly cell, '.' = free),
// 4-directional. Used to route the UAV around obstacles before takeoff.
GridPath astar(const std::vector<std::string>& grid, std::pair<int, int> start,
               std::pair<int, int> goal);

// Convert grid cells to flight waypoints at cruise altitude, dropping
// collinear intermediate points so the UAV flies straight legs.
std::vector<Vec3> cellsToWaypoints(const std::vector<std::pair<int, int>>& cells,
                                   double cellSizeMetres, double cruiseAltitude);

struct FlightResult {
    bool reachedFinal = false;
    double flightTime = 0.0;
    double distanceFlown = 0.0;
    double finalError = 0.0;      // metres from final waypoint
    double batteryPercent = 0.0;
    Mode finalMode = Mode::Mission;
    int waypointsReached = 0;
};

// Fly a waypoint list in simulation. Acceptance radius 0.8 m for
// intermediate waypoints; the final waypoint must be held within 0.35 m
// at low speed, or maxTime expires. onTelemetry (optional) is called
// about once per simulated second.
FlightResult flyWaypoints(Quadcopter& quad, const std::vector<Vec3>& waypoints,
                          double dt = 0.02, double maxTime = 300.0,
                          void (*onTelemetry)(const Quadcopter&, int) = nullptr);

}  // namespace uav
