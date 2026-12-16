#include "Uav.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace uav {

double Vec3::length() const { return std::sqrt(x * x + y * y + z * z); }
double Vec3::horizontalLength() const { return std::hypot(x, y); }

Pid::Pid(double kp, double ki, double kd, double integralLimit)
    : kp_(kp), ki_(ki), kd_(kd), integralLimit_(integralLimit) {}

double Pid::update(double setpoint, double measurement, double measurementVelocity,
                   double dt) {
    const double error = setpoint - measurement;
    integral_ = std::clamp(integral_ + error * dt, -integralLimit_, integralLimit_);
    return kp_ * error + ki_ * integral_ - kd_ * measurementVelocity;
}

void Pid::reset() { integral_ = 0.0; }

Quadcopter::Quadcopter() : Quadcopter(Config{}) {}

Quadcopter::Quadcopter(Config config)
    : config_(config), batteryWh_(config.batteryCapacityWh) {}

void Quadcopter::setBatteryPercent(double percent) {
    batteryWh_ = config_.batteryCapacityWh * std::clamp(percent, 0.0, 100.0) / 100.0;
}

double Quadcopter::batteryPercent() const {
    return 100.0 * batteryWh_ / config_.batteryCapacityWh;
}

Vec3 Quadcopter::setTarget(Vec3 target) {
    target.x = std::clamp(target.x, config_.geofenceMin.x, config_.geofenceMax.x);
    target.y = std::clamp(target.y, config_.geofenceMin.y, config_.geofenceMax.y);
    target.z = std::clamp(target.z, config_.geofenceMin.z, config_.geofenceMax.z);
    target_ = target;
    return target_;
}

void Quadcopter::step(double dt) {
    if (dt <= 0) throw std::invalid_argument("dt must be positive");
    if (mode_ == Mode::Landed) return;

    // Failsafe: low battery abandons the mission and heads home, then lands.
    if (mode_ == Mode::Mission && batteryPercent() < config_.lowBatteryPercent) {
        mode_ = Mode::ReturnToHome;
    }
    Vec3 goal = target_;
    if (mode_ == Mode::ReturnToHome) {
        const double homeDist = (home_ - position_).horizontalLength();
        goal = homeDist > 1.0 ? Vec3{home_.x, home_.y, std::max(position_.z, 8.0)}
                              : Vec3{home_.x, home_.y, 0.0};
        if (homeDist <= 1.0 && position_.z <= 0.15) {
            position_.z = 0.0;
            velocity_ = {};
            mode_ = Mode::Landed;
            return;
        }
    }

    Vec3 accelCmd{pidX_.update(goal.x, position_.x, velocity_.x, dt),
                  pidY_.update(goal.y, position_.y, velocity_.y, dt),
                  pidZ_.update(goal.z, position_.z, velocity_.z, dt)};
    const double horiz = accelCmd.horizontalLength();
    if (horiz > config_.maxHorizontalAccel) {
        const double scale = config_.maxHorizontalAccel / horiz;
        accelCmd.x *= scale;
        accelCmd.y *= scale;
    }
    accelCmd.z = std::clamp(accelCmd.z, -config_.maxVerticalAccel,
                            config_.maxVerticalAccel);

    // Thrust must also cancel gravity; drag and wind act on the airframe.
    const Vec3 thrustAccel{accelCmd.x, accelCmd.y, accelCmd.z + config_.gravity};
    const Vec3 accel = thrustAccel - Vec3{0.0, 0.0, config_.gravity} -
                       velocity_ * config_.dragCoeff + wind_;

    velocity_ = velocity_ + accel * dt;
    position_ = position_ + velocity_ * dt;
    if (position_.z < 0.0) {  // ground
        position_.z = 0.0;
        if (velocity_.z < 0.0) velocity_.z = 0.0;
    }
    time_ += dt;

    // Battery: hover baseline plus a term growing with thrust magnitude.
    const double thrustRatio = thrustAccel.length() / config_.gravity;
    const double powerW = 90.0 + 140.0 * thrustRatio * thrustRatio;
    batteryWh_ = std::max(0.0, batteryWh_ - powerW * dt / 3600.0);
}

GridPath astar(const std::vector<std::string>& grid, std::pair<int, int> start,
               std::pair<int, int> goal) {
    if (grid.empty() || grid[0].empty()) throw std::invalid_argument("grid is empty");
    const int h = static_cast<int>(grid.size());
    const int w = static_cast<int>(grid[0].size());
    for (const auto& row : grid) {
        if (static_cast<int>(row.size()) != w) {
            throw std::invalid_argument("grid rows must all have the same width");
        }
    }
    auto inside = [&](int x, int y) { return x >= 0 && y >= 0 && x < w && y < h; };
    if (!inside(start.first, start.second) || !inside(goal.first, goal.second)) {
        throw std::invalid_argument("start/goal outside the grid");
    }
    auto blocked = [&](int x, int y) {
        if ((x == start.first && y == start.second) ||
            (x == goal.first && y == goal.second)) return false;
        return grid[y][x] == '#';
    };
    auto heuristic = [&](int x, int y) {
        return static_cast<double>(std::abs(x - goal.first) + std::abs(y - goal.second));
    };

    std::unordered_map<int, double> gScore;
    std::unordered_map<int, int> cameFrom;
    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    const int startIdx = start.second * w + start.first;
    const int goalIdx = goal.second * w + goal.first;
    gScore[startIdx] = 0.0;
    open.push({heuristic(start.first, start.second), startIdx});

    const int dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    while (!open.empty()) {
        const auto [f, idx] = open.top();
        open.pop();
        const int x = idx % w, y = idx / w;
        if (f > gScore[idx] + heuristic(x, y) + 1e-9) continue;
        if (idx == goalIdx) {
            GridPath result;
            result.found = true;
            result.cost = gScore[idx];
            for (int cur = idx;; cur = cameFrom[cur]) {
                result.cells.push_back({cur % w, cur / w});
                if (cur == startIdx) break;
            }
            std::reverse(result.cells.begin(), result.cells.end());
            return result;
        }
        for (const auto& d : dirs) {
            const int nx = x + d[0], ny = y + d[1];
            if (!inside(nx, ny) || blocked(nx, ny)) continue;
            const int nIdx = ny * w + nx;
            const double tentative = gScore[idx] + 1.0;
            auto it = gScore.find(nIdx);
            if (it == gScore.end() || tentative < it->second) {
                gScore[nIdx] = tentative;
                cameFrom[nIdx] = idx;
                open.push({tentative + heuristic(nx, ny), nIdx});
            }
        }
    }
    return GridPath{};
}

std::vector<Vec3> cellsToWaypoints(const std::vector<std::pair<int, int>>& cells,
                                   double cellSizeMetres, double cruiseAltitude) {
    std::vector<Vec3> waypoints;
    for (std::size_t i = 0; i < cells.size(); ++i) {
        const bool first = i == 0;
        const bool last = i + 1 == cells.size();
        bool turn = false;
        if (!first && !last) {
            const int dx1 = cells[i].first - cells[i - 1].first;
            const int dy1 = cells[i].second - cells[i - 1].second;
            const int dx2 = cells[i + 1].first - cells[i].first;
            const int dy2 = cells[i + 1].second - cells[i].second;
            turn = dx1 != dx2 || dy1 != dy2;
        }
        if (first || last || turn) {
            waypoints.push_back({(cells[i].first + 0.5) * cellSizeMetres,
                                 (cells[i].second + 0.5) * cellSizeMetres,
                                 cruiseAltitude});
        }
    }
    return waypoints;
}

FlightResult flyWaypoints(Quadcopter& quad, const std::vector<Vec3>& waypoints,
                          double dt, double maxTime,
                          void (*onTelemetry)(const Quadcopter&, int)) {
    FlightResult result;
    if (waypoints.empty()) return result;
    std::size_t index = 0;
    quad.setTarget(waypoints[0]);
    double lastTelemetry = -1.0;
    Vec3 previous = quad.position();

    while (quad.time() < maxTime) {
        quad.step(dt);
        result.distanceFlown += (quad.position() - previous).length();
        previous = quad.position();

        if (onTelemetry && quad.time() - lastTelemetry >= 1.0) {
            lastTelemetry = quad.time();
            onTelemetry(quad, static_cast<int>(index));
        }
        if (quad.mode() != Mode::Mission) break;  // failsafe took over

        const double dist = (waypoints[index] - quad.position()).length();
        const bool last = index + 1 == waypoints.size();
        if (!last && dist < 0.8) {
            ++index;
            ++result.waypointsReached;
            quad.setTarget(waypoints[index]);
        } else if (last && dist < 0.35 && quad.velocity().length() < 0.6) {
            ++result.waypointsReached;
            result.reachedFinal = true;
            break;
        }
    }
    result.flightTime = quad.time();
    result.finalError = (waypoints.back() - quad.position()).length();
    result.batteryPercent = quad.batteryPercent();
    result.finalMode = quad.mode();
    return result;
}

}  // namespace uav
