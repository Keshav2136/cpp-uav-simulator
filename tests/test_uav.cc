#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "Uav.h"

using namespace uav;

static int failures = 0;
static int checks = 0;
static void check(bool ok, const char* name) {
    ++checks;
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}

int main() {
    // Hover: target == position, thrust cancels gravity, stays put.
    {
        Quadcopter quad;
        quad.setHome({10.0, 10.0, 10.0});
        quad.setTarget({10.0, 10.0, 10.0});
        for (int i = 0; i < 250; ++i) quad.step(0.02);
        check((quad.position() - Vec3{10.0, 10.0, 10.0}).length() < 0.05,
              "hover holds position");
        check(quad.batteryPercent() < 100.0 && quad.batteryPercent() > 95.0,
              "hover drains battery slowly");
    }

    // Altitude step: PID climbs to 15 m and settles without huge overshoot.
    {
        Quadcopter quad;
        quad.setHome({0.0, 0.0, 0.0});
        quad.setTarget({0.0, 0.0, 15.0});
        double peak = 0.0;
        for (int i = 0; i < 1500; ++i) {
            quad.step(0.02);
            peak = std::max(peak, quad.position().z);
        }
        check(std::abs(quad.position().z - 15.0) < 0.2, "PID settles at target altitude");
        check(peak < 17.0, "altitude overshoot stays under 2 m");
    }

    // A* routes around a building; sealed goal reports no path.
    {
        const std::vector<std::string> grid = {
            ".....",
            ".###.",
            ".#.#.",
            ".###.",
            ".....",
        };
        check(astar(grid, {0, 0}, {4, 4}).found, "A* finds route around building");
        check(!astar(grid, {0, 0}, {2, 2}).found, "A* reports sealed goal unreachable");
        auto wps = cellsToWaypoints(astar(grid, {0, 0}, {4, 0}).cells, 4.0, 12.0);
        check(wps.size() == 2 && wps[0].z == 12.0,
              "straight A* path simplifies to 2 waypoints at cruise altitude");
    }

    // Waypoint mission in wind reaches the final waypoint.
    {
        Quadcopter quad;
        quad.setHome({0.0, 0.0, 10.0});
        quad.setWind({0.4, -0.3, 0.0});
        FlightResult r = flyWaypoints(
            quad, {{20.0, 0.0, 10.0}, {20.0, 20.0, 12.0}, {0.0, 20.0, 10.0}});
        check(r.reachedFinal, "waypoint mission completes in wind");
        check(r.finalError < 0.35, "final waypoint error under 0.35 m");
        check(r.distanceFlown > 55.0, "distance flown covers the route");
    }

    // Low battery failsafe: abandons mission, returns home, lands.
    {
        Quadcopter quad;
        quad.setHome({0.0, 0.0, 0.0});
        quad.setBatteryPercent(24.0);  // below the 25% threshold
        quad.setTarget({30.0, 30.0, 12.0});
        for (int i = 0; i < 20000 && quad.mode() != Mode::Landed; ++i) quad.step(0.02);
        check(quad.mode() == Mode::Landed, "low battery triggers return-to-home and landing");
        check(quad.position().horizontalLength() < 1.5, "lands near home");
    }

    // Geofence clamps targets.
    {
        Quadcopter quad;
        Vec3 clamped = quad.setTarget({1000.0, -1000.0, 1000.0});
        check(clamped.x == 100.0 && clamped.y == -5.0 && clamped.z == 50.0,
              "geofence clamps target into the allowed box");
    }

    std::printf("%d/%d checks passed\n", checks - failures, checks);
    return failures == 0 ? 0 : 1;
}
