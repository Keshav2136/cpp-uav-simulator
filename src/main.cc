#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "Uav.h"

using namespace uav;

static void telemetry(const Quadcopter& quad, int waypointIndex) {
    const Vec3 p = quad.position();
    std::printf("t=%5.1fs  wp=%d  pos=(%5.1f, %5.1f, %4.1f)  speed=%4.1f m/s  "
                "battery=%5.1f%%\n",
                quad.time(), waypointIndex, p.x, p.y, p.z,
                quad.velocity().length(), quad.batteryPercent());
}

int main() {
    // '#' = building / no-fly cell. One cell = 4 m.
    const std::vector<std::string> map = {
        "....................",
        "....####............",
        "....####....#####...",
        "....####....#####...",
        "....................",
        "......#####.........",
        "......#####....###..",
        "......#####....###..",
        "....................",
        "..####..............",
        "..####.....#####....",
        "....................",
    };
    const double cellSize = 4.0;
    const double cruiseAltitude = 12.0;

    GridPath path = astar(map, {1, 10}, {18, 1});
    if (!path.found) {
        std::cout << "A* found no route around the buildings\n";
        return 1;
    }
    std::vector<Vec3> waypoints = cellsToWaypoints(path.cells, cellSize, cruiseAltitude);
    std::printf("A* route: %zu cells (cost %.0f), simplified to %zu waypoints "
                "at %.0f m cruise altitude\n",
                path.cells.size(), path.cost, waypoints.size(), cruiseAltitude);

    Quadcopter quad;
    quad.setHome({6.0, 42.0, 0.0});  // centre of start cell (1,10), on the ground
    quad.setWind({0.35, -0.20, 0.0});  // steady breeze the PID must fight

    // Take off to cruise altitude above home first.
    std::vector<Vec3> mission;
    mission.push_back({6.0, 42.0, cruiseAltitude});
    mission.insert(mission.end(), waypoints.begin(), waypoints.end());

    FlightResult result = flyWaypoints(quad, mission, 0.02, 300.0, telemetry);
    std::printf("\nReached final waypoint: %s\n", result.reachedFinal ? "yes" : "no");
    std::printf("Flight time: %.1f s   distance flown: %.1f m   final error: %.2f m\n",
                result.flightTime, result.distanceFlown, result.finalError);
    std::printf("Battery remaining: %.1f%%   waypoints reached: %d/%zu\n",
                result.batteryPercent, result.waypointsReached, mission.size());
    return result.reachedFinal ? 0 : 1;
}
