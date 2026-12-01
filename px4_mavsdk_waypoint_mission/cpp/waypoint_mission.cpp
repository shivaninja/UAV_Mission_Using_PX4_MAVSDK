#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include <mavsdk/mavsdk.h>
#include <mavsdk/plugins/action/action.h>
#include <mavsdk/plugins/mission/mission.h>
#include <mavsdk/plugins/telemetry/telemetry.h>

using namespace std::chrono_literals;

struct GpsPoint {
    double latitude;
    double longitude;
};

GpsPoint offset_gps(double home_lat, double home_lon, double north_m, double east_m)
{
    constexpr double meters_per_degree = 111111.0;
    const double latitude = home_lat + north_m / meters_per_degree;
    constexpr double pi = 3.14159265358979323846;
    const double longitude =
        home_lon + east_m / (meters_per_degree * std::cos(home_lat * pi / 180.0));
    return {latitude, longitude};
}

int main()
{
    const char* env_url = std::getenv("MAVSDK_SERVER_ADDRESS");
    const std::string connection_url =
        env_url ? env_url : "udpin://0.0.0.0:14540";

    mavsdk::Mavsdk mavsdk;
    if (mavsdk.add_any_connection(connection_url) !=
        mavsdk::ConnectionResult::Success) {
        std::cerr << "Could not set up MAVSDK UDP connection.\n";
        return 1;
    }

    std::cout << "Waiting for PX4 on " << connection_url << " ...\n";
    std::shared_ptr<mavsdk::System> system;
    const auto connection_deadline = std::chrono::steady_clock::now() + 30s;

    while (std::chrono::steady_clock::now() < connection_deadline) {
        for (const auto& candidate : mavsdk.systems()) {
            if (candidate->is_connected()) {
                system = candidate;
                break;
            }
        }
        if (system) break;
        std::this_thread::sleep_for(500ms);
    }

    if (!system) {
        std::cerr << "Timed out waiting for PX4. Check SITL and UDP port 14540.\n";
        return 1;
    }

    std::cout << "Connected to PX4.\n";
    mavsdk::Telemetry telemetry{system};
    mavsdk::Action action{system};
    mavsdk::Mission mission{system};

    telemetry.position_async([](mavsdk::Telemetry::Position p) {
        std::cout << "GPS " << p.latitude_deg << ", " << p.longitude_deg
                  << " | altitude " << p.relative_altitude_m << " m\n";
    });

    telemetry.battery_async([](mavsdk::Telemetry::Battery b) {
        std::cout << "Battery: " << b.remaining_percent * 100.0f << "%\n";
    });

    telemetry.flight_mode_async([](mavsdk::Telemetry::FlightMode mode) {
        std::cout << "Flight mode: " << mavsdk::Telemetry::flight_mode_str(mode) << '\n';
    });

    std::cout << "Waiting for global and home position health ...\n";
    const auto health_deadline = std::chrono::steady_clock::now() + 60s;
    while (std::chrono::steady_clock::now() < health_deadline) {
        const auto h = telemetry.health();
        if (h.is_global_position_ok && h.is_home_position_ok) break;
        std::this_thread::sleep_for(1s);
    }

    const auto health = telemetry.health();
    if (!health.is_global_position_ok || !health.is_home_position_ok) {
        std::cerr << "Position health did not become ready; not arming.\n";
        return 1;
    }

    const auto home = telemetry.home();
    const double home_lat = home.latitude_deg;
    const double home_lon = home.longitude_deg;
    std::cout << "Home: " << home_lat << ", " << home_lon << '\n';

    constexpr double takeoff_altitude_m = 5.0;
    constexpr float mission_altitude_m = 15.0f;
    constexpr float waypoint_speed_m_s = 5.0f;
    constexpr double offset_m = 40.0;

    // Rectangular route around the current home position.
    const std::vector<std::pair<double, double>> offsets{
        {0.0, offset_m},
        {offset_m, offset_m},
        {offset_m, 0.0},
        {0.0, -offset_m},
    };

    std::vector<mavsdk::Mission::MissionItem> items;
    for (const auto& [north_m, east_m] : offsets) {
        const auto point = offset_gps(home_lat, home_lon, north_m, east_m);
        mavsdk::Mission::MissionItem item{};
        item.latitude_deg = point.latitude;
        item.longitude_deg = point.longitude;
        item.relative_altitude_m = mission_altitude_m;
        item.speed_m_s = waypoint_speed_m_s;
        item.is_fly_through = false;
        item.gimbal_pitch_deg = 0.0f;
        item.gimbal_yaw_deg = std::numeric_limits<float>::quiet_NaN();
        item.camera_action = mavsdk::Mission::MissionItem::CameraAction::None;
        items.push_back(item);
    }

    mavsdk::Mission::MissionPlan plan{items};

    std::cout << "Uploading 4-waypoint mission ...\n";
    if (mission.upload_mission(plan) != mavsdk::Mission::Result::Success) {
        std::cerr << "Mission upload failed. Check PX4/QGC messages.\n";
        return 1;
    }
    std::cout << "Mission uploaded. Check QGroundControl Plan view.\n";

    if (action.set_takeoff_altitude(static_cast<float>(takeoff_altitude_m)) !=
        mavsdk::Action::Result::Success) {
        std::cerr << "Could not set takeoff altitude.\n";
        return 1;
    }

    std::cout << "Arming ...\n";
    if (action.arm() != mavsdk::Action::Result::Success) {
        std::cerr << "Arming failed. Check PX4 health and QGC messages.\n";
        return 1;
    }

    std::cout << "Taking off to 5 m ...\n";
    if (action.takeoff() != mavsdk::Action::Result::Success) {
        std::cerr << "Takeoff command failed.\n";
        return 1;
    }

    std::cout << "Waiting until the vehicle is airborne ...\n";
    const auto takeoff_deadline = std::chrono::steady_clock::now() + 45s;
    while (std::chrono::steady_clock::now() < takeoff_deadline) {
        if (telemetry.position().relative_altitude_m >= takeoff_altitude_m * 0.8) {
            break;
        }
        std::this_thread::sleep_for(500ms);
    }

    std::cout << "Starting waypoint mission ...\n";
    if (mission.start_mission() != mavsdk::Mission::Result::Success) {
        std::cerr << "Could not start mission.\n";
        return 1;
    }

    // Poll mission progress and print changes.
    unsigned last_current = 999;
    unsigned total = 0;
    const auto mission_deadline = std::chrono::steady_clock::now() + 5min;
    while (std::chrono::steady_clock::now() < mission_deadline) {
        const auto progress = mission.mission_progress();
        total = static_cast<unsigned>(progress.total);
        if (static_cast<unsigned>(progress.current) != last_current) {
            last_current = static_cast<unsigned>(progress.current);
            std::cout << "Mission progress: " << progress.current
                      << "/" << progress.total << '\n';
        }
        if (total > 0 && static_cast<unsigned>(progress.current) >= total) break;
        std::this_thread::sleep_for(1s);
    }

    if (total == 0 || last_current < total) {
        std::cerr << "Mission did not report completion before timeout; "
                     "not issuing automatic RTL.\n";
        return 1;
    }

    std::cout << "All waypoints reached. Commanding RTL ...\n";
    if (action.return_to_launch() != mavsdk::Action::Result::Success) {
        std::cerr << "RTL command failed. Check QGroundControl immediately.\n";
        return 1;
    }

    std::cout << "RTL commanded. Waiting for landing ...\n";
    const auto landing_deadline = std::chrono::steady_clock::now() + 120s;
    while (std::chrono::steady_clock::now() < landing_deadline) {
        if (!telemetry.in_air()) {
            std::cout << "Landed at launch. Mission complete.\n";
            return 0;
        }
        std::this_thread::sleep_for(1s);
    }

    std::cout << "RTL is still in progress. Continue monitoring QGroundControl.\n";
    return 0;
}
