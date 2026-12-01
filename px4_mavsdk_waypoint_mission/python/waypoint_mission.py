#!/usr/bin/env python3
"""Simple PX4 SITL waypoint mission: upload route, fly it, then RTL."""

import asyncio
import math
import os

from mavsdk_grpc import System
from mavsdk_grpc.mission import MissionItem, MissionPlan

CONNECTION_URL = os.getenv("MAVSDK_SERVER_ADDRESS", "udpin://0.0.0.0:14540")

TAKEOFF_ALTITUDE_M = 5.0
MISSION_ALTITUDE_M = 15.0
WAYPOINT_SPEED_M_S = 5.0
OFFSET_M = 40.0


def offset_gps(home_lat: float, home_lon: float, north_m: float, east_m: float):
    """Return a GPS point at a small north/east offset from the home position."""
    latitude = home_lat + north_m / 111_111.0
    longitude = home_lon + east_m / (
        111_111.0 * math.cos(math.radians(home_lat))
    )
    return latitude, longitude


async def wait_for_connection(drone: System):
    print(f"Waiting for PX4 on {CONNECTION_URL} ...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected to PX4.")
            return


async def telemetry_monitor(drone: System):
    async def gps():
        async for position in drone.telemetry.position():
            print(
                f"GPS {position.latitude_deg:.6f}, {position.longitude_deg:.6f} | "
                f"altitude {position.relative_altitude_m:.1f} m"
            )

    async def battery():
        async for battery_info in drone.telemetry.battery():
            print(f"Battery: {battery_info.remaining_percent:.0f}%")

    async def mode():
        async for flight_mode in drone.telemetry.flight_mode():
            print(f"Flight mode: {flight_mode}")

    return [
        asyncio.create_task(gps()),
        asyncio.create_task(battery()),
        asyncio.create_task(mode()),
    ]


async def main():
    drone = System()
    await drone.connect(system_address=CONNECTION_URL)
    await wait_for_connection(drone)

    monitor_tasks = await telemetry_monitor(drone)

    try:
        print("Waiting for global position and home position ...")
        async for health in drone.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                break

        async for home in drone.telemetry.home():
            home_lat = home.latitude_deg
            home_lon = home.longitude_deg
            break

        print(f"Home: {home_lat:.6f}, {home_lon:.6f}")

        # A small rectangular path around the current home position.
        # (north offset in metres, east offset in metres)
        route_offsets = [
            (0, OFFSET_M),
            (OFFSET_M, OFFSET_M),
            (OFFSET_M, 0),
            (0, -OFFSET_M),
        ]

        mission_items = []
        for north_m, east_m in route_offsets:
            lat, lon = offset_gps(home_lat, home_lon, north_m, east_m)
            mission_items.append(
                MissionItem(
                    lat,
                    lon,
                    MISSION_ALTITUDE_M,
                    WAYPOINT_SPEED_M_S,
                    False,                         # is_fly_through (False = stop at waypoint)
                    0.0,                           # gimbal_pitch_deg
                    float("nan"),                  # gimbal_yaw_deg
                    MissionItem.CameraAction.NONE,
                    0.0,                           # loiter_time_s
                    0.0,                           # camera_photo_interval_s
                    1.0,                           # acceptance_radius_m
                    float("nan"),                  # yaw_deg (NaN = point toward next waypoint)
                    0.0,                           # camera_photo_distance_m
                    MissionItem.VehicleAction.NONE,
                )
            )

        mission_plan = MissionPlan(mission_items)

        print("Uploading 4-waypoint mission ...")
        await drone.mission.upload_mission(mission_plan)
        print("Mission uploaded. QGroundControl can display the route in its Plan view.")

        print(f"Arming and taking off to {TAKEOFF_ALTITUDE_M:.1f} m ...")
        await drone.action.set_takeoff_altitude(TAKEOFF_ALTITUDE_M)
        await drone.action.arm()
        await drone.action.takeoff()

        print("Waiting until the vehicle is airborne ...")
        async for position in drone.telemetry.position():
            if position.relative_altitude_m >= TAKEOFF_ALTITUDE_M * 0.8:
                break

        print("Starting waypoint mission ...")
        await drone.mission.start_mission()

        # Report mission progress until all waypoints have been reached.
        async for progress in drone.mission.mission_progress():
            print(f"Mission progress: {progress.current}/{progress.total}")
            if progress.total > 0 and progress.current == progress.total:
                break

        print("All waypoints reached. Commanding Return-to-Launch (RTL) ...")
        await drone.action.return_to_launch()

        print("RTL commanded. Monitor QGroundControl until the vehicle lands.")
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                print("Landed at launch. Mission complete.")
                break

    finally:
        for task in monitor_tasks:
            task.cancel()
        await asyncio.gather(*monitor_tasks, return_exceptions=True)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nMission interrupted by user.")