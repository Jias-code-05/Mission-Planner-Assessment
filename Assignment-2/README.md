# Autonomous Quadcopter Mission in ArduCopter SITL

`mission.py` uses Python and MAVLink to fly a simulated quadcopter from GIKI Ground. It verifies preflight conditions, takes off to 35 m relative to HOME, flies A → B → C → D for the requested number of laps, and commands Return to Launch (RTL). The script verifies that the quadcopter lands and disarms within 5 m of HOME.

## Set up Mission Planner

1. Install `pymavlink` with the Python interpreter you will use for the mission.

   ```powershell
   python -m pip install pymavlink
   ```

2. In Mission Planner, set the planning HOME to latitude `34.068635`, longitude `72.641571`. Launch **Multirotor** from **Simulation** and verify the simulated vehicle starts at that location. Use the same HOME for both runs.
3. In **Plan**, select **Fence** and load `fence.waypoints`. It contains the four inclusion vertices listed in `home_and_fence.txt`. Click **Write** to transfer the fence from Mission Planner to SITL. Set the fence and RTL parameters in `home_and_fence.txt` and read the fence back to confirm the vertices.
4. Keep Mission Planner connected and open **Flight Data → Messages**. The script reads the waypoint coordinates from `waypoints.csv`. Any waypoint markers in **Plan** are a map preview for the screenshot.

## Run the demonstrations

From the directory containing `mission.py`, run each command separately. Start each demonstration with a charged simulated battery. Let the simulated quadcopter land and disarm before starting the next run.

```powershell
python mission.py --laps 2 --radius 3
python mission.py --laps 3 --radius 6
```

The default SITL endpoint is `tcp:127.0.0.1:5762`. If Mission Planner exposes a different local SITL port, pass the matching endpoint with `--connect`. To supply a different CSV file, use `--waypoints path/to/file.csv`. Preserve the `name,lat,lon` columns and the four rows ordered A, B, C, D. Laps must be an integer from 1 through 20. The radius must be 0.5–20 m. For a waypoint to count as reached, horizontal distance must be within the requested radius and altitude within 2 m of 35 m.

The terminal lists individual preflight results and the final result. With an active SITL connection, the script also sends MAVLink `STATUSTEXT` messages prefixed with `MSN:` for Mission Planner. A passing run progresses through arming, takeoff, each waypoint and lap, RTL, landing, and disarming. `MISSION COMPLETE` is printed after the landing checks pass.

Use `python mission.py --preflight-only` to run the same preflight checks while keeping the simulator disarmed.

## Verify that preflight blocks arming

With SITL connected and disarmed, run `python mission.py --laps 0 --radius 3`. The lap-count check should fail and the script should report `Preflight FAILED - arming blocked`. An alternative test is to disable the fence in SITL, run the script while the vehicle is disarmed, and restore `FENCE_ENABLE=1` immediately afterward.

## Submission evidence

- `waypoints.csv` contains the mission inputs. `home_and_fence.txt` lists HOME, the fence vertices, and configuration values. `fence_downloaded.txt` is generated from the actual fence readback.
- `screenshots/` is the location for the preflight result and the Mission Planner map showing the waypoints and inclusion fence.
- `video-link.txt` is the location for an accessible recording link showing both complete SITL runs.

## Verified SITL results

| Run | Laps | Acceptance radius | Result |
|---|---:|---:|---|
| 1 | 2 | 3 m | All laps completed. RTL landed and disarmed at HOME. |
| 2 | 3 | 6 m | All laps completed. RTL landed and disarmed at HOME. |
| Invalid input | 0 | 3 m | Preflight rejected the lap count and blocked arming. |

The simulator reported a final distance of 0.0 m from HOME in both successful runs. Mission Planner displayed the script's `MSN:` status updates throughout the runs. The second successful run started with a fresh simulated charge.
