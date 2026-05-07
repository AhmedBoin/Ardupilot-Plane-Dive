# ArduPlane DIVE Command Installation Guide

Complete guide for adding the `MAV_CMD_NAV_DIVE` command to ArduPlane. This command enables direct 3D navigation to a point in space with no pitch angle limits.

---

## What is DIVE Command?

The DIVE command (`MAV_CMD_NAV_DIVE`) allows a fixed-wing aircraft to navigate directly to a 3D point in space:

- **3D Navigation**: Flies in a straight line to target (lat, lon, alt)
- **No Pitch Limits**: Can dive at any angle, including vertical (-90°)
- **Roll Limited**: Roll angle respects `ROLL_LIMIT` parameter for safety
- **GPS Update**: Continuously recalculates path based on current position
- **GPS Loss Resilient**: Maintains last known vector if GPS fails

**⚠️ WARNING**: This command bypasses normal flight envelope protections. Use with extreme caution and test thoroughly in SITL first!

---

## Prerequisites

### Required Software

```bash
# Python 3
python3 --version  # Should be 3.6 or higher

# ArduPilot repository
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git submodule update --init --recursive
```

### Installation

#### File 1: MAVLink Definition

**File:** `modules/mavlink/message_definitions/v1.0/ardupilotmega.xml`

**Location:** Find any `<entry>` tag (e.g., after `MAV_CMD_NAV_WAYPOINT`) and add:

```xml
<entry value="42" name="MAV_CMD_NAV_DIVE" hasLocation="true" isDestination="true">
  <description>Dive directly to 3D point in space with no flight envelope limits. Continuously updates aim point based on current GPS position. WARNING: Bypasses all safety limits - use with extreme caution!</description>
  <param index="1" label="Acceptance Radius" units="m" minValue="0">Acceptance radius (3D sphere). Zero = No Return (Crash).</param>
  <param index="2" label="Target Speed" units="m/s" minValue="0">Target speed in m/s. Zero = full throttle.</param>
  <param index="3">Reserved</param>
  <param index="4">Reserved</param>
  <param index="5" label="Latitude">Target latitude</param>
  <param index="6" label="Longitude">Target longitude</param>
  <param index="7" label="Altitude" units="m">Target altitude (respects altitude frame)</param>
</entry>
```

**Rebuild MAVLink headers:**

```bash
cd modules/mavlink/pymavlink
python3 -m pymavlink.tools.mavgen --lang=C --wire-protocol=2.0 \
    --output=../../libraries/GCS_MAVLink/include/mavlink/v2.0 \
    ../../message_definitions/v1.0/ardupilotmega.xml
cd ../../..
```

---

#### File 2: AP_Mission.cpp

**File:** `libraries/AP_Mission/AP_Mission.cpp`

**Change 1:** In function `stored_in_location()`, after `case MAV_CMD_NAV_WAYPOINT:`, add:

```cpp
    case MAV_CMD_NAV_DIVE:
```

**Change 2:** In function `sanity_check_params()`, after the `MAV_CMD_NAV_WAYPOINT` case, add:

```cpp
    case MAV_CMD_NAV_DIVE:
        nan_mask = ~(1 << 3); // param 4 can be nan
        break;
```

**Change 3:** In function `mavlink_int_to_mission_cmd()`, after the `MAV_CMD_NAV_WAYPOINT` case, add:

```cpp
    case MAV_CMD_NAV_DIVE: {
        // Param1: acceptance radius 0 = No Return (Crash)
        float radius = packet.param1;
        cmd.p1 = (uint16_t)(radius * 10.0f);  // Store as cm * 10 (max 6553.5m)
        
        // Param2: target speed (0 = max throttle)
        // Store in high byte of p1 (max 25.5 m/s)
        uint8_t speed_encoded = (uint8_t)(constrain_float(packet.param2, 0, 25.5f) * 10.0f);
        cmd.p1 |= (speed_encoded << 8);
    }
    break;
```

**Change 4:** In function `mission_cmd_to_mavlink_int()`, after the `MAV_CMD_NAV_WAYPOINT` case, add:

```cpp
    case MAV_CMD_NAV_DIVE:
        // Extract acceptance radius from low byte
        packet.param1 = (cmd.p1 & 0xFF) * 0.1f;
        // Extract target speed from high byte
        packet.param2 = ((cmd.p1 >> 8) & 0xFF) * 0.1f;
        break;
```

**Change 5:** In function `Mission_Command::type()`, after `case MAV_CMD_NAV_WAYPOINT:`, add:

```cpp
case MAV_CMD_NAV_DIVE:
    return "Dive";
```

---

#### File 3: Plane.h

**File:** `ArduPlane/Plane.h`

**Change 1:** Inside `class Plane : public AP_Vehicle`, add this struct (place it near other state structures):

```cpp
    // Dive command state
    struct {
        bool active;                    // Currently executing dive
        Location target_loc;            // 3D target point
        float acceptance_radius_m;      // Success radius
        float target_speed_ms;          // Target speed (0 = max)
        uint32_t start_time_ms;         // When dive started
        Location last_gps_loc;          // Last known GPS position
        Vector3f last_nav_vector;       // Last calculated nav vector
        bool gps_healthy_at_start;      // GPS status when started
        bool vector_locked;             // true once plane passes target in crash mode
    } dive_state;

    void do_nav_dive(const AP_Mission::Mission_Command& cmd); 
    bool verify_nav_dive(const AP_Mission::Mission_Command& cmd); 
    void update_dive_navigation();
```

---

#### File 4: commands_logic.cpp

**File:** `ArduPlane/commands_logic.cpp`

**Change 1:** In function `start_command()`, inside the switch statement, after `case MAV_CMD_NAV_WAYPOINT:`, add:

```cpp
    case MAV_CMD_NAV_DIVE:
        do_nav_dive(cmd);
        break;
```

**Change 2:** In function `verify_command()`, inside the switch statement, after `case MAV_CMD_NAV_WAYPOINT:`, add:

```cpp
    case MAV_CMD_NAV_DIVE:
        return verify_nav_dive(cmd);
```

**Change 3:** At the **end of the file**, add these two functions:

```cpp
/********************************************************************************/
// DIVE command - navigate to 3D point with no limits
/********************************************************************************/
void Plane::do_nav_dive(const AP_Mission::Mission_Command& cmd)
{
    // Initialize dive state
    dive_state.active = true;
    dive_state.target_loc = cmd.content.location;
    dive_state.vector_locked = false;
    
    // Extract acceptance radius from low byte (stored as cm * 10)
    dive_state.acceptance_radius_m = (cmd.p1 & 0xFF) * 0.1f;
    
    // Extract target speed from high byte (stored as m/s * 10)
    dive_state.target_speed_ms = ((cmd.p1 >> 8) & 0xFF) * 0.1f;
    
    dive_state.start_time_ms = AP_HAL::millis();
    dive_state.gps_healthy_at_start = gps.status() >= AP_GPS::GPS_OK_FIX_3D;
    
    // Store current GPS position
    dive_state.last_gps_loc = current_loc;
    
    // Calculate initial navigation vector
    if (dive_state.gps_healthy_at_start) {
        // Calculate 3D vector to target (NED frame)
        float north_m = (dive_state.target_loc.lat - current_loc.lat) * LATLON_TO_CM * 0.01f;
        float east_m = (dive_state.target_loc.lng - current_loc.lng) * LATLON_TO_CM * cosf(radians(current_loc.lat * 1.0e-7f)) * 0.01f;
        float down_m = -(dive_state.target_loc.alt - current_loc.alt) * 0.01f; // NED: down is positive
        
        dive_state.last_nav_vector = Vector3f(north_m, east_m, down_m);
    } else {
        dive_state.last_nav_vector.zero();
    }
    
    float distance_m = dive_state.last_nav_vector.length();
    
    gcs().send_text(MAV_SEVERITY_INFO, 
        "DIVE: target %.1fm, radius %.1fm, speed %.1fm/s",
        (double)distance_m,
        (double)dive_state.acceptance_radius_m,
        (double)dive_state.target_speed_ms);
}

bool Plane::verify_nav_dive(const AP_Mission::Mission_Command& cmd)
{
    // Check if GPS available
    bool gps_healthy = gps.status() >= AP_GPS::GPS_OK_FIX_3D;
    
    if (gps_healthy) {
        // Dive until Crash
        if (dive_state.acceptance_radius_m <= 0) {
            // No acceptance radius - just dive until we crash
            return false;
        }
        
        // Update last known GPS location
        dive_state.last_gps_loc = current_loc;
        
        // Calculate horizontal distance
        float horizontal_dist = current_loc.get_distance(dive_state.target_loc);
        
        // Get altitude error in the target's reference frame
        float alt_error_m;
        int32_t current_alt_in_target_frame;
        
        if (current_loc.get_alt_cm(dive_state.target_loc.get_alt_frame(), current_alt_in_target_frame)) {
            // Successfully converted current altitude to target's frame
            alt_error_m = fabsf((dive_state.target_loc.alt - current_alt_in_target_frame) * 0.01f);
        } else {
            // Conversion failed (shouldn't happen for ABSOLUTE/ABOVE_HOME, might for TERRAIN)
            gcs().send_text(MAV_SEVERITY_WARNING, "DIVE: Alt frame conversion failed");
            alt_error_m = 0;
        }
        
        // Check altitude acceptance first
        bool altitude_reached = alt_error_m <= dive_state.acceptance_radius_m;
        
        if (altitude_reached) {
            // Altitude is within acceptance, now check horizontal position
            // Similar to waypoint logic - check if within acceptance radius or past the point
            
            if (horizontal_dist <= dive_state.acceptance_radius_m) {
                // Within 3D acceptance sphere
                dive_state.active = false;
                gcs().send_text(MAV_SEVERITY_INFO, 
                    "DIVE complete: Range=%.2fm Alt=%.2fm", 
                    (double)horizontal_dist, 
                    (double)alt_error_m);
                return true;
            }
            
            // Check if we've passed the waypoint horizontally
            // This prevents loitering around the point at correct altitude
            if (current_loc.past_interval_finish_line(prev_WP_loc, dive_state.target_loc)) {
                dive_state.active = false;
                gcs().send_text(MAV_SEVERITY_INFO, 
                    "DIVE passed target: Range=%.2fm Alt=%.2fm",
                    (double)horizontal_dist,
                    (double)alt_error_m);
                return true;
            }
        }
    }
    
    // Safety timeout: 2 minutes max
    if (AP_HAL::millis() - dive_state.start_time_ms > 120000) {
        dive_state.active = false;
        gcs().send_text(MAV_SEVERITY_WARNING, "DIVE timeout");
        return true;
    }
    
    return false; // Still diving
}
```

---

#### File 5: mode_auto.cpp

**File:** `ArduPlane/mode_auto.cpp`

**Change:** In function `ModeAuto::update()`, find the main if condition for check which mission point type is called and add this check **inside** it:

```cpp
    } else if (nav_cmd_id == MAV_CMD_NAV_DIVE || plane.dive_state.active) {
        // DIVE command - custom 3D navigation
        plane.update_dive_navigation();
        plane.calc_throttle();
```

The structure should look like:

```cpp
void ModeAuto::update()
{
    // ... existing code ...
    
    if (some_condition) {
        // ... existing code ...
    } else if (nav_cmd_id == MAV_CMD_NAV_DIVE || plane.dive_state.active) {
        // DIVE command - custom 3D navigation
        plane.update_dive_navigation();
        plane.calc_throttle();
    } else {
        plane.calc_nav_roll();
        plane.calc_nav_pitch();
        plane.calc_throttle();
    }
}
```

---

#### File 6: navigation.cpp

**File:** `ArduPlane/navigation.cpp`

**Change:** At the **end of the file**, add this function:

```cpp
/*
  update_dive_navigation - aim directly at 3D target point
  Roll is LIMITED by ROLL_LIMIT_DEG, pitch is UNLIMITED.

  Crash mode (acceptance_radius_m == 0):
    Once the plane reaches or passes the target point, both the heading
    and the pitch are frozen at the most aggressive values reached.
    The nav vector is no longer recalculated — the plane holds its last
    committed dive direction until impact.
*/
void Plane::update_dive_navigation()
{
    // Check GPS health
    bool gps_healthy = gps.status() >= AP_GPS::GPS_OK_FIX_3D;

    Vector3f nav_vector_ned; // Navigation vector in NED frame

    // =========================================================
    // Crash mode vector lock
    // In crash mode, once we have passed (or are at) the target,
    // stop recalculating the nav vector entirely — hold the last
    // committed direction so heading and pitch never reverse.
    // dive_state.vector_locked is set true the first time the plane
    // passes the target horizontal finish line.
    // =========================================================
    bool lock_vector = (dive_state.acceptance_radius_m <= 0 && dive_state.vector_locked);

    if (lock_vector) {
        // Frozen — reuse last known vector, do not touch GPS or recalculate
        nav_vector_ned = dive_state.last_nav_vector;

    } else if (gps_healthy) {
        // GPS available - calculate fresh 3D vector to target

        int32_t current_alt_cm = current_loc.alt;
        int32_t target_alt_cm  = dive_state.target_loc.alt;

        if (dive_state.target_loc.relative_alt && !current_loc.relative_alt) {
            target_alt_cm += home.alt;
        } else if (!dive_state.target_loc.relative_alt && current_loc.relative_alt) {
            current_alt_cm += home.alt;
        }

        float north_m = (dive_state.target_loc.lat - current_loc.lat) * LATLON_TO_CM * 0.01f;
        float east_m  = (dive_state.target_loc.lng - current_loc.lng) * LATLON_TO_CM * cosf(radians(current_loc.lat * 1.0e-7f)) * 0.01f;
        float down_m  = (current_alt_cm - target_alt_cm) * 0.01f; // NED: positive = down

        nav_vector_ned = Vector3f(north_m, east_m, down_m);

        // In crash mode, check if we have passed the target horizontally.
        // Once past it, lock the vector so heading/pitch never reverse.
        if (dive_state.acceptance_radius_m <= 0) {
            bool passed_target = current_loc.past_interval_finish_line(dive_state.last_gps_loc, dive_state.target_loc);
            float horiz_dist = sqrtf(north_m * north_m + east_m * east_m);
            bool within_range = horiz_dist < 5.0f; // within 5m counts as "at target"

            if (passed_target || within_range) {
                dive_state.vector_locked = true;
                // Keep last_nav_vector at the pre-lock value (set just below)
                gcs().send_text(MAV_SEVERITY_INFO, "DIVE: vector locked - committing dive");
            }
        }

        // Store for GPS loss and vector-lock scenarios
        dive_state.last_nav_vector = nav_vector_ned;
        dive_state.last_gps_loc    = current_loc;

    } else {
        // GPS lost - maintain last known dive vector
        nav_vector_ned = dive_state.last_nav_vector;
        gcs().send_text(MAV_SEVERITY_WARNING, "DIVE: GPS LOST - holding vector");
    }

    // Horizontal distance and bearing
    float horizontal_dist_m  = sqrtf(nav_vector_ned.x * nav_vector_ned.x + nav_vector_ned.y * nav_vector_ned.y);
    float target_bearing_rad = atan2f(nav_vector_ned.y, nav_vector_ned.x);
    float target_bearing_deg = degrees(target_bearing_rad);

    // Required pitch angle (negative = nose down)
    float target_pitch_deg = -degrees(atan2f(nav_vector_ned.z, horizontal_dist_m));
    float target_pitch_diff = target_pitch_deg - ahrs.get_pitch_deg();
    if ((fabsf(target_pitch_diff) < 20.0f) && fabsf(target_pitch_deg) < 70.0f) {
        target_pitch_deg += (target_pitch_diff * 0.5f); // add some smoothing to pitch commands, to avoid oscillations when close to target
    }

    // Calculate heading error and roll demand
    float current_heading_deg = degrees(ahrs.get_yaw());
    float heading_error_deg   = wrap_180(target_bearing_deg - current_heading_deg);
    float target_roll_deg     = heading_error_deg * 3.0f;

    // Apply ROLL limit (pitch is unlimited)
    float max_roll_deg = aparm.roll_limit;
    target_roll_deg = constrain_float(target_roll_deg, -max_roll_deg, max_roll_deg);

    nav_roll_cd = (int32_t)(target_roll_deg * 100.0f); // LIMITED

    // =========================================================
    // Pitch assignment: ratchet in crash mode, free in normal mode
    // =========================================================
    if ((dive_state.acceptance_radius_m <= 0) && dive_state.vector_locked) {
        // Crash mode: only allow pitch to go more negative — never recover upward.
        // This handles both the pre-lock phase (vector still updating) and
        // the post-lock phase (vector frozen) in one unified ratchet.
        nav_pitch_cd = -9000;
        // nav_pitch_cd stays at its most-negative value otherwise
    } else {
        // Normal mode: recalculate freely each cycle
        nav_pitch_cd = (int32_t)(target_pitch_deg * 100.0f);
    }
    // =========================================================

    // Throttle / airspeed
    if (dive_state.target_speed_ms > 0) {
        target_airspeed_cm = (int32_t)(dive_state.target_speed_ms * 100.0f);
    } else {
        target_airspeed_cm = aparm.airspeed_max * 100;
    }

    // Log every second
    static uint32_t last_log_ms = 0;
    uint32_t now = AP_HAL::millis();
    if (now - last_log_ms > 1000) {
        float total_dist_m = nav_vector_ned.length();
        float alt_error_m  = fabsf(nav_vector_ned.z);

        gcs().send_text(MAV_SEVERITY_INFO,
            "DIVE: Dist=%.0fm Alt=%.0fm Req=%.0f Apy=%.0f Lock=%d",
            (double)total_dist_m,
            (double)alt_error_m,
            (double)(nav_pitch_cd / 100.0f),
            (double)ahrs.get_pitch_deg(),
            (int)dive_state.vector_locked);
        last_log_ms = now;
    }
}
```

---

#### File 7: Attitude.cpp
 
**File:** `ArduPlane/Attitude.cpp`
 
**Change:** Inside the function `Plane::stabilize_pitch_get_pitch_out()`, add the following block **at the very beginning of the function body**, before any existing logic:
 
```cpp
float Plane::stabilize_pitch_get_pitch_out()
{
    // ========================================================================
    // DIVE COMMAND: Bypass all pitch controller limits and compensations
    // ========================================================================
    uint16_t nav_cmd_id = plane.mission.get_current_nav_cmd().id;
    if (nav_cmd_id == MAV_CMD_NAV_DIVE) {
        // Use raw nav_pitch_cd without trim or throttle compensation
        int32_t demanded_pitch = nav_pitch_cd;
        float result = pitchController.get_servo_out(demanded_pitch - ahrs.pitch_sensor, 
                                                     speed_scaler, 
                                                     false,   // disable_integrator
                                                     true); // ground_mode
        return result;
    }
    // ========================================================================
    // END DIVE BLOCK — fall through to normal pitch stabilization below
    // ========================================================================
 
    // ... existing stabilize_pitch_get_pitch_out() code continues unchanged ...
```
 
---
 
#### File 8: system.cpp

**File:** `ArduPlane/system.cpp`

**Change:** In function `init_ardupilot()`, add this initialization (near the beginning or end of the function):

```cpp
    // Initialize dive state
    dive_state = {};
    dive_state.acceptance_radius_m = 0.0f;
    dive_state.vector_locked = false;
```

---

#### Rebuild Everything

```bash
./waf clean
./waf configure --board sitl
./waf plane
```

---

## Testing

### Test in SITL

```bash
# Start SITL
Tools/autotest/sim_vehicle.py -v ArduPlane -f plane --no-rebuild
```

### Mission Planner

1. Open Mission Planner.
2. Ctrl + F, choose `Manage Command List` and Click `ADD`.
3. write **42** in ID and name the command as **Dive** or any other name you prefer.
4. Set parameters name 1 **Acceptance Radius** and 2 **Speed**
5. for last 3 parameters it will be **Lat**, **Long** and **Alt** the click `Exit & Save`.
6. Go to **Flight Plan** tab
7. Right-click on map → **Add Waypoint**
8. Change command type to **DIVE** (should appear if MAVLink was rebuilt correctly)
9. Set parameters:
   - **Param1**: Acceptance radius (meters, 0 = no return and crash at -90 if ground not reached yet)
   - **Param2**: Target speed (m/s, 0 = full throttle)
   - **Lat/Lon/Alt**: Target position
10. make sure parameter `PTCH_LIM_MIN_DEG` is set to **-90** or any other safe value if you want to recover from dive
    and also make sure you set acceptance radius to any positive value greater than zero.

---

**Happy Crashing! 🚀💥🔥**
