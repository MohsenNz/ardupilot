-- auto_alt_nudge_bench_safe.lua
-- ALT_OFS sent every loop (Parvaz Agro OFS tile): silence means no script.
-- ArduCopter 4.6.x
--
-- Flight behavior:
--   AUTO + armed + flying + supported navigation command:
--     throttle controls the RATE of change of an upward altitude offset.
--
-- Bench-test behavior:
--   AUTO + disarmed:
--     the same offset logic runs so RC input, accumulation and messages
--     can be tested without arming the vehicle.
--
-- IMPORTANT SAFETY FEATURE:
--   Any bench-test offset is cleared whenever the arming state changes.
--   Therefore a disarmed test offset is not carried into an armed flight.
--
-- Throttle above center : increase upward offset
-- Throttle centered     : hold accumulated offset
-- Throttle below center : reduce offset toward zero
--
-- The offset never becomes negative, so this script does not command
-- flight below the mission-programmed altitude.

local MODE_AUTO = 3

local UPDATE_MS = 100
local INACTIVE_UPDATE_MS = 500
local REPORT_MS = 1000

-- Set false after bench testing if disarmed operation is no longer wanted.
local ALLOW_DISARMED_BENCH_TEST = true

-- Safety: never carry a bench offset through an arm/disarm transition.
local CLEAR_OFFSET_ON_ARM_STATE_CHANGE = true

-- Tune after SITL/bench testing.
local MAX_UP_OFFSET_M = 5.0
local MAX_CLIMB_RATE_MPS = 1.0
local MAX_RETURN_RATE_MPS = 0.7
local STICK_DEADBAND_US = 80

-- AUTO navigation commands allowed during real flight.
local MAV_CMD_NAV_WAYPOINT = 16
local MAV_CMD_NAV_LOITER_UNLIM = 17
local MAV_CMD_NAV_LOITER_TURNS = 18
local MAV_CMD_NAV_LOITER_TIME = 19
local MAV_CMD_NAV_SPLINE_WAYPOINT = 82

local MAV_SEVERITY = {
    EMERGENCY = 0,
    ALERT = 1,
    CRITICAL = 2,
    ERROR = 3,
    WARNING = 4,
    NOTICE = 5,
    INFO = 6,
    DEBUG = 7
}

local throttle_ch = math.floor(param:get("RCMAP_THROTTLE") or 3)

-- Hardcoded throttle PWM calibration for altitude nudge.
-- RCx_MIN, RCx_TRIM and RCx_MAX parameters are intentionally ignored.
local rc_min = 1000
local rc_mid = 1500
local rc_max = 2000
local rc_reversed = false

local zero_vec = Vector3f()

local target_up_m = 0.0
local neutral_seen = false
local control_was_active = false
local last_rate_mps = 0.0

local last_loop_ms = millis()
local last_report_ms = millis()

local rc_loss_reported = false
local set_failure_reported = false
local was_armed = arming:is_armed()

local function constrain(value, minimum, maximum)
    if value < minimum then
        return minimum
    end

    if value > maximum then
        return maximum
    end

    return value
end

local function current_up_offset_m()
    local pos_offset_ned, _, _ = poscontrol:get_posvelaccel_offset()

    if pos_offset_ned == nil then
        return nil
    end

    -- Lua API uses NED: negative Z means upward.
    return constrain(-pos_offset_ned:z(), 0.0, MAX_UP_OFFSET_M)
end

local function set_up_offset(up_m, up_rate_mps)
    local pos_offset_ned = Vector3f()
    local vel_offset_ned = Vector3f()

    up_m = constrain(up_m, 0.0, MAX_UP_OFFSET_M)

    pos_offset_ned:x(0.0)
    pos_offset_ned:y(0.0)
    pos_offset_ned:z(-up_m)

    vel_offset_ned:x(0.0)
    vel_offset_ned:y(0.0)
    vel_offset_ned:z(-up_rate_mps)

    return poscontrol:set_posvelaccel_offset(
        pos_offset_ned,
        vel_offset_ned,
        zero_vec
    )
end

local function clear_offset()
    target_up_m = 0.0
    last_rate_mps = 0.0

    return poscontrol:set_posvelaccel_offset(
        zero_vec,
        zero_vec,
        zero_vec
    )
end

local function nav_command_allows_nudge()
    local nav_id = mission:get_current_nav_id()

    return nav_id == MAV_CMD_NAV_WAYPOINT
        or nav_id == MAV_CMD_NAV_LOITER_UNLIM
        or nav_id == MAV_CMD_NAV_LOITER_TURNS
        or nav_id == MAV_CMD_NAV_LOITER_TIME
        or nav_id == MAV_CMD_NAV_SPLINE_WAYPOINT
end

local function logical_pwm(pwm)
    if rc_reversed then
        return rc_min + rc_max - pwm
    end

    return pwm
end

local function stick_is_neutral(pwm)
    local value = logical_pwm(pwm)
    return math.abs(value - rc_mid) <= STICK_DEADBAND_US
end

-- Returns UP-positive offset rate in m/s.
local function requested_up_rate_mps(pwm)
    local value = logical_pwm(pwm)
    local upper = rc_mid + STICK_DEADBAND_US
    local lower = rc_mid - STICK_DEADBAND_US

    if value > upper then
        local span = math.max(rc_max - upper, 1)
        local normalized = constrain(
            (value - upper) / span,
            0.0,
            1.0
        )

        return normalized * MAX_CLIMB_RATE_MPS
    end

    if value < lower then
        local span = math.max(lower - rc_min, 1)
        local normalized = constrain(
            (lower - value) / span,
            0.0,
            1.0
        )

        return -normalized * MAX_RETURN_RATE_MPS
    end

    return 0.0
end

local function control_is_allowed(armed)
    if vehicle:get_mode() ~= MODE_AUTO then
        return false
    end

    -- Bench mode deliberately ignores flying state and current mission item.
    if not armed then
        return ALLOW_DISARMED_BENCH_TEST
    end

    -- Real-flight behavior remains restrictive.
    return vehicle:get_likely_flying()
        and nav_command_allows_nudge()
end

local function state_label(armed)
    if armed then
        return "FLIGHT"
    end

    return "BENCH"
end

local function reset_after_arm_state_change(armed)
    clear_offset()
    neutral_seen = false
    control_was_active = false
    rc_loss_reported = false
    set_failure_reported = false

    if armed then
        gcs:send_text(
            MAV_SEVERITY.WARNING,
            "AUTO nudge: armed; bench offset cleared"
        )
    else
        gcs:send_text(
            MAV_SEVERITY.INFO,
            "AUTO nudge: disarmed; offset cleared"
        )
    end
end

local update

-- One loop of the nudge; returns the delay before the next, in ms.
local function step()
    local now_ms = millis()
    local dt = (now_ms - last_loop_ms):tofloat() * 0.001
    last_loop_ms = now_ms

    -- Protect against a delayed callback causing a large integration jump.
    dt = constrain(dt, 0.0, 0.5)

    local armed = arming:is_armed()

    if armed ~= was_armed then
        if CLEAR_OFFSET_ON_ARM_STATE_CHANGE then
            reset_after_arm_state_change(armed)
        else
            neutral_seen = false
            control_was_active = false
        end

        was_armed = armed
    end

    if not control_is_allowed(armed) then
        if control_was_active then
            clear_offset()
            gcs:send_text(
                MAV_SEVERITY.INFO,
                "AUTO altitude nudge inactive; offset cleared"
            )
        end

        control_was_active = false
        neutral_seen = false
        rc_loss_reported = false

        return INACTIVE_UPDATE_MS
    end

    if not control_was_active then
        target_up_m = current_up_offset_m() or 0.0
        last_rate_mps = 0.0
        neutral_seen = false
        control_was_active = true

        gcs:send_text(
            MAV_SEVERITY.INFO,
            string.format(
                "AUTO nudge %s: center throttle to enable",
                state_label(armed)
            )
        )
    end

    -- Invalid RC freezes the accumulated offset.
    if not rc:has_valid_input() then
        local actual_up_m = current_up_offset_m()

        if actual_up_m ~= nil then
            target_up_m = actual_up_m
        end

        set_up_offset(target_up_m, 0.0)
        neutral_seen = false
        last_rate_mps = 0.0

        if not rc_loss_reported then
            gcs:send_text(
                MAV_SEVERITY.WARNING,
                "AUTO nudge: RC invalid; holding offset"
            )
            rc_loss_reported = true
        end

        return UPDATE_MS
    end

    local throttle_pwm = rc:get_pwm(throttle_ch)

    if throttle_pwm == nil then
        set_up_offset(target_up_m, 0.0)
        neutral_seen = false
        last_rate_mps = 0.0

        return UPDATE_MS
    end

    rc_loss_reported = false

    -- Require passing through center before accepting commands.
    if not neutral_seen then
        set_up_offset(target_up_m, 0.0)

        if stick_is_neutral(throttle_pwm) then
            neutral_seen = true

            gcs:send_text(
                MAV_SEVERITY.INFO,
                string.format(
                    "AUTO nudge %s ready",
                    state_label(armed)
                )
            )
        end

        return UPDATE_MS
    end

    local requested_rate_mps = requested_up_rate_mps(throttle_pwm)
    local actual_up_m = current_up_offset_m()

    -- On return to center, hold the offset actually reached.
    if requested_rate_mps == 0.0
        and last_rate_mps ~= 0.0
        and actual_up_m ~= nil then
        target_up_m = actual_up_m
    else
        -- Cumulative integration:
        -- offset = previous offset + rate * elapsed time
        target_up_m =
            target_up_m + requested_rate_mps * dt
    end

    target_up_m = constrain(
        target_up_m,
        0.0,
        MAX_UP_OFFSET_M
    )

    if target_up_m >= MAX_UP_OFFSET_M
        and requested_rate_mps > 0.0 then
        requested_rate_mps = 0.0
    elseif target_up_m <= 0.0
        and requested_rate_mps < 0.0 then
        requested_rate_mps = 0.0
    end

    local success = set_up_offset(
        target_up_m,
        requested_rate_mps
    )

    if not success then
        if not set_failure_reported then
            gcs:send_text(
                MAV_SEVERITY.ERROR,
                "AUTO nudge: poscontrol rejected offset"
            )
            set_failure_reported = true
        end
    else
        set_failure_reported = false
    end

    last_rate_mps = requested_rate_mps

    actual_up_m = current_up_offset_m() or target_up_m

    if (now_ms - last_report_ms):tofloat() >= REPORT_MS then
        last_report_ms = now_ms

        gcs:send_text(
            MAV_SEVERITY.INFO,
            string.format(
                "%s RC=%d OFS=%.2fm RATE=%.2fm/s",
                state_label(armed),
                throttle_pwm,
                actual_up_m,
                requested_rate_mps
            )
        )
    end

    return UPDATE_MS
end

-- ALT_OFS on every loop, active or not, so silence means no script (app: NoSensor).
-- View it as NAMED_VALUE_FLOAT in telemetry/logging tools.
update = function()
    local interval_ms = step()
    gcs:send_named_float("ALT_OFS", current_up_offset_m() or target_up_m)
    return update, interval_ms
end

gcs:send_text(
    MAV_SEVERITY.INFO,
    string.format(
        "ALT nudge loaded CH%d PWM=%d/%d/%d",
        throttle_ch,
        rc_min,
        rc_mid,
        rc_max
    )
)

return update()
