-- ArduCopter 4.6 - Quad X
-- Ground directional motor cut
-- BENCH TEST ONLY: remove propellers before enabling.

local POSHOLD = 16
local STICK_THRESHOLD = 0.30
local THROTTLE_MAX = -0.90
local UPDATE_MS = 10
local TIMEOUT_MS = 20

assert(param:get("FRAME_CLASS") == 1, "Quad required")
assert(param:get("FRAME_TYPE") == 1, "X frame required")

local PWM_STOP = assert(param:get("MOT_PWM_MIN"))
assert(PWM_STOP >= 800 and PWM_STOP <= 1200,
    "Invalid MOT_PWM_MIN")

local roll = assert(rc:get_channel(param:get("RCMAP_ROLL")))
local pitch = assert(rc:get_channel(param:get("RCMAP_PITCH")))
local throttle = assert(rc:get_channel(param:get("RCMAP_THROTTLE")))
local enable = assert(rc:find_channel_for_option(300),
    "Missing enable switch")

local motor = {}
for i = 1, 4 do
    motor[i] = assert(SRV_Channels:find_channel(32 + i))
end

local pairs = {
    FRONT = { 1, 3 },
    REAR  = { 2, 4 },
    RIGHT = { 1, 4 },
    LEFT  = { 2, 3 }
}

local ready = false
local last = nil

local function update()
    local safe =
        arming:is_armed()
        and rc:has_valid_input()
        and vehicle:get_mode() == POSHOLD
        and not vehicle:get_likely_flying()
        and not SRV_Channels:get_emergency_stop()
        and throttle:norm_input_ignore_trim() <= THROTTLE_MAX

    local direction = nil

    if not safe then
        ready = false
    elseif enable:get_aux_switch_pos() == 0 then
        ready = true
    elseif ready and enable:get_aux_switch_pos() == 2 then
        local r = roll:norm_input_dz()
        local p = pitch:norm_input_dz()

        if math.abs(p) >= math.abs(r) then
            if p < -STICK_THRESHOLD then
                direction = "FRONT"
            elseif p > STICK_THRESHOLD then
                direction = "REAR"
            end
        else
            if r > STICK_THRESHOLD then
                direction = "RIGHT"
            elseif r < -STICK_THRESHOLD then
                direction = "LEFT"
            end
        end
    end

    if last and last ~= direction then
        last = nil
        return update, TIMEOUT_MS + UPDATE_MS
    end

    if direction then
        for _, m in ipairs(pairs[direction]) do
            SRV_Channels:set_output_pwm_chan_timeout(
                motor[m], PWM_STOP, TIMEOUT_MS
            )
        end
        if direction ~= last then
            gcs:send_text(6, "Motor cut: " .. direction)
        end
    end

    last = direction
    return update, UPDATE_MS
end

gcs:send_text(6, "Ground Motor Cut loaded")
return update()
