-- prox-fuse.lua -- proximity fuse
--
-- Independent of the flight computer: reads the same datalink target and own
-- pose, fires bool output 1 at the predicted closest approach between target
-- and warhead. Max Detonation Distance gates the predicted miss; it is not a
-- radius-entry trigger, so a pass predicted wide does not fire and leaves the
-- missile free to re-attack.
--   1. With three relative samples: time to closest approach from a two-tick
--      central difference of relative velocity. Fire on the first tick where
--      it is due within COMP ticks (the fuse-to-warhead delay) and the miss
--      there is inside the radius.
--   2. With no usable velocity (a feed step, or nearly zero closing): current
--      distance inside the radius.
--   3. With only two samples: the segment swept since last tick passed
--      through the radius (catches a fly-through between samples).
-- Through a datalink gap the target is dead-reckoned for up to COAST_MAX
-- ticks on its last derived velocity, then the fuse holds fire.
--
-- NUMBER INPUTS: 1-3 target position (zero triple = feed dropout), 7-9 own
-- position (raw physics-sensor order), 10/12 own pitch / heading (turns),
-- 30 LAUNCHED level (>= 0.5 armed). A number rather than a bool so it rides
-- an existing composite write instead of adding a tick to the bus.
-- BOOL OUTPUT: 1 fire, latched.
-- PROPERTIES: Safety Ticks, Missile Lifetime, Fuse Tick Compensation,
-- Max Detonation Distance.

IN    = input.getNumber
ONB   = output.setBool
PROPN = property.getNumber
sqrt, max, huge = math.sqrt, math.max, math.huge
sin, cos, TAU = math.sin, math.cos, math.pi * 2

PAYLOAD_FWD = 2.25        -- m: warhead sits this far ahead of the physics sensor
FEED_AGE    = 0           -- ticks the datalink fix is advanced to own position's epoch

SAFETY_TICKS = max(0, PROPN("Safety Ticks"))
LIFE_T     = PROPN("Missile Lifetime")
LIFE_TICKS = LIFE_T > 0 and LIFE_T * 60 or huge
COMP   = max(0, PROPN("Fuse Tick Compensation")) + 0.5   -- +0.5: fire on the nearest tick
RADIUS = max(0.1, PROPN("Max Detonation Distance"))
R2 = RADIUS * RADIUS

TGT_VW    = 8             -- ticks of target-position differencing for velocity
COAST_MAX = 40            -- ticks to coast the target through a datalink gap

PRED_VMAX = 20            -- m/tick: reject implausible closing speeds in the
                          -- prediction (a feed re-lock step, not physics)

launchTk = 0
fired    = false
firedTk  = 0
relN     = 0
relX, relY, relZ = 0, 0, 0
r1X, r1Y, r1Z = 0, 0, 0
r2X, r2Y, r2Z = 0, 0, 0
tgtN = 0
tgtHX, tgtHY, tgtHZ = {}, {}, {}
for i = 1, TGT_VW + 1 do tgtHX[i], tgtHY[i], tgtHZ[i] = 0, 0, 0 end
lastTX, lastTY, lastTZ = 0, 0, 0
tvX, tvY, tvZ = 0, 0, 0
coastN = -1

function retired() end

-- squared distance from the origin to the segment a-b
function segDist2(ax, ay, az, bx, by, bz)
    dx, dy, dz = bx - ax, by - ay, bz - az
    l2 = dx * dx + dy * dy + dz * dz
    if l2 < 1e-9 then return ax * ax + ay * ay + az * az end
    s = -(ax * dx + ay * dy + az * dz) / l2
    s = s < 0 and 0 or (s > 1 and 1 or s)
    px, py, pz = ax + dx * s, ay + dy * s, az + dz * s
    return px * px + py * py + pz * pz
end

function onTick()
    if fired then
        ONB(1, true)
        firedTk = firedTk + 1
        if firedTk > 60 then onTick = retired end
        return
    end

    launchTk = IN(30) >= .5 and launchTk + 1 or 0
    if launchTk == 0 then
        relN, tgtN, coastN = 0, 0, -1
        ONB(1, false)
        return
    end

    if launchTk > LIFE_TICKS then
        ONB(1, false)
        onTick = retired
        return
    end

    tx, ty, tz = IN(1), IN(2), IN(3)
    ownX, ownY, ownZ = IN(7), IN(9), IN(8)

    if tx == 0 and ty == 0 and tz == 0 then
        -- datalink gap: coast the target on its last derived velocity
        tgtN = 0
        if coastN >= 0 and coastN < COAST_MAX then
            coastN = coastN + 1
            tx = lastTX + tvX * coastN
            ty = lastTY + tvY * coastN
            tz = lastTZ + tvZ * coastN
        else
            relN = 0
            ONB(1, false)
            return
        end
    else
        for i = 1, TGT_VW do
            tgtHX[i], tgtHY[i], tgtHZ[i] = tgtHX[i + 1], tgtHY[i + 1], tgtHZ[i + 1]
        end
        tgtHX[TGT_VW + 1], tgtHY[TGT_VW + 1], tgtHZ[TGT_VW + 1] = tx, ty, tz
        tgtN = tgtN + 1
        if tgtN > TGT_VW then
            tvX = (tx - tgtHX[1]) / TGT_VW
            tvY = (ty - tgtHY[1]) / TGT_VW
            tvZ = (tz - tgtHZ[1]) / TGT_VW
        else
            tvX, tvY, tvZ = 0, 0, 0
        end
        lastTX, lastTY, lastTZ, coastN = tx, ty, tz, 0
    end

    -- warhead position: PAYLOAD_FWD along the nose (heading negated, forward
    -- carries no roll term)
    pitchR, yawR = IN(10) * TAU, -IN(12) * TAU
    cp = cos(pitchR)
    payX = ownX + PAYLOAD_FWD * sin(yawR) * cp
    payY = ownY + PAYLOAD_FWD * cos(yawR) * cp
    payZ = ownZ + PAYLOAD_FWD * sin(pitchR)

    -- advance the fix by FEED_AGE so the relative geometry is at one epoch
    r2X, r2Y, r2Z = r1X, r1Y, r1Z
    r1X, r1Y, r1Z = relX, relY, relZ
    relX = tx + tvX * FEED_AGE - payX
    relY = ty + tvY * FEED_AGE - payY
    relZ = tz + tvZ * FEED_AGE - payZ
    relN = relN + 1

    if launchTk <= SAFETY_TICKS then
        ONB(1, false)
        return
    end

    -- fire at the predicted closest approach, not at radius entry: entry
    -- fires with the warhead a full radius out by construction
    d2 = relX * relX + relY * relY + relZ * relZ
    fire = false
    if relN >= 3 then
        vX, vY, vZ = (relX - r2X) * 0.5, (relY - r2Y) * 0.5, (relZ - r2Z) * 0.5
        a = vX * vX + vY * vY + vZ * vZ
        if a > 1e-9 and a <= PRED_VMAX * PRED_VMAX then
            tc = -(relX * vX + relY * vY + relZ * vZ) / a
            s = tc > 0 and tc or 0
            eX, eY, eZ = relX + vX * s, relY + vY * s, relZ + vZ * s
            fire = tc <= COMP and eX * eX + eY * eY + eZ * eZ <= R2
        else
            fire = d2 <= R2
        end
    elseif relN == 2 then
        fire = segDist2(r1X, r1Y, r1Z, relX, relY, relZ) <= R2
    end

    fired = fire
    ONB(1, fired)
end
