RADAR = 1                 -- rig position 1..8: the only per-copy edit

-- nr-radar-fe.lua -- per-radar-pair front end
--
-- One instance per stacked radar pair (8 copies, 16 radars). Each copy reads
-- radar A on the main row and radar B, the identical block 1 m above it.
-- Converts each radar's polar contacts to world coordinates, merges
-- detections of the same object, and picks one contact per radar. The two
-- picks are averaged when they agree within the game's own noise (3-dof
-- chi-square gate at the 0.1% point); otherwise A is forwarded alone, since
-- the gate cannot tell which radar is right. B is never forwarded alone.
--
-- The radar block reports contacts as distance / azimuth / elevation in the
-- radar's own frame. The radars are mounted rolled 90 degrees, so the
-- block's azimuth channel sweeps the vehicle's vertical axis and its
-- elevation channel the horizontal one; RIG_SIDE carries the per-position
-- horizontal sign. Radars must be in static scan mode with gimbal input 0.
--
-- Epochs as wired: A arrives one tick before the mount pose, B on the same
-- tick as the pose. A therefore converts with the pose advanced one tick by
-- its own last step; B converts with the raw pose. A stale pose would put
-- the contact in the wrong place (mount rate x range x 1 tick of cross-range
-- error while the mount slews), which no downstream filter can remove.
--
-- NUMBER INPUTS: 1-12 radar A slots 1-3, i*4-3 .. i*4 = distance /
-- azimuth / elevation / time-since-detected; 13-24 radar B slots 1-4 as
-- triples 10+3j .. 12+3j = distance / azimuth / elevation; 25/27/26 mount
-- position (raw physics-sensor order), 28-30 mount pitch / roll / heading
-- (turns).
-- BOOL INPUTS: 1-3 radar A contact detected per slot. A B slot is live when
-- its distance is at least MIN_RANGE.
-- OUTPUTS: numbers 1-3 world contact position; bool 1 contact valid,
-- bool 2 fresh scan this tick (from A), bool 3 contact is the A/B average.

getN = input.getNumber
getB = input.getBool
setN = output.setNumber
setB = output.setBool
m = math
sine = m.sin
cosine = m.cos
TAU = m.pi * 2

BLOCK      = 0.25         -- m per block
RIG_X      = { -3, -2, 2, 3, -5, -4, 4, 5 }   -- radar offsets on the rig, blocks
RIG_Z      = -1
RIG_Z_B    = 3            -- upper row (B): 4 blocks above A
RIG_SIDE   = { -1, -1, 1, 1, -1, -1, 1, 1 }   -- horizontal-axis sign per position
MIN_RANGE  = 20           -- m: ignore returns off the rig itself
PICK_JUMP  = 60           -- m: max tick-to-tick jump before re-picking

SAME_OBJ   = 30           -- m: contacts closer than this are the same object
PAIR_GATE  = 16.27        -- 3-dof chi-square, 0.1% point
slX, slY, slZ = {}, {}, {}
ceX, ceY, ceZ = {}, {}, {}
pvX, pvY, pvZ, havePrev = {}, {}, {}, {}   -- last pick per radar: 1 = A, 2 = B

function configure()
    SIDE = RIG_SIDE[RADAR]
    OFF_X, OFF_Y, OFF_Z = RIG_X[RADAR] * BLOCK, 0, RIG_Z * BLOCK
    OFF_Z_B = RIG_Z_B * BLOCK
end
configure()

function axesFromYPR(yaw, pitch, roll)
    cy, sy = cosine(yaw), sine(yaw)
    cp, sp = cosine(pitch), sine(pitch)
    cr, sr = cosine(roll), sine(roll)
    axR = { cy * cr + sy * sp * sr, -sy * cr + cy * sp * sr, -cp * sr }
    axF = { sy * cp, cy * cp, sp }
    axU = { cy * sr - sy * cr * sp, -sy * sr - cy * cr * sp, cr * cp }
end

-- angle step in turns, wrapped into -0.5..0.5
function wrapTurn(t) return t - m.floor(t + 0.5) end

function toWorldX(lr, lf, lu) return lr * axR[1] + lf * axF[1] + lu * axU[1] end
function toWorldY(lr, lf, lu) return lr * axR[2] + lf * axF[2] + lu * axU[2] end
function toWorldZ(lr, lf, lu) return lr * axR[3] + lf * axF[3] + lu * axU[3] end

-- radar block world position; A and B differ only in height
function placeRadar(offZ)
    radarX = mountX + toWorldX(OFF_X, OFF_Y, offZ)
    radarY = mountY + toWorldY(OFF_X, OFF_Y, offZ)
    radarZ = mountZ + toWorldZ(OFF_X, OFF_Y, offZ)
end

-- polar contact to world point; the rolled mount swaps the channels
function addSlot(dist, azCh, elCh)
    vert  = azCh * TAU
    horiz = elCh * SIDE * TAU
    cv = cosine(vert)
    lr = dist * cv * sine(horiz)
    lf = dist * cv * cosine(horiz)
    lu = dist * sine(vert)
    nsl = nsl + 1
    slX[nsl] = radarX + toWorldX(lr, lf, lu)
    slY[nsl] = radarY + toWorldY(lr, lf, lu)
    slZ[nsl] = radarZ + toWorldZ(lr, lf, lu)
end

-- merge contacts within SAME_OBJ of each other, then pick for radar p:
-- prefer the strongest cluster unless it jumped away from last tick's pick
-- while another did not (the decoy signature). Leaves best > 0 and the pick
-- in bx, by, bz when the radar has a contact.
function pick(p)
    best, bestD, alt = 0, 1e18, 0
    for j = 1, nsl do
        sx, sy, sz, sn = slX[j], slY[j], slZ[j], 1
        for k = 1, nsl do
            if k ~= j and (slX[k] - slX[j]) ^ 2 + (slY[k] - slY[j]) ^ 2
                        + (slZ[k] - slZ[j]) ^ 2 <= SAME_OBJ ^ 2 then
                sx, sy, sz, sn = sx + slX[k], sy + slY[k], sz + slZ[k], sn + 1
            end
        end
        ceX[j], ceY[j], ceZ[j] = sx / sn, sy / sn, sz / sn

        if alt == 0 then alt, aX, aY, aZ = j, ceX[j], ceY[j], ceZ[j] end

        d = havePrev[p] and ((ceX[j] - pvX[p]) ^ 2 + (ceY[j] - pvY[p]) ^ 2 + (ceZ[j] - pvZ[p]) ^ 2) or 0
        if d < bestD then best, bestD, bx, by, bz = j, d, ceX[j], ceY[j], ceZ[j] end
    end

    if not havePrev[p] or (aX - pvX[p]) ^ 2 + (aY - pvY[p]) ^ 2 + (aZ - pvZ[p]) ^ 2 <= PICK_JUMP ^ 2
       or best == 0 or bestD > PICK_JUMP ^ 2 then
        best, bx, by, bz = alt, aX, aY, aZ
    end

    havePrev[p] = best > 0
    if best > 0 then pvX[p], pvY[p], pvZ[p] = bx, by, bz end
end

function onTick()
    mountX, mountY, mountZ = getN(25), getN(27), getN(26)

    -- the pose is one tick older than radar A: advance it by its own last step
    rawPitch, rawRoll, rawHdg = getN(28), getN(29), getN(30)
    if not havePose then prevPitch, prevRoll, prevHdg, havePose = rawPitch, rawRoll, rawHdg, true end
    mountPitch = rawPitch + wrapTurn(rawPitch - prevPitch)
    mountRoll  = rawRoll  + wrapTurn(rawRoll  - prevRoll)
    mountHdg   = rawHdg   + wrapTurn(rawHdg   - prevHdg)
    prevPitch, prevRoll, prevHdg = rawPitch, rawRoll, rawHdg

    -- radar A: slots 1-3, advanced pose
    axesFromYPR(-mountHdg * TAU, mountPitch * TAU, mountRoll * TAU)
    placeRadar(OFF_Z)
    nsl = 0
    for i = 1, 3 do
        dist = getN(i * 4 - 3)
        if getB(i) and dist >= MIN_RANGE then
            addSlot(dist, getN(i * 4 - 2), getN(i * 4 - 1))
            -- one physical scan refreshes the whole block; gated on a live
            -- contact because an empty slot reads age 0 every tick
            if nsl == 1 then fresh = getN(i * 4) < 0.5 end
        end
    end
    pick(1)
    haveA, fx, fy, fz = best > 0, bx, by, bz

    -- radar B: triples on 13-24, raw pose
    axesFromYPR(-rawHdg * TAU, rawPitch * TAU, rawRoll * TAU)
    placeRadar(OFF_Z_B)
    nsl = 0
    for j = 1, 4 do
        dist = getN(10 + 3 * j)
        if dist >= MIN_RANGE then addSlot(dist, getN(11 + 3 * j), getN(12 + 3 * j)) end
    end
    pick(2)

    -- pair gate: A-B difference against two looks of game noise, radial and
    -- tangential about the pair's mean bearing (range U[+-1%], angle
    -- U[+-0.001 turns])
    both = false
    if haveA and best > 0 then
        px, py, pz = (fx + bx) / 2 - mountX, (fy + by) / 2 - mountY, (fz + bz) / 2 - mountZ
        rr = m.sqrt(px * px + py * py + pz * pz)
        dx, dy, dz = fx - bx, fy - by, fz - bz
        radial = (dx * px + dy * py + dz * pz) / m.max(rr, 1)
        chi = radial ^ 2 / (2 * (0.01 * rr) ^ 2 / 3)
            + m.max(0, dx * dx + dy * dy + dz * dz - radial ^ 2) / (2 * (0.001 * TAU * rr) ^ 2 / 3)
        if chi <= PAIR_GATE then
            fx, fy, fz, both = (fx + bx) / 2, (fy + by) / 2, (fz + bz) / 2, true
        end
    end

    if haveA then
        setN(1, fx); setN(2, fy); setN(3, fz)
        setB(1, true)
    else

        setN(1, 0); setN(2, 0); setN(3, 0)
        setB(1, false)
    end

    setB(2, fresh)
    setB(3, both)

end
