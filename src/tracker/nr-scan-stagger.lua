-- nr-scan-stagger.lua -- staggered radar power-up
--
-- Raises eight radar enables one tick apart. A radar starts its scan cycle
-- when enabled, so this spreads the scan phases across the refresh cycle
-- instead of having every radar sample the target on the same tick.
-- Bool input 1 is master power; bool outputs 1..8 are the enables, one per
-- rig position. Wiring order does not matter, only that the phases differ.

ticks = 0

function onTick()
    power = input.getBool(1)

    if power then
        if ticks < 12 then ticks = ticks + 1 end
    else
        ticks = 0
    end

    for i = 1, 8 do output.setBool(i, power and ticks > i - 1) end
end
