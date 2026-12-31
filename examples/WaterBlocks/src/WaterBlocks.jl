"""
A small example of a package that adds blocks to Embody: a water tank and a valve. The guide explains
it in docs/guide/blockPackages.md.
"""
module WaterBlocks

using Embody

export Tank, Valve

const GRAVITY_MPS2 = 9.80665

"""
    Tank(; area = 1.0, level = 1.0)

A tank with straight walls. `area` is that of the water surface [m²], and `level` the one at the start [m].

Ports: inputs `inflow` and `outflow` [m³/s], output `level` [m]. The level has no limits, so the tank
never overflows, and it can go below 0 if more is taken out than there is.
"""
struct Tank <: AbstractBlock
    area_m2::Float64
    start_m::Float64

    function Tank(area_m2, start_m)
        area_m2 > 0 || throw(ArgumentError("the area of a tank must be positive"))
        return new(area_m2, start_m)
    end
end
Tank(; area = 1.0, level = 1.0) = Tank(area, level)

Embody.inports(::Tank) = (Port(:inflow; unit = "m^3/s"), Port(:outflow; unit = "m^3/s"))
Embody.outports(::Tank) = (Port(:level; unit = "m"),)
Embody.feedthrough(::Tank) = (false, false)     # the level does not depend on the flows at once
Embody.initial_continuous(tank::Tank) = [tank.start_m]
Embody.outputs!(y, ::Tank, x, z, u, t) = (y[1][] = x[1]; nothing)
function Embody.derivatives!(dx, tank::Tank, x, z, u, t)
    dx[1] = (u[1][] - u[2][]) / tank.area_m2
    return nothing
end

"""
    Valve(; opening = 0.001)

A valve at the bottom of a tank. `opening` is the area through which the water flows [m²].

Ports: input `level` of the water above the valve [m], output `flow` [m³/s]. The flow follows Torricelli's
law, `opening * sqrt(2 * g * level)`, and is 0 without water.
"""
struct Valve <: AbstractBlock
    opening_m2::Float64
end
Valve(; opening = 0.001) = Valve(opening)

Embody.inports(::Valve) = (Port(:level; unit = "m"),)
Embody.outports(::Valve) = (Port(:flow; unit = "m^3/s"),)
function Embody.outputs!(y, valve::Valve, x, z, u, t)
    y[1][] = valve.opening_m2 * sqrt(2 * GRAVITY_MPS2 * max(u[1][], 0))
    return nothing
end

# Julia calls this whenever the package is loaded. From then on, the editor and model files know the blocks.
function __init__()
    register_block!(Tank; category = "Water", summary = "The water level in a tank",
        settings = [
            Setting(
                "area", :number, 1.0, "Area of the water surface in m²"; label = "Area"),
            Setting(
                "level", :number, 1.0, "Level at the start in m"; label = "First level")],
        build = (area, level) -> Tank(; area, level),
        values = tank -> (tank.area_m2, tank.start_m))
    register_block!(Valve; category = "Water", summary = "The flow out of a tank",
        settings = [Setting(
            "opening", :number, 0.001, "Area of the opening in m²"; label = "Opening")],
        build = opening -> Valve(; opening),
        values = valve -> (valve.opening_m2,))
    return nothing
end

end
