# The Earth around an aircraft. The atmosphere comes from the package ISAtmosphere.

const GRAVITIES = ["wgs84", "inverse_square"]

"""
    Gravity(model = "wgs84")

The acceleration of gravity, in m/s², downwards.

- `"wgs84"` is the normal gravity of the WGS 84 ellipsoid. It depends on `altitude` in metres and `latitude` in
  radians, and includes the effect of the Earth's rotation. It is meant for altitudes up to about 20 km.
- `"inverse_square"` is 9.80665 at sea level and falls with the distance from the centre of a round Earth. It
  needs only `altitude`.

For a constant, use a [`Constant`](@ref).

Ports: inputs `altitude` and, for `"wgs84"`, `latitude`; output `g`.
"""
struct Gravity <: AbstractBlock
    model::Symbol
    function Gravity(model::AbstractString = "wgs84")
        model in GRAVITIES ||
            throw(ArgumentError("unknown model `$model`; use one of $(quoted_list(GRAVITIES))"))
        return new(Symbol(model))
    end
end
function inports(block::Gravity)
    block.model === :wgs84 ? (Port(:altitude; unit = "m"), Port(:latitude; unit = "rad")) :
    (Port(:altitude; unit = "m"),)
end
outports(::Gravity) = (Port(:g; unit = "m/s^2"),)

const EARTH_RADIUS_m = 6_356_766.0      # of the round Earth in standard atmospheres

# NIMA TR8350.2, World Geodetic System 1984, equations 4-1 and 4-3.
function normal_gravity(altitude_m, latitude_rad)
    equatorRadius_m, flattening, rotationRatio = 6_378_137.0, 1 / 298.257223563,
    0.00344978650684
    sineSquared = sin(latitude_rad)^2
    surface_mps2 = 9.7803253359 * (1 + 0.00193185265241sineSquared) /
              sqrt(1 - 0.00669437999013sineSquared)
    return surface_mps2 * (1 -
            2 / equatorRadius_m *
            (1 + flattening + rotationRatio - 2flattening * sineSquared) * altitude_m +
            3 * (altitude_m / equatorRadius_m)^2)
end

function outputs!(y, block::Gravity, x, z, u, t)
    y[1][] = block.model === :wgs84 ? normal_gravity(u[1][], u[2][]) :
             9.80665 * (EARTH_RADIUS_m / (EARTH_RADIUS_m + u[1][]))^2
    return nothing
end

"""
    Atmosphere(; temperature_offset = 0.0)

The International Standard Atmosphere, up to an altitude of 20 km. `altitude` is in metres above sea level, and
can be a little below 0. `temperature_offset` is added to the temperature at every altitude, for a hotter
or colder day: 15 for ISA + 15 °C. The pressure stays that of the standard atmosphere.

The numbers come from the package ISAtmosphere, by R. J. Verbeek.

Ports: input `altitude`; outputs `density` (kg/m³), `pressure` (Pa), `temperature` (K) and
`speed_of_sound` (m/s).
"""
struct Atmosphere <: AbstractBlock
    temperature_offset::Float64
end
Atmosphere(; temperature_offset::Real = 0.0) = Atmosphere(temperature_offset)
inports(::Atmosphere) = (Port(:altitude; unit = "m"),)
function outports(::Atmosphere)
    (Port(:density; unit = "kg/m^3"), Port(:pressure; unit = "Pa"),
        Port(:temperature; unit = "K"), Port(:speed_of_sound; unit = "m/s"))
end
function outputs!(y, block::Atmosphere, x, z, u, t)
    altitude_m = float(u[1][])
    pressure_pa = ISAtmosphere.p_Pa(altitude_m, block.temperature_offset)
    temperature_k = ISAtmosphere.T_K(altitude_m, block.temperature_offset)
    y[1][] = ISAtmosphere.ρ_kg_m³(pressure_pa, temperature_k)
    y[2][], y[3][], y[4][] = pressure_pa, temperature_k, ISAtmosphere.a_m_s(temperature_k)
    return nothing
end

# The temperature stops falling at the tropopause.
condition_count(::Atmosphere) = 1
function conditions!(on, ::Atmosphere, x, z, u, t)
    (on[1] = u[1][] > ISAtmosphere.Hp_trop_m; nothing)
end
