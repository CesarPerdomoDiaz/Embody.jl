const OUTSIDE = ["hold", "extrapolate"]

function check_breakpoints(name, points)
    length(points) >= 2 || throw(ArgumentError("$name needs at least 2 values"))
    all(isfinite, points) && issorted(points; lt = <=) ||
        throw(ArgumentError("$name must increase from each value to the next"))
    return collect(Float64, vec(points))
end

function check_outside(outside)
    outside in OUTSIDE ? outside == "extrapolate" :
    throw(ArgumentError("outside the table, choose `hold` or `extrapolate`; got `$outside`"))
end

# The interval of `points` to use for `value`, and how far along it `value` is, from 0 to 1.
function locate(points, value, extrapolate)
    k = clamp(searchsortedlast(points, value), 1, length(points) - 1)
    fraction = (value - points[k]) / (points[k + 1] - points[k])
    return k, extrapolate ? fraction : clamp(fraction, zero(fraction), one(fraction))
end

blend(a, b, fraction) = a + (b - a) * fraction

"""
    Lookup1D(x, values; outside = "hold", size = ())

Reads a table by straight-line interpolation: `values[k]` is the output for the input
`x[k]`. The numbers in `x` must increase. Beyond the table, the output holds the end
value, or continues the last line with `outside = "extrapolate"`.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Lookup1D{N} <: AbstractBlock
    x::Vector{Float64}
    values::Vector{Float64}
    extrapolate::Bool
    size::Dims{N}

    function Lookup1D(x::AbstractArray{<:Real}, values::AbstractArray{<:Real};
            outside::AbstractString = "hold", size::Dims{N} = ()) where {N}
        points = check_breakpoints("x", x)
        length(values) == length(points) || throw(ArgumentError(
            "the table needs one value for each x; got $(length(values)) values for $(length(points))"))
        return new{N}(points, collect(Float64, vec(values)), check_outside(outside), size)
    end
end

inports(block::Lookup1D) = (Port(:in; size = block.size),)
outports(block::Lookup1D) = (Port(:out; size = block.size),)

function look_up(block::Lookup1D, value)
    k, fraction = locate(block.x, value, block.extrapolate)
    return blend(block.values[k], block.values[k + 1], fraction)
end

outputs!(y, block::Lookup1D, x, z, u, t) = (y[1] .= look_up.(Ref(block), u[1]); nothing)

"""
    Lookup2D(x, y, table; outside = "hold")

Reads a two-way table by straight-line interpolation in both directions, such as a lift
coefficient against angle of attack and Mach number. `table[i, j]` is the output for
`x[i]` and `y[j]`, so the table has a row for each `x` and a column for each `y`.

Ports: inputs `x` and `y`, and output `out`, all scalars.
"""
struct Lookup2D <: AbstractBlock
    x::Vector{Float64}
    y::Vector{Float64}
    table::Matrix{Float64}
    extrapolate::Bool

    function Lookup2D(x::AbstractArray{<:Real}, y::AbstractArray{<:Real},
            table::AbstractMatrix{<:Real};
            outside::AbstractString = "hold")
        rows, columns = check_breakpoints("x", x), check_breakpoints("y", y)
        size(table) == (length(rows), length(columns)) || throw(ArgumentError(
            "the table must have $(length(rows)) rows, one for each x, and $(length(columns)) " *
            "columns, one for each y; got a $(describe_size(size(table)))"))
        return new(rows, columns, Matrix{Float64}(table), check_outside(outside))
    end
end

inports(::Lookup2D) = (Port(:x), Port(:y))
outports(::Lookup2D) = (Port(:out),)

function outputs!(y, block::Lookup2D, x, z, u, t)
    i, across = locate(block.x, u[1][], block.extrapolate)
    j, along = locate(block.y, u[2][], block.extrapolate)
    y[1][] = blend(blend(block.table[i, j], block.table[i + 1, j], across),
        blend(block.table[i, j + 1], block.table[i + 1, j + 1], across), along)
    return nothing
end
