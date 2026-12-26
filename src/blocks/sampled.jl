"""
    ZeroOrderHold(period; size = ())

Reads its input every `period` seconds and holds that value until the next sample,
like the converter between a continuous signal and a digital controller.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct ZeroOrderHold{N} <: AbstractBlock
    rate::Periodic
    size::Dims{N}

    function ZeroOrderHold(period::Real; size::Dims{N} = ()) where {N}
        new{N}(Periodic(period), size)
    end
end

inports(b::ZeroOrderHold) = (Port(:in; size = b.size),)
outports(b::ZeroOrderHold) = (Port(:out; size = b.size),)
sample_time(b::ZeroOrderHold) = b.rate
outputs!(y, ::ZeroOrderHold, x, z, u, t) = (copyto!(y[1], u[1]); nothing)

"""
    UnitDelay(period; x0 = 0.0)

Runs every `period` seconds and outputs the value its input had one sample earlier.
The first output is `x0`, which also sets the signal size. Inside a triggered
[`Subsystem`](@ref), use a period of 0: it then runs at each trigger.

Its output never depends immediately on its input, so it can also break an
algebraic loop.

Ports: input `in` and output `out`, both the size of `x0`.
"""
struct UnitDelay{R <: SampleTime, V} <: AbstractBlock
    rate::R
    x0::V

    function UnitDelay(period::Real; x0::Union{Real, AbstractArray{<:Real}} = 0.0)
        rate, v = periodic_or_triggered(period), parameter(x0)
        return new{typeof(rate), typeof(v)}(rate, v)
    end
end

inports(b::UnitDelay) = (Port(:in; size = size(b.x0)),)
outports(b::UnitDelay) = (Port(:out; size = size(b.x0)),)
feedthrough(::UnitDelay) = (false,)
sample_time(b::UnitDelay) = b.rate
initial_discrete(b::UnitDelay) = [v for v in vec(collect(b.x0))]

outputs!(y, ::UnitDelay, x, z, u, t) = (copyto!(y[1], z); nothing)
update!(znext, ::UnitDelay, x, z, u, t) = (copyto!(znext, u[1]); nothing)

"""
    DiscreteIntegrator(period; x0 = 0.0, method = "forward", lower = -Inf, upper = Inf, reset = "none")

Adds up its input every `period` seconds, starting from `x0`. Each sample adds the area
under the input since the last one, taking the input as its value at the last sample
(`"forward"`), at this one (`"backward"`), or the average (`"trapezoidal"`).

`lower`, `upper` and `reset` work as in [`Integrator`](@ref), checked at each sample.

Ports: input `in` and output `out`, both the size of `x0`, and the scalar input
`reset` if used.
"""
struct DiscreteIntegrator{V} <: AbstractBlock
    rate::Periodic
    x0::V
    before::Float64     # share of the period weighted by the input before, and now
    now::Float64
    method::String
    lower::Float64
    upper::Float64
    reset::Symbol

    function DiscreteIntegrator(period::Real; x0::Union{Real, AbstractArray{<:Real}} = 0.0,
            method::AbstractString = "forward", lower::Real = -Inf, upper::Real = Inf,
            reset::Union{Symbol, AbstractString} = "none")
        method in METHODS ||
            throw(ArgumentError("unknown method `$method`; use one of $(quoted_list(METHODS))"))
        rate, v = Periodic(period), parameter(x0)
        check_limits(v, lower, upper)
        T = Float64(rate.period)
        before, now = method == "forward" ? (T, 0.0) :
                      method == "backward" ? (0.0, T) : (T / 2, T / 2)
        return new{typeof(v)}(
            rate, v, before, now, method, lower, upper, check_reset(reset))
    end
end

const METHODS = ["forward", "backward", "trapezoidal"]

inports(b::DiscreteIntegrator) = (Port(:in; size = size(b.x0)), reset_ports(b)...)
outports(b::DiscreteIntegrator) = (Port(:out; size = size(b.x0)),)
feedthrough(b::DiscreteIntegrator) = (b.now != 0, map(_ -> true, reset_ports(b))...)
sample_time(b::DiscreteIntegrator) = b.rate
# State: the total so far, then whether the reset signal was positive (-1 if unknown).
main_states(b::DiscreteIntegrator) = length(b.x0)       # the last one is for the reset
function initial_discrete(b::DiscreteIntegrator)
    [vec(collect(Float64, b.x0 isa Real ? [b.x0] : b.x0)); -1.0]
end

function output_element(b::DiscreteIntegrator, z, u, k)
    positive = has_reset(b) && u[2][] > 0
    restarting = has_reset(b) && z[end] >= 0 && positive != (z[end] > 0) &&
                 resets(b, positive)
    restarting && return float(b.x0[k])
    total = b.now == 0 ? z[k] : z[k] + b.now * u[1][k]
    return clamp(total, b.lower, b.upper)
end

function outputs!(y, b::DiscreteIntegrator, x, z, u, t)
    for k in 1:length(b.x0)
        y[1][k] = output_element(b, z, u, k)
    end
    return nothing
end

function update!(znext, b::DiscreteIntegrator, x, z, u, t)
    for k in 1:length(b.x0)
        znext[k] = clamp(output_element(b, z, u, k) + b.before * u[1][k], b.lower, b.upper)
    end
    znext[end] = has_reset(b) && u[2][] > 0
    return nothing
end

"""
    DiscreteTransferFunction(num, den, period)

A sampled linear system given by the coefficients of its transfer function, highest
power of `z` first: `DiscreteTransferFunction([1], [1, -0.9], 0.1)` is `1 / (z - 0.9)`,
or `y[k] = 0.9 y[k-1] + u[k-1]`. All states start at zero. A period of 0 means at each
trigger, inside a triggered [`Subsystem`](@ref).

Ports: input `in` and output `out`, both scalars.
"""
struct DiscreteTransferFunction{F <: TransferFunction, R <: SampleTime} <: AbstractBlock
    system::F
    rate::R
end
function DiscreteTransferFunction(num, den, period::Real)
    DiscreteTransferFunction(TransferFunction(num, den), periodic_or_triggered(period))
end

"""
    DiscreteStateSpace(A, B, C, D, period; x0 = 0)

A sampled linear system in state-space form, starting from the state `x0`:

    x[k+1] = A x[k] + B u[k]
    y[k]   = C x[k] + D u[k]

The matrices follow the same rules as in [`StateSpace`](@ref). A period of 0 means at each
trigger, inside a triggered [`Subsystem`](@ref).

Ports: input `in` and output `out`. A single input or output is a scalar.
"""
struct DiscreteStateSpace{F <: StateSpace, R <: SampleTime} <: AbstractBlock
    system::F
    rate::R
end
function DiscreteStateSpace(A, B, C, D, period::Real; x0 = 0.0)
    DiscreteStateSpace(StateSpace(A, B, C, D; x0), periodic_or_triggered(period))
end

# The continuous blocks compute "rate of change = A x + B u". Here the same sum is the
# next state.
const DiscreteSystem = Union{DiscreteTransferFunction, DiscreteStateSpace}
inports(b::DiscreteSystem) = inports(b.system)
outports(b::DiscreteSystem) = outports(b.system)
feedthrough(b::DiscreteSystem) = feedthrough(b.system)
sample_time(b::DiscreteSystem) = b.rate
initial_discrete(b::DiscreteSystem) = initial_continuous(b.system)
outputs!(y, b::DiscreteSystem, x, z, u, t) = outputs!(y, b.system, z, x, u, t)
update!(znext, b::DiscreteSystem, x, z, u, t) = derivatives!(znext, b.system, z, x, u, t)

"""
    LowPassFilter(cutoff; size = ())
    LowPassFilter(cutoff, period; size = ())

Smooths a signal by removing changes faster than `cutoff`, in radians per second. It is
the first-order filter `cutoff / (s + cutoff)`, starting at zero. With a `period` it is
sampled, and gives the same response to a held input. For other filters, use a
transfer function.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct LowPassFilter{R <: SampleTime, N} <: AbstractBlock
    cutoff::Float64
    rate::R
    size::Dims{N}

    function LowPassFilter(cutoff::Real, period::Real = 0; size::Dims{N} = ()) where {N}
        isfinite(cutoff) && cutoff > 0 ||
            throw(ArgumentError("the cutoff must be positive, got $cutoff"))
        rate = iszero(period) ? Continuous() : Periodic(period)
        return new{typeof(rate), N}(cutoff, rate, size)
    end
end

inports(b::LowPassFilter) = (Port(:in; size = b.size),)
outports(b::LowPassFilter) = (Port(:out; size = b.size),)
feedthrough(::LowPassFilter) = (false,)
sample_time(b::LowPassFilter) = b.rate
initial_continuous(b::LowPassFilter{Continuous}) = zeros(prod(b.size))
initial_discrete(b::LowPassFilter{Periodic}) = zeros(prod(b.size))
outputs!(y, ::LowPassFilter{Continuous}, x, z, u, t) = (copyto!(y[1], x); nothing)
outputs!(y, ::LowPassFilter{Periodic}, x, z, u, t) = (copyto!(y[1], z); nothing)

function derivatives!(dx, b::LowPassFilter{Continuous}, x, z, u, t)
    for k in eachindex(x)
        dx[k] = b.cutoff * (u[1][k] - x[k])
    end
end
function update!(znext, b::LowPassFilter{Periodic}, x, z, u, t)
    share = -expm1(-b.cutoff * Float64(b.rate.period))
    for k in eachindex(z)
        znext[k] = z[k] + share * (u[1][k] - z[k])
    end
end
