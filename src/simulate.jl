"""
    SimulationResult

Signals recorded by [`simulate`](@ref). `result.time` holds the times and
`result["block.port"]` the values: a vector for a scalar signal, otherwise an
array whose first dimension is time.

Where a signal jumps, the time appears twice, with the values before and after.
"""
struct SimulationResult
    time::Vector{Float64}
    values::Matrix{Float64}         # signal storage × time
    slots::Dict{String,SignalSlot}
end

Base.keys(r::SimulationResult) = sort!(collect(keys(r.slots)))
Base.show(io::IO, r::SimulationResult) = print(io, "SimulationResult with ",
    length(r.time), " time points from ", first(r.time), " to ", last(r.time), " s")

function Base.getindex(r::SimulationResult, name::AbstractString)
    haskey(r.slots, name) || throw(ArgumentError(
        "no signal named `$name`; the result has $(quoted_list(keys(r)))"))
    slot = r.slots[name]
    return reshape(permutedims(r.values[slot.range, :]), length(r.time), slot.size...)
end

"""
    simulate(model; stop, start = 0.0, reltol = 1e-6, abstol = 1e-8,
             maxstep = (stop - start) / 50)

Simulate `model` from `start` to `stop` seconds and return a
[`SimulationResult`](@ref) holding every signal at every solver step.

The step size adapts to meet the relative and absolute error tolerances, and
never exceeds `maxstep`. Reduce `maxstep` for smoother plots, or if the solver
could step over a brief change. The model itself is not modified.

`after_step` is a function called after every solver step. It can stop the run
early by throwing an exception.
"""
function simulate(m::Model; stop::Real, start::Real = 0.0, reltol::Real = 1e-6,
        abstol::Real = 1e-8, maxstep::Real = (stop - start) / 50, after_step = () -> nothing)
    isfinite(start) && isfinite(stop) && start < stop || throw(ArgumentError(
        "`stop` must be later than `start`, and both finite; got $start and $stop"))
    maxstep > 0 || throw(ArgumentError("`maxstep` must be positive, got $maxstep"))

    c = compile(m)
    t0, t1 = Float64(start), Float64(stop)
    # The run is split into segments at the times where a signal may jump.
    jumps = filter(t -> t0 < t <= t1, c.switch_times)
    ends = union(jumps, t1)

    # Within a segment, blocks never see its end time, only the instant before.
    # Otherwise the solver would use values from after the jump too early.
    limit = Ref(prevfloat(first(ends)))
    rhs!(dx, x, p, t) = evaluate_derivatives!(dx, c, x, min(t, limit[]))

    # The solver needs at least one state, so a model without any gets a dummy.
    has_states = !isempty(c.x)
    x0 = has_states ? copy(c.x) : [0.0]
    solver_rhs! = has_states ? rhs! : (dx, x, p, t) -> (fill!(dx, 0); nothing)
    solver = init(ODEProblem(solver_rhs!, x0, (t0, t1)), Tsit5(); reltol, abstol,
        dtmax = Float64(maxstep), tstops = ends, maxiters = typemax(Int),
        save_everystep = false, save_start = false, save_end = false, dense = false)

    time, values = Float64[], Float64[]
    function record(t, seen_by_blocks = t)
        evaluate_outputs!(c, has_states ? solver.u : c.x, seen_by_blocks)
        push!(time, t)
        append!(values, c.signals)
    end

    record(t0)
    for (k, segment_end) in enumerate(ends)
        limit[] = prevfloat(segment_end)
        while solver.t < segment_end
            step!(solver)
            status = check_error(solver)
            status in (ReturnCode.Default, ReturnCode.Success) && all(isfinite, solver.u) ||
                error("simulation failed at t = $(solver.t) s ($status). A signal may be " *
                    "growing without limit, or changing too fast for the tolerances")
            record(solver.t, min(solver.t, limit[]))
            after_step()
        end
        segment_end in jumps && record(segment_end)
        # The derivative the solver saved belongs to the old segment.
        k < length(ends) && derivative_discontinuity!(solver, true)
    end
    return SimulationResult(time, reshape(values, length(c.signals), :), c.slots)
end
