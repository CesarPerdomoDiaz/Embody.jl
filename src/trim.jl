# Finding steady operating points: docs/design/001-engine.md, section 8.

"""
    OperatingPoint

The states of a model at one moment, from [`findop`](@ref), [`trim`](@ref) or
[`operating_point`](@ref). `point["block.port"]` is the value of a signal there, and
`point["elevator"]` that of an `Inport` or `Outport`.

After `findop`, `point.converged` tells whether every requirement was met, and
`point.report` is a text that compares each with what was found.

Use it as `simulate(m; from = point, stop = 5)` or `linearise(m, inputs, outputs; at = point)`.
"""
struct OperatingPoint
    time::Float64
    states::Dict{String, NTuple{2, Vector{Float64}}}    # block => continuous and discrete
    free::Vector{String}                              # signals that `trim` chose
    offsets::Dict{String, Vector{Float64}}             # what it added to each of them
    held::Dict{String, Vector{Float64}}                # outputs of blocks that were not running
    signals::Dict{String, Union{Float64, Array{Float64}}}
    converged::Bool
    report::String
end

function Base.getindex(p::OperatingPoint, name::AbstractString)
    key = signal_key(p.signals, name)
    key === nothing && throw(ArgumentError(
        "no signal named `$name`; the operating point has $(quoted_list(sort!(collect(keys(p.signals)))))"))
    return p.signals[key]
end
Base.keys(p::OperatingPoint) = sort!(collect(keys(p.signals)))

function Base.show(io::IO, ::MIME"text/plain", p::OperatingPoint)
    title = "Operating point at $(neat(p.time)) s"
    isempty(p.report) || return print_lines(io, [title; split(p.report, '\n')])
    rows = [[name, found_value(p[name]), "found by trim"] for name in p.free]
    for name in sort!(collect(keys(p.states)))
        x, z = p.states[name]
        isempty(x) || push!(rows, [name, found_value(x), "state"])
        isempty(z) || push!(rows, [name, found_value(z), "sampled state"])
    end
    print_lines(io,
        [title; ""; table_lines(["Name", "Value", "Kind"], rows; most = most_rows(io))])
end
Base.show(io::IO, p::OperatingPoint) = print(io, "OperatingPoint(", p.time, " s)")

# A value that was found, where rounding can leave a tiny number in place of a 0.
found_value(v::Real) = 0 < abs(v) < 1e-10 ? "≈ 0" : neat(v)
found_value(v::AbstractArray) = neat([abs(x) < 1e-10 ? 0.0 : x for x in v])

rounded(v) = abs(v) < 1e-12 ? 0.0 : round(v; sigdigits = 6)
short(v::Real) = string(rounded(v))
short(v::AbstractArray) = length(v) == 1 ? short(only(v)) : string(rounded.(v))

"""
    operating_point(model; time, options...)

Simulate to `time` and return the [`OperatingPoint`](@ref) there. The options are those
of [`simulate`](@ref). To find a steady state directly, use [`findop`](@ref) or [`trim`](@ref).
"""
function operating_point(m::Model; time::Real, from = nothing, options...)
    from === nothing || from isa OperatingPoint ||
        throw(ArgumentError("`from` must be an operating point here"))
    _, c, driven = run_simulation(m; options..., from, stop = time, save = String[])
    states = Dict(name =>
                      map(v -> Vector{Float64}(v), keep_state(r.block, r.x, r.z, r.y, r.u))
    for (name, r) in zip(c.names, c.runners))
    offsets = from === nothing ? Dict{String, Vector{Float64}}() : copy(from.offsets)
    # An Inport on its own is 0, so what it had here must be added to it.
    for name in driven
        clear_offset!(offsets, c, name)
        offsets["$name.out"] = c.signals[c.slots["$name.out"].range]
    end
    return make_point(c, time, states, String[], offsets)
end

function clear_offset!(offsets, c, name)
    slot = c.slots["$name.out"]
    filter!(((other, _),) -> find_signal(c, other).range != slot.range, offsets)
end

function make_point(c, time, states, free, offsets; converged = true, report = "")
    OperatingPoint(time,
        filter(((_, (x, z)),) -> !(isempty(x) && isempty(z)), states), free, offsets,
        Dict(name => c.signals[r.range]
        for (name, r) in zip(c.names, c.runners) if !r.gate.active),
        Dict(name => (v = c.signals[slot.range];
                 slot.size == () ? only(v) : reshape(v, slot.size))
        for (name, slot) in c.slots), converged, report)
end

# Put a compiled model at an operating point, for a run or for analysis from time t.
function restore_point!(
        c::CompiledModel, p::OperatingPoint, t; saved = false, except = String[])
    for (name, r) in zip(c.names, c.runners)
        x, z = get(p.states, name, (nothing, nothing))
        x === nothing && continue
        # With `saved`, the blocks are already in the form the states were saved for.
        if saved || r.block === linear_form(r.block)
            length(x) == length(r.x) && length(z) == length(r.z) || throw(ArgumentError(
                "the operating point does not fit block `$name`; was the model changed?"))
            copyto!(r.x, x)
            copyto!(r.z, z)
        else
            restore_state!(r.x, r.z, r.block, x, z, t)
        end
    end
    for (name, r) in zip(c.names, c.runners)
        held = get(p.held, name, nothing)
        held !== nothing && length(held) == length(r.range) &&
            (c.kept[r.range] = c.signals[r.range] = held)
    end
    offsets = copy(p.offsets)
    foreach(name -> clear_offset!(offsets, c, name), except)
    for (name, offset) in offsets
        change_signal!(c, find_signal(c, name), offset; replace = false)
    end
end

# ---- Rates of change with respect to many numbers ----

"""
    jacobian(f, v, conditions)

Derivatives of the vector `f(v)`, by comparing small steps to both sides. `conditions()`
gives the conditions of the blocks after a call of `f`. If a step to one side changes
them, only the other side is used, because the step crossed a switch. If both do, the
column is zero. Returns the matrix, and the columns with a switch.
"""
function jacobian(f, v, conditions)
    f0, on = copy(f(v)), copy(conditions())
    result, switching = zeros(length(f0), length(v)), Int[]
    trial = copy(v)
    at(k, change) = (trial[k] = v[k] + change; value = copy(f(trial));
        same = conditions() == on; trial[k] = v[k]; (value, same))
    for k in eachindex(v)
        h = max(1e-5, 7e-4 * abs(v[k]))
        for attempt in 1:4
            (a, a_same), (b, b_same) = at(k, h), at(k, 2h)
            (d, d_same), (e, e_same) = at(k, -h), at(k, -2h)
            above, below = a_same && b_same, d_same && e_same
            if above && below
                result[:, k] = (8 .* (a .- d) .- (b .- e)) ./ 12h
                break
            elseif attempt < 4
                h /= 10       # there may be a switch nearby, but not here
            else
                push!(switching, k)
                above && (result[:, k] = (4 .* a .- b .- 3 .* f0) ./ 2h)
                below && (result[:, k] = (3 .* f0 .- 4 .* d .+ e) ./ 2h)
            end
        end
    end
    f(v)      # leave the model at the point itself
    return result, switching
end

# The discrete states of all sampled blocks, one after the other.
sampled_runners(c) = [r for r in c.runners if r.every > 0]
sampled_states(c) = reduce(vcat, (r.z for r in sampled_runners(c)); init = Float64[])
function set_sampled_states!(c, z)
    from = 1
    for r in sampled_runners(c)
        copyto!(r.z, 1, z, from, length(r.z))
        from += length(r.z)
    end
end
# What they would be after a sample. The states themselves do not change.
function next_sampled_states(c)
    for r in sampled_runners(c)
        r.gate.active ? update!(r.znext, r.block, r.x, r.z, r.u, r.clock[]) :
        copyto!(r.znext, r.z)
    end
    return reduce(vcat, (r.znext for r in sampled_runners(c)); init = Float64[])
end

element_names(name, n) = n == 1 ? [name] : ["$name[$k]" for k in 1:n]
function continuous_names(c)
    (
        found = [(first(parentindices(r.x)[1]), element_names(name, length(r.x)))
                 for (name, r) in zip(c.names, c.runners) if !isempty(r.x)];
        reduce(vcat, last.(sort!(found)); init = String[]))
end
function sampled_names(c)
    reduce(vcat,
        (element_names(name, length(r.z))
        for (name, r) in zip(c.names, c.runners) if r.every > 0);
        init = String[])
end

# ---- Trim ----

"""
    trim(model; free = [], targets = [], moving = [], time = 0.0, guess = nothing)

Find a steady operating point: one where no state changes, so that a run beginning there
stays there. Returns an [`OperatingPoint`](@ref).

- `free`: signals that may take any value to make this possible, normally the outputs of
  `Constant`, `Step` or top-level `Inport` blocks. Write `"throttle.out" => 0.5` to give a first guess.
- `targets`: signals and the values they must have, such as `["altitude.out" => 1000]`.
- `moving`: blocks whose states need not be steady, such as an integrator that holds the
  distance flown. For one state of several, write `"position[1]"`.
- `time`: when to read the sources, such as after a `Step`.
- `guess`: an `OperatingPoint` to search from. By default, the states the model starts
  with. A nonlinear model can have several steady points, and the search finds a nearby one.

```julia
m = load_model("aircraft.toml")
p = trim(m; free = ["elevator.out", "throttle.out"], targets = ["speed.out" => 60, "climb.out" => 0])
p["elevator.out"]                      # what it takes to fly like this
simulate(m; from = p, stop = 10)       # the free signals keep these values
```

In a run from the point, a free signal is moved by a constant amount, so a later `Step`
in it still has its effect.
"""
function trim(
        m::Model; free = [], targets = [], moving = [], time::Real = 0.0, guess = nothing)
    c = compile(m; form = linear_form)
    if guess !== nothing
        restore_point!(c, guess, time; saved = true)
    end
    set_due!(c, 0)
    evaluate_outputs!(c, copy(c.x), Float64(time))
    foreach(r -> empty!(r.changes), c.runners)

    names, slots, values = String[], SignalSlot[], Float64[]
    for entry in free
        name, first_value = entry isa Pair ? (String(entry[1]), entry[2]) :
                            (String(entry), nothing)
        slot = find_signal(c, name)
        any(s -> !isdisjoint(s.range, slot.range), slots) &&
            throw(ArgumentError("`$name` is listed as free twice"))
        push!(names, name)
        push!(slots, slot)
        append!(values, first_value === nothing ? c.signals[slot.range] :
                        fit_value(name, slot, first_value))
    end
    wanted = map(collect(targets)) do (name, value)
        slot = find_signal(c, name)
        value = fit_value(name, slot, value)
        Wanted(name, slot, value, value)
    end
    state_names, z_names = continuous_names(c), sampled_names(c)
    known = Set([c.names; state_names; z_names])
    for name in moving
        name in known ||
            throw(ArgumentError("`moving`: there is no block or state named `$name`"))
    end
    steady(name) = !(name in moving || replace(name, r"\[\d+\]$" => "") in moving)
    start = [c.x; sampled_states(c); values]
    v, problems = solve_point(c, Float64(time), collect(zip(names, slots)), wanted, start;
        steady = [steady.(state_names); steady.(z_names)])
    isempty(problems) ||
        throw(ArgumentError("no steady point was found near the start: $(join(problems, ", ")). " *
                            "Allow more signals to be `free`, list states that need not be steady in `moving`, or give a better `guess`"))
    states, offsets = finish_point(c, Float64(time), collect(zip(names, slots)), v)
    return make_point(c, Float64(time), states, names, offsets)
end

# A signal that must lie between two values, which are equal for a target.
struct Wanted
    name::String
    slot::SignalSlot
    lower::Vector{Float64}
    upper::Vector{Float64}
end
outside(v, lower, upper) = v > upper ? v - upper : v < lower ? v - lower : 0.0

# Put the numbers of a search into the model: continuous states, sampled states, then the
# value of each free signal. Returns the continuous states used, which are within limits.
function place_values!(c, time, free, v)
    nx, nz = length(c.x), length(sampled_states(c))
    x = v[1:nx]
    for r in c.runners
        isempty(r.x) || limit_state!(view(x, parentindices(r.x)[1]), r.block)
    end
    set_sampled_states!(c, view(v, (nx + 1):(nx + nz)))
    foreach(r -> empty!(r.changes), c.runners)
    from = nx + nz
    for (_, slot) in free
        change_signal!(c, slot, view(v, from .+ (1:length(slot.range))); replace = true)
        from += length(slot.range)
    end
    evaluate_derivatives!(similar(x), c, x, time)
    return x
end

"""
Search for a point from `start`, changing only the numbers that are not `fixed`, and those
only from `lower` to `upper`. Returns the numbers, and a list of what is still wrong.
"""
function solve_point(c, time, free, wanted, start; steady, fixed = falses(length(start)),
        lower = fill(-Inf, length(start)), upper = fill(Inf, length(start)))
    nx = length(c.x)
    steady_x, steady_z = findall(steady[1:nx]), findall(steady[(nx + 1):end])
    v = [fixed[k] ? start[k] : clamp(start[k], lower[k], upper[k])
         for k in eachindex(start)]
    open = findall(.!fixed .& (lower .< upper))
    function evaluate(some)
        v[open] = some
        place_values!(c, time, free, v)
        errors = [c.dx[steady_x]; (next_sampled_states(c) .- sampled_states(c))[steady_z]]
        for w in wanted, (i, lo, hi) in zip(w.slot.range, w.lower, w.upper)

            push!(errors, outside(c.signals[i], lo, hi))
        end
        return errors
    end
    found, errors, solved = search(
        evaluate, v[open], () -> current_conditions(c), lower[open], upper[open])
    v[open] = found
    return v,
    solved ? String[] :
    describe_errors(errors, continuous_names(c)[steady_x], sampled_names(c)[steady_z], wanted)
end

# Leave the model at the point. Returns its states, and what must be added to each free
# signal. That is stored rather than the value, so that the signal can still change.
function finish_point(c, time, free, v)
    x = place_values!(c, time, free, v)
    found = [c.signals[slot.range] for (_, slot) in free]
    foreach(r -> empty!(r.changes), c.runners)
    offsets = Dict{String, Vector{Float64}}()
    for ((name, slot), value) in zip(free, found)
        # Earlier ones are applied first, in case this signal depends on them.
        evaluate_outputs!(c, x, time)
        offsets[name] = value .- c.signals[slot.range]
        change_signal!(c, slot, offsets[name]; replace = false)
    end
    evaluate_derivatives!(similar(x), c, x, time)
    return Dict(name => (Vector{Float64}(r.x), copy(r.z))
    for (name, r) in zip(c.names, c.runners)),
    offsets
end

function fit_value(name, slot, value)
    value isa Union{Real, AbstractArray{<:Real}} && size(value) == slot.size &&
    all(isfinite, value) || throw(ArgumentError(
        "the value for `$name` must be a $(describe_size(slot.size)); got $value"))
    return Float64[value...]
end

struct UndefinedPoint <: Exception end

# Tried in turn, because each solves some problems that the other does not. The first is
# itself a series of methods, chosen by NonlinearSolve.
const SEARCH_METHODS = (FastShortcutBoundedPolyalg(), Dogbox())

# Make every element of `evaluate(v)` zero, with each number within its limits. The search
# is done by NonlinearSolve. Returns the numbers, the errors left, and whether they are
# small enough.
function search(evaluate, v, conditions, lower, upper)
    errors = copy(evaluate(v))
    isempty(errors) && return v, errors, true
    isempty(v) && return v, errors, maximum(abs, errors) < 1e-9
    # Solve for numbers near 1, so that units do not matter.
    scale = max.(1, abs.(v))
    f(y, _) = copy(evaluate(y .* scale))
    function slopes(y, _)
        J = first(jacobian(evaluate, y .* scale, conditions))
        all(isfinite, J) || throw(UndefinedPoint())
        return J .* scale'
    end
    problem = NonlinearLeastSquaresProblem(
        NonlinearFunction{false}(f; jac = slopes), v ./ scale;
        lb = lower ./ scale, ub = upper ./ scale)
    best, least = nothing, Inf
    for method in SEARCH_METHODS
        found = try
            clamp.(
                solve(problem, method; abstol = 1e-12, reltol = 1e-14, maxiters = 200).u .*
                scale,
                lower,
                upper)
        catch e
            e isa UndefinedPoint || rethrow()
            continue
        end
        errors = copy(evaluate(found))
        all(isfinite, errors) || continue
        # The solver's own verdict depends on units, so judge each error by how strongly it can change.
        J = first(jacobian(evaluate, found, conditions))
        all(isfinite, J) || continue
        weights = 1 ./ max.(1, vec(maximum(abs, J .* max.(1, abs.(found))'; dims = 2)))
        maximum(abs, errors .* weights) < 1e-7 && return found, errors, true
        norm(errors) < least && ((best, least) = ((found, errors, false), norm(errors)))
    end
    best === nothing && throw(ArgumentError(
        "a signal became infinite or undefined during the search; start from a better `guess`"))
    return best
end

# The largest errors, in words.
function describe_errors(errors, state_names, z_names, wanted)
    lines = [["`$name` still changes at $(short(e)) per second"
              for (name, e) in zip(state_names, errors)];
             ["`$name` still changes by $(short(e)) at each sample"
              for (name, e) in zip(z_names, errors[(length(state_names) + 1):end])]]
    from = length(lines)
    for w in wanted, k in eachindex(w.lower)

        e = errors[from += 1]
        push!(lines,
            w.lower[k] == w.upper[k] ? "`$(w.name)` misses its target by $(short(e))" :
            "`$(w.name)` is outside its limits by $(short(e))")
    end
    worst = sortperm(errors; by = abs, rev = true)
    worst = filter(k -> abs(errors[k]) > 1e-9, worst[1:min(3, end)])
    return lines[worst]
end
