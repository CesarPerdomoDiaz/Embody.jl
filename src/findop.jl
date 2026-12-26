# Operating point specifications, as `operspec` and `findop` in MATLAB.

# One state, input or output of a specification, with a number for each of its elements.
struct SpecEntry
    kind::Symbol                    # :state, :input or :output
    name::String
    size::Dims
    value::Vector{Float64}
    known::Vector{Bool}
    steady::Vector{Bool}
    lower::Vector{Float64}
    upper::Vector{Float64}
end
function SpecEntry(kind, name, size, value)
    SpecEntry(kind, name, size, Vector{Float64}(vec([value...])), fill(false, prod(size)),
        fill(kind === :state, prod(size)), fill(-Inf, prod(size)), fill(Inf, prod(size)))
end

const VALUE_NAMES = Dict(:state => :x, :input => :u, :output => :y)
function spec_field(e::SpecEntry, name)
    kind = getfield(e, :kind)
    fields = (; VALUE_NAMES[kind] => :value, known = :known, min = :lower,
        max = :upper, (kind === :state ? (; steady = :steady) : (;))...)
    haskey(fields, name) && return getfield(e, fields[name])
    throw(ArgumentError("a$(kind === :state ? "" : "n") $kind has no `$name`; it has $(quoted_list(keys(fields)))"))
end
function Base.getproperty(e::SpecEntry, name::Symbol)
    name === :name && return getfield(e, :name)
    values, size = spec_field(e, name), getfield(e, :size)
    return size == () ? only(values) : reshape(values, size)
end
function Base.setproperty!(e::SpecEntry, name::Symbol, value)
    values, title = spec_field(e, name), getfield(e, :name)
    kind = eltype(values) === Bool ? Bool : Real
    all(v -> v isa kind, value) ||
        throw(ArgumentError("`$title`: `$name` must be $(kind === Bool ? "true or false" : "a number"); got $value"))
    any(v -> isnan(v), value) && throw(ArgumentError("`$title`: `$name` cannot be NaN"))
    value isa Union{Real, AbstractArray} &&
    (length(value) == 1 || length(value) == length(values)) || throw(ArgumentError(
        "`$title`: `$name` must be one value, or $(length(values)); got $(length(value))"))
    values .= value isa Real ? value : length(value) == 1 ? only(value) : vec(value)
    return value
end
function Base.propertynames(e::SpecEntry)
    (:name, VALUE_NAMES[getfield(e, :kind)], :known, :min, :max,
        (getfield(e, :kind) === :state ? (:steady,) : ())...)
end

# A list that takes numbers, or names as in `spec.inputs["elevator"]`.
struct SpecList <: AbstractVector{SpecEntry}
    entries::Vector{SpecEntry}
end
Base.size(l::SpecList) = size(l.entries)
Base.getindex(l::SpecList, k::Int) = l.entries[k]
Base.keys(l::SpecList, ::Type{String}) = [e.name for e in l.entries]
function Base.getindex(l::SpecList, name::AbstractString)
    k = findfirst(e -> e.name == name, l.entries)
    k === nothing &&
        throw(ArgumentError(isempty(l.entries) ? "there is no `$name`: this list is empty" :
                            "there is no `$name` here; there is $(quoted_list([e.name for e in l.entries]))"))
    return l.entries[k]
end

# Made by `operspec`.
mutable struct OperSpec
    time::Float64
    states::SpecList
    inputs::SpecList
    outputs::SpecList
end

"""
    operspec(model; time = 0.0, guess = nothing)

What [`findop`](@ref) must find: a specification to fill in, like `operspec` in MATLAB. It
lists every state, `Inport` and `Outport`.

```julia
spec = operspec(m)
spec.states["aircraft/altitude"].steady = false  # may change
spec.states["aircraft/pitch_rate"].x = 0         # x: value, or first guess
spec.states["aircraft/pitch_rate"].known = true  # must keep that value
spec.inputs["throttle"].min = 0                  # limits, also `max`
spec.inputs["elevator"].u = -0.05                # u: value, or first guess
spec.outputs["speed"].y = 60                     # y: value wanted
spec.outputs["speed"].known = true
op = findop(m, spec)
```

At first, states must be steady, nothing is `known`, and there are no limits. An output
that is not known may have any value within its limits. For a vector, each of these can be one
value for all elements, or a vector. Lists also take numbers: `spec.inputs[1]`.

`guess` is an [`OperatingPoint`](@ref) to take first guesses from. `time` is when to read
sources such as a `Step`. Use [`addoutputspec!`](@ref) to restrict other signals.
"""
function operspec(m::Model; time::Real = 0.0, guess = nothing)
    c = compile(m; form = linear_form)
    guess === nothing || restore_point!(c, guess, time; saved = true)
    set_due!(c, 0)
    evaluate_outputs!(c, copy(c.x), Float64(time))
    runners = Dict(zip(c.names, c.runners))
    states = SpecEntry[]
    for name in flatten(m)[1].names         # in the order of the model, not of execution
        value = main_values(runners[name])
        isempty(value) || push!(states, SpecEntry(
            :state, name, length(value) == 1 ? () :
                          (length(value),), value))
    end
    ports(kind, port, type) = SpecList([SpecEntry(kind, name, c.slots["$name.$port"].size,
                                            c.signals[c.slots["$name.$port"].range])
                                        for (name, b) in zip(m.names, m.blocks)
                                        if b isa type])
    return OperSpec(time, SpecList(states), ports(:input, "out", Inport), ports(:output, "in", Outport))
end

main_values(r::BlockRunner) = [r.x; r.every > 0 ? r.z[1:main_states(r.block)] : Float64[]]

"""
    addoutputspec!(spec, model, signal)

Add any signal of the model, such as `"aircraft/lift.out"`, to `spec.outputs`, so that it can
be given a value or limits. Returns the new entry.
"""
function addoutputspec!(spec::OperSpec, m::Model, signal::AbstractString)
    any(e -> e.name == signal, spec.outputs) &&
        throw(ArgumentError("`$signal` is already in the outputs"))
    c = compile(m; form = linear_form)
    slot = find_signal(c, signal)
    set_due!(c, 0)
    evaluate_outputs!(c, copy(c.x), spec.time)
    push!(spec.outputs.entries, SpecEntry(:output, String(signal), slot.size, c.signals[slot.range]))
    return last(spec.outputs)
end

function limits_text(e::SpecEntry, k)
    known, lower, upper = getfield(e, :known)[k], getfield(e, :lower)[k],
    getfield(e, :upper)[k]
    known && return "= " * neat(getfield(e, :value)[k])
    return lower == -Inf && upper == Inf ? "" :
           lower == -Inf ? "at most $(neat(upper))" :
           upper == Inf ? "at least $(neat(lower))" : "$(neat(lower)) to $(neat(upper))"
end

function labels(e::SpecEntry)
    getfield(e, :size) == () ? [e.name] :
    ["$(e.name)[$(join(Tuple(k), ", "))]"
     for k in vec(CartesianIndices(getfield(e, :size)))]
end

# What an element must meet, such as `0 to 3000, steady`.
function requirement(e::SpecEntry, k)
    state = getfield(e, :kind) !== :state ? "" :
            getfield(e, :steady)[k] ? "steady" : "may change"
    return join(filter(!isempty, [limits_text(e, k), state]), ", ")
end

function Base.show(io::IO, ::MIME"text/plain", s::OperSpec)
    lines = ["Requirements for an operating point at $(neat(s.time)) s"]
    for (title, list, value) in (("State", s.states, "x"), ("Input", s.inputs, "u"),
        ("Output", s.outputs, "y"))
        rows = [[label, neat(getfield(e, :value)[k]), requirement(e, k)]
                for e in list for (k, label) in enumerate(labels(e))]
        isempty(rows) || append!(
            lines, ["", table_lines([title, value, "Required"], rows; right = 2:2)...])
    end
    print_lines(io, lines)
end
function Base.show(io::IO, s::OperSpec)
    print(io, "OperSpec(", length(s.states), " states, ",
        length(s.inputs), " inputs, ", length(s.outputs), " outputs)")
end
function Base.show(io::IO, e::SpecEntry)
    print(io, getfield(e, :kind), " ", e.name, "(",
        join(("$k = $(getproperty(e, k))" for k in propertynames(e)[2:end]), ", "), ")")
end
Base.show(io::IO, ::MIME"text/plain", e::SpecEntry) = show(io, e)
function Base.show(io::IO, ::MIME"text/plain", l::SpecList)
    (print(io, length(l), " entries"); foreach(e -> print(io, "\n  ", e), l))
end
Base.copy(s::OperSpec) = deepcopy(s)

"""
    findop(model, spec)
    findop(model, time)

Find an [`OperatingPoint`](@ref), like `findop` in MATLAB: either one that meets a
specification from [`operspec`](@ref), or the one reached by simulating to `time`.

Show the result to see what was asked and found. If not everything can be met, you get a
warning and the closest point, with `op.converged` false. The search looks near
the first guesses, so better ones help.

```julia
op = findop(m, spec)
op["elevator"]                      # the value of an input, output or other signal
sys = linearise(m, op)
simulate(m; from = op, stop = 10)
```
"""
findop(m::Model, time::Real; options...) = operating_point(m; time, options...)

function findop(m::Model, spec::OperSpec)
    c = compile(m; form = linear_form)
    time, nx = spec.time, length(c.x)
    set_due!(c, 0)
    evaluate_outputs!(c, copy(c.x), time)

    # Where each number of the specification goes in the list that the search works on.
    start = [c.x; sampled_states(c)]
    fixed, lower, upper = falses(length(start)), fill(-Inf, length(start)),
    fill(Inf, length(start))
    steady = trues(length(start))
    places = state_places(c)
    different(name) = throw(ArgumentError("the specification does not fit `$name`; make a new one with `operspec` after changing the model"))
    issetequal([e.name for e in spec.states], keys(places)) ||
        different(first(symdiff([e.name for e in spec.states], keys(places))))
    for e in spec.states
        at = places[e.name]
        length(at) == length(getfield(e, :value)) || different(e.name)
        start[at], fixed[at], steady[at] = getfield(e, :value), getfield(e, :known),
        getfield(e, :steady)
        lower[at], upper[at] = getfield(e, :lower), getfield(e, :upper)
    end
    free = Tuple{String, SignalSlot}[]
    for e in spec.inputs
        slot = get(m.numbers, e.name, 0) > 0 && m.blocks[m.numbers[e.name]] isa Inport ?
               c.slots["$(e.name).out"] : different(e.name)
        slot.size == getfield(e, :size) || different(e.name)
        push!(free, ("$(e.name).out", slot))
        append!(start, getfield(e, :value))
        append!(fixed, getfield(e, :known))
        append!(lower, getfield(e, :lower))
        append!(upper, getfield(e, :upper))
    end
    for e in [spec.states; spec.inputs; spec.outputs], k in eachindex(getfield(e, :value))

        getfield(e, :lower)[k] <= getfield(e, :upper)[k] ||
            throw(ArgumentError("`$(e.name)`: `min` is above `max`"))
        getfield(e, :known)[k] && !isfinite(getfield(e, :value)[k]) &&
            throw(ArgumentError("`$(e.name)`: a known value must be finite"))
    end
    wanted = map(collect(spec.outputs)) do e
        slot = find_signal(c, e.name)
        slot.size == getfield(e, :size) || different(e.name)
        value, known = getfield(e, :value), getfield(e, :known)
        Wanted(e.name, slot, ifelse.(known, value, getfield(e, :lower)),
            ifelse.(known, value, getfield(e, :upper)))
    end

    v, problems = solve_point(c, time, free, wanted, start; steady, fixed, lower, upper)
    states, offsets = finish_point(c, time, free, v)
    after = next_sampled_states(c) .- sampled_states(c)
    # Far smaller than what `solve_point` accepts, so only what rounding left.
    function rate(i, value)
        change, unit = i <= nx ? (c.dx[i], "/s") : (after[i - nx], "/sample")
        iszero(change) && return "0"
        return abs(change) < 1e-8 * max(1, abs(value)) ? "≈ 0" : "$(neat(change)) $unit"
    end
    signal(e, port) = c.signals[find_signal(c, port === nothing ? e.name :
                                               "$(e.name).$port").range]
    function rows(list, port)
        [[label, found_value(signal(e, port)[k]), requirement(e, k)]
         for e in list for (k, label) in enumerate(labels(e))]
    end
    state_rows = [[label, found_value(v[place]), requirement(e, k), rate(place, v[place])]
                  for e in spec.states
                  for (k, (label, place)) in enumerate(zip(labels(e), places[e.name]))]
    lines = [isempty(problems) ? "Every requirement is met." :
             "NOT every requirement is met: $(join(problems, ", ")).";]
    for table in (
        table_lines(["State", "x", "Required", "Change"], state_rows; right = [2, 4]),
        table_lines(["Input", "u", "Required"], rows(spec.inputs, "out"); right = 2:2),
        table_lines(["Output", "y", "Required"], rows(spec.outputs, nothing); right = 2:2))
        isempty(table) || append!(lines, ["", table...])
    end
    isempty(problems) ||
        @warn "findop could not meet every requirement: $(join(problems, ", "))"
    return make_point(c, time, states, first.(free), offsets;
        converged = isempty(problems), report = join(lines, "\n"))
end

# Block => the places of its states in the list [continuous states; sampled states].
function state_places(c)
    places, from = Dict{String, Vector{Int}}(), length(c.x)
    for (name, r) in zip(c.names, c.runners)
        at = isempty(r.x) ? Int[] : collect(parentindices(r.x)[1])
        if r.every > 0
            append!(at, from .+ (1:main_states(r.block)))
            from += length(r.z)
        end
        isempty(at) || (places[name] = at)
    end
    return places
end
