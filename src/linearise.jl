# Linear models of a diagram near an operating point: docs/design/001-engine.md, section 8.

"""
    LinearModel

A linear model from [`linearise`](@ref), with the matrices `A`, `B`, `C` and `D`, the names
of its `states`, `inputs` and `outputs`, and its `poles`. All values are changes from the
operating point. `period` is 0 for a continuous model:

    x' = A x + B u            x[k+1] = A x[k] + B u[k]      (sampled every `period` s)
    y  = C x + D u            y[k]   = C x[k] + D u[k]

`StateSpace(model)` makes a block of it. [`frequency_response`](@ref) and
[`step_response`](@ref) give the numbers for plots. For control design, pass the
matrices to ControlSystems.jl: `ss(l.A, l.B, l.C, l.D)`, or with `l.period` as well.
`notes` lists anything that may make the model a poor description.
"""
struct LinearModel
    A::Matrix{Float64}
    B::Matrix{Float64}
    C::Matrix{Float64}
    D::Matrix{Float64}
    period::Float64
    states::Vector{String}
    inputs::Vector{String}
    outputs::Vector{String}
    notes::Vector{String}
end

Base.propertynames(::LinearModel) = (fieldnames(LinearModel)..., :poles)
function Base.getproperty(l::LinearModel, name::Symbol)
    name === :poles ? (isempty(l.A) ? ComplexF64[] : complex(eigvals(l.A))) :
    getfield(l, name)
end

# A pole on the edge, such as that of an integrator, does not count as stable. Rounding
# can put it on either side.
"Whether all poles are stable: left of the imaginary axis, or within the unit circle if sampled."
function is_stable(l::LinearModel)
    all(p -> l.period == 0 ? real(p) < -1e-9 * max(1, abs(p)) : abs(p) < 1 - 1e-9, l.poles)
end

function StateSpace(l::LinearModel)
    isempty(l.A) && throw(ArgumentError("this linear model has no states; use `Gain(l.D)`"))
    return l.period == 0 ? StateSpace(l.A, l.B, l.C, l.D) :
           DiscreteStateSpace(l.A, l.B, l.C, l.D, l.period)
end

Base.show(io::IO, l::LinearModel) = print(io, "LinearModel(", length(l.states), " states)")
function Base.show(io::IO, ::MIME"text/plain", l::LinearModel)
    kind = l.period == 0 ? "continuous" : "sampled every $(neat(l.period)) s"
    lines = ["Linear model, $kind: " * join(
        (counted(length(l.states), "state"), counted(length(l.inputs), "input"),
            counted(length(l.outputs), "output")), ", ")]
    for (name, rows, columns) in (("A", l.states, l.states), ("B", l.states, l.inputs),
        ("C", l.outputs, l.states), ("D", l.outputs, l.inputs))
        matrix = getfield(l, Symbol(name))
        isempty(matrix) && continue
        if get(io, :limit, false) && maximum(size(matrix)) > 30
            push!(lines, "", "  $name: $(size(matrix, 1)) × $(size(matrix, 2)) matrix")
        else
            append!(lines, matrix_lines(name, matrix, rows, columns; width = room(io)[2]))
        end
    end
    if !isempty(l.A)
        append!(lines,
            ["", pole_lines(l; most = most_rows(io))..., "",
                is_stable(l) ? "  Stable" : "  Not stable"])
    end
    foreach(note -> push!(lines, "", "  Note: " * note), l.notes)
    print_lines(io, lines)
end

# The poles with their damping and frequency, like `damp` in MATLAB. A pair is one row.
function pole_lines(l::LinearModel; most)
    rows = map(filter(p -> imag(p) >= 0, l.poles)) do p
        s = l.period == 0 ? p : iszero(p) ? complex(-Inf) : log(p) / l.period
        w = abs(s)
        [iszero(imag(p)) ? neat(real(p)) : "$(neat(real(p))) ± $(neat(imag(p)))i",
            w < 1e-9 ? "" : isfinite(w) ? neat(-real(s) / w) : "1", neat(w)]
    end
    return table_lines(["Poles", "Damping", "Frequency (rad/s)"], rows; right = 2:3, most)
end

"""
    linearise(model, point = nothing)
    linearise(model, io, point = nothing)
    linearise(model, inputs, outputs; at = nothing, open_loop = false)

The [`LinearModel`](@ref) that describes small changes in the outputs caused by small
changes in the inputs. `linearize` is the same function.

By default, the inputs and outputs are the linear analysis points marked in the model. If
none is an input, the `Inport` blocks of the top diagram are used, and if none is an output,
the `Outport` blocks. `io` is a list of [`linio`](@ref) to use instead of the marked ones.

`point` says where: an [`OperatingPoint`](@ref) from [`findop`](@ref) or [`trim`](@ref), a
time to simulate to, or nothing for the start. Linear models are most meaningful at a
steady point.

The last form is a shortcut that takes the names of signals.

A change is added to the signal on an input's wire, wherever the wire leads. Feedback
stays connected, so this gives the closed loop. With `open_loop = true` the wire is cut
instead, and the input replaces what was on it: cut the controller's output to get the
plant, for example.

```julia
p = trim(m; time = 2)
plant = linearise(m, "controller.voltage", "motor.speed"; at = p, open_loop = true)
plant.poles
```

If the model has sampled blocks, they must all have the same period. The result is then
also sampled: it gives exactly what the linear parts do from one sample to the next, with
the inputs constant in between.

A `TimeDelay` is replaced by a second-order approximation, and a `RateLimiter` by a plain
wire. A switch, limit or comparison counts as staying as it is. States that do not connect
an input to an output are left out, and listed in `notes`.
"""
function linearise(m::Model, inputs, outputs; at = nothing, open_loop::Bool = false)
    names(v) = v isa AbstractString ? [String(v)] : String[String(x) for x in v]
    inputs, outputs = names(inputs), names(outputs)
    (isempty(inputs) || isempty(outputs)) &&
        throw(ArgumentError("name at least one input and one output"))
    return linear_model(
        m, [linio.(inputs, open_loop ? "openinput" : "input");
            linio.(outputs, "output")], at)
end

linearise(m::Model; at = nothing) = linear_model(m, with_ports(m, m.points), at)
linearise(m::Model, at::Union{Nothing, Real, OperatingPoint}) = linearise(m; at)
function linearise(m::Model, io::Union{LinearPoint, AbstractVector{LinearPoint}},
        at::Union{Nothing, Real, OperatingPoint} = nothing)
    linear_model(m, with_ports(m, io isa LinearPoint ? [io] : io), at)
end

const linearize = linearise

is_input(p::LinearPoint) = POINT_TYPES[p.type].add
is_output(p::LinearPoint) = POINT_TYPES[p.type].before || POINT_TYPES[p.type].after

# Use the ports of the top diagram where the points name no input, or no output.
function with_ports(m, points)
    ports(kind, port, type) = [linio("$name.$port", type)
                               for (name, b) in zip(m.names, m.blocks) if b isa kind]
    any(is_input, points) || (points = [ports(Inport, "out", "input"); points])
    any(is_output, points) || (points = [points; ports(Outport, "in", "output")])
    any(is_input, points) && any(is_output, points) ||
        throw(ArgumentError("there is no input or no output: mark " *
                            "linear analysis points, name the signals, or add `Inport` and `Outport` blocks to the top diagram"))
    return points
end

function linear_model(m::Model, points, at::Union{Nothing, Real, OperatingPoint})
    c = compile(m; form = linear_form)
    length(c.multiples) <= 1 ||
        throw(ArgumentError("the model has sampled blocks with different periods, " *
                            "$(join(Float64.(c.base .* c.multiples), ", ")) s, so it has no single linear model; linearise a model of one part at a time"))
    point = at isa Real ? operating_point(m; time = at) : at
    time = point === nothing ? 0.0 : point.time
    point === nothing || restore_point!(c, point, time; saved = true)

    set_due!(c, 0)
    evaluate_outputs!(c, copy(c.x), time)
    given = named_signals(m)
    slots = [find_signal(c, get(given, p.signal, p.signal)) for p in points]
    inputs, input_slots = [p.signal for p in points if is_input(p)],
    slots[is_input.(points)]
    outputs, output_slots = [p.signal for p in points if is_output(p)],
    slots[is_output.(points)]
    allunique(slot.range for slot in input_slots) ||
        throw(ArgumentError("the same signal is an input twice"))
    x0, z0, changes = copy(c.x), sampled_states(c), [copy(r.changes) for r in c.runners]
    nx, nz, nu = length(x0), length(z0),
    sum(slot -> length(slot.range), input_slots; init = 0)

    # Two points on one signal act together, such as an open input and an open output.
    cut = unique(slot for (p, slot) in zip(points, slots) if POINT_TYPES[p.type].cut)
    values = [c.signals[slot.range] for slot in cut]
    first_change = Dict{UnitRange{Int}, Any}()       # signal => the first change to it
    function set_inputs!(u)
        foreach((r, own) -> (resize!(r.changes, length(own)); copyto!(r.changes, own)), c.runners, changes)
        empty!(first_change)
        for (slot, value) in zip(cut, values)
            first_change[slot.range] = change_signal!(c, slot, value; replace = true)
        end
        from = 0
        for slot in input_slots
            made = change_signal!(c, slot, view(u, from .+ (1:length(slot.range))); replace = false)
            get!(first_change, slot.range, made)
            from += length(slot.range)
        end
    end
    # Whether an output is measured before the changes. A plain one is, if a cut would
    # otherwise leave nothing to measure.
    measured_first(p, slot) = POINT_TYPES[p.type].before ||
                              (slot in cut && !(slot in input_slots))
    read_first = [measured_first(p, slot)
                  for (p, slot) in zip(points, slots) if is_output(p)]
    read_outputs() = reduce(vcat,
        (first ? [change.before for change in first_change[slot.range]] :
         c.signals[slot.range]
        for (slot, first) in zip(output_slots, read_first));
        init = Float64[])
    conditions() = current_conditions(c)

    labels = [continuous_names(c); sampled_names(c); signal_names(inputs, input_slots)]
    notes = String[]
    function note_switches(columns)
        for k in columns
            text = "`$(labels[k])` is exactly where something switches, so this may describe one side only"
            text in notes || push!(notes, text)
        end
    end

    # At a sample, all blocks run: states and inputs give the outputs, the values that
    # sampled blocks hold until the next sample, and their next states.
    held = reduce(
        vcat, (findall(==(k), c.owner) for (k, r) in enumerate(c.runners) if r.every > 0);
        init = Int[])
    nh = length(held)
    function sample(v)
        set_sampled_states!(c, view(v, (nx + 1):(nx + nz)))
        set_inputs!(view(v, (nx + nz + 1):(nx + nz + nu)))
        set_due!(c, 0)
        evaluate_derivatives!(similar(x0), c, v[1:nx], time)
        return [c.dx; c.signals[held]; next_sampled_states(c); read_outputs()]
    end
    start = [x0; z0; zeros(nu)]
    J, switching = jacobian(sample, start, conditions)
    note_switches(switching)
    ny = size(J, 1) - nx - nh - nz
    rows(from, n) = J[(from + 1):(from + n), :]
    dx, H, Z, Y = rows(0, nx), rows(nx, nh), rows(nx + nh, nz), rows(nx + nh + nz, ny)
    state, input = 1:(nx + nz), (nx + nz + 1):(nx + nz + nu)
    period = 0.0
    if isempty(sampled_runners(c))
        A, B = dx[:, state], dx[:, input]
    else
        period = Float64(c.base * only(c.multiples))
        # Between samples, only the continuous states move, while the rest is constant.
        held_values = c.signals[held]
        function between(v)
            set_inputs!(view(v, (nx + nh + 1):(nx + nh + nu)))
            c.signals[held] = view(v, (nx + 1):(nx + nh))
            set_due!(c, nothing)
            evaluate_derivatives!(similar(x0), c, v[1:nx], time)
            return c.dx
        end
        F, _ = jacobian(between, [x0; held_values; zeros(nu)], conditions)
        # The matrix exponential gives the motion over one period exactly.
        whole = exp([F * period; zeros(nh + nu, nx + nh + nu)])
        E, G, K = whole[1:nx, 1:nx], whole[1:nx, (nx + 1):(nx + nh)],
        whole[1:nx, (nx + nh + 1):end]
        moved = [E zeros(nx, nz) K] + G * H
        A, B = [moved[:, state]; Z[:, state]], [moved[:, input]; Z[:, input]]
    end
    all(isfinite, J) && all(isfinite, A) ||
        throw(ArgumentError("a signal is infinite or undefined at this operating point"))
    C, D = Y[:, state], Y[:, input]

    # Leave out states that do not lie between an input and an output.
    after = spread(vec(any(!iszero, B; dims = 2)), A)
    before = spread(vec(any(!iszero, C; dims = 1)), A')
    keep = after .& before
    # A state that nothing changes is only storage, such as a reset flag.
    moves(k) = k <= nx || any(!iszero, A[k, :])
    unused = [labels[k] for k in state if !keep[k] && moves(k)]
    isempty(unused) ||
        push!(notes, "left out, with no effect from input to output: $(join(unused, ", "))")
    if any(b -> b isa SmoothDelay, (r.block for r in c.runners))
        push!(notes, "time delays are approximated, which is good only for slow changes")
    end
    return LinearModel(
        A[keep, keep], B[keep, :], C[:, keep], D, period, labels[state][keep],
        signal_names(inputs, input_slots), signal_names(outputs, output_slots), notes)
end

# Everything reached from the marked states, where A[i, k] ≠ 0 leads from k to i.
function spread(marked, A)
    while true
        more = marked .|
               [any(k -> marked[k] && !iszero(A[i, k]), axes(A, 2)) for i in axes(A, 1)]
        more == marked && return marked
        marked = more
    end
end

function signal_names(names, slots)
    reduce(vcat,
        (slot.size == () ? [name] :
         ["$name[$(join(Tuple(k), ", "))]" for k in vec(CartesianIndices(slot.size))]
        for (name, slot) in zip(names, slots));
        init = String[])
end
