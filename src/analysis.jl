# Trimming and linearising from the editor. The choices are kept in the model file, in a
# table `analysis`, which the engine ignores:
#
#   free, targets       lists of { signal = "a.out", value = 1.0 }, a value being optional for `free`
#   moving              names of blocks or states that need not be steady
#   time                when to read the sources
#   inputs, outputs     signal names; without them, the points marked in the model
#   at                  "trim", "start" or "time", where to linearise
#   at_time, open_loop
#   step_time           how long the step plot is, in seconds; 0 or absent for a suitable time

function get_analysis(doc)
    settings = get(doc, "analysis", Dict{String, Any}())
    settings isa Table || throw(ArgumentError("`analysis` must be a table"))
    return settings
end

function analysis_names(settings, key)
    list = get(settings, key, Any[])
    list isa AbstractVector && all(x -> x isa AbstractString, list) ||
        throw(ArgumentError("`$key` must be a list of names"))
    return String[x for x in list]
end

function analysis_time(settings, key)
    time = get(settings, key, 0.0)
    time isa Real && isfinite(time) && time >= 0 ||
        throw(ArgumentError("the time must be a number of seconds, 0 or more"))
    return Float64(time)
end

# Pairs of a signal and its value, which can be a variable as in any block.
function analysis_values(doc, settings, key, workspace)
    variables = read_variables(doc, (;), Problem[])
    number = Setting("value", :number, nothing, "")
    list = get(settings, key, Any[])
    list isa AbstractVector || throw(ArgumentError("`$key` must be a list"))
    return map(list) do entry
        entry isa Table && get(entry, "signal", nothing) isa AbstractString ||
            throw(ArgumentError("each entry of `$key` needs a `signal`"))
        name = String(entry["signal"])
        value = get(entry, "value", nothing)
        value === nothing && key == "free" && return name
        value === nothing && throw(ArgumentError("give the value that `$name` must have"))
        try
            return name => read_setting(number, value, variables, workspace)
        catch e
            e isa ArgumentError || rethrow()
            throw(ArgumentError("the value for `$name`: $(e.msg)"))
        end
    end
end

function trim_document(m, doc, workspace)
    settings = get_analysis(doc)
    # The model may call functions defined after the editor started.
    return Base.invokelatest(
        trim, m; free = analysis_values(doc, settings, "free", workspace),
        targets = analysis_values(doc, settings, "targets", workspace),
        moving = analysis_names(settings, "moving"), time = analysis_time(settings, "time"))
end

# Do what `action` asks, and describe the result for the page.
function analyse_document(s::EditorSession, doc, action, place = Place())
    checked = check_document(doc, s.workspace, place)
    isempty(checked.problems) || return (; checked.problems)
    m, _ = build_model(doc; s.workspace, place)
    isempty(m.blocks) && return (; error = "the model is empty")
    try
        settings = get_analysis(doc)
        if action == "trim"
            point = trim_document(m, doc, s.workspace)
            states = [(; name, value = short([x; z]))
                      for (name, (x, z)) in sort!(collect(point.states); by = first)]
            return (; free = [(; name, value = short(point[name])) for name in point.free],
                states,
                not_set = keep_variables(s, "op" => point))
        end
        where = get(settings, "at", "trim")
        at = where == "trim" ? trim_document(m, doc, s.workspace) :
             where == "time" ? analysis_time(settings, "at_time") : nothing
        at === 0.0 && (at = nothing)
        inputs, outputs = analysis_names(settings, "inputs"),
        analysis_names(settings, "outputs")
        l = if isempty(inputs) && isempty(outputs)
            Base.invokelatest(linearise, m; at)
        else
            type = get(settings, "open_loop", false) === true ? "openinput" : "input"
            points = with_ports(m, [linio.(inputs, type); linio.(outputs, "output")])
            Base.invokelatest(linearise, m, points, at)
        end
        rows(matrix) = [[short(v) for v in row] for row in eachrow(matrix)]
        return (; l.period, l.states, l.inputs, l.outputs, l.notes,
            stable = is_stable(l), poles = describe_poles(l),
            matrices = [(; name, rows = rows(getfield(l, Symbol(name))))
                        for name in ("A", "B", "C", "D")
                        if !isempty(getfield(l, Symbol(name)))],
            plots = response_plots(l, analysis_time(settings, "step_time")),
            not_set = keep_variables(s, "lin" => l, (at isa OperatingPoint ? ("op" => at,) :
                                                     ())...))
    catch e
        e isa InterruptException && rethrow()
        return (; error = message_of(e))
    end
end

# The curves for the page, for each pair of an input and an output. `null` leaves a gap.
const MOST_PLOTS = 64
function response_plots(l::LinearModel, stop)
    bode, step = frequency_response(l), step_response(l; stop = stop == 0 ? nothing : stop)
    numbers(list) = [isfinite(v) ? round(v; sigdigits = 7) : nothing for v in list]
    pairs = [(i, j) for j in eachindex(l.inputs) for i in eachindex(l.outputs)]
    return (; frequency = numbers(bode.frequency), step.time, total = length(pairs),
        curves = [(; input = l.inputs[j], output = l.outputs[i],
                      magnitude = numbers(bode.magnitude[:, i, j]),
                      phase = numbers(bode.phase[:, i, j]), step = numbers(step.response[:, i, j]))
                  for (i, j) in first(pairs, MOST_PLOTS)])
end

function keep_variables(s, variables...)
    [name for (name, value) in variables if !set_variable(s.workspace, name, value)]
end

# Poles with their frequency in rad/s and damping ratio, also for a sampled model.
function describe_poles(l::LinearModel)
    return map(l.poles) do p
        s = l.period == 0 ? p : iszero(p) ? complex(-Inf) : log(p) / l.period
        value = iszero(imag(p)) ? short(real(p)) :
                "$(short(real(p))) $(imag(p) < 0 ? "−" : "+") $(short(abs(imag(p))))i"
        w = abs(s)
        (; value, frequency = isfinite(w) ? short(w) : "∞",
            damping = w < 1e-9 ? "–" : isfinite(w) ? short(-real(s) / w) : "1.0")
    end
end
