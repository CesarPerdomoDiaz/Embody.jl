# Signals of finished runs, for the plots on the editor's page: docs/design/002-editor.md.
#
# The page asks for what it shows: a list of items, each { run, signal } with a run's number and a
# signal's full name, and perhaps `minus`, another run to subtract. It asks again when zooming in, because
# long signals are thinned. Measurements are worked out here, from every recorded point.

const MOST_RUNS = 5

# What the page knows is replaced after each run, so a run keeps the number it had while it went on.
function keep_run!(s::EditorSession, result, title = "")
    number = isempty(s.runs) ? 1 : last(s.runs).number + 1
    push!(s.runs, Run(number, isempty(title) ? "Run $number" : "Run $number: $title", result))
    # A long run of a large model can be big, so keep fewer of those.
    while length(s.runs) > 1 && (length(s.runs) > MOST_RUNS ||
           sum(run -> sizeof(run.result.values), s.runs) > 2^30)
        popfirst!(s.runs)
    end
end

function describe_runs(s::EditorSession)
    [(; run.number, run.name, from = first(run.result.time), to = last(run.result.time),
         signals = [(; name, title = signal_title(run.result, name),
                        size = run.result.slots[name].size) for name in keys(run.result)])
     for run in s.runs]
end

# What to call a signal: the name given to it, or else its block.
function signal_title(r::SimulationResult, key)
    names = [name for (name, k) in r.names if k == key]
    return isempty(names) ? String(chopsuffix(key, ".out")) : first(names)
end

# The scopes of a model with the signals they show, labelled by what is connected.
function describe_scopes(m)
    found = NamedTuple[]
    for (level, prefix) in all_levels(m), (i, b) in enumerate(level.blocks)

        name = prefix * level.names[i]
        b isa Scope && shown_name(m, name) == name || continue
        signals = map(enumerate(inports(b))) do (j, port)
            output = level.sources[(i, j)]
            from = level.blocks[output[1]]
            usual = from isa From ? from.tag :
                    chopsuffix(output_name(level, output), ".out")
            source = prefix * get(level.signals, output, usual)
            (; signal = "$name.$(port.name)",
                label = isempty(b.labels) ? source : b.labels[j])
        end
        push!(found, (; name, b.layout, signals))
    end
    return found
end

function find_run(s::EditorSession, number)
    k = findfirst(run -> run.number == number, s.runs)
    k === nothing && throw(ArgumentError("run $number is no longer kept"))
    return s.runs[k].result
end

# One item as a result of its own, with the signal named "signal".
function read_item(s::EditorSession, item)
    item isa Table || throw(ArgumentError("each item must name a run and a signal"))
    r, name = find_run(s, get(item, "run", nothing)), get_text(item, "signal", "")
    slot = signal_slot(r, name)
    minus, time = get(item, "minus", nothing), r.time
    values = if minus === nothing
        view(r.values, slot.range, :)
    else
        d = compare_results(r, find_run(s, minus), name)
        time = d.time
        permutedims(reshape(d.difference, length(time), :))
    end
    return SimulationResult(time, collect(values),
        Dict("signal" => SignalSlot(1:length(slot.range), slot.size)))
end

function read_signals(s::EditorSession, action, body)
    items = get_list(body, "items", Problem[])
    results = [read_item(s, item) for item in items]
    limit(key) = (v = get(body, key, nothing);
        v === nothing || v isa Real && isfinite(v) ? v :
        throw(ArgumentError("`$key` must be a time")))
    from, to = limit("from"), limit("to")
    action == "csv" && return (;
        text = signals_csv(results, [item_name(s, item, items) for item in items], from, to))
    # Runs can have different lengths, so give each only the times it has. `nothing` if it has none.
    within(r) = (a = from === nothing ? nothing : max(from, first(r.time));
        b = to === nothing ? nothing : min(to, last(r.time));
        something(a, first(r.time)) <= something(b, last(r.time)) ? (; from = a, to = b) :
        nothing)
    finite(v) = isfinite(v) ? v : nothing       # a gap in a plot
    labels(r) = element_labels("", r.slots["signal"].size)
    return (;
        series = map(results) do r
        range = within(r)
        if action == "signals"
            x = get(body, "x", nothing)
            range === nothing && return (; time = Float64[], lines = [])
            # One more point on each side, so that lines go on to the edge of the plot.
            first_row = range.from === nothing ? 1 :
                        max(1, searchsortedfirst(r.time, range.from) - 1)
            last_row = range.to === nothing ? length(r.time) :
                       min(length(r.time), searchsortedlast(r.time, range.to) + 1)
            rows = first_row:last_row
            keep = rows[points_to_plot(permutedims(view(r.values, :, rows)))]
            return (; time = r.time[keep], thinned = length(keep) < length(rows),
                lines = [(; label, values = finite.(r.values[i, keep]))
                         for (i, label) in enumerate(labels(r))])
        elseif range === nothing
            return (; lines = [])
        elseif action == "measure"
            function each(f)
                (found = each_element(f, r, "signal"; range...);
                    found isa NamedTuple && first(found) isa Real ? [found] :
                    [map(v -> v[k], found) for k in eachindex(first(found))])
            end
            tidy(found) = map(finite, found)
            # The values at the cursors, if there are any.
            inside(t) = t isa Real && first(r.time) <= t <= last(r.time)
            at = [inside(t) ? vec(collect(signal_at(r, "signal", t))) : nothing
                  for t in get_list(body, "at", Problem[])]
            return (;
                lines = [(; label, statistics = tidy(a), step = tidy(b),
                             at = [v === nothing ? nothing : finite(v[k]) for v in at])
                         for (k, (label, a, b)) in enumerate(zip(
                labels(r), each(statistics_of), each(step_numbers)))])
        end
        something(range.from, first(r.time)) < something(range.to, last(r.time)) ||
            return (; frequency = Float64[], lines = [])
        found = spectrum(r, "signal"; range...)
        amplitude = reshape(found.amplitude, length(found.frequency), :)
        keep = points_to_plot(amplitude)
        (; frequency = found.frequency[keep],
            lines = [(; label, values = finite.(amplitude[keep, i]))
                     for (i, label) in enumerate(labels(r))])
    end)
end

# What to call an item in a table: with its run if there are several.
function item_name(s, item, items)
    name(number) = s.runs[findfirst(run -> run.number == number, s.runs)].name
    several = !allequal([item["run"] for item in items])
    minus = get(item, "minus", nothing)
    return signal_title(find_run(s, item["run"]), item["signal"]) *
           (several || minus !== nothing ? " $(name(item["run"]))" : "") *
           (minus === nothing ? "" : " minus $(name(minus))")
end

# One table, with all the times of all the items. A run that does not have a time has a blank there.
function signals_csv(results, names, from, to)
    headings, columns = String["time"], Vector{Float64}[]
    times = allequal([r.time for r in results]) && !isempty(results) ? first(results).time :
            sort!(reduce(union, (r.time for r in results); init = Float64[]))
    times = filter(t -> (from === nothing || t >= from) && (to === nothing || t <= to), times)
    twice(k) = k < length(times) && times[k + 1] == times[k]
    for (r, name) in zip(results, names)
        for (i, label) in enumerate(element_labels("", r.slots["signal"].size))
            push!(headings, replace(name, ',' => ' ') * replace(label, ", " => ";"))
            push!(columns,
                [first(r.time) <= t <= last(r.time) ?
                 value_at(r.time, view(r.values, i, :), t; after = !twice(k)) : NaN
                 for (k, t) in enumerate(times)])
        end
    end
    cell(v) = isnan(v) ? "" : string(v)
    return join(
        [join(headings, ",");
         [join([string(times[k]); [cell(c[k]) for c in columns]], ",")
          for k in eachindex(times)]],
        "\n") * "\n"
end

"""
    plot_signals(result, signals...; layout = "overlay")
    plot_signals(["name" => result, ...], signals...; layout = "overlay")

Open a window that plots signals of one or more results, with the tools of a scope: zoom, cursors, measurements,
spectrum and export. Any other signal can be added there, and runs compared. `layout` is `"overlay"` or `"separate"`.

```julia
out = simulate(m; stop = 5)
plot_signals(out, "speed", "voltage"; layout = "separate")
plot_signals(["before" => out, "after" => simulate(changed; stop = 5)], "speed")
```

In a script it waits until the window is closed. For figures to print, use the package Plots, which must be installed
separately: `using Plots; plot(out, "speed", "voltage")`.
"""
function plot_signals(r::SimulationResult, signals::AbstractString...; options...)
    plot_signals(["result" => r], signals...; options...)
end
function plot_signals(results::AbstractVector{<:Pair}, signals::AbstractString...;
        layout::AbstractString = "overlay",
        window::Bool = true, wait::Bool = !isinteractive())
    layout in LAYOUTS ||
        throw(ArgumentError("`layout` must be one of $(quoted_list(LAYOUTS)); got `$layout`"))
    isempty(results) && throw(ArgumentError("give at least one result"))
    runs = [Run(k, String(name), r) for (k, (name, r)) in enumerate(results)]
    chosen = map(collect(signals)) do name
        keys = [result_key(run.result, name) for run in runs]
        k = findfirst(!isnothing, keys)
        k === nothing ? signal_slot(first(runs).result, name) : keys[k]     # the first explains what is there
    end
    session = start_editor()
    append!(session.runs, runs)
    session.plots = (; signals = chosen, layout)
    if window
        open_window(editor_url(session)) ||
            println("Open this address in a browser: ", editor_url(session))
        wait && Base.wait(session)
    end
    return session
end
