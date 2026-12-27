# The graphical editor: a local web server for the page in `editor/`, shown in its
# own window. Design: docs/design/002-editor.md.

const EDITOR_FILES = joinpath(pkgdir(@__MODULE__), "editor")
const EXAMPLE_FILES = joinpath(pkgdir(@__MODULE__), "examples")

# A result kept for the plots on the page.
struct Run
    number::Int
    name::String
    result::SimulationResult
end

"""
    EditorSession

A running editor, returned by [`open_editor`](@ref). `close(session)` stops it.
"""
mutable struct EditorSession
    token::String                     # proves a request comes from our own page
    model::Union{Nothing, Model}       # the one in the workspace that the page shows, if any
    lock::ReentrantLock                # held while that model is read or changed
    path::Union{Nothing, String}       # the only file the editor may write
    saved_text::Union{Nothing, String} # what we last read from or wrote to `path`
    workspace::Union{Nothing, Module}  # where variables are read and `out` is set
    server::Any
    @atomic stop_run::Bool
    @atomic requests::Int              # how many have arrived
    closed::Base.Event
    opened::Vector{EditorSession}      # on models that this one uses
    runs::Vector{Run}                  # the latest ones, oldest first
    plots::Any                         # what to show instead of a model, for `plot_signals`
    live::Union{Nothing, LiveRun}      # the run that is going on
    live_model::Any                    # its scopes and the keys it listens to
    finished::Union{Nothing, SimulationResult}    # the last run of the model, to go on from
end
function EditorSession(
        token, path = nothing, saved_text = nothing, workspace = nothing, model = nothing)
    EditorSession(
        token, model, ReentrantLock(), path, saved_text, workspace, nothing, false,
        0, Base.Event(), EditorSession[], Run[], nothing, nothing, nothing, nothing)
end

editor_url(s::EditorSession) = "http://127.0.0.1:$(HTTP.port(s.server))/#$(s.token)"
Base.isopen(s::EditorSession) = !s.closed.set
Base.wait(s::EditorSession) = (wait(s.closed); foreach(wait, s.opened))
function Base.show(io::IO, s::EditorSession)
    print(io, "EditorSession(", isopen(s) ? "open" : "closed", ")")
end
function Base.show(io::IO, ::MIME"text/plain", s::EditorSession)
    print(io, s.plots === nothing ? "Editor" : "Plot window", ": ",
        isopen(s) ? "open" : "closed")
end

function Base.close(s::EditorSession)
    isopen(s) || return nothing
    stop_run!(s)
    notify(s.closed)
    HTTP.forceclose(s.server)
    return nothing
end

function stop_run!(s::EditorSession)
    @atomic s.stop_run = true
    live = s.live
    live === nothing || (@atomic live.stopping = true)
end

"""
    open_editor(path = nothing; workspace = Main, window = true, wait = !isinteractive())
    open_editor(model; ...)

Open the graphical editor, on the model file at `path` if given. A file that does
not exist yet is created when you save.

With a [`Model`](@ref), the window shows that model itself, like `open_system` in MATLAB. A change in the
window changes the model, so `simulate(m; stop = 5)` uses it straight away. A change made in Julia, such as
`add!(m, ...)`, appears in the window within about a second. While something in the window is wrong, the model
stays as it was before the mistake. Closing the window keeps the model. If the model was loaded from a file
or saved to one, Save writes to that file.

The editor shares the Julia workspace, like Simulink and MATLAB. A block can use any
global variable you define at the prompt, such as `Kp = 3`, unless the model has its
own variable of that name. Each run sets the variable `out` to a
[`SimulationResult`](@ref), replacing any earlier value. Variables inside a function
are not visible. Use `workspace = nothing` to share nothing.

The editor runs on this computer only and stops when its window is closed. In a
script, `open_editor` waits for that; at the Julia prompt it returns straight away. Use
`window = false` to start it without opening a window.
"""
function open_editor(path::Union{Nothing, AbstractString, Model} = nothing;
        workspace::Union{Nothing, Module} = Main,
        window::Bool = true, wait::Bool = !isinteractive())
    session = start_editor(path; workspace)
    if window
        open_window(editor_url(session)) || println("Open this address in a browser:")
    end
    window || println("SimulationLink editor: ", editor_url(session))
    if wait
        try
            Base.wait(session)
        finally
            close(session)
        end
    end
    return session
end

start_editor(; options...) = start_editor(nothing; options...)
function start_editor(m::Model; workspace = nothing)
    d = current_drawing!(m)             # fails now if it has a block that the editor cannot show
    return start_server(EditorSession(new_token(), d.path, d.text, workspace, m))
end
function start_editor(path; workspace = nothing)
    text = nothing
    if path !== nothing
        path = abspath(path)
        isdir(dirname(path)) ||
            throw(ArgumentError("there is no folder $(repr(dirname(path)))"))
        if isfile(path)
            text = read(path, String)
            parse_document(text)  # fail now rather than in the window
        end
    end
    return start_server(EditorSession(new_token(), path, text, workspace))
end

new_token() = bytes2hex(rand(Random.RandomDevice(), UInt8, 16))
function start_server(session)
    session.server = HTTP.serve!(request -> respond(session, request), "127.0.0.1", 0)
    return session
end

# Edge and Chrome can show a page in a window of its own, without tabs or an
# address bar. Otherwise use the default browser.
function open_window(url)
    for browser in app_browsers()
        try
            # A browser that is already running ignores the size, so `main.js` sets it too.
            run(detach(`$browser --app=$url --start-maximized`); wait = false)
            return true
        catch
        end
    end
    command = Sys.iswindows() ? `rundll32 url.dll,FileProtocolHandler $url` :
              Sys.isapple() ? `open $url` : `xdg-open $url`
    try
        run(detach(command); wait = false)
        return true
    catch
        return false
    end
end

function app_browsers()
    if Sys.iswindows()
        roots = [get(ENV, k, "")
                 for k in ("ProgramFiles(x86)", "ProgramFiles", "LOCALAPPDATA")]
        programs = [joinpath("Microsoft", "Edge", "Application", "msedge.exe"),
            joinpath("Google", "Chrome", "Application", "chrome.exe")]
        return [f for p in programs
                for f in joinpath.(filter(!isempty, roots), p) if isfile(f)]
    elseif Sys.isapple()
        return filter(isfile,
            ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
                "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"])
    end
    names = ("google-chrome", "chromium", "chromium-browser", "microsoft-edge")
    return [Sys.which(n) for n in names if Sys.which(n) !== nothing]
end

# ---- Requests ----

const CONTENT_TYPES = Dict(
    ".html" => "text/html; charset=utf-8", ".svg" => "image/svg+xml",
    ".css" => "text/css; charset=utf-8", ".js" => "text/javascript; charset=utf-8")

function reply(status, type, body)
    headers = ["Content-Type" => type, "Cache-Control" => "no-store",
        "X-Content-Type-Options" => "nosniff", "Referrer-Policy" => "no-referrer",
        "Content-Security-Policy" => "default-src 'self'; img-src 'self' data:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'"]
    return HTTP.Response(status, headers, body)
end

reply_json(value; status = 200) = reply(status, "application/json", JSON.json(value))

function respond(s::EditorSession, request)
    @atomic s.requests += 1
    path = first(split(request.target, '?'))
    startswith(path, "/api/") || return respond_file(request, path)
    request.method == "POST" || return reply_json((; error = "use POST"); status = 405)
    try
        body = JSON.parse(String(request.body); dicttype = Dict{String, Any})
        # Other web pages can reach this address, but cannot know the token.
        body isa Table && get(body, "token", "") == s.token ||
            return reply_json((; error = "wrong or missing token"); status = 403)
        return respond_api(s, chopprefix(path, "/api/"), body)
    catch e
        e isa ArgumentError && return reply_json((; error = e.msg); status = 400)
        @error "The editor could not handle a request" path exception = (
            e, catch_backtrace())
        return reply_json((; error = "internal error: $(sprint(showerror, e))"); status = 500)
    end
end

function respond_file(request, path)
    name = path == "/" ? "index.html" : chopprefix(path, "/")
    request.method == "GET" && name in readdir(EDITOR_FILES) ||
        return reply(404, "text/plain", "not found")
    type = get(CONTENT_TYPES, last(splitext(name)), "application/octet-stream")
    return reply(200, type, read(joinpath(EDITOR_FILES, name)))
end

function respond_api(s::EditorSession, action, body)
    if action == "start"
        saved = s.saved_text === nothing ? nothing : parse_document(s.saved_text)
        drawing = s.model === nothing ? nothing : current_drawing(s)
        doc = drawing === nothing ? saved : drawing.document
        return reply_json((;
            library = library_description(), document = to_json(doc), path = s.path,
            in_workspace = drawing !== nothing,
            drawing = drawing === nothing ? 0 : drawing.number,
            unsaved = saved !== nothing && format_document(saved) != format_document(doc),
            examples = example_names(), s.plots, runs = describe_runs(s)))
    elseif action == "changes"
        return reply_json(changes_in_julia(s, get(body, "drawing", 0)))
    elseif action == "check"
        doc = get_document(body)
        linked = haskey(body, "drawing") ?
                 Base.invokelatest(
            update_model!, s, doc, body["drawing"], get_place(s, body)) : (;)
        haskey(linked, :document) && return reply_json(linked)
        return reply_json((; linked...,
            check_document(doc, s.workspace, get_place(s, body))...,
            workspace = workspace_variables(s.workspace), shares_workspace = s.workspace !==
                                                                             nothing))
    elseif action == "simulate"
        return reply_json(run_document(s, get_document(body), get_place(s, body);
            go_on = get(body, "go_on", false) === true))
    elseif action == "live"
        return reply_json(watch_run(s, body))
    elseif action in ("trim", "linearise")
        return reply_json(analyse_document(s, get_document(body), action, get_place(s, body)))
    elseif action == "c_code"
        return reply_json(code_document(
            s, get_document(body), get(body, "subsystem", nothing), get_place(s, body)))
    elseif action == "sil"
        return reply_json(sil_document(
            s, get_document(body), get(body, "subsystem", nothing),
            get(body, "period", nothing), get_place(s, body)))
    elseif action == "stop"
        stop_run!(s)
        return reply_json((; ok = true))
    elseif action == "parse"
        return reply_json((;
            document = to_json(parse_document(get_text(body, "text", "")))))
    elseif action == "format"
        return reply_json((; text = format_document(get_document(body))))
    elseif action == "save"
        return save_document(s, format_document(get_document(body)), get(body, "overwrite", false) ===
                                                                     true)
    elseif action == "example"
        name = get_text(body, "name", "")
        name in example_names() || throw(ArgumentError("there is no example named `$name`"))
        return reply_json((;
            document = to_json(read_document(joinpath(EXAMPLE_FILES, "$name.toml")))))
    elseif action == "open_file"
        open_reference(s, get_text(body, "file", ""), get_place(s, body))
        return reply_json((; ok = true))
    elseif action in ("signals", "measure", "spectrum", "csv")
        return reply_json(read_signals(s, action, body))
    elseif action == "bye"
        close_unless_reopened(s)
        return reply_json((; ok = true))
    end
    return reply_json((; error = "unknown action"); status = 404)
end

# ---- A model of the workspace in the window ----

current_drawing(s) = lock(() -> Base.invokelatest(current_drawing!, s.model), s.lock)

# The model as a new document for the page, if it is no longer the drawing that the page has.
function changes_in_julia(s::EditorSession, number)
    s.model === nothing && return (;)
    d = try
        current_drawing(s)
    catch e
        e isa ArgumentError || rethrow()
        return (; trouble = "the model in the workspace cannot be shown: $(e.msg)")
    end
    return d.number == number ? (;) : (; document = to_json(d.document), drawing = d.number)
end

# Take the page's document into the model. If the model was changed in Julia in the meantime, that
# change comes first. `behind` says that the model could not follow, because something is wrong.
function update_model!(s::EditorSession, doc, number, place)
    s.model === nothing && return (;)
    return lock(s.lock) do
        answer = changes_in_julia(s, number)
        isempty(answer) || return answer
        d = s.model.drawing
        new, problems = build_model(doc; s.workspace, place)
        isempty(problems) || return (; drawing = d.number, behind = true)
        known = try
            document(new)
        catch e
            e isa ArgumentError || rethrow()
            return (; drawing = d.number, behind = true)
        end
        isequal(doc, d.document) && isequal(known, d.known) ||
            (d = replace_model!(s.model, new, doc))
        return (; drawing = d.number, behind = false)
    end
end

function save_document(s::EditorSession, text, overwrite)
    s.path === nothing && throw(ArgumentError("this model has no file yet"))
    current = isfile(s.path) ? read(s.path, String) : nothing
    if !overwrite && current != s.saved_text
        return reply_json((; error = "the file was changed by another program"); status = 409)
    end
    # Write next to the file, then swap, so a failure cannot leave half a model.
    temporary = tempname(dirname(s.path))
    write(temporary, text)
    mv(temporary, s.path; force = true)
    s.saved_text = text
    s.model === nothing || lock(() -> remember_file!(s.model, s.path, text), s.lock)
    return reply_json((; path = s.path))
end

# Where the model on the page finds the files it uses. An example has its own.
function get_place(s::EditorSession, body)
    get(body, "is_example", false) === true && return Place(EXAMPLE_FILES)
    return s.path === nothing ? Place() : place_of_file(s.path)
end

# Open a model that this one uses in an editor of its own. Changes count once saved.
function open_reference(s::EditorSession, file, place; window = true)
    path = reference_path(file, place.folder)
    filter!(isopen, s.opened)
    any(other -> other.path == path, s.opened) &&
        throw(ArgumentError("`$file` is already open in another window"))
    other = start_editor(path; s.workspace)
    if window && !open_window(editor_url(other))
        close(other)
        throw(ArgumentError("no window could be opened; use `open_editor` on the file at the Julia prompt"))
    end
    push!(s.opened, other)
    return other
end

# A page says goodbye both when it is closed and when it is reloaded. Only a
# reloaded page sends another request.
function close_unless_reopened(s::EditorSession; seconds = 4)
    goodbye = @atomic s.requests
    errormonitor(@async begin
        sleep(seconds)
        (@atomic s.requests) == goodbye && close(s)
    end)
end

function example_names()
    isdir(EXAMPLE_FILES) ?
    [first(splitext(f)) for f in readdir(EXAMPLE_FILES) if endswith(f, ".toml")] : String[]
end

# ---- Documents to and from the page ----

# JSON has no infinity, so it travels as text.
to_json(v::AbstractFloat) = isfinite(v) ? v : toml_value(v)
to_json(v::Table) = Dict{String, Any}(k => to_json(x) for (k, x) in v)
to_json(v::Union{Tuple, AbstractVector}) = Any[to_json(x) for x in v]
to_json(f::Function) = string(nameof(f))
to_json(v) = v

from_json(v::AbstractString) = v == "inf" ? Inf : v == "-inf" ? -Inf : v == "nan" ? NaN : v
from_json(v::AbstractVector) = Any[from_json(x) for x in v]
from_json(v::Table) = Dict{String, Any}(k => from_json(x) for (k, x) in v)
from_json(v) = v

function get_document(body)
    doc = get(body, "document", nothing)
    doc isa Table || throw(ArgumentError("the request has no document"))
    variables = get(doc, "variables", nothing)
    variables isa Table && map!(from_json, values(variables))
    read_blocks!(doc)
    return doc
end

function read_blocks!(level)
    blocks = get(level, "blocks", nothing)
    blocks isa AbstractVector || return
    for block in blocks
        block isa Table || continue
        for key in keys(block)
            key in ("name", "type") || key in INNER_KEYS ||
                (block[key] = from_json(block[key]))
        end
        read_blocks!(block)
    end
end

describe_ports(ports) = [(; name = p.name, size = p.size) for p in ports]
function describe_block(b)
    (; inputs = describe_ports(inports(b)), outputs = describe_ports(outports(b)))
end

function library_description()
    map(LIBRARY) do t
        settings = [(; s.name, s.kind, default = to_json(s.default),
                        s.help, s.label, s.options) for s in t.settings]
        ports = describe_block(t.build((s.default for s in t.settings)...))
        (; t.name, t.category, t.summary, settings, ports)
    end
end

# ---- Checking and running ----

# `level` is "error" for a mistake, or "incomplete" for something not done yet.
function page_problem(p::Problem)
    (; level = "error", p.message, p.connection, at = p.level,
        blocks = p.block === nothing ? String[] : [p.block])
end

# The block that shows a name: for a block in another file, the one that uses that file.
function shown_name(m, name)
    prefix = ""
    for part in split(name, '/')
        haskey(m.numbers, part) || break
        b = m.blocks[m.numbers[part]]
        b isa Subsystem || break
        isempty(b.file) || return prefix * part
        m, prefix = b.model, "$prefix$part/"
    end
    return String(name)
end

function check_document(doc, workspace = nothing, place = Place())
    m, problems = build_model(doc; workspace, place)
    found = Any[page_problem(p) for p in problems]

    # Inputs whose connection was rejected above are not reported a second time.
    tried = wired_inputs(doc)
    blocks = Dict{String, Any}()
    for (level, prefix) in all_levels(m)
        elsewhere = !isempty(prefix) && shown_name(m, prefix * "x") != prefix * "x"      # in another file
        for (i, j) in unconnected_inputs(level)
            name, port = prefix * level.names[i], inports(level.blocks[i])[j].name
            "$name.$port" in tried && continue
            push!(found,
                (; level = "incomplete",
                    message = "input `$port` is not connected" *
                              (elsewhere ? " to `$name`" : ""),
                    connection = nothing, at = elsewhere ? "" : prefix, blocks = [shown_name(m, name)]))
        end
        elsewhere && continue
        for (name, b) in zip(level.names, level.blocks)
            blocks[prefix * name] = describe_block(b)
        end
    end
    try
        tags = tag_problems(m)
        flat, _ = flatten(m)
        for (name, reason) in [tags; misplaced_blocks(flat)]
            shown = shown_name(m, name)
            push!(found,
                (; level = "error", message = shown == name ? reason : "`$name`: $reason",
                    connection = nothing, at = "", blocks = [shown]))
        end
        _, loop = find_order(flat)
        isempty(loop) || push!(found,
            (; level = "error", message = describe_loop(flat, loop),
                connection = nothing, at = "",
                blocks = unique(shown_name(m, name) for name in flat.names[loop])))
    catch e         # a loop with no block in it
        e isa ArgumentError || rethrow()
        push!(found, (; level = "error", message = e.msg,
            connection = nothing, at = "", blocks = String[]))
    end
    return (; blocks, problems = found)
end

function wired_inputs(doc, prefix = "", found = Set{String}())
    for c in get_list(doc, "connections", Problem[])
        c isa Table && push!(found, prefix * get_text(c, "to", ""))
    end
    for b in get_list(doc, "blocks", Problem[])
        b isa Table && haskey(b, "blocks") &&
            wired_inputs(b, prefix * get_text(b, "name", "") * "/", found)
    end
    return found
end

# C code for a subsystem, or for the whole model for `nothing`. Only that part has to be complete.
function code_document(s::EditorSession, doc, subsystem, place = Place())
    subsystem isa Union{Nothing, AbstractString} ||
        throw(ArgumentError("`subsystem` must be text"))
    start = subsystem === nothing ? "" : "$subsystem/"
    problems = filter(p -> p.level == "error" || any(startswith(start), p.blocks),
        check_document(doc, s.workspace, place).problems)
    isempty(problems) || return (; problems)
    m, _ = build_model(doc; s.workspace, place)
    isempty(m.blocks) && throw(ArgumentError("the model is empty"))
    inner, prefix = c_scope(m, subsystem)
    try
        check_model(inner)          # a tag may come from outside
    catch e
        e isa ArgumentError || rethrow()
        return (;
            problems = [(; level = "error", message = "cannot write C code: $(e.msg)",
            connection = nothing, at = "", blocks = String[])])
    end
    found = c_problems(first(flatten(inner)))
    isempty(found) || return (;
        problems = [(; level = "error", message = "no C code: $reason",
                        connection = nothing, at = "",
                        blocks = isempty(name) ? String[] : [shown_name(m, prefix * name)])
                    for (name, reason) in found])
    code = c_code(m, subsystem)
    return (;
        files = [(; name = code.name * ".h", text = code.header),
            (; name = code.name * ".c", text = code.source)],
        period = code.period === nothing ? nothing : Float64(code.period))
end

# A software-in-the-loop test of a subsystem, with the settings of a normal run. Both runs are kept for the plots.
function sil_document(s::EditorSession, doc, subsystem, period, place = Place())
    subsystem isa AbstractString ||
        throw(ArgumentError("`subsystem` must be the name of the controller"))
    period isa Union{Nothing, Real} || throw(ArgumentError("`period` must be a number"))
    prepared = prepare_run(s, doc, place)
    haskey(prepared, :problems) && return prepared
    (; m, settings, stop, options, after_step, failure) = prepared
    get(settings, "from", nothing) == "trim" &&
        return failure("a SIL test cannot begin at the trim point, because the C code always starts from its first values; set the run to start from the blocks' own values")
    r = try
        Base.invokelatest(sil_test, m, subsystem; period, stop, after_step, options...)
    catch e
        e isa RunStopped && return (; stopped = true)
        e isa InterruptException && rethrow()
        return failure(message_of(e))
    end
    keep_run!(s, r.model, "model")
    keep_run!(s, r.code, "C code")
    return (; r.passed, r.signals, r.steps, r.period, r.coverage,
        scopes = describe_scopes(m), runs = describe_runs(s))
end

struct RunStopped <: Exception end

# What a run needs, or the problems that stop it.
function prepare_run(s::EditorSession, doc, place)
    @atomic s.stop_run = false          # first, because a request to stop may come at any time from now
    checked = check_document(doc, s.workspace, place)
    isempty(checked.problems) || return (; checked.problems)
    failure(message) = (;
        problems = [(;
        level = "error", message, connection = nothing, at = "", blocks = String[])])

    m, _ = build_model(doc; s.workspace, place)
    isempty(m.blocks) &&
        return failure("the model is empty; drag some blocks onto the canvas first")
    settings = get(doc, "simulation", Dict{String, Any}())
    stop = settings isa Table ? get(settings, "stop", 10.0) : nothing
    stop isa Real && isfinite(stop) && stop > 0 ||
        return failure("the stop time must be a positive number")

    options = try
        solver_options(settings, stop)
    catch e
        e isa ArgumentError || rethrow()
        return failure(e.msg)
    end

    # Yielding lets the server hear a request to stop while the run continues.
    after_step() = (yield(); (@atomic s.stop_run) && throw(RunStopped()); nothing)
    return (; m, settings, stop, options, after_step, failure)
end

# With `go_on`, the run goes on where the last one ended: to the stop time, or if that was reached, as long again.
function run_document(s::EditorSession, doc, place = Place(); go_on = false)
    s.live === nothing || throw(ArgumentError("the model is already running"))
    prepared = prepare_run(s, doc, place)
    haskey(prepared, :problems) && return prepared
    (; m, settings, stop, options, failure) = prepared
    earlier = go_on ? s.finished : nothing
    go_on && earlier === nothing &&
        return failure("there is no run to continue; press Run first")
    pace = get(settings, "pace", 0)
    pace isa Real && isfinite(pace) && pace >= 0 ||
        return failure("the pace must be 0 or more")
    if earlier !== nothing
        reached = final_state(earlier).time
        stop > reached || (stop += reached)
    end
    flat, _ = flatten(m)
    scopes = describe_scopes(m)
    s.live_model = (; scopes,
        run = Ref(0),
        keys = unique(lowercase(key)
        for b in flat.blocks if b isa Keyboard
        for key in (b.increase, b.decrease) if !isempty(key)))
    s.live = live = LiveRun(pace)
    runs = length(s.runs) == 0 ? 0 : last(s.runs).number
    result = try
        from = earlier !== nothing ? earlier :
               get(settings, "from", nothing) == "trim" ?
               trim_document(m, doc, s.workspace) : nothing
        # The model may call functions defined after the editor started. Yielding lets the server hear
        # a request to stop while the run continues.
        new = Base.invokelatest(
            simulate, m; stop, from, live, after_step = yield, options...)
        earlier === nothing ? new : vcat(earlier, new)
    catch e
        # What was shown while it ran is not a result.
        !isempty(s.runs) && last(s.runs).number > runs && pop!(s.runs)
        e isa InterruptException && rethrow()
        return failure(message_of(e))
    finally
        s.live = nothing
    end
    s.finished = result
    !isempty(s.runs) && last(s.runs).number > runs && pop!(s.runs)
    keep_run!(s, result)
    variables = Dict{String, Any}("out" => result)
    for (name, b) in zip(flat.names, flat.blocks)
        b isa ToWorkspace &&
            (variables[b.variable] = (; result.time, values = result["$name.in"]))
    end
    not_set = [name
               for (name, value) in variables if !set_variable(s.workspace, name, value)]
    return (; scopes, not_set, runs = describe_runs(s), stopped = (@atomic live.stopping),
        time = last(result.time), behind = live.behind)
end

const LIVE_WINDOW = 30      # seconds of the model shown while it runs

# What the page sends and asks for while a run goes on: the keys held down, whether to pause, and,
# with `plots`, the latest signals, which it then reads like those of any other run.
function watch_run(s::EditorSession, body)
    live = s.live
    live === nothing && return (; running = false)
    keys = get(body, "keys", nothing)
    keys isa AbstractVector && all(k -> k isa AbstractString, keys) && set_keys!(live, keys)
    paused = get(body, "paused", nothing)
    paused isa Bool && (@atomic live.paused = paused)
    answer = (;
        running = true, paused = (@atomic live.paused), live.behind, s.live_model.keys)
    get(body, "plots", false) === true || return answer
    result = recent_result(live, LIVE_WINDOW)
    result === nothing && return answer
    number = s.live_model.run
    if !isempty(s.runs) && last(s.runs).number == number[]
        s.runs[end] = Run(number[], last(s.runs).name, result)
        get(body, "run", nothing) == number[] &&
            return (; answer..., from = first(result.time), to = last(result.time))
    else
        keep_run!(s, result)
        number[] = last(s.runs).number
    end
    return (; answer..., from = first(result.time), to = last(result.time),
        s.live_model.scopes, runs = describe_runs(s))
end

# The solver chosen in the model file, as options for `simulate`.
function solver_options(settings, stop)
    solver, step = get(settings, "solver", "variable"), get(settings, "step", 0.001)
    solver in VARIABLE_METHODS && return (; maxstep = stop / 500, method = solver)
    solver in FIXED_METHODS ||
        throw(ArgumentError("unknown solver `$solver`; use one of $(quoted_list([VARIABLE_METHODS; FIXED_METHODS]))"))
    step isa Real && isfinite(step) && step > 0 ||
        throw(ArgumentError("the step must be a positive number of seconds"))
    return (; step, method = solver)
end

# Rows to send for a plot. A long one is thinned by keeping the lowest and highest
# point of every stretch, so that no peak is lost.
function points_to_plot(values; stretches = 1000)
    n = Base.size(values, 1)
    n <= 4 * stretches && return collect(1:n)
    keep = Set([1, n])
    for part in Iterators.partition(1:n, cld(n, stretches)), column in eachcol(values)

        push!(keep, part[argmin(view(column, part))], part[argmax(view(column, part))])
    end
    return sort!(collect(keep))
end
