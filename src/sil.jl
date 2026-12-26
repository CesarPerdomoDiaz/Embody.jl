# Software-in-the-loop (SIL) testing: docs/design/003-c-code.md.
#
# The generated C is compiled into a small program of its own. In a simulation a `CProgram` block takes the
# place of the controller, and sends its inputs to that program at every sample.

"""
    sil_test(model, subsystem = nothing; stop, tolerance = 1e-6, period = nothing, coverage = true, options...)

Test the C code of a controller by software in the loop (SIL). The model is run twice: once with the
controller `subsystem` as it is, and once with its compiled C code in its place, controlling the rest of the
model. The test passes if the inputs and outputs of the controller are the same in both at every step.

```julia
r = sil_test(load_model("motor.toml"), "controller"; stop = 3)
r.passed
plot_signals(["model" => r.model, "C code" => r.code], "controller.voltage")
```

It returns a [`SILResult`](@ref). `tolerance` is the largest difference allowed, as a part of the largest value
of each signal. In both runs the controller reads its inputs once per step, as it would on its processor.

With `coverage`, the result also says which lines of the C never ran, and which decisions only ever went one
way. Change the model or its inputs until they do, or that code is not tested. This needs gcc.

`subsystem` is named as in [`generate_c`](@ref). Without it the whole model is the controller, and `inputs`
gives the values of its `Inport` blocks. `period` is needed only for a controller without any sample time. The
other options are those of [`simulate`](@ref), except `from` and `save`.

A C compiler is needed: `gcc`, `clang` or `cc` in the path, the one in the environment variable `CC`, or on
Windows a `gcc` in WSL. A test on the computer says nothing about the speed or the wiring of the real processor.
"""
function sil_test(m::Model, subsystem = nothing; options...)
    test_code(m, subsystem, c_code(m, subsystem); options...)
end

function test_code(m::Model, subsystem, code::CCode; tolerance::Real = 1e-6,
        period = nothing, coverage::Bool = true, options...)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError("`tolerance` must be 0 or a positive number, got $tolerance"))
    haskey(options, :stop) ||
        throw(ArgumentError("give a `stop` time, such as `stop = 10`"))
    for (name, reason) in (:from => "the C code always starts from its first values",
        :save => "the test compares signals that must be kept")
        haskey(options, name) &&
            throw(ArgumentError("`$name` cannot be used here: $reason"))
    end
    rate = if code.period === nothing
        period === nothing &&
            throw(ArgumentError("the controller has no sample time; choose how often it runs, such as `period = 0.01`"))
        Periodic(period)
    else
        period === nothing || Periodic(period).period == code.period ||
            throw(ArgumentError(
                "the controller runs every $(Float64(code.period)) s, so `period` cannot be $period"))
        Periodic(code.period)
    end
    subsystem === nothing && ((m, subsystem) = around_controller(m))
    path = split(string(subsystem), '/')
    inner, _ = c_scope(m, subsystem)

    compiler = find_c_compiler()
    mktempdir() do folder
        compile_controller(compiler, folder, code)
        model = simulate(replace_controller(m, path, b -> hold_inputs(b, rate)); options...)
        program = CProgram(inner, rate, start_program(compiler, folder, program_name(code)))
        result = try
            simulate(replace_controller(m, path, _ -> program); options...)
        finally
            stop_program(program)
        end
        ports = unique(string(p.name) for p in (outports(program)..., inports(program)...))
        signals = [compare_samples(
                       model, result, "$(join(path, '/')).$port", rate, tolerance)
                   for port in ports]
        found = coverage ? measure_coverage(compiler, folder, code, program.messages) :
                nothing
        return SILResult(all(s -> s.largest <= s.allowed, signals), signals,
            length(program.messages), Float64(rate.period), found, model, result)
    end
end

"""
    SILResult

What [`sil_test`](@ref) found:

- `passed`: whether all signals agree
- `signals`: for each input and output of the controller, its `name`, the `largest` difference, the time `at`
  which it was, and the difference `allowed`
- `steps`: how often the C code ran, every `period` seconds
- `coverage`: `nothing` if it was not measured, or else `lines` and `lines_run`, `branches` and `branches_taken`,
  and a list `missed` with the `line`, `text` and `reason` for each line that was not fully tested
- `model` and `code`: the [`SimulationResult`](@ref) of each run
"""
struct SILResult
    passed::Bool
    signals::Vector{@NamedTuple{
        name::String, largest::Float64, at::Float64, allowed::Float64}}
    steps::Int
    period::Float64
    coverage::Union{Nothing, NamedTuple}
    model::SimulationResult
    code::SimulationResult
end

function Base.show(io::IO, ::MIME"text/plain", r::SILResult)
    lines = ["SIL test $(r.passed ? "passed" : "FAILED"): " *
             "the C code ran $(r.steps) steps of $(neat(r.period)) s"]
    rows = [[s.name, s.largest <= s.allowed ? "same" : "DIFFERS", neat(s.largest),
                s.largest > 0 ? "$(neat(s.at)) s" : "", neat(s.allowed)] for s in r.signals]
    append!(lines,
        ["",
            table_lines(
                ["Signal", "Result", "Largest difference", "At", "Allowed"], rows; right = 3:5)...])
    c = r.coverage
    if c === nothing
        push!(lines, "", "  Coverage was not measured")
    else
        push!(lines,
            "",
            "  Coverage: $(c.lines_run) of $(c.lines) lines, " *
            "$(c.branches_taken) of $(c.branches) branches")
        missed = [[string(v.line), v.reason, v.text] for v in c.missed]
        isempty(missed) || append!(lines,
            ["",
                table_lines(
                    ["Line", "Not tested fully", "Code"], missed; right = 1:1, most = 20)...])
        length(missed) > 20 && push!(lines, "  `coverage.missed` has them all")
    end
    print_lines(io, lines)
end
function Base.show(io::IO, r::SILResult)
    print(io, "SILResult(", r.passed ? "passed" : "failed", ")")
end

# The largest difference of a signal at the samples, just after the C code has run.
function compare_samples(model, code, name, rate, tolerance)
    start, stop = first(model.time), last(model.time)
    ticks, times = sample_ticks(rate.period, [1], start, stop)
    rows(r) = [searchsortedlast(r.time, t) for t in times]
    a, b = model.values[signal_slot(model, name).range, rows(model)],
    code.values[signal_slot(code, name).range, rows(code)]
    difference = abs.(a .- b)
    worst = argmax(difference)
    # Rounding can leave a tiny value in place of a 0.
    allowed = max(1e-12, tolerance * max(maximum(abs, a), maximum(abs, b)))
    return (;
        name = String(name), largest = difference[worst], at = times[worst[2]], allowed)
end

# ---- The models of the two runs ----

# Put a model that is itself the controller into one with the same inputs and outputs.
function around_controller(m::Model)
    outer, name = Model(m.name), "controller"
    while haskey(m.numbers, name)
        name *= "_"
    end
    add!(outer, name, m)
    for (block, b) in zip(m.names, m.blocks)
        b isa Union{Inport, Outport} || continue
        add!(outer, block, b)
        connect!(outer, b isa Inport ? "$block.out" => "$name.$block" :
                        "$name.$block" => "$block.in")
    end
    return outer, name
end

# A copy of the model with `change` made to the subsystem at `path`.
function replace_controller(m::Model, path, change)
    m, k = copy(m), m.numbers[first(path)]
    b = m.blocks[k]
    m.blocks[k] = length(path) == 1 ? change(b) :
                  Subsystem(replace_controller(b.model, path[2:end], change);
        b.runs, b.states, b.outputs, b.file, b.variables)
    return m
end

# The same subsystem, but it reads its inputs only at its samples.
function hold_inputs(b::Subsystem, rate)
    m = copy(b.model)
    for i in inner_ports(b, Inport)
        name = m.names[i] * "_held"
        while haskey(m.numbers, name)
            name *= "_"
        end
        add!(m, name, ZeroOrderHold(rate.period; size = m.blocks[i].size))
        k = length(m.blocks)
        for (target, source) in collect(m.sources)
            source == (i, 1) && (m.sources[target] = (k, 1))
        end
        m.sources[(k, 1)] = (i, 1)
    end
    return Subsystem(m; b.runs, b.states, b.outputs, b.file, b.variables)
end

# ---- The C code as a block ----

# The engine may evaluate a block several times at one sample, until the signals settle. So the program tries
# each step on a copy of the state, and keeps that copy only when the next message says so.
mutable struct CProgram{I <: Tuple, O <: Tuple} <: AbstractBlock
    const inputs::I
    const outputs::O
    const through::Vector{Bool}         # inputs that some output depends on immediately
    const rate::Periodic
    const process::Base.Process
    const errors::IOBuffer
    const messages::Vector{String}      # the inputs of every step that counted
    last::Vector{Float64}               # the inputs of the last try
    result::Vector{Float64}             # and its outputs
    keep::Bool                          # whether that try counted
end

function CProgram(inner::Model, rate, (process, errors))
    as_block = Subsystem(inner)
    ins, outs = inports(as_block), outports(as_block)
    return CProgram(ins, outs, reaches_output(inner), rate, process,
        errors, String[], [NaN], Float64[], false)
end

inports(b::CProgram) = b.inputs
outports(b::CProgram) = b.outputs
sample_time(b::CProgram) = b.rate
feedthrough(b::CProgram) = Tuple(b.through)

# For each Inport, whether any Outport depends on it immediately.
function reaches_output(m::Model)
    flat, _ = flatten(m)
    found = findall(b -> b isa Outport, flat.blocks)
    for i in found, j in feedthrough_sources(flat, i)       # it grows meanwhile

        j in found || push!(found, j)
    end
    return [i in found for i in findall(b -> b isa Inport, flat.blocks)]
end

function outputs!(y, b::CProgram, x, z, u, t)
    # The others are not known yet. They cannot change the outputs, and are sent before the step counts.
    try_step!(b,
        reduce(vcat,
            (b.through[k] ? vec(collect(u[k])) : zeros(length(u[k])) for k in eachindex(u));
            init = Float64[]))
    offset = 0
    for part in y
        copyto!(part, 1, b.result, offset + 1, length(part))
        offset += length(part)
    end
    return nothing
end

function update!(znext, b::CProgram, x, z, u, t)
    try_step!(b, reduce(vcat, (vec(collect(v)) for v in u); init = Float64[]))
    push!(b.messages, join(b.last, ' '))
    b.keep = true
    return nothing
end

function try_step!(b::CProgram, inputs)
    !b.keep && isequal(inputs, b.last) && return
    answer = try
        println(b.process, b.keep ? "1 " : "0 ", join(inputs, ' '))
        readline(b.process)
    catch e
        e isa Base.IOError || rethrow()
        ""
    end
    if isempty(answer)
        wait(b.process)
        error("the C code stopped after $(length(b.messages)) steps. " *
              strip(String(take!(b.errors))))
    end
    b.result, b.last, b.keep = parse.(Float64, split(answer)), inputs, false
    return
end

function stop_program(b::CProgram)
    try
        close(b.process.in)             # it then ends by itself
    catch
    end
    timedwait(() -> process_exited(b.process), 3) === :ok || kill(b.process)
    close(b.process)
end

# The program around the C code. Each line it reads has whether to keep the last step, and the inputs.
program_name(code::CCode) = "$(code.name)_sil"
function program_source(code::CCode)
    n = code.name
    fields(list, start) = [(replace(v.name, r"^\w+->" => start * "."), v)
                           for (_, v) in list]
    numbers(list, start) = [at(CSignal(name, v.size), k)
                            for (name, v) in fields(list, start)
                            for k in 0:(c_length(v) - 1)]
    return """
        #include <stdio.h>
        #include <string.h>
        #include "$n.h"

        static int read_number(double *v)
        {
            return scanf("%lf", v) == 1;
        }

        static void write_number(double v)
        {
            if (v != v) printf("nan ");
            else printf("%.17g ", v);
        }

        int main(void)
        {
            $(n)_state state, next;
            $(n)_input input;
            $(n)_output output;
            int keep;
            // Memory is not 0 at the start of a real program either.
            memset(&state, 0x55, sizeof state);
            memset(&output, 0x55, sizeof output);
            memset(&input, 0, sizeof input);
            $(n)_init(&state);
            next = state;
            while (scanf("%d", &keep) == 1) {
        $(join(("        if (!read_number(&$v)) return 1;\n" for v in numbers(code.inputs, "input"))))
                if (keep) state = next;
                next = state;
                $(n)_step(&next, &input, &output);
        $(join(("        write_number($v);\n" for v in numbers(code.outputs, "output"))))
                printf("\\n");
                fflush(stdout);
            }
            return 0;
        }
        """
end

# ---- The compiler ----

struct CCompiler
    prefix::Vector{String}              # before every command, to run it in WSL
    name::String
end

const NO_COMPILER = "a SIL test needs a C compiler, and none was found. Install gcc or clang and put it in the path" *
                    (Sys.iswindows() ? ", or install gcc in WSL" : "") *
                    ", then restart Julia"

function find_c_compiler()
    for name in (get(ENV, "CC", ""), "gcc", "clang", "cc")
        isempty(name) || Sys.which(name) === nothing || return CCompiler(String[], name)
    end
    wsl = CCompiler(["wsl.exe", "-e"], "gcc")
    Sys.iswindows() && Sys.which("wsl.exe") !== nothing &&
        first(run_tool(wsl, tempdir(), ["gcc", "--version"])) && return wsl
    throw(ArgumentError(NO_COMPILER))
end

in_folder(c::CCompiler, folder, words) = Cmd(Cmd([c.prefix; words]); dir = folder)

# Whether a command worked, and what it wrote.
function run_tool(c::CCompiler, folder, words; input = devnull)
    text = IOBuffer()
    worked = try
        success(pipeline(in_folder(c, folder, words); stdin = input, stdout = text, stderr = text))
    catch e
        e isa Base.IOError || rethrow()
        false
    end
    return worked, String(take!(text))
end

# Do not let the compiler join a multiplication and an addition, which would round differently.
const SIL_FLAGS = ["-std=c99", "-ffp-contract=off"]
const SIL_CHECKS = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]

function compile_controller(c::CCompiler, folder, code::CCode)
    name = program_name(code)
    write(joinpath(folder, code.name * ".h"), code.header)
    write(joinpath(folder, code.name * ".c"), code.source)
    write(joinpath(folder, name * ".c"), program_source(code))
    build(flags) = run_tool(c,
        folder,
        [c.name; SIL_FLAGS; flags; code.name * ".c"; name * ".c"; "-o"; name * ".exe";
         "-lm"])
    # The checks find wrong use of memory. Not every compiler has them.
    first(build(["-O2"; SIL_CHECKS])) &&
        first(run_tool(c, folder, program_words(c, folder, name))) && return
    worked, text = build(["-O2"])
    worked || error("the C code could not be compiled:\n$text")
    return
end
function program_words(c, folder, name)
    isempty(c.prefix) ? [joinpath(folder, name * ".exe")] : ["./$name.exe"]
end

function start_program(c::CCompiler, folder, name)
    errors = IOBuffer()
    return open(pipeline(in_folder(c, folder, program_words(c, folder, name)); stderr = errors), "r+"),
    errors
end

# ---- Coverage ----

# Run the same steps again in a program that counts them. It is separate because the test itself also
# tries steps that do not count. Returns `nothing` if the compiler cannot do this.
function measure_coverage(c::CCompiler, folder, code::CCode, messages)
    name = "$(code.name)_coverage"
    first(run_tool(c,
        folder,
        [c.name; SIL_FLAGS; "-O0"; "--coverage"; "-c"; code.name * ".c"; "-o";
         code.name * ".o"])) &&
    first(run_tool(c,
        folder,
        [c.name; SIL_FLAGS; "--coverage"; code.name * ".o"; program_name(code) * ".c"; "-o";
         name * ".exe"; "-lm"])) || return nothing
    steps = IOBuffer(join(("1 $m\n" for m in messages)))
    first(run_tool(c, folder, program_words(c, folder, name); input = steps)) ||
        return nothing
    first(run_tool(c, folder, ["gcov", "-b", "-c", code.name * ".o"])) || return nothing
    report = joinpath(folder, code.name * ".c.gcov")
    return isfile(report) ? read_coverage(readlines(report)) : nothing
end

function read_coverage(report)
    lines = lines_run = branches = branches_taken = 0
    missed = @NamedTuple{line::Int, text::String, reason::String}[]
    line, text, ran = 0, "", false
    for row in report
        found = match(r"^\s*(\d+\*?|#####|=====|-):\s*(\d+):(.*)$", row)
        if found !== nothing
            count = found[1]
            line, text, ran = parse(Int, found[2]), String(strip(found[3])),
            isdigit(first(count))
            (count == "-" || line == 0) && continue
            lines += 1
            ran ? (lines_run += 1) : push!(missed, (; line, text, reason = "never ran"))
        elseif startswith(row, "branch")
            branches += 1
            if occursin(r"taken [1-9]", row)
                branches_taken += 1
            elseif ran && !(!isempty(missed) && last(missed).line == line)
                push!(missed, (; line, text, reason = "a decision never went both ways"))
            end
        end
    end
    return (; lines, lines_run, branches, branches_taken, missed)
end
