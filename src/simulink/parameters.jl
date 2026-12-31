# Reads the values of variables from a MATLAB® script, such as `RADIUS = 0.323 / 2;`. The script is never run: only
# assignments and `if` are followed. A variable whose value is not certain is left out, with the reason.

mutable struct ParameterReader
    statements::Vector{Pair{Int, String}}       # number of the line => text
    k::Int                                      # the one that comes next
    given::Any                                  # name => value of what is known before, or `NotDefined()`
    values::Dict{String, Any}
    unclear::Dict{String, String}               # variables without a certain value => why
    unused::Vector{Int}                         # lines that were not understood
    # How to read what comes after this: `:skip` after a `return`, or why all of it is uncertain.
    rest::Union{Nothing, Symbol, String}
end

"""
The values of the variables that a MATLAB script sets, those that are not certain with the reason, and the lines that
were not understood. `given(name)` is the value that a variable has before, or `NotDefined()`.
"""
function read_parameters(text::AbstractString, given = name -> NotDefined())
    reader = ParameterReader(matlab_statements(text), 1, given, Dict(), Dict(), Int[], nothing)
    any(((_, statement),) -> first_word(statement) == "classdef", reader.statements) &&
        throw(ArgumentError("this file defines a class, and not the values of variables"))
    !isempty(reader.statements) && first_word(last(first(reader.statements))) == "function" &&
        throw(ArgumentError("this file defines a function; choose a script that sets the variables"))
    while reader.k <= length(reader.statements)
        read_block!(reader, :run)
        # An `end` too many. What follows may belong to something else.
        reader.k <= length(reader.statements) && next_statement!(reader)
    end
    return (; reader.values, reader.unclear, unused = unique!(sort!(reader.unused)))
end

# The statements of a script, without comments. They end with a line, `;` or `,`, but not inside brackets.
function matlab_statements(text)
    statements, statement, line, start = Pair{Int, String}[], IOBuffer(), 1, 1
    brackets, quoted, before, comment_blocks = 0, nothing, ' ', 0
    function finish!()
        found = strip(String(take!(statement)))
        isempty(found) || push!(statements, start => found)
        before = ' '
    end
    lines = split(replace(text, "\ufeff" => "", "\r\n" => "\n", '\r' => '\n'), '\n')
    for (number, content) in enumerate(lines)
        strip(content) in ("%{", "#{") && (comment_blocks += 1; continue)
        if comment_blocks > 0
            strip(content) in ("%}", "#}") && (comment_blocks -= 1)
            continue
        end
        goes_on, quoted, k = false, nothing, firstindex(content)
        while k <= lastindex(content)
            char = content[k]
            position(statement) == 0 && (start = number)
            if quoted !== nothing
                char == quoted && (quoted = nothing)
            elseif char == '%'
                break
            elseif startswith(SubString(content, k), "...")
                goes_on = true
                break
            elseif char == '"' || char == '\'' && !(isletter(before) || isdigit(before) || before in "_)]}'.")
                quoted = char                   # otherwise it transposes
            elseif char in "([{"
                brackets += 1
            elseif char in ")]}"
                brackets = max(0, brackets - 1)
            elseif char in ";," && brackets == 0
                finish!()
                k = nextind(content, k)
                continue
            end
            print(statement, char)
            before = char
            k = nextind(content, k)
        end
        if goes_on
            print(statement, ' ')
        elseif brackets > 0
            print(statement, '\n')              # a new row of a matrix
        else
            finish!()
        end
        before = ' '
    end
    finish!()
    brackets == 0 || throw(ArgumentError("a bracket is not closed in line $start"))
    return statements
end

# The first word, but nothing for `name = value`.
first_word(statement) = something(match(r"^[A-Za-z]\w*+(?!\s*=(?!=))|", statement)).match
next_statement!(reader) = (reader.k += 1; reader.statements[reader.k - 1])

const MATLAB_LOOPS = ("for", "parfor", "while", "switch", "try", "spmd", "function")
const MATLAB_BLOCK_ENDS = ("end", "else", "elseif", "case", "otherwise", "catch")
# These change no variables.
const HARMLESS_COMMANDS = ("clc", "close", "format", "disp", "fprintf", "figure", "more", "warning", "addpath", "hold")

# Read up to the end of a block, or of the file. `mode` is `:run`, `:skip` for a branch that is not
# taken, or the reason why it is not certain whether these statements run.
function read_block!(reader, mode)
    while reader.k <= length(reader.statements)
        line, statement = reader.statements[reader.k]
        word = first_word(statement)
        word in MATLAB_BLOCK_ENDS && return
        reader.k += 1
        now = mode == :run ? something(reader.rest, :run) : mode
        if word == "if"
            read_if!(reader, line, chopprefix(statement, "if"), now)
        elseif word in MATLAB_LOOPS
            why = "it is set in a `$word` block, in line $line"
            now == :skip || word == "function" || forget_all!(reader, statement, why)
            inside = now == :skip || word == "function" ? :skip : why
            read_block!(reader, inside)
            while reader.k <= length(reader.statements)
                last_word = first_word(last(next_statement!(reader)))
                last_word == "end" && break
                read_block!(reader, inside)
            end
        elseif now != :skip
            read_statement!(reader, line, statement, now)
        end
    end
end

function read_if!(reader, line, condition, mode)
    taken = false
    while true
        branch = if mode != :run
            mode
        elseif taken
            :skip
        else
            try
                taken = is_true(reader, condition)
                taken ? :run : :skip
            catch err
                err isa ArgumentError || rethrow()
                # From here on, no branch is certain.
                mode = "it depends on the `if` in line $line, where $(err.msg)"
            end
        end
        branch isa String && forget_all!(reader, condition, branch)
        read_block!(reader, branch)
        reader.k <= length(reader.statements) || throw(ArgumentError("the `if` in line $line has no `end`"))
        line, statement = next_statement!(reader)
        word = first_word(statement)
        word == "elseif" || word == "else" || return
        condition = word == "else" ? "1" : chopprefix(statement, "elseif")
    end
end

function look_up(reader::ParameterReader, name)
    haskey(reader.unclear, name) && return NotDefined()
    return haskey(reader.values, name) ? reader.values[name] : reader.given(name)
end

# The value of an expression here is worked out by `evaluate(expression, lookup)`.
function work_out(reader, text, evaluate)
    expression = translate_matlab(text)
    absent = filter(name -> look_up(reader, name) isa NotDefined, variables_in(expression))
    isempty(absent) || throw(ArgumentError("there is no value for $(quoted_list(absent))"))
    return evaluate(expression, name -> look_up(reader, name))
end

function is_true(reader, condition)
    truth(node, lookup) =
        if node isa Expr && node.head == :&&
            truth(node.args[1], lookup) && truth(node.args[2], lookup)
        elseif node isa Expr && node.head == :||
            truth(node.args[1], lookup) || truth(node.args[2], lookup)
        elseif node isa Expr && node.head == :call && node.args[1] == :!
            !truth(node.args[2], lookup)
        else
            value = expression_value(node, lookup)
            value isa Real || throw(ArgumentError("the condition is not a single value"))
            value != 0
        end
    return work_out(reader, condition, (expression, lookup) -> truth(parse_expression(expression), lookup))
end

function read_statement!(reader, line, statement, mode)
    word = first_word(statement)
    if (found = match(r"^([A-Za-z]\w*)\s*=(?!=)(.*)$"s, statement)) !== nothing
        name, text = String(found[1]), strip(found[2])
        mode == :run || return forget!(reader, name, mode)
        try
            # Rows and columns are the same here, as for signals.
            value = as_signal(work_out(reader, text, evaluate_expression))
            reader.values[name] = value
            delete!(reader.unclear, name)
        catch err
            err isa ArgumentError || rethrow()
            forget!(reader, name, "line $line cannot be worked out: $(err.msg)")
        end
    elseif (found = match(r"^\[([^\]]*)\]\s*=(?!=)", statement)) !== nothing
        for name in eachmatch(r"[A-Za-z]\w*", found[1])
            forget!(reader, name.match, "line $line sets several variables at once")
        end
    elseif (found = match(r"^([A-Za-z]\w*)\s*[({.][^'\"]*?(?<![=~<>!])=(?!=)", statement)) !== nothing
        forget!(reader, found[1], "line $line sets only a part of it")
    elseif word in ("clear", "clearvars")
        # Without names, or with options, it may clear everything.
        names = split(chopprefix(statement, word))
        all(name -> occursin(r"^[A-Za-z]\w*$", name) && name != "all", names) && !isempty(names) ||
            (names = collect(keys(reader.values)))
        foreach(name -> forget!(reader, name, "it is cleared in line $line"), names)
    elseif word == "return" && !occursin('(', statement)
        if mode == :run
            reader.rest = :skip
        else
            reader.rest = "the script may already end in line $line"
        end
    elseif !(word in HARMLESS_COMMANDS)
        push!(reader.unused, line)
    end
    return nothing
end

function forget!(reader, name, why)
    delete!(reader.values, name)
    reader.unclear[name] = why
end
# Every variable that this text could set.
function forget_all!(reader, text, why)
    for found in eachmatch(r"([A-Za-z]\w*)\s*=(?!=)", text)
        forget!(reader, found[1], why)
    end
end

"A value in the form that MATLAB and the dialogs of the editor read."
matlab_text(value::Union{Real, AbstractVector}) = toml_value(value)
matlab_text(value::AbstractMatrix) = "[" * join((join(toml_value.(row), ", ") for row in eachrow(value)), "; ") * "]"
