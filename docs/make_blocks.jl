# Writes docs/blocks.md from what the package knows about its blocks. Run it after changing one:
#
#   julia --project=. docs/make_blocks.jl
using SimulationLink
using SimulationLink: LIBRARY, describe_size, inports, outports, toml_value

function block_reference()
    io = IOBuffer()
    println(
        io, """
    # Block reference

    Every block, with its settings as shown in the editor. The name in brackets is the one
    used in model files. For help on using a block in code, type `?Gain` at the Julia prompt.

    Ports are those of a block with its default settings; some settings add or remove ports.

    This page is written by `docs/make_blocks.jl`. Do not edit it by hand.""")
    clean(text) = replace(text, "|" => "\\|", "\n" => " ")
    value(v) = v === nothing ? "automatic" :
               v == () ? "scalar" :
               v == "" ? "blank" :
               v isa AbstractDict ? "none" :
               v isa Function ? "`$(nameof(v))`" :
               v isa AbstractMatrix ?
               "`[" * join((join(row, ", ") for row in eachrow(v)), "; ") * "]`" :
               v isa AbstractString ? "`$v`" :
               "`$(toml_value(v isa Tuple ? collect(v) : v))`"
    ports(list) = isempty(list) ? "none" :
                  join(
        ("`$(p.name)`" * (p.size == () ? "" : " ($(describe_size(p.size)))") for p in list),
        ", ")
    for category in unique(t.category for t in LIBRARY)
        println(io, "\n## ", category)
        for t in LIBRARY
            t.category == category || continue
            block = t.build((s.default for s in t.settings)...)
            println(io,
                "\n### ",
                t.name,
                "\n\n",
                t.summary,
                ".\n\n",
                t.type == Subsystem ?
                "Its ports are the `Inport` and `Outport` blocks inside, and `enable` or `trigger` if it does not always run." :
                "Inputs: $(ports(inports(block))). Outputs: $(ports(outports(block))).")
            isempty(t.settings) && continue
            println(io, "\n| Setting | Default | Meaning |\n|---|---|---|")
            for s in t.settings
                choices = isempty(s.options) ? "" :
                          ". One of " * join(("`$(clean(o))`" for o in s.options), ", ")
                println(io, "| ", clean(s.label), " (`", s.name, "`) | ",
                    clean(value(s.default)), " | ", clean(s.help), choices, " |")
            end
        end
    end
    return String(take!(io))
end

abspath(PROGRAM_FILE) == @__FILE__() &&
    write(joinpath(@__DIR__, "blocks.md"), block_reference())
