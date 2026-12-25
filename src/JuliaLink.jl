"""
    JuliaLink

Block-diagram modelling and simulation of dynamic systems.

Models can be built in code or in the graphical editor (`open_editor()`), then simulated.
Sampled blocks are not supported yet.
See `docs/design/001-engine.md` for the design.
"""
module JuliaLink

using LinearAlgebra: mul!
import HTTP, JSON, Random, TOML
using OrdinaryDiffEqTsit5: Tsit5
using SciMLBase: ODEProblem, ReturnCode, check_error, derivative_discontinuity!, init, step!

export AbstractBlock, Port, Continuous, Periodic, check_block
export Model, add!, connect!, check_model, execution_order
export simulate, SimulationResult
export open_editor, load_model, save_model, register_block!, Setting
export Constant, Demux, Gain, Integrator, Mux, Product, Saturation, Scope, Sine, Step, Sum, TransferFunction

include("interface.jl")
include("check.jl")
include("blocks/basic.jl")
include("blocks/math.jl")
include("blocks/routing.jl")
include("blocks/linear.jl")
include("model.jl")
include("order.jl")
include("compile.jl")
include("simulate.jl")
include("library.jl")
include("workspace.jl")
include("modelfile.jl")
include("editor.jl")
include("precompile.jl")

end
