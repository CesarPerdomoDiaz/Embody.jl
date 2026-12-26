# SimulationLink

An open source block-diagram modelling and simulation tool in Julia, aimed at
aerospace control systems and flight dynamics.

**Status:** early development, and the interface may change. Models, continuous or sampled
at fixed rates, can be built in the graphical editor or in Julia code, simulated, trimmed and
linearised. A six degree of freedom aircraft is included as an example.

SimulationLink is an independent project, not connected with or endorsed by MathWorks.
MATLAB and Simulink are trademarks of The MathWorks, Inc.

## Install

You need [Julia](https://julialang.org/downloads/) 1.10 or later. At the Julia prompt:

```julia
using Pkg
Pkg.add(url = "https://github.com/aryanptel/SimulationLink.jl")
```

The first time takes several minutes, while Julia downloads and compiles packages. They need
about 1 GB of disk space. To get a newer version later, use `Pkg.update("SimulationLink")`.

## The editor

```julia
using SimulationLink
open_editor()
```

This opens the editor in its own window, using Edge or Chrome if installed and
your default browser otherwise. Pick **Examples → motor speed** and press **Run**.
Use `open_editor("motor.toml")` to work on a particular file.

**Examples → digital motor control** is a fuller demo: a DC motor driven by a
controller that samples every 10 ms, with a 24 V limit. The motor speeds up to
100 rad/s, and a load at 1 second slows it until the controller recovers. Double-click
`motor` and `controller` to look inside, and try other values of `Kp`, `Ki` and `Ts`.

The editor and the Julia prompt share one workspace, like Simulink and MATLAB:

```julia
Kp = 3                  # type Kp in a block to use it; run again after changing it
out.time                # after a run, `out` holds the results
out["speed.in"]         # the signal shown by the scope named "speed"
```

A variable stored in the model wins over one of the same name in the workspace. Store
the values a model needs in the model if others should be able to run it.

Everything stays on your computer. Models are saved as readable TOML files, which
also work from Julia: `simulate(load_model("motor.toml"); stop = 5)`.

## Example in code

A step that switches on at 1 second, fed into an integrator, gives a ramp:

```julia
using SimulationLink

m = Model("ramp")
add!(m, "step", Step(time = 1))
add!(m, "x", Integrator())
add!(m, "scope", Scope())
connect!(m, "step.out" => "x.in")
connect!(m, "x.out" => "scope.in")

result = simulate(m; stop = 5)
result.time          # times in seconds
result["scope.in"]   # the ramp, ending at 4.0
```

## Blocks

Type `?Gain` in Julia for help on a block.

| Group | Blocks |
|---|---|
| Sources | `Constant`, `Step`, `Sine`, `Clock` |
| Maths | `Gain`, `Sum`, `Product`, `Abs`, `Sqrt`, `Trigonometry`, `MathFunction`, `MinMax`, `DotProduct`, `CrossProduct` |
| Control | `PID` (continuous or sampled, with limits and anti-windup) |
| Limits and logic | `Saturation`, `RateLimiter`, `DeadZone`, `Switch`, `Compare`, `Logic` |
| Tables | `Lookup1D`, `Lookup2D` |
| Dynamics | `Integrator` (with limits and reset), `Derivative`, `TransferFunction`, `StateSpace`, `LowPassFilter`, `TimeDelay` |
| Sampled | `ZeroOrderHold`, `UnitDelay`, `DiscreteIntegrator`, `DiscreteTransferFunction`, `DiscreteStateSpace` |
| Routing | `Mux`, `Demux`, `Selector`, `BusCreator`, `BusSelector` |
| Subsystems | `Subsystem`, `Inport`, `Outport` |
| Viewing | `Scope`, `ToWorkspace` |
| Your own | `Formula`, `JuliaFunction` |

### Your own calculations

For one line, type it into a `Formula` block, such as `0.5 * rho * V^2 * S` with the
inputs `rho, V, S`. For anything longer, write a Julia function and give its name to a
`JuliaFunction` block, which works like the MATLAB Function block:

```julia
function lift(V, alpha)
    q = 0.5 * 1.225 * V^2
    return 16 * q * 5.7 * alpha, q      # two outputs: L, q
end
```

The function stays in your own Julia session or file. A model stores only its name, so
opening a model from someone else never runs code that came with it.

### Subsystems

Select blocks and press **Ctrl+G** to put them into one block. Double-click it to go
inside, and use the path above the diagram to come back. In code, build a model with
`Inport` and `Outport` blocks and `add!` it to another. Signals inside are named by
their path: `out["controller/gain.out"]`.

### Keeping signals

A `ToWorkspace` block stores a signal in a variable of its own after a run. In code,
`simulate(m; stop = 5, save = ["x.out"])` keeps only the signals you name, and
`save_csv("run.csv", result)` writes them to a file.

### Choosing a solver

By default the solver chooses its steps to meet an error tolerance. If a run is slow
because the model mixes very fast and very slow parts, such as a quick actuator on a slow
aircraft, choose **Variable: stiff** in the toolbar, or in code:

```julia
simulate(m; stop = 5, method = "stiff")
```

It can be 100 times faster on such a model, and is slower on others. Try both if unsure.
It is like `ode15s` or `ode23t` in Simulink.

For steps of equal
length, choose a fixed solver and a step in the toolbar, or in code:

```julia
simulate(m; stop = 5, step = 0.001, method = "rk4")     # or "heun", "euler"
```

The error is then not controlled, so compare with a shorter step.

### Trim and linearise

**Trim** finds a steady operating point, and **linearise** gives the matrices `A`, `B`, `C`
and `D` for small changes about it. Use **Trim / linearise** in the toolbar, or code:

```julia
examples = joinpath(pkgdir(SimulationLink), "examples")     # the models that come with the package
m = load_model(joinpath(examples, "digital_motor_control.toml"))
p = trim(m; free = ["target.out"], targets = ["motor.speed" => 90])
p["controller.voltage"]                                 # what it takes to hold 90 rad/s

plant = linearise(m, "controller.voltage", "motor.speed"; at = p, open_loop = true)
plant.A, plant.poles
simulate(m; from = p, stop = 2)                         # a run beginning there
```

**Bode and step plots** of the linear model appear in the same window. Point at a curve to read
it. In code, the numbers come from:

```julia
r = frequency_response(plant)      # r.frequency (rad/s), r.magnitude (dB), r.phase (degrees)
s = step_response(plant)           # s.time, s.response
r.magnitude[:, 1, 1]               # first output, first input
```

A step is 1 in the input's own unit, so 1 radian for an elevator, and the linear model does not know that this is
far too much. Scale the result: 0.01 radian gives 0.01 times the curve.

`Inport` and `Outport` blocks in the top diagram mark the inputs and outputs of the whole
model, so that `linearise(m; at = p)` needs no names. An `Inport` there is 0 in a run,
unless trim or your script gives it a value.

### Working from a script, as with Simulink

Build a harness: a diagram with an `Inport` for each input of your system and an `Outport`
for each output. Right-click a wire to mark it as a **linear analysis point**. Then do the
rest in a script, by the name of the file:

```julia
harness = joinpath(pkgdir(SimulationLink), "examples", "aircraft_trim_harness.toml")
parameters = (mass = 1200,)                      # replaces values for these calls only

spec = operspec(harness; parameters)
spec.states["aircraft/altitude"].known = true    # keep the value in the model
spec.outputs["speed"].y = 60                     # wanted
spec.outputs["speed"].known = true
spec.inputs["throttle"].min = 0                  # limits
spec.inputs["throttle"].max = 1
op = findop(harness, spec; parameters)           # shows a report

sys = linearise(harness, op; parameters)         # between the marked points

t = 0:0.02:20
u = [op["elevator"] + (1 <= x < 2 ? -0.01 : 0.0) for x in t]
out = sim(harness; inputs = ["elevator" => (t, u)], from = op, stop = 20, parameters)
out["speed"]
```

[examples/aircraft_trim.jl](examples/aircraft_trim.jl) is this as a full script.

[examples/six_dof_aircraft.jl](examples/six_dof_aircraft.jl) does the same for a full
six degree of freedom aircraft, wired up from basic blocks only. It trims level flight and
a banked turn, finds the natural motions of the aircraft, and flies an aileron input. To look
at the diagram, open the editor and pick **Examples → six dof aircraft**. The motions agree with
published values within 1%. The effects of the controls are typical values, not measured ones.

| MATLAB | SimulationLink |
|---|---|
| `opspec = operspec(mdl)` | `spec = operspec(mdl)` |
| `opspec.States(1).SteadyState = false` | `spec.states["block"].steady = false` |
| `opspec.Inputs(1).Known = true` | `spec.inputs["throttle"].known = true` |
| `opspec.Outputs(1).y = 60; ...Known = true` | `spec.outputs["speed"].y = 60; ....known = true` |
| `addoutputspec(opspec, block, port)` | `addoutputspec!(spec, mdl, "block.out")` |
| `[op, report] = findop(mdl, opspec)` | `op = findop(mdl, spec)`, then `op.report` and `op.converged` |
| `op = findop(mdl, 5)` | `op = findop(mdl, 5)` |
| `io(1) = linio('mdl/block', 1, 'openinput')` | `io = [linio("block", "openinput"), ...]` |
| `setlinio(mdl, io)`, `getlinio(mdl)` | the same on a loaded model: `setlinio!(m, io)`, `getlinio(m)` |
| `sys = linearize(mdl, io, op)` | `sys = linearise(mdl, io, op)`, or `linearize` |
| `bode(sys)`, `step(sys)` | `frequency_response(sys)`, `step_response(sys)`, or the plots in the editor |
| `in = in.setExternalInput([t u])` | `sim(mdl; inputs = [t u])`, or by name |
| `in = in.setVariable('mass', 1200)` | `sim(mdl; parameters = (mass = 1200,))` |

Things that differ from MATLAB:

- States, inputs and outputs can be named, not only numbered: `spec.inputs["throttle"]`.
- Before the first and after the last time, an input keeps its nearest value. Simulink
  extends the line.
- All signals are recorded, not only the logged ones: `out["aircraft/lift"]`.
- Give the same `parameters` to every call, or set the variables at the Julia prompt if the
  file has no value for them.
- To put a system you already have into a harness, group its blocks with **Ctrl+G**, or in code
  use `add!(harness, "aircraft", load_model("aircraft.toml"))`. That is a copy: a
  harness does not follow later changes to the other file.

## Roadmap

1. **Engine:** blocks, vector signals, continuous and sampled systems
2. **Flight dynamics:** an example built from basic blocks is done; ready-made 6-DOF, atmosphere and gravity blocks to come
3. **Aircraft model:** aerodynamics, propulsion, actuators, sensors, wind
4. **Control design:** trim, linearisation, Bode and step plots are done; autopilots and Monte Carlo to come
5. **Graphical editor:** first version done; live plots to come

Design notes: [the engine](docs/design/001-engine.md) and [the editor](docs/design/002-editor.md).

## Development

Download the repository with git. From its folder, set up its packages once with
`julia --project=. -e "using Pkg; Pkg.instantiate()"`. Then open the editor with
`julia --project=. -i -e "using SimulationLink; open_editor()"`, and run the tests with:

```
julia --project=. -e "using Pkg; Pkg.test()"
```

The editor's page is plain JavaScript in `editor/`, with nothing to build: change a
file and reload the window.

## Safety

SimulationLink is intended for research, education and early design. It is not
certified or qualified for producing flight software.

## Licence

MIT. See [LICENSE](LICENSE).
