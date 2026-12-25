# JuliaLink

An open source block-diagram modelling and simulation tool in Julia, aimed at
aerospace control systems and flight dynamics.

**Status:** early development. Small models, continuous or sampled at fixed
rates, can be built in the graphical editor or in Julia code, and simulated. A discrete
PID block and flight dynamics do not exist yet, and the interface may change.

## The editor

```
julia --project=. -i -e "using JuliaLink; open_editor()"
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

The first start on a new computer takes a few minutes, while Julia downloads and
compiles packages.

## Example in code

A step that switches on at 1 second, fed into an integrator, gives a ramp:

```julia
using JuliaLink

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

## Roadmap

1. **Engine:** blocks, vector signals, continuous and sampled systems
2. **Flight dynamics:** 6-DOF motion, reference frames, atmosphere, gravity
3. **Aircraft model:** aerodynamics, propulsion, actuators, sensors, wind
4. **Control design:** trim, linearisation, autopilots, Monte Carlo
5. **Graphical editor:** first version done; live plots to come

Design notes: [the engine](docs/design/001-engine.md) and [the editor](docs/design/002-editor.md).

## Development

Requires Julia 1.10 or later. From the repository root, run the tests with:

```
julia --project=. -e "using Pkg; Pkg.test()"
```

The editor's page is plain JavaScript in `editor/`, with nothing to build: change a
file and reload the window.

## Safety

JuliaLink is intended for research, education and early design. It is not
certified or qualified for producing flight software.

## Licence

MIT. See [LICENSE](LICENSE).
