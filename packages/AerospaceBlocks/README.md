# AerospaceBlocks

Blocks for aircraft, for [Embody](../../README.md).

| Block | What it does |
|---|---|
| `Atmosphere` | Density, pressure, temperature and speed of sound of the standard atmosphere, up to 84.8 km |
| `Gravity` | The acceleration of gravity at an altitude, and a latitude |
| `FlightGear` | Shows the aircraft in 3D in FlightGear |
| `FlightGearControls` | The controls that a pilot moves in FlightGear |
| `ArduPilot` | Lets ArduPilot's simulator (SITL) fly the model |

## Installing

In a Julia project that has Embody:

```julia
using Pkg
Pkg.add(url = "https://github.com/aryanptel/Embody.jl", subdir = "packages/AerospaceBlocks")
```

Then press **Packages** in the block library of the editor and load AerospaceBlocks, or type `using AerospaceBlocks` at the Julia prompt.
There, `?Atmosphere` shows the help of a block. The guide shows how to [fly a model](../../docs/guide/realTime.md) with these blocks, and
[falling_body.jl](examples/falling_body.jl) is a short script.

## Models from Embody 0.1.0

These blocks were a part of Embody itself. In older model files, put the name of the package in front of the types, such as
`type = "AerospaceBlocks.Atmosphere"` instead of `type = "Atmosphere"`. In scripts, add `using AerospaceBlocks`.
