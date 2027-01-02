- **The flight blocks are now in a package of their own, AerospaceBlocks**: `Atmosphere`, `Gravity`, `FlightGear`, `FlightGearControls` and
  `ArduPilot`. It is in the folder `packages/AerospaceBlocks` of this repository, and its README says how to install it. In model files,
  write `AerospaceBlocks.Atmosphere` instead of `Atmosphere`, and in scripts add `using AerospaceBlocks`
- The example `fly_aircraft` runs without FlightGear. The guide says how to add the view in 3D
