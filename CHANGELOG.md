# Changelog

## 0.1.0 (not yet released)

The first public version. The interface may still change.

- Block diagrams, continuous or sampled at fixed rates, built in Julia code or in a graphical editor
- Variable-step, stiff and fixed-step solvers, real-time runs, and runs that stop and go on later
- Trim, linearisation, and Bode and step plots
- C code from sampled controllers, with software-in-the-loop (SIL) tests
- Atmosphere, gravity, and a six degree of freedom aircraft as an example
- Links to keyboards, joysticks, UDP, FlightGear and ArduPilot

### Known limits

- `RateLimiter` and `Backlash` can be inaccurate if their input turns within a step of the solver. A small `maxstep` avoids this.
- The automatic tests run on Windows and Linux, not on macOS, and do not cover the editor's page in the browser.
- The package is not certified or qualified for producing flight software.
