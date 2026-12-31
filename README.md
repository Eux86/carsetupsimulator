# Corner Setup Lab

A visual, interactive teaching tool for generic race-car setup. It illustrates the trade-offs of setup changes rather than recommending a universally optimal setup.

[Open the simulator](https://eux86.github.io/carsetupsimulator/)

## Use

- Choose a medium corner, hairpin, high-speed sweeper, chicane, bumpy corner, or straight-line braking test.
- Scrub or play the replay, jump to corner phases, or click the handling balance timeline.
- Compare the current setup with the baseline at equal elapsed time or equal projected track position. A position not reached is explicitly indicated.
- Fixed inputs replay the baseline driver's commands. Adaptive driving uses the same simple steering/speed feedback controller for both configurations.
- Inspect tyre usage, normal loads, force directions, steering, braking, acceleration, exit speed and track deviation alongside the handling indicator.
- Choose one of ten setup groups to reveal an animated, contextual comparison. Use the information button for explanations and the suggested test to explore the relevant scenario.
- Save, restore, or isolate changes to compare individual parameters.

## Physical interpretation

The model integrates planar vehicle dynamics with four load-sensitive tyres, combined grip, longitudinal and lateral load transfer, simplified aero, alignment, pressure, differential and brake bias effects. A quarter-car approximation models vertical tyre loads and suspension movement over the bumpy test. The handling indicator is the turn-direction-normalized difference of load-weighted front and rear slip angles, not a standardized understeer gradient. It is omitted on straight sections and should be interpreted with tyre saturation, sideslip and line deviation. Neither an oversteer nor an understeer bias is inherently faster.

This model is educational, not calibrated for any specific vehicle, tyre, or commercial simulator. Contact patch areas, suspension geometry, aero response and tyre force parameters are approximate. Individual wheel speeds, ABS, traction control, thermal behaviour and detailed suspension kinematics are not resolved. Adaptive driving is not a lap-time optimizer. Markers and some diagram angles are enlarged for readability.

## Run locally

Open `index.html` in a modern browser. No build step or external dependencies.

Run the model regression tests: `node physics.test.js`.

GitHub Pages serves the root of `main`.

## Source

- `physics.js`: reusable generic vehicle model, scenario geometry and sampling.
- `simulator.js`: interactive controls, replay and visualizations.
- `index.html` / `styles.css`: accessible responsive UI.
- `physics.test.js`: model regression tests.
