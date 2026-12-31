# Corner Setup Lab

A browser-based, interactive race-car setup demonstrator. Compare a modified generic GT3-style vehicle against its baseline using the same scripted steering, throttle and braking inputs.

## Run locally

Open `index.html` in a modern browser. No dependencies, backend, package installation, or build step are needed.

## GitHub Pages

In the repository, open **Settings → Pages**, choose **Deploy from a branch**, select **main** and **/ (root)**, then save. GitHub Pages will deploy the site at https://eux86.github.io/carsetupsimulator/.

## Controls

- Scrub through the corner or play a slow-motion replay.
- Select any of ten parameter groups: tyre pressure, camber, toe, springs, dampers, anti-roll bars, ride height, wing, differential, brake bias.
- Compare trajectories, speed, lateral acceleration, yaw rate, lateral deviation, front axle share of lateral load transfer, tyre grip usage and slip angles. Follow either setup using a zoomed car view. Entry, apex and exit are aligned to the baseline track position.
- Save the current setup as a baseline or restore baseline and default settings.

## Model

The JavaScript simulator integrates a simplified planar four-tyre vehicle model at 100 Hz, with load-sensitive tyres, combined longitudinal/lateral friction, approximate transient load transfer, pressure and alignment effects, differential and brake bias effects, and speed-dependent aero.

The baseline driver produces the input sequence; the current setup replays that sequence without corrections. Comparison is at the same time, not necessarily the same track position. The model is educational and not calibrated to a real GT3 car, Assetto Corsa, or any particular tyre compound. It does not resolve detailed suspension kinematics, temperature, ABS, traction control, or wheel-speed dynamics. The car markers are enlarged for legibility.

## Source structure

- `index.html` — page markup, accessible controls and layout.
- `styles.css` — responsive standalone styling.
- `simulator.js` — physical model, inputs, replay and visualization.

