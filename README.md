# Pelagic

An endless jellyfish descent for macOS. Press Space, Return, or click the title screen to enter the current.

Watch the small jellyfish inside your bell. A bright aqua pulse passes between them, leaving a fine thread that fades after each handoff. The last swimmer sends it up to the host. Watch for the gold fork at the point of contact as that side of the bell draws in.

The colony influences your rhythm and gently biases your drift. The same feedback runs through the larger hosts. Stay close to a neighbour and the two swimmers grow familiar, so the initial startle fades. Press **C** to hide the traces while the simulation continues. Memory fades with time and resets with **R**.

Nearby swimmers gradually match their beat with a small delay across the colony. Look for faint green wisps drifting behind them. A swimmer can follow another's scent for up to four seconds. **C** hides these traces along with the circuitry.

## Build and play

Requires CMake and the Xcode Command Line Tools.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
open build/Pelagic.app
```

| Input | Action |
| --- | --- |
| Hold W / A / S / D | Swim a little up / left / down / right. Keep steering toward the same nearby jellyfish to linger. Release to ease back into the current |
| Move the mouse or use the arrow keys | Look around freely. Horizontal turns wrap through 360° |
| Double-click | Centre the view |
| − / + | Slow down / speed up |
| [ / ] | Narrow / widen the field of view |
| V | Switch between chase and first-person view |
| F | Show / hide the current ribbons in the water (visible by default) |
| C | Show / hide the jellyfish circuitry. Aqua pulses carry sensory input inward, and gold pulses follow each muscle contraction out to the rim |
| T | Toggle gentle camera banking while steering (off by default) |
| Space | Pause / resume |
| R | Return to the starting depth |
| Esc or ⌘Q | Quit |
