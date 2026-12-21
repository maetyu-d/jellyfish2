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
| G | Switch between Natural (default) and Vivid (the 2× recording look) on Metal. Speed and feedback settings stay unchanged |
| B | Toggle recursive analogue video feedback, tracking drift, colour bleed and scanlines (Metal, on by default) |
| T | Toggle gentle camera banking while steering (off by default) |
| Space | Pause / resume |
| R | Return to the starting depth |
| Esc or ⌘Q | Quit |

## Comparing Metal rendering paths

The renderer builds a depth barrier from the first fully opaque combination of water layers. An enclosing membrane can see through its own wall, so it retains its separate visibility test. On GPUs with 32-wide SIMD groups, an 8×8 depth reduction also lets Metal skip fully hidden distant swimmers before mesh deformation. Open water and partially covered pixels keep their geometry.

The optional timing bundle runs the same offscreen 1920×1080 turn on both paths with the detail threshold fixed at 170 pixels. It reports throughput, median frame interval, the 95th percentile and the number of frames within the 16.67 ms budget after 16 warmup frames. Run both commands in reverse order too, since sustained GPU load can change the results. Display presentation is excluded.

```sh
cmake --build build --target pelagic_timing
build/pelagic_timing.app/Contents/MacOS/pelagic_timing
PELAGIC_REFERENCE=1 build/pelagic_timing.app/Contents/MacOS/pelagic_timing
```

To play with the visibility passes disabled, launch with `PELAGIC_REFERENCE=1 build/Pelagic.app/Contents/MacOS/Pelagic`.


## Native playback

Pelagic renders every displayed frame directly from the simulation. When a frame takes longer than 75 ms, the simulation advances in smaller steps to keep the swimming and camera motion stable. The display rate depends on GPU throughput and window size.

On Metal, the analogue feedback reveals distant giants in the trails they leave behind. Patches of verdigris, violet and sulphur yellow drift through the crimson. Press **B** for a clear view of the underlying scene.

## Colony life

The tide runs for 540 simulation seconds, about 12½ minutes at normal speed. It pauses with the game. During the opening migration, groups drift together and a travelling glow follows their turns. Neighbours briefly match their breathing, then recover their own rhythms. A front of marine snow passes through, a broad shadow crosses overhead, and the colonies slow into dormancy before waking together.

The distant silhouettes track the next two hosts. Follow the current through the folds of each mouth to enter the colony inside. Every third basin has a budding resident. Growth follows the journey through that basin, so lingering nearby slows the separation.

Water displacement uses local approximations. The five current ribbons bend around the player and route residents, suspended grains swirl around nearby swimmers, and neighbours compress the facing sides of their bells. These effects use the same positions as the colony simulation.
