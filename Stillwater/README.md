# Stillwater

A separate, silent macOS jellyfish game. Open `build/Stillwater.app` to enter the water. The pearl-coloured jellyfish in the centre is yours. Drift for a full stroke before steering, then release the keys and watch the ends of the fringe catch up.

The water cycles through Pelagic's six habitats, starting in the violet Lantern Basin. The amber host and cobalt colony keep their own colours as the light changes around them.

The current takes about 108 seconds to carry you through one habitat at the default speed. Hold a direction towards a nearby jellyfish to linger. Look for a small turquoise light moving through your bell. When it reaches the membrane, a gold impulse travels out along the rim.

## Controls

| Input | Action |
| --- | --- |
| W A S D | Lean into the current and move towards a neighbour |
| Mouse or arrows | Orbit the bell or look around in first person |
| Double-click | Ease back to the original view |
| V | Change between chase and first-person view |
| C | Toggle nerve traces, relays and scent markers. The simulation continues |
| F | Toggle visible currents |
| T | Toggle gentle camera banking |
| − or + | Change forward drift speed |
| [ or ] | Change field of view |
| Space | Pause motion while keeping camera control |
| R | Reset the swim and controls |
| Escape or Command-Q | Quit |

## Motion

Water, bells and filaments advance in 1/120-second steps. Each display frame interpolates the simulated poses. Three coupled motions model muscle tension, the rim and the slower deformation of the dome. A pulse raises muscle tension over time. The thick shoulder resists the initial squeeze.

Ten flexible guides carry the player's fringe. Each guide has fifteen points with velocity, drag, bending and length constraints. Water velocity changes along the guide, and each strand shares motion with its neighbours. The arms move with the same wake. The smallest jellyfish use simpler procedural strands.

A layer contains a giant host and a swimming colony. Two of its larger jellyfish have internal colonies, as does the player. Nearby swimmers adjust their rhythms to one another with a spatial delay, respond to light and water pressure, and can follow chemical traces for four seconds. The game retains local familiarity while a layer is active. Four layers travel with the camera. Old layers fall away as new ones come into view.

## Build

Requires macOS with Metal, CMake and the Xcode Command Line Tools. Run from this directory.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
cmake --build build --target test
open build/Stillwater.app
```

The app compiles the bundled Metal shader on startup. The screen uses up to 3.2 million rendered pixels to keep frame times steady. The app has no title screen or HUD. Switching away releases the pointer and suspends drawing.

## Record

The executable can send raw BGRA frames to standard output. The arguments after `--record` are width, height, frame count, frames per second, frames to skip and an optional camera mode. Use `drift` for the default swim, `orbit` for the preview movement, `first` for first person or `passage` for accelerated travel.

```sh
build/Stillwater.app/Contents/MacOS/Stillwater --record 1920 1080 1080 60 0 orbit |
  ffmpeg -n -f rawvideo -pix_fmt bgra -s:v 1920x1080 -framerate 60 -i pipe:0 \
    -vf 'scale=out_color_matrix=bt709,format=yuv420p' -colorspace bt709 \
    -color_primaries bt709 -color_trc bt709 -c:v libx264 -preset veryfast \
    -crf 16 -movflags +faststart build/preview.mp4
```

## Preserved version

The original Pelagic project remains in the parent directory with its separate build. `Pelagic-Glide-source.tar.gz` contains a snapshot of its source, tests, build configuration and README taken before starting Stillwater. Extract the snapshot in an empty folder if you want to rebuild it separately.
