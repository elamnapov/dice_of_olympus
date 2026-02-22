# dice_of_olympus (C++ / SFML / Bullet)

Playable 3D prototype:
- Left click throws rigid cubes toward the mouse pointer direction.
- Greek-style blue marble floor and columns in the scene.
- Cubes roll, collide, stack, and accumulate until reset.

## Why this version

Your distro already has SFML (`2.5.1`) and supports your preferred one-line `g++` build flow.  
This port removes raylib and uses:
- SFML for window/input
- Bullet for rigid-body physics
- software-projected 3D mesh rendering via SFML triangles (WSL-friendly)

## Dependencies (WSL)

```bash
sudo apt update
sudo apt install -y g++ pkg-config libsfml-dev libbullet-dev
```

## Build and Run (One-liner Style)

```bash
cd /path/to/dice_of_olympus
g++ -std=c++20 -O2 -Wall -Wextra -pedantic \
  src/main.cpp \
  -o dice_of_olympus \
  $(pkg-config --cflags --libs sfml-graphics sfml-window sfml-system bullet)
./dice_of_olympus
```

## Controls

- `Left Mouse`: throw cube
- `F`: throw cube straight forward (fallback if mouse click is not captured)
- `Right Mouse (hold) + move`: rotate camera
- `I/J/K/L`: rotate camera (keyboard alternative)
- `Arrow Keys`: move camera (forward/back/strafe)
- `Mouse Wheel`: zoom in/out (changes field of view)
- `W/A/S/D`: move camera on horizontal plane
- `Q / E`: move camera down / up
- `R`: reset all thrown cubes
- `Esc`: quit

## Visual Theme

- Dark night sky gradient
- Twinkling stars and drifting planets
- Ancient-Greek-inspired columns around the arena
- Blue marble-style floor (stable top-face rendering)

## Notes on Physics Feel

Cubes are rigid (no deformation) with tuned parameters:
- low mass
- medium/high friction
- low restitution
- linear/angular damping

This gives a light "foam-like" feel while preserving realistic rigid-body stacking.

To reduce tunneling/clipping, dynamic cubes also use Bullet CCD settings.

## Optional CMake Build

```bash
cd /path/to/dice_of_olympus
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/dice_of_olympus
```

## Troubleshooting

- `Package bullet was not found in the pkg-config search path`:
  - Install `libbullet-dev`.
- `SFML/... not found`:
  - Install `libsfml-dev`.
- Window does not appear in WSL:
  - Use Windows 11 WSLg, or configure an X server on older setups.
