# Frozen Storm with Projective Dynamics

The Frozen Storm with Projective Dynamics project is an interactive cloth-simulation scene built around a Projective Dynamics solver. Elsa and Anna stand in front of a frozen castle while their capes respond to gravity and wind. The scene also includes falling snow, a snow-covered ground, textured GLB assets, and an ImGui control panel for changing the simulation while it runs.

![Frozen Storm with Projective Dynamics demo](Project/pbs-proj_sim.gif)

The application lives in `Project/`. CMake builds the viewer, the solver and asset tests, and a small command-line character diagnostic tool.

## Motivation and goal

Deformable garments need to respond plausibly to gravity and wind while remaining stable enough for real-time interaction. The project focuses on simulating the main characters' capes with fixed attachments, edge-based stretch and bending constraints, gravity, wind, and collision handling against the ground and character bodies.

The broader collision design also considers interactions between the ground, garments, and characters. The current interactive configuration uses the fast ground and body-collision path by default, while the more expensive imported-geometry and self-collision paths remain available in the solver for further refinement.

## System architecture

The application follows this pipeline:

1. **GLB assets** are loaded for the characters and the castle.
2. **Mesh and texture loading** converts the imported assets into the internal mesh representation.
3. **Garment extraction and attachment selection** identifies the deformable cape meshes and pins their attachment vertices to the character.
4. **Projective Dynamics** simulates gravity and wind, enforces cloth constraints, and resolves enabled collisions.
5. **Real-time visualization** displays the characters, castle, capes, snow, and interactive controls through Polyscope and ImGui.

## Solver pipeline

Each Projective Dynamics time step follows this general sequence:

1. Predict vertex motion from the current velocity and external acceleration.
2. Project edge-based stretch and bending constraints.
3. Solve the resulting sparse global system.
4. Project the enabled ground, body, static-geometry, and self-collision constraints.
5. Update velocities and apply damping, friction, and collision response.

The solver supports pinned attachments, edge-based stretch, bending resistance, and tethering for disconnected garment pieces. Collision handling keeps enabled garments from penetrating the snowy ground or an enabled character body profile.

## What is simulated

The interactive scene has three deformable garments:

- Elsa's outer cape
- Elsa's inner cape layer
- Anna's outer cape

Each garment uses Projective Dynamics with fixed attachment vertices, stretch constraints, bending constraints, gravity, damping, and wind forces. The characters, castle, and most clothing meshes remain rigid imported geometry; only the selected cape meshes are driven by the solver.

Snow particles and the snow surface are visual and physical parts of the scene. The snow surface is also used as a height-varying ground collider.

## Collision configuration

The fast collision path is enabled when the application starts:

- All three garments collide with the snow ground.
- Anna's cape uses a body-profile collision for Anna's dress/body region.
- Ground friction is applied when a garment is resting on the snow.
- The `Cloth collision` checkbox in the Appearance tab toggles these ground and body-profile collisions.

### Collision pairs

| Collision pair | Default status | Notes |
|---|---|---|
| Elsa outer cape ↔ snow ground | Enabled | Uses the snow height function and ground friction. |
| Elsa inner cape ↔ snow ground | Enabled | Uses the snow height function and ground friction. |
| Anna cape ↔ snow ground | Enabled | Uses the snow height function and ground friction. |
| Anna cape ↔ Anna body/dress profile | Enabled | Uses Anna's extracted body profile. |

## Requirements

- CMake 3.21 or newer
- A C++17 compiler
- A desktop OpenGL implementation
- Git and internet access for the first configure, unless the dependencies are already cached

The standard configure downloads Polyscope 2.6.1 and Eigen 3.4.0 into the build directory. They are build dependencies and are not copied into the source tree.

## Build, test, and run

Run these commands from the repository root:

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --parallel 2
ctest --test-dir build-release --output-on-failure
./build-release/frozen_storm
```

The first configure can take a little longer while CMake downloads dependencies. The application opens a desktop viewer; close its window to exit.

For a non-Release build, use a different build directory and choose the desired configuration, for example:

```bash
cmake -S . -B build-debug -DCMAKE_BUILD_TYPE=Debug
cmake --build build-debug --parallel 2
./build-debug/frozen_storm
```

## Controls

The viewer has three control tabs:

### Scene

- Reload the imported Elsa, Anna, and castle assets.
- Inspect which scene layers are rigid or Projective Dynamics-driven.

### Simulation

- Pause or resume the storm.
- Adjust wind strength.
- Adjust the simulation time scale.
- Reset the storm state.

### Appearance

- Show garment edges.
- Enable or disable the ground/body cloth-collision path.
- Show or hide the characters, castle, and snow.
- Change the outer-garment material.
- Reset the camera.

## Repository layout

```text
.
├── CMakeLists.txt
├── Project/
│   ├── CMakeLists.txt
│   ├── src/
│   ├── tests/
│   ├── tools/
│   ├── elsa_coronation_with_glove.glb
│   ├── kh3-anna-frozen/
│   ├── frozen-castle/
│   └── pbs-proj_sim.gif
└── .github/workflows/build.yml
```

The main source modules are organized by responsibility:

- `Application.cpp` assembles the scene and registers the imported characters.
- `GltfLoader.cpp` reads GLB files, applies node transforms, normalizes scale, and places assets in the scene.
- `ApplicationSimulation.cpp` initializes and advances the garment solvers and snow simulation.
- `ApplicationUi.cpp` contains the ImGui control panels.
- `CollisionGeometry.cpp/.h` builds body profiles, ground geometry, and optional imported collision geometry.
- `ProjectiveDynamicsSolver.cpp` contains the core solver.
- `ProjectiveDynamicsCollisions.cpp` contains ground, body, static-geometry, and self-collision routines.

## Tests and tools

Run the complete test suite with:

```bash
ctest --test-dir build-release --output-on-failure
```

The suite includes:

- `frozen_storm_mesh_tests` for mesh construction and mesh operations
- `frozen_storm_solver_tests` for Projective Dynamics, ground, body, static-geometry, friction, and self-collision behavior
- `frozen_storm_asset_tests` for GLB loading and asset handling

The `frozen_storm_character_debug` executable prints asset statistics and exports a normalized GLB scene to OBJ:

```bash
./build-release/Project/frozen_storm_character_debug \
  Project/elsa_coronation_with_glove.glb \
  /tmp/elsa-debug.obj
```

## References

1. S. Bouaziz et al., “Projective Dynamics: Fusing Constraint Projections for Fast Simulation,” ACM Transactions on Graphics, 2014. [DOI](https://doi.org/10.1145/2601097.2601116)
2. C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005. [Book website](https://realtimecollisiondetection.net/)
3. M. Müller et al., “Position Based Dynamics,” Journal of Visual Communication and Image Representation, 2007. [DOI](https://doi.org/10.1016/j.jvcir.2007.01.005)
4. N. Sharp, *Polyscope: C++ Visualization Library*, v2.6.1. [Project website](https://polyscope.run/)
5. Eigen, *C++ Linear Algebra Library*, v3.4.0. [Project website](https://libeigen.gitlab.io/)
6. Khronos Group, *glTF 2.0 Specification*. [Specification](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html)

### Reference website

[Sketchfab](https://sketchfab.com) was used as the reference website for the project assets:

- Anna Character — [KH3 Anna (Frozen)](https://sketchfab.com/3d-models/kh3-anna-frozen-9590ef898b364f408da7182cb18a7cd8)
- Elsa Character — [HK3 Elsa Coronation](https://sketchfab.com/3d-models/hk3-elsa-coronation-262696981bf447a785945e1c7e31c0aa)
- Castle — [Frozen Castle](https://sketchfab.com/3d-models/frozen-castle-672ded09be644b7eacd3016494785afa)
