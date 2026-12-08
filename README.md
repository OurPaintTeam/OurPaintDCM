# OurPaintDCM

OurPaintDCM is a C++20 library for 2D geometric constraints. It powers sketch solving and dragging in [OurPaint Desktop](https://github.com/OurPaintTeam/OurPaint-Desktop) and can be embedded without a GUI toolkit.

[Quick start](#quick-start) · [Supported geometry and constraints](#supported-geometry-and-constraints) · [Diagnostics](#diagnostics) · [Build and integrate](#build-and-integrate) · [Automatic solver selection](#automatic-solver-selection) · [Benchmarks](#benchmarks)

## How it solves a sketch

DCM solves only the components touched by a drag. It can split a component at articulation points, solve the blocks separately, and fall back to a joint solve.

The sparse solver core is implemented in-house in [OurPaint Math](https://github.com/OurPaintTeam/Math), including Newton, Gauss–Newton, Levenberg–Marquardt, Dogleg, and the rank-revealing sparse QR used for diagnostics.

## Automatic solver selection

**Drag the sketch without picking a solver first.** A trained model uses the constraint graph and numerical features to choose a method. DCM caches the choice across drag updates and checks the original constraints.

With no retries, the selector solved 3,829 of 4,358 tasks against 3,828 for fixed Levenberg–Marquardt. It took 1.14% less time on tasks both solved. It can still pick a slower method on large sketches.

Automatic selection is [experimental](https://github.com/OurPaintTeam/OurPaintDCM/tree/feat/integrate_ml) and is not part of the standard build.

## Quick start

Fix one point, set the other 50 units away, and print its solved coordinates.

```cpp
#include "DCMManager.h"
#include <iostream>

int main() {
    using namespace OurPaintDCM;
    using namespace OurPaintDCM::Utils;

    DCMManager sketch;
    const auto anchor = sketch.addFigure(FigureDescriptor::point(0.0, 0.0));
    const auto handle = sketch.addFigure(FigureDescriptor::point(30.0, 0.0));

    sketch.addRequirement(RequirementDescriptor::fixPoint(anchor));
    sketch.addRequirement(RequirementDescriptor::pointPointDist(anchor, handle, 50.0));

    sketch.setSolveMode(SolveMode::GLOBAL);
    if (!sketch.solve()) {
        return 1;
    }

    const auto point = sketch.getFigure(handle);
    if (!point || !point->x || !point->y) {
        return 1;
    }
    std::cout << *point->x << ", " << *point->y << '\n';
}
```

| Mode | When to use it |
| --- | --- |
| `GLOBAL` | Recompute the whole sketch after creation or a batch of edits. |
| `LOCAL` | Get a component with `getComponentForFigure(id)` and pass its ID to `solve(componentId)`. |
| `DRAG` | Set the mode once, then call `updatePoint(PointUpdateDescriptor(id, x, y))` or `updatePoints(...)` as the user drags. Geometry updates trigger a solve of touched components. |

`solve()` returns `true` when the selected constraints have finite residuals within tolerance.

## Supported geometry and constraints

### Geometry primitives

Create figures from coordinates or existing point IDs. Use coincidence to join points with separate IDs.

| Primitive | What it represents |
| --- | --- |
| Point (`Point2D`) | X and Y coordinates. Also used for endpoints, centers, and control points. |
| Line (`Line`) | Two endpoints. Constraints may use the finite segment or its supporting line. |
| Circle (`Circle`) | Center and radius. |
| Circular arc (`Arc`) | Center, two endpoints at the same radius, and a counterclockwise sweep. |
| NURBS curve (`Curve2D`) | NURBS, Bézier, and B-spline curves with editable control points. No constraints on the curve itself yet. |

### Coincidence, incidence, and alignment

| Constraint | What it does |
| --- | --- |
| `pointOnPoint` | Makes two points coincide. |
| `pointOnLine` | Puts a point on the infinite line through a segment's endpoints. If the segment collapses, the point must coincide with the first endpoint. |
| `pointOnCircle`, `pointOnArc` | Puts a point on a circle or on an arc's supporting circle. The arc variant does not limit the point to the visible sweep. |
| `lineOnCircle` | Puts both endpoints of a segment on the same circle. It does not constrain the segment to be tangent. |
| `pointPointHorizontal`, `pointPointVertical` | Makes two points share a Y or X coordinate, respectively. Their separation along the other axis remains free. |
| `horizontal`, `vertical` | Constrains the direction of a nonzero segment. |
| `lineLineParallel`, `lineLinePerpendicular`, `lineLineAngle` | Constrains the relative direction or angle of two nonzero segments. |
| `arcCenterOnPerpendicular` | Puts the center on the perpendicular bisector of the chord between the arc endpoints. |

### Dimensions, clearance, and equality

| Constraint | What it does |
| --- | --- |
| `pointPointDist` | Sets the Euclidean distance between two points. |
| `pointPointHorizontalDist`, `pointPointVerticalDist` | Sets the absolute difference in X or Y, respectively. Use the alignment constraints instead if you only want the matching coordinates to agree. |
| `pointLineDist` | Sets a signed distance to the supporting line for a nonzero segment. A collapsed segment is treated as its first endpoint. |
| `pointCircleDist`, `pointArcDist` | Sets signed radial clearance. The value is positive outside, zero on, and negative inside the supporting circle. |
| `lineCircleDist`, `lineArcDist` | Sets nonnegative clearance from a finite segment to a circle or arc supporting circle, using the closest point on the segment. |
| `circleRadius`, `circleDiameter` | Sets a positive circle dimension without fixing the center. The diameter residual is evaluated in radius units. |
| `arcRadius`, `arcAngle` | Sets the arc radius or its counterclockwise sweep. The sweep is expressed in radians and must be strictly between zero and one full turn. |
| `equalLength`, `equalRadius` | Makes two segments equally long or two circles equally large without prescribing the common value. |

### Midpoints and symmetry

| Constraint | What it does |
| --- | --- |
| `pointAtMidpoint` | Puts a point halfway between a segment's endpoints. A collapsed segment still has a midpoint. |
| `pointAtArcMidpoint` | Puts a point halfway along the arc's counterclockwise sweep, not at the midpoint of the chord. |
| `lineLineMidpoint`, `lineArcMidpoint`, `arcArcMidpoint` | Makes the midpoints of two segments, a segment and an arc, or two arcs coincide. |
| `symmetricAboutLine` | Mirrors two points about the line through a segment's endpoints. The mirror line can itself move. |
| `symmetricAboutHorizontal`, `symmetricAboutVertical` | Mirrors two points about a horizontal axis at a given Y or a vertical axis at a given X. |
| `symmetricAboutPoint` | Uses a third point as the center of symmetry between two points. |

### Tangency and fixed geometry

| Constraint | What it does |
| --- | --- |
| `lineCircleTangent`, `arcLineTangent` | Sets tangency to a supporting line. Choose which side holds the circle or arc center, using the direction from the line's first endpoint to its second. |
| `circleCircleTangent`, `circleArcTangent`, `arcArcTangent` | Sets external tangency or internal tangency with a specified containing object. For internal tangency the containing radius must be strictly larger. |
| `fixPoint`, `fixLine`, `fixCircle`, `fixArc` | Fixes the geometry at the moment the constraint is created. A fixed line locks both endpoints, a fixed circle locks the center and radius, and a fixed arc locks its center and both endpoints. |

Tangency does not join endpoints or clip contact to the visible segment or arc. For a fillet, add coincidence constraints for the endpoints that should meet, then add tangency to the supporting geometry.

For the exact factory signatures, see [`FigureDescriptor.h`](headers/utils/FigureDescriptor.h) and [`RequirementDescriptor.h`](headers/utils/RequirementDescriptor.h). The latter also contains the `lineInCircle` descriptor, which is **not supported** through `addRequirement()`.

## Diagnostics

- `getRequirementSystem().diagnoseDetailed()` reports Jacobian rank and local degrees of freedom.
- `diagnoseConstraints()` groups dependent equations, identifies affected figures, and flags potential conflicts.
- `solveWithDiagnosis()` runs both steps. Ordinary drag updates skip diagnosis.

These checks apply to the current linearization and cannot establish global infeasibility.

## Build and integrate

Requires CMake 3.26+ and a C++20 compiler. Clone with submodules. The first configuration fetches build dependencies.

```bash
git clone --branch dev --recurse-submodules https://github.com/OurPaintTeam/OurPaintDCM.git
cd OurPaintDCM
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

To embed DCM, add the source checkout or submodule to your CMake project. For the example below, save the quick start as `main.cpp` and put DCM in `external/OurPaintDCM`.

```cmake
cmake_minimum_required(VERSION 3.26)
project(dcm_example LANGUAGES CXX)

add_subdirectory(external/OurPaintDCM)
add_executable(dcm_example main.cpp)
target_compile_features(dcm_example PRIVATE cxx_std_20)
target_link_libraries(dcm_example PRIVATE OurPaintDCM)
```

Keep your editor IDs mapped to DCM IDs. Use [`DCMManager`](headers/DCMManager.h) for edits and snapshots for undo and redo.

## Benchmarks

Measured on [`af41fc2`](https://github.com/OurPaintTeam/OurPaintDCM/commit/af41fc2c6c8f06dce514fdae1bdfc62f46ee1109), Linux, AMD EPYC 9V74, GCC 14.2, Release build. The tests use sparse Levenberg–Marquardt on synthetic point sketches. Times are in milliseconds. They exclude sketch construction, diagnosis, and rendering. All 12 cases passed.

### Solving a connected component

Median first solve over five fresh sketches. Repeated solve is the median of five runs of 20 solves after point edits, averaged per run.

| Sketch | Points | First solve (ms) | Repeated solve (ms) |
| --- | ---: | ---: | ---: |
| Chain | 32 | 0.73 | 0.049 |
| Chain | 128 | 3.55 | 0.166 |
| Chain | 512 | 13.37 | 0.829 |
| Star | 32 | 0.82 | 0.045 |
| Star | 128 | 2.98 | 0.133 |
| Star | 512 | 13.01 | 0.558 |
| Cycle | 32 | 1.19 | 0.595 |
| Cycle | 128 | 14.58 | 9.289 |
| Cycle | 512 | 159.73 | 472.431 |

### Dragging a point

Star leaf drag after one warm-up update. Median of five runs of 20 updates, averaged per run.

| Sketch | Points | Time per drag update (ms) |
| --- | ---: | ---: |
| Star | 32 | 0.492 |
| Star | 128 | 1.793 |
| Star | 512 | 7.753 |

### Run the benchmarks

From the repository root, build and run [`ConstraintSolveRegressionBenchmark`](tests/ConstraintSolveRegressionBenchmark.cpp):

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDCM_BUILD_DIAGNOSTIC_BENCHMARKS=ON
cmake --build build --config Release --target ConstraintSolveRegressionBenchmark
ctest --test-dir build -C Release -R '^ConstraintSolveRegressionBenchmark$' -V
```

## Contributing

[Report a bug](https://github.com/OurPaintTeam/OurPaintDCM/issues/new) with a sketch or C++ reproducer, commit, solve mode, and expected result.

[MIT license](LICENSE).
