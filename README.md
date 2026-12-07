# OurPaintDCM

OurPaintDCM is a C++20 library for solving geometric constraints in 2D sketches. [OurPaint Desktop](https://github.com/OurPaintTeam/OurPaint-Desktop) uses it to update sketch geometry when you change a dimension or drag a point. It also builds as a standalone library with no GUI dependency.

[Quick start](#quick-start) · [Supported geometry and constraints](#supported-geometry-and-constraints) · [Diagnostics](#diagnostics) · [Build and integrate](#build-and-integrate) · [Automatic solver selection](#automatic-solver-selection) · [Benchmarks](#benchmarks)

## How it solves a sketch

DCM groups geometry by connected component. During a drag, it solves the components touched by the edit. If a component can be split at articulation points, DCM solves the smaller blocks and falls back to a joint solve if needed. A single update can move several points.

The available methods are sparse Newton, Gauss–Newton, Levenberg–Marquardt, and Dogleg. [OurPaint Math](https://github.com/OurPaintTeam/Math) supplies the numerical methods and the sparse QR used for diagnostics. DCM keeps IDs for figures and constraints. A snapshot restores those IDs so the editor can implement undo and redo.

## Automatic solver selection

**Drag the sketch without picking a solver first.** We trained a model to choose between sparse Newton, Gauss–Newton, Levenberg–Marquardt, and Dogleg. It uses the sketch's constraint graph and numerical features to pick a method before solving. DCM caches that choice across drag updates and checks the result against the original constraints.

In a run with no retries, the selector solved 3,829 of 4,358 tasks. Fixed Levenberg–Marquardt solved 3,828. On tasks both solved, the selector took 1.14% less time. It can still pick a slower method on large sketches. On four connected apartment layouts it picked Levenberg–Marquardt, while Newton was about four times faster on the same drag paths.

Automatic selection is [experimental](https://github.com/OurPaintTeam/OurPaintDCM/tree/feat/integrate_ml) and is not part of the standard build.

## Quick start

Fix one point and set its distance from the second point to 50. The second point starts 30 units away. The example solves the sketch and prints the new coordinates.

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

Use `FigureDescriptor` to create geometry and keep the IDs returned by `DCMManager::addFigure()`. You can supply coordinates directly or build composite figures from existing point IDs. Sharing a point ID makes that point common to both figures. To join two points that already have separate IDs, use a coincidence constraint instead.

| Primitive | What it represents |
| --- | --- |
| Point (`Point2D`) | A point with independent X and Y coordinates. Use points as sketch handles, endpoints, centers, or curve control points. |
| Line (`Line`) | A segment between two endpoints. Some constraints use the infinite line through those endpoints; others use the finite segment. |
| Circle (`Circle`) | A center point and a radius. The center can move independently of the radius unless other constraints fix it. |
| Circular arc (`Arc`) | A center and two endpoints at the same radius. The sweep runs counterclockwise from the first endpoint to the second and can exceed 180°. |
| NURBS curve (`Curve2D`) | A degree, control points, positive weights, and a knot vector. Supports rational NURBS, polynomial B-splines, and Bézier curves, including periodic NURBS. You can evaluate the curve and edit its control points; **geometric constraints on the curve itself are not supported yet**. |

For example, the following cubic Bézier starts at (0, 0), ends at (2, 0), and uses (0, 2) and (2, 2) as its intermediate control points:

```cpp
const auto curve = sketch.addFigure(FigureDescriptor::curve(
    3, std::vector<double>{0, 0, 0, 2, 2, 2, 2, 0},
    {1, 1, 1, 1}, {0, 0, 0, 0, 1, 1, 1, 1}));
const auto halfwayInParameter = sketch.getStorage().evaluateCurve(curve, 0.5);
```

A nonperiodic curve with `N` control points and degree `p` uses `N + p + 1` knots. A periodic curve stores the control points without duplication, uses `N + 2p + 1` knots, and wraps the parameter into one period.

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

`sketch.getRequirementSystem().diagnoseDetailed()` reports the Jacobian rank and local degrees of freedom. `sketch.diagnoseConstraints()` groups dependent equations, lists the related constraints and figures, and marks potential conflicts. `sketch.solveWithDiagnosis()` solves first and diagnoses the resulting geometry. Regular drag updates skip diagnosis.

If you add the same distance twice, the equations are dependent but compatible. If you set two different distances between the same points, the check can report a conflict. It checks the linearization at the current geometry; it cannot prove that a nonlinear sketch has no solution.

## Build and integrate

Use a C++20 compiler and CMake 3.26 or newer. Clone with submodules to obtain OurPaint Math. A fresh standalone configuration needs network access to fetch Eigen and GoogleTest.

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

Keep a mapping from your editor's entity and constraint IDs to DCM's IDs. Apply edits through [`DCMManager`](headers/DCMManager.h), read solved geometry back into your document, and use `snapshot()` and `restoreSnapshot()` at your own undo boundaries. DCM does not implement document history, rendering, or 3D modelling.

## Benchmarks

Measured on [`af41fc2`](https://github.com/OurPaintTeam/OurPaintDCM/commit/af41fc2c6c8f06dce514fdae1bdfc62f46ee1109), Linux, AMD EPYC 9V74, GCC 14.2, Release build. The tests use sparse Levenberg–Marquardt on synthetic point sketches. Times are in milliseconds. They exclude sketch construction, diagnosis, and rendering. All 12 cases passed.

### Solving a connected component

The first solve starts with a fresh sketch. Repeated solves reuse the same sketch and perturb its final point before each call. The benchmark reports the median first solve and the median of five runs of 20 updates, averaged per solve within each run.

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

The benchmark moves a leaf of a star after an initial solve and one warm-up update. The table shows the median of five runs, each averaged over 20 drag updates. Each update includes the solve and the benchmark checks the constraints afterward.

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

If you have a sketch that breaks the solver, [open an issue](https://github.com/OurPaintTeam/OurPaintDCM/issues/new). Attach the sketch or a small C++ example and include the commit, solve mode, and expected result. The [tests](tests) show how to reproduce cases without the editor.

[MIT license](LICENSE).
