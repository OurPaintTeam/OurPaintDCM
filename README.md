# OurPaintDCM

**A C++20 geometric constraint solver for interactive 2D CAD sketches.**

Give OurPaintDCM a sketch, constrain its geometry, and move a point. The library updates the dependent geometry so your editor can redraw the sketch without losing the constraints. It is the sketch solver behind [OurPaint Desktop](https://github.com/OurPaintTeam/OurPaint-Desktop), and you can embed it without bringing in the editor or a GUI toolkit.

[Quick start](#quick-start) · [Supported geometry and constraints](#supported-geometry-and-constraints) · [Diagnostics](#diagnostics) · [Build and integrate](#build-and-integrate) · [Benchmarks](#benchmarks)

## Why OurPaintDCM?

- **Solve the part you edit.** Solve a whole sketch, a single connected component, or only the components touched by a drag. When a component can be split at articulation points, DCM can solve smaller blocks and fall back to a joint solve if needed. Batch updates let an editor move several handles in one operation.
- **Get more than a failure flag.** Inspect local degrees of freedom, dependent equations, and potential conflicts. Diagnostic groups link back to the original sketch entities and, when available, the decomposition blocks involved.
- **Keep control of the solver and the editor.** Choose sparse Newton, Gauss–Newton, Levenberg–Marquardt, or Dogleg. DCM uses [OurPaint Math](https://github.com/OurPaintTeam/Math), including its own rank-revealing sparse QR for diagnostics. Geometry and constraints have IDs, and snapshots restore those IDs for editor-managed undo and redo. The library is [MIT licensed](LICENSE).

## Quick start

Create two points, fix one, and constrain the distance between them to 50. The other point starts 30 units away; after solving, read its updated coordinates back into your editor.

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

A successful `solve()` means the selected constraints have finite residuals within the requested tolerance. Optimizer termination alone is not enough.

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

Call `sketch.getRequirementSystem().diagnoseDetailed()` for the Jacobian rank and local degrees of freedom. Call `sketch.diagnoseConstraints()` to inspect dependent equations and potential conflicts by component. For an explicit solve followed by analysis, call `sketch.solveWithDiagnosis()`.

For example, two copies of the same distance can yield a dependent but compatible group. Asking the same point pair to have two different distances can yield a potential conflict. These are reports about the **current linearization**, not proofs of global infeasibility or suggestions to automatically remove constraints. Reports can also mark a case numerically undefined. Diagnostics are opt-in and are not run on every drag update.

## Build and integrate

Use a C++20 compiler and CMake 3.26 or newer. Clone with submodules to obtain OurPaint Math. A fresh standalone configuration needs network access to fetch Eigen and GoogleTest.

```bash
git clone --branch dev --recurse-submodules https://github.com/OurPaintTeam/OurPaintDCM.git
cd OurPaintDCM
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

The supported integration path is to embed the source, for example as a Git submodule. To run the quick start, save it as `main.cpp`, put the DCM checkout under `external/OurPaintDCM`, and use this consumer project:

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

### Sketch updates with articulation-point decomposition

Development measurements on two synthetic 512-point sketches. The baseline solves the connected component without articulation-point decomposition. These are solver timings, not application frame times.

| Sketch and operation | Without block decomposition | With block decomposition | Speedup |
| --- | ---: | ---: | ---: |
| 512-point chain, repeated solve | 21.71 ms | 2.29 ms | 9.48× |
| 512-point star, drag update | 50.29 ms | 13.09 ms | 3.84× |

See the [decomposition implementation](https://github.com/OurPaintTeam/OurPaintDCM/pull/29) and the [solve and drag benchmark](tests/ConstraintSolveRegressionBenchmark.cpp). These cases favor splitting; speedup depends on the sketch topology and affected block sizes.

### Sparse QR on diagnostic matrices

Selected timings from the [OurPaint Math benchmark report](https://github.com/OurPaintTeam/Math/pull/9#issuecomment-7288591244). Values are medians of five runs and measure QR on diagnostic matrices, not end-to-end sketch solving or the full diagnosis pipeline.

| Matrix | OurPaint Math before | OurPaint Math after | SuiteSparseQR DEFAULT, 1 thread |
| --- | ---: | ---: | ---: |
| Chain, 2,048 points | 15.57 ms | **0.74 ms** | 1.06 ms |
| Star, 2,048 links | 1,462.05 ms | **45.28 ms** | 157.71 ms |
| Stripe with dependent equations | 1,188.14 ms | **0.96 ms** | 0.98 ms |
| Chain, 512 circles | 1.53 ms | 0.094 ms | **0.037 ms** |

### Run the benchmarks

The repository includes [diagnostic](tests/ConstraintDiagnosticsBenchmark.cpp) and [solve and drag](tests/ConstraintSolveRegressionBenchmark.cpp) benchmarks. Enable them with `-DDCM_BUILD_DIAGNOSTIC_BENCHMARKS=ON` when configuring, then build and run `ctest --test-dir build -C Release -L perf -V`. The two benchmarks separate diagnostics from ordinary solving so you can measure the operation you actually use.

## Contributing

Have a sketch that drags slowly, flips unexpectedly, or produces a confusing diagnostic? [Open an issue](https://github.com/OurPaintTeam/OurPaintDCM/issues/new) with a small sketch or API repro, the commit, solve mode, and expected behavior. See [the tests](tests) for examples of supported and degenerate cases.

[MIT license](LICENSE).
