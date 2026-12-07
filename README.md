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

DCM stores points, line segments, circles, circular arcs, and NURBS curves, including Bézier and polynomial B-splines. Composite geometry can use existing point IDs. NURBS can be created, evaluated, and edited through their control points; **geometric constraints on NURBS are not yet supported**.

| Family | Available constraints |
| --- | --- |
| Coincidence and incidence | Point coincidence, point on a line or circle, point on an arc's supporting circle, line endpoints on a circle |
| Distances and dimensions | Point-to-point, horizontal and vertical offsets, point-to-line, signed point-to-circle or point-to-arc clearance, segment-to-circle or segment-to-arc clearance, circle radius/diameter, arc radius and sweep |
| Orientation and equality | Horizontal and vertical alignment of points or lines, parallel and perpendicular lines, angle between lines, equal segment lengths, equal circle radii |
| Midpoints and symmetry | Point at a segment or arc midpoint; coincident midpoints for segment/segment, segment/arc, and arc/arc; symmetry about a line, coordinate-aligned axis, or point |
| Tangency and fixes | Side-aware line/circle and line/arc tangency; external and internal tangency between circles and arcs; fixed points, lines, circles, and arcs |

See [`RequirementDescriptor.h`](headers/utils/RequirementDescriptor.h) for the factory names and arguments. A descriptor alone does not guarantee manager support: `lineInCircle` is not implemented through `addRequirement()`.

**Geometry conventions.** Point-on-line uses the infinite supporting line. Arc incidence, clearance, and tangency use the supporting circle without clipping to the visible sweep; arc midpoint and sweep constraints follow the arc counterclockwise. Tangency does not join endpoints: add a separate point-coincidence constraint if you need that. A collapsed segment still has a midpoint, but it has no direction for angle or parallelism constraints.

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
