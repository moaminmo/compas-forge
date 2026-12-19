# COMPAS Forge

In-process Rust mesh diagnostics and trajectory preflight for COMPAS and COMPAS FAB 2.
Inspect geometry and planned motions before handing them off downstream, while keeping
explicit records of assumptions, exclusions, violations, and unresolved intervals.

**Version:** `0.6.0` · **License:** MIT · **Status:** Research software, not certified for physical robot safety.

## What it provides

COMPAS runs natively inside Rhino's CPython runtime, and COMPAS FAB already ships collision
backends. Forge sits alongside them rather than replacing them:

- **Mesh diagnostics and repair:** deterministic spatial-hash welding, boundary and
  vertex-manifold checks, degenerate-face detection, RTree triangle self-intersection checks,
  planar concave triangulation, component-aware volume with compensated summation, and
  optional reversible acceleration for `Mesh.is_closed` and `Mesh.is_manifold`.
- **Rigid-motion collision and clearance:** double-precision Parry (`parry3d-f64`) sweeps
  with conservative swept-AABB rejection via OBB projection (`|R| * local_half`) and a
  pure-translation fast path. Interval clearance verification uses deterministic min-heap
  best-first refinement (or opt-in `"dfs"` for comparisons) and always reports `clear`,
  `violation`, or `unknown`.
- **Low-allocation batch reductions:** `verify_clearance_cached_batch_summary` aggregates
  counts, evaluation stats, worst witnessed distance, bounded `violation_indices` /
  `unknown_indices`, and optional compact `status_codes` bytes without constructing one
  Python dictionary per query. Heavy kernels run inside a single GIL release with Rayon.
- **COMPAS FAB 2 cell preflight:** `prepare_compas_fab_cell` and
  `sweep_compas_fab_cell_trajectory` handle robot self-collision, attached tools/workpieces,
  SRDF exclusions, hidden/touch pairs, partial joint trajectories, and strict input
  validation before running geometry queries.
- **Opt-in restricted solid checks:** single-shell and nested even-odd containment checks
  under documented mesh-validity assumptions.

See [ROBUSTNESS.md](ROBUSTNESS.md), [CLEARANCE.md](CLEARANCE.md), [LAB_WORKFLOW.md](LAB_WORKFLOW.md),
and [CLAIMS.md](CLAIMS.md) for contracts and known limitations.

## Installation

Prebuilt wheels (Windows/Linux/macOS, CPython 3.9–3.14) and the source archive are attached
to the [`v0.6.0` GitHub release](https://github.com/moaminmo/compas-forge/releases/tag/v0.6.0).
Python 3.9 builds target Rhino 8's embedded CPython runtime; Python 3.13 matches Rhino 9.
Legacy IronPython is not supported.

Install from source with stable Rust and CPython:

```sh
python -m pip install ".[fab]"
# Or install a downloaded wheel matching your interpreter ABI:
# python -m pip install "./compas_forge-0.6.0-<cp>-<platform>.whl[fab]"
compas-forge --help
```

For development:

```sh
python -m venv .venv
python -m pip install maturin ".[test]"
maturin develop --release
cargo test --lib
python -m pytest tests -q
```

## Quick start

Mesh inspection:

```python
from compas.datastructures import Mesh
from compas_forge import analyze_mesh, mesh_acceleration

mesh = Mesh.from_vertices_and_faces([[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2]])
report = analyze_mesh(mesh)
print(report["boundary_edges_count"])  # 3

with mesh_acceleration():
    print(mesh.is_closed(), mesh.is_manifold())
```

Batch clearance verification (including summary reduction for large sweeps):

```python
import compas_forge as forge

forge.register_mesh_to_cache("member_a", mesh_a)
forge.register_mesh_to_cache("member_b", mesh_b)

summary = forge.verify_clearance_cached_batch_summary(
    queries,
    clearance=0.005,
    search_strategy="best_first",  # or "dfs"
    include_status_codes=False,    # skip allocating per-query byte array
)
print(summary["clear_count"], summary["violation_indices"], summary["unknown_count"])
forge.clear_mesh_cache()
```

COMPAS FAB 2 cell preflight:

```python
with forge.prepare_compas_fab_cell(cell, state) as prepared:
    hit_report = prepared.sweep(trajectory)
    clearance_report = prepared.verify_clearance(trajectory, clearance=0.005)
```

Close and recreate prepared snapshots whenever geometry or cell state changes. Units must
be consistent across a cell; fabrication profiles expect metres.

## Architecture notes

- Simple planar polygons are projected to their dominant plane and triangulated with ear
  clipping.
- Translation-only sweeps use Parry's linear shape cast. Rotational sweeps use rigid-motion
  interpolation over bounded substeps on normalized time `[0, 1]`.
- `src/bounds.rs` computes swept endpoint AABBs by projecting local box half-extents via
  `|R| * h` and inflating by the arc/chord bound `r * theta^2 / 8` plus defensive floating-point
  padding. Pure translations skip rotation work and arc padding.
- `src/clearance.rs` orders subdivision intervals by sound lower bound in a deterministic
  `BinaryHeap` (`"best_first"`). Tie-breaking on `worst_query_index` chooses the smallest
  query index on equal witnessed distance.
- `scan_mesh_buffers_borrowed` scans contiguous `float64`/`int32` buffers without copying;
  retained collision caches copy once into owned `Arc<TriMesh>` snapshots so Rayon workers
  can release the GIL safely.

Compatibility aliases containing `zero_copy` remain exported, though high-level APIs
(`analyze_mesh`, `repair_mesh`, `preflight_mesh`, `sweep_collision`,
`sweep_compas_fab_cell_trajectory`, `verify_clearance_cached_batch_summary`) are preferred.

## Verification and benchmarks

Current `0.6.0` verification on Windows / CPython 3.14:

- `cargo fmt --all -- --check` and `cargo clippy --all-targets --all-features --locked -- -D warnings`: clean.
- `cargo test --lib`: **13 passed** (including `proptest` enclosure over randomized rigid
  motions for the OBB-projected swept bounds and DFS/best-first parity).
- `pytest tests/test_clearance.py`: **10 passed** (analytical linear near-misses, rotation-only
  interior contacts, budget exhaustion returning `unknown`, summary parity, `dfs` vs
  `best_first`, and `include_status_codes=False`).
- Full cross-platform CI runs `rust-quality`, independent `compas-cgal`, independent
  `pybullet`, and the 12-job OS × Python matrix (3.9–3.14).

Measured search-strategy comparison ([`benchmark-search-strategy-v060.json`](benchmark-search-strategy-v060.json),
Windows / CPython 3.14, `include_status_codes=False`, Python pose packing included):

| Workload | Queries | `dfs` evals (ms) | `best_first` evals (ms) |
|---|---:|---:|---:|
| `late_linear_violations_200` | 200 | 637 (4.05 ms) | 637 (3.76 ms) |
| `rotating_near_miss_100` | 100 | 396 (3.61 ms) | 396 (3.43 ms) |
| `rotating_late_violation_50` | 50 | 550 (2.43 ms) | **450 (2.30 ms)** |
| `pure_translation_broadphase_2000` | 2,000 | 0 (13.84 ms) | 0 (13.65 ms) |

On monotonic and fully clear sweeps both traversals evaluate identical counts; on the
late-dip rotating workload, best-first cuts distance evaluations by 18.2%.

Earlier `0.4.0` evidence logs remain in place at the repository root so links in
[PUBLICATION_20261008.md](PUBLICATION_20261008.md), [HARDENING_20261008.md](HARDENING_20261008.md),
[FINALIZATION_AUDIT.md](FINALIZATION_AUDIT.md), and [RELEASE_CHECK.md](RELEASE_CHECK.md)
stay valid. Highlights include Rhino 8 and Rhino 9 WIP smoke checks ([RHINO.md](RHINO.md)),
a 2.01× broadphase ablation (`benchmark-clearance-filter-reviewed-20261008.json`), and
isolated `pyperf` timings (`pyperf-presentation-candidate.json`,
`pyperf-topology-presentation-candidate.json`).

## Scope and limitations

- Floating-point triangle predicates and distance queries are not exact interval arithmetic.
  A `clear` outcome is conditional on `numerical_margin` bounding numerical and oracle error
  (`numerical_error_bound_proven` is always `false`).
- Surface clearance does not imply solid containment unless `solid=True` is requested on
  eligible closed embedded meshes.
- Full Grasshopper component-graph recompute testing and physical robot cell acceptance
  remain outside automated CI.
- Passing software checks does not authorize execution on physical hardware.

## Examples and documentation

- `examples/example_compas_fab_trajectory.py` — UR5 sweep catching an intermediate clash.
- `examples/example_compas_fab_full_robot.py` — full UR5 link meshes and SRDF exclusions.
- `examples/example_compas_fab_cell.py` — complete `RobotCellState` preflight.
- `benches/native_ccd.rs` — Criterion fixture (`cargo bench --features bench-support --bench native_ccd`).
- [CHANGELOG.md](CHANGELOG.md) · [CONTRIBUTING.md](CONTRIBUTING.md) · [CITATION.cff](CITATION.cff) · [GAP_ANALYSIS.md](GAP_ANALYSIS.md) · [VALIDATION.md](VALIDATION.md)

## License

Copyright Mohammad Amin Moradi. Released under the [MIT License](LICENSE).
