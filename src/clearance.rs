//! Interval clearance verification for linear translation + shortest-arc rotation.
//! The distance oracle and floating point operations are not interval arithmetic.
//! A clear result is conditional on the caller's numerical-error allowance.

use super::*;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

struct ClearanceResult {
    status: &'static str,
    reason: &'static str,
    evaluations: usize,
    witness_time: Option<f64>,
    witness_distance: Option<f64>,
    unresolved: Option<(f64, f64)>,
    speed_bound: f64,
    initial_solid_relationship: Option<&'static str>,
}

/// Min-heap entry ordered by the interval's sound lower bound on clearance distance.
/// Ties break deterministically by earliest `lo`, then narrowest `hi`.
#[derive(Copy, Clone, Debug)]
struct IntervalCandidate {
    priority_bits: f64,
    lo: f64,
    hi: f64,
}

impl IntervalCandidate {
    fn new(priority: f64, lo: f64, hi: f64) -> Self {
        let safe_priority = if priority.is_finite() {
            priority
        } else {
            f64::NEG_INFINITY
        };
        Self {
            priority_bits: safe_priority,
            lo,
            hi,
        }
    }
}

impl PartialEq for IntervalCandidate {
    fn eq(&self, other: &Self) -> bool {
        self.priority_bits.to_bits() == other.priority_bits.to_bits()
            && self.lo.to_bits() == other.lo.to_bits()
            && self.hi.to_bits() == other.hi.to_bits()
    }
}

impl Eq for IntervalCandidate {}

impl PartialOrd for IntervalCandidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for IntervalCandidate {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse order turns BinaryHeap into a deterministic min-heap on lower bound.
        other
            .priority_bits
            .total_cmp(&self.priority_bits)
            .then_with(|| other.lo.total_cmp(&self.lo))
            .then_with(|| other.hi.total_cmp(&self.hi))
    }
}

fn angular_distance(start: &Pose, end: &Pose) -> f64 {
    let mut delta = (end.rotation * start.rotation.conjugate()).normalize();
    if delta.w < 0.0 {
        delta = -delta;
    }
    delta.to_scaled_axis().length()
}

fn parse_search_strategy(name: &str) -> PyResult<bool> {
    match name {
        "best_first" => Ok(true),
        "dfs" => Ok(false),
        _ => Err(PyValueError::new_err(
            "search_strategy must be 'best_first' or 'dfs'",
        )),
    }
}

#[allow(clippy::too_many_arguments)]
fn verify(
    query: &PreparedCachedSweep,
    clearance: f64,
    numerical_margin: f64,
    time_tolerance: f64,
    max_evaluations: usize,
    solid: bool,
    even_odd: bool,
    broadphase: bool,
    best_first: bool,
) -> PyResult<ClearanceResult> {
    let motion_a = rigid_motion(&query.pose1_start, &query.pose1_end);
    let motion_b = rigid_motion(&query.pose2_start, &query.pose2_end);
    // Translation common to both objects cancels. Rotation about each origin
    // displaces any mesh point at at most |omega| * max vertex radius.
    let relative_translation = (query.pose1_end.translation - query.pose1_start.translation)
        - (query.pose2_end.translation - query.pose2_start.translation);
    let speed_bound = relative_translation.length()
        + angular_distance(&query.pose1_start, &query.pose1_end) * query.mesh1.origin_radius
        + angular_distance(&query.pose2_start, &query.pose2_end) * query.mesh2.origin_radius;
    if !speed_bound.is_finite() {
        return Err(PyValueError::new_err(
            "nonfinite motion bound; rescale input geometry",
        ));
    }
    let mut result = ClearanceResult {
        status: "clear",
        reason: "intervals_separated_under_error_assumption",
        evaluations: 0,
        witness_time: None,
        witness_distance: None,
        unresolved: None,
        speed_bound,
        initial_solid_relationship: None,
    };
    if solid {
        let (relation, evaluations) =
            solid::initial_relationship(query, numerical_margin, even_odd)?;
        result.evaluations += evaluations;
        result.initial_solid_relationship = Some(relation);
        match relation {
            "disjoint" => {}
            "a_inside_b" | "b_inside_a" | "mutual_component_containment" => {
                result.status = "violation";
                result.reason = "initial_solid_containment_under_contract";
                result.witness_time = Some(0.0);
                result.witness_distance = Some(0.0);
                return Ok(result);
            }
            "surface_contact_or_crossing" if 2.0 * numerical_margin < clearance => {
                result.status = "violation";
                result.reason = "initial_surface_contact_under_error_assumption";
                result.witness_time = Some(0.0);
                // Contact distance was not necessarily exactly zero.
                return Ok(result);
            }
            _ => {
                result.status = "unknown";
                result.reason = relation;
                result.unresolved = Some((0.0, 1.0));
                return Ok(result);
            }
        }
    }
    if broadphase {
        let (alo, ahi) =
            bounds::swept_endpoint_bounds(&query.mesh1, &query.pose1_start, &query.pose1_end);
        let (blo, bhi) =
            bounds::swept_endpoint_bounds(&query.mesh2, &query.pose2_start, &query.pose2_end);
        let gaps: [f64; 3] =
            std::array::from_fn(|i| (alo[i] - bhi[i]).max(blo[i] - ahi[i]).max(0.0));
        let separation = gaps[0].hypot(gaps[1]).hypot(gaps[2]);
        if separation.is_finite() && separation - numerical_margin > clearance {
            result.reason = "swept_aabb_separation_under_error_assumption";
            return Ok(result);
        }
    }
    let mut heap = BinaryHeap::new();
    let mut stack = Vec::new();
    if best_first {
        heap.push(IntervalCandidate::new(f64::NEG_INFINITY, 0.0, 1.0));
    } else {
        stack.push((0.0, 1.0));
    }
    loop {
        let next = if best_first {
            heap.pop().map(|c| (c.lo, c.hi))
        } else {
            stack.pop()
        };
        let Some((lo, hi)) = next else {
            break;
        };
        if result.evaluations >= max_evaluations {
            result.status = "unknown";
            result.reason = "evaluation_budget_exhausted";
            result.unresolved = Some((lo, hi));
            return Ok(result);
        }
        let mid = lo + (hi - lo) * 0.5;
        let pa = motion_a.position_at_time(mid);
        let pb = motion_b.position_at_time(mid);
        let d = distance(&pa, &query.mesh1.mesh, &pb, &query.mesh2.mesh)
            .map_err(|e| PyValueError::new_err(format!("Unsupported clearance distance: {e:?}")))?
            .distance;
        result.evaluations += 1;
        if !d.is_finite() || d < 0.0 {
            result.status = "unknown";
            result.reason = "invalid_distance_oracle";
            result.unresolved = Some((lo, hi));
            return Ok(result);
        }
        if d + numerical_margin < clearance {
            result.status = "violation";
            result.reason = "sample_below_clearance_under_error_assumption";
            result.witness_time = Some(mid);
            result.witness_distance = Some(d);
            result.unresolved = None;
            return Ok(result);
        }
        let half_dt = (hi - lo) * 0.5;
        let lower_bound = d - numerical_margin - speed_bound * half_dt;
        if lower_bound > clearance {
            continue;
        }
        if hi - lo <= time_tolerance || mid <= lo || mid >= hi {
            result.status = "unknown";
            result.reason = "resolution_limit";
            result.unresolved.get_or_insert((lo, hi));
            continue;
        }
        if best_first {
            let child_priority = d - numerical_margin - speed_bound * (half_dt * 0.5);
            heap.push(IntervalCandidate::new(child_priority, lo, mid));
            heap.push(IntervalCandidate::new(child_priority, mid, hi));
        } else {
            stack.push((mid, hi));
            stack.push((lo, mid));
        }
    }
    Ok(result)
}

#[pyfunction(signature = (queries, clearance, numerical_margin=1e-8, time_tolerance=1e-5, max_evaluations=4096, parallel=true, solid=false, clearance_offsets=None, solid_rule="single_shell", broadphase=true, search_strategy="best_first"))]
#[allow(clippy::too_many_arguments)]
pub(super) fn verify_clearance_cached_batch_native(
    py: Python<'_>,
    queries: Vec<CachedSweepInput>,
    clearance: f64,
    numerical_margin: f64,
    time_tolerance: f64,
    max_evaluations: usize,
    parallel: bool,
    solid: bool,
    clearance_offsets: Option<Vec<f64>>,
    solid_rule: &str,
    broadphase: bool,
    search_strategy: &str,
) -> PyResult<Vec<Py<PyDict>>> {
    let best_first = parse_search_strategy(search_strategy)?;
    let even_odd = match solid_rule {
        "single_shell" => false,
        "even_odd" if solid => true,
        _ => {
            return Err(PyValueError::new_err(
                "solid_rule must be single_shell, or even_odd with solid=True",
            ))
        }
    };
    if !clearance.is_finite() || clearance <= 0.0 {
        return Err(PyValueError::new_err(
            "clearance must be finite and positive",
        ));
    }
    if !numerical_margin.is_finite() || numerical_margin < 0.0 {
        return Err(PyValueError::new_err(
            "numerical_margin must be finite and nonnegative",
        ));
    }
    if !time_tolerance.is_finite() || time_tolerance <= 0.0 || time_tolerance > 1.0 {
        return Err(PyValueError::new_err("time_tolerance must be in (0, 1]"));
    }
    if max_evaluations == 0 {
        return Err(PyValueError::new_err("max_evaluations must be positive"));
    }
    let offsets = clearance_offsets.unwrap_or_else(|| vec![0.0; queries.len()]);
    if offsets.len() != queries.len()
        || offsets
            .iter()
            .any(|v| !v.is_finite() || *v < 0.0 || !(clearance + v).is_finite())
    {
        return Err(PyValueError::new_err(
            "clearance_offsets must contain one finite nonnegative offset per query, without overflow",
        ));
    }
    let prepared = prepare_cached_sweeps(queries)?;
    let execute = |(q, offset): (&PreparedCachedSweep, &f64)| {
        verify(
            q,
            clearance + offset,
            numerical_margin,
            time_tolerance,
            max_evaluations,
            solid,
            even_odd,
            broadphase,
            best_first,
        )
    };
    let results = py.detach(|| {
        if parallel {
            prepared
                .par_iter()
                .zip(offsets.par_iter())
                .map(execute)
                .collect::<PyResult<Vec<_>>>()
        } else {
            prepared
                .iter()
                .zip(offsets.iter())
                .map(execute)
                .collect::<PyResult<Vec<_>>>()
        }
    })?;
    results
        .into_iter()
        .zip(offsets)
        .map(|(r, offset)| {
            let out = PyDict::new(py);
            out.set_item("status", r.status)?;
            out.set_item("reason", r.reason)?;
            out.set_item("clearance", clearance + offset)?;
            out.set_item("clearance_offset", offset)?;
            out.set_item("numerical_margin", numerical_margin)?;
            out.set_item("time_tolerance", time_tolerance)?;
            out.set_item("distance_evaluations", r.evaluations)?;
            out.set_item(
                "broadphase_rejected",
                r.reason == "swept_aabb_separation_under_error_assumption",
            )?;
            out.set_item("witness_time", r.witness_time)?;
            out.set_item("witness_distance", r.witness_distance)?;
            out.set_item("unresolved_interval", r.unresolved)?;
            out.set_item("relative_speed_bound", r.speed_bound)?;
            out.set_item("initial_solid_relationship", r.initial_solid_relationship)?;
            out.set_item("solid_input_certified", false)?;
            out.set_item("solid_rule", solid_rule)?;
            out.set_item("method", "lipschitz_interval_subdivision")?;
            out.set_item(
                "distance_semantics",
                if even_odd {
                    "even_odd_shell_solid_clearance_under_contract"
                } else if solid {
                    "single_shell_solid_clearance_under_contract"
                } else {
                    "surface_distance_not_solid_containment"
                },
            )?;
            out.set_item("numerical_error_bound_proven", false)?;
            out.set_item("search_strategy", search_strategy)?;
            Ok(out.unbind())
        })
        .collect()
}

/// Low-allocation batch reduction for large clearance sweeps without per-query dicts.
#[pyfunction(signature = (queries, clearance, numerical_margin=1e-8, time_tolerance=1e-5, max_evaluations=4096, parallel=true, solid=false, clearance_offsets=None, solid_rule="single_shell", broadphase=true, max_witness_indices=256, search_strategy="best_first", include_status_codes=true))]
#[allow(clippy::too_many_arguments)]
pub(super) fn verify_clearance_cached_batch_summary_native(
    py: Python<'_>,
    queries: Vec<CachedSweepInput>,
    clearance: f64,
    numerical_margin: f64,
    time_tolerance: f64,
    max_evaluations: usize,
    parallel: bool,
    solid: bool,
    clearance_offsets: Option<Vec<f64>>,
    solid_rule: &str,
    broadphase: bool,
    max_witness_indices: usize,
    search_strategy: &str,
    include_status_codes: bool,
) -> PyResult<Py<PyDict>> {
    let best_first = parse_search_strategy(search_strategy)?;
    let even_odd = match solid_rule {
        "single_shell" => false,
        "even_odd" if solid => true,
        _ => {
            return Err(PyValueError::new_err(
                "solid_rule must be single_shell, or even_odd with solid=True",
            ))
        }
    };
    if !clearance.is_finite() || clearance <= 0.0 {
        return Err(PyValueError::new_err(
            "clearance must be finite and positive",
        ));
    }
    if !numerical_margin.is_finite() || numerical_margin < 0.0 {
        return Err(PyValueError::new_err(
            "numerical_margin must be finite and nonnegative",
        ));
    }
    if !time_tolerance.is_finite() || time_tolerance <= 0.0 || time_tolerance > 1.0 {
        return Err(PyValueError::new_err("time_tolerance must be in (0, 1]"));
    }
    if max_evaluations == 0 {
        return Err(PyValueError::new_err("max_evaluations must be positive"));
    }
    let total = queries.len();
    let offsets = clearance_offsets.unwrap_or_else(|| vec![0.0; total]);
    if offsets.len() != total
        || offsets
            .iter()
            .any(|v| !v.is_finite() || *v < 0.0 || !(clearance + v).is_finite())
    {
        return Err(PyValueError::new_err(
            "clearance_offsets must contain one finite nonnegative offset per query, without overflow",
        ));
    }
    let prepared = prepare_cached_sweeps(queries)?;
    let execute = |(q, offset): (&PreparedCachedSweep, &f64)| {
        verify(
            q,
            clearance + offset,
            numerical_margin,
            time_tolerance,
            max_evaluations,
            solid,
            even_odd,
            broadphase,
            best_first,
        )
    };
    let results = py.detach(|| {
        if parallel {
            prepared
                .par_iter()
                .zip(offsets.par_iter())
                .map(execute)
                .collect::<PyResult<Vec<_>>>()
        } else {
            prepared
                .iter()
                .zip(offsets.iter())
                .map(execute)
                .collect::<PyResult<Vec<_>>>()
        }
    })?;

    let mut clear_count = 0usize;
    let mut violation_count = 0usize;
    let mut unknown_count = 0usize;
    let mut broadphase_rejected_count = 0usize;
    let mut total_evals = 0usize;
    let mut max_evals = 0usize;
    let mut min_witness_distance: Option<f64> = None;
    let mut worst_query_index: Option<usize> = None;
    let mut status_codes = if include_status_codes {
        Vec::with_capacity(total)
    } else {
        Vec::new()
    };
    let mut violation_indices = Vec::new();
    let mut unknown_indices = Vec::new();

    for (idx, r) in results.into_iter().enumerate() {
        total_evals += r.evaluations;
        if r.evaluations > max_evals {
            max_evals = r.evaluations;
        }
        if r.reason == "swept_aabb_separation_under_error_assumption" {
            broadphase_rejected_count += 1;
        }
        match r.status {
            "clear" => {
                clear_count += 1;
                if include_status_codes {
                    status_codes.push(0u8);
                }
            }
            "violation" => {
                violation_count += 1;
                if include_status_codes {
                    status_codes.push(1u8);
                }
                if violation_indices.len() < max_witness_indices {
                    violation_indices.push(idx);
                }
                if let Some(d) = r.witness_distance {
                    let is_worse = match (min_witness_distance, worst_query_index) {
                        (None, _) => true,
                        (Some(cur), Some(wi)) => d < cur || (d == cur && idx < wi),
                        (Some(cur), None) => d < cur,
                    };
                    if is_worse {
                        min_witness_distance = Some(d);
                        worst_query_index = Some(idx);
                    }
                }
            }
            _ => {
                unknown_count += 1;
                if include_status_codes {
                    status_codes.push(2u8);
                }
                if unknown_indices.len() < max_witness_indices {
                    unknown_indices.push(idx);
                }
            }
        }
    }

    let mean_evals = if total > 0 {
        total_evals as f64 / total as f64
    } else {
        0.0
    };
    let out = PyDict::new(py);
    out.set_item("total", total)?;
    out.set_item("clear_count", clear_count)?;
    out.set_item("violation_count", violation_count)?;
    out.set_item("unknown_count", unknown_count)?;
    out.set_item("broadphase_rejected_count", broadphase_rejected_count)?;
    out.set_item("total_distance_evaluations", total_evals)?;
    out.set_item("max_distance_evaluations", max_evals)?;
    out.set_item("mean_distance_evaluations", mean_evals)?;
    out.set_item("min_witness_distance", min_witness_distance)?;
    out.set_item("worst_query_index", worst_query_index)?;
    out.set_item("status_codes", status_codes)?;
    out.set_item("violation_indices", violation_indices)?;
    out.set_item("unknown_indices", unknown_indices)?;
    out.set_item("method", "lipschitz_interval_subdivision")?;
    out.set_item("search_strategy", search_strategy)?;
    out.set_item("numerical_error_bound_proven", false)?;
    Ok(out.unbind())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_cube_mesh() -> Arc<RegisteredMesh> {
        let vertices = vec![
            Vector::new(-0.5, -0.5, -0.5),
            Vector::new(0.5, -0.5, -0.5),
            Vector::new(0.5, 0.5, -0.5),
            Vector::new(-0.5, 0.5, -0.5),
            Vector::new(-0.5, -0.5, 0.5),
            Vector::new(0.5, -0.5, 0.5),
            Vector::new(0.5, 0.5, 0.5),
            Vector::new(-0.5, 0.5, 0.5),
        ];
        let triangles = vec![
            [0, 3, 2],
            [0, 2, 1],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        Arc::new(RegisteredMesh {
            origin_radius: (0.75f64).sqrt(),
            local_bounds: ([-0.5, -0.5, -0.5], [0.5, 0.5, 0.5]),
            solid_issue: OnceLock::new(),
            solid_representatives: OnceLock::new(),
            mesh: TriMesh::new(vertices, triangles).unwrap(),
        })
    }

    #[test]
    fn best_first_heap_orders_lowest_bound_first() {
        let mut h = BinaryHeap::new();
        h.push(IntervalCandidate::new(0.5, 0.0, 0.5));
        h.push(IntervalCandidate::new(0.1, 0.5, 1.0));
        h.push(IntervalCandidate::new(f64::NAN, 0.25, 0.75));
        assert_eq!(h.pop().unwrap().lo, 0.25);
        assert_eq!(h.pop().unwrap().lo, 0.5);
        assert_eq!(h.pop().unwrap().lo, 0.0);
    }

    #[test]
    fn best_first_detects_late_violation_and_verifies_clear() {
        let cube = unit_cube_mesh();
        let fixed = Pose::identity();
        // Moves near the obstacle around t=0.90 where clearance drops below 0.2.
        let late_hit = PreparedCachedSweep {
            mesh1: Arc::clone(&cube),
            pose1_start: Pose::from_parts(Vector::new(1.5, 0.0, 0.0), Rotation::IDENTITY),
            pose1_end: Pose::from_parts(Vector::new(1.05, 0.0, 0.0), Rotation::IDENTITY),
            mesh2: Arc::clone(&cube),
            pose2_start: fixed,
            pose2_end: fixed,
        };
        let r = verify(&late_hit, 0.2, 1e-8, 1e-5, 256, false, false, true, true).unwrap();
        assert_eq!(r.status, "violation");
        assert!(
            r.evaluations <= 16,
            "expected tight evaluation count, got {}",
            r.evaluations
        );
        let r_dfs = verify(&late_hit, 0.2, 1e-8, 1e-5, 256, false, false, true, false).unwrap();
        assert_eq!(r_dfs.status, "violation");

        let clear = PreparedCachedSweep {
            mesh1: Arc::clone(&cube),
            pose1_start: Pose::from_parts(Vector::new(2.0, 0.0, 0.0), Rotation::IDENTITY),
            pose1_end: Pose::from_parts(Vector::new(1.5, 0.0, 0.0), Rotation::IDENTITY),
            mesh2: Arc::clone(&cube),
            pose2_start: fixed,
            pose2_end: fixed,
        };
        let rc = verify(&clear, 0.2, 1e-8, 1e-5, 256, false, false, true, true).unwrap();
        assert_eq!(rc.status, "clear");
        let rc_dfs = verify(&clear, 0.2, 1e-8, 1e-5, 256, false, false, true, false).unwrap();
        assert_eq!(rc_dfs.status, "clear");
    }
}
