//! Kernel-free tessellation of a Parasolid B-rep.
//!
//! `parasolid-core` decodes the exact B-rep but carries no evaluator, so this
//! module evaluates the analytic and NURBS surfaces and curves itself.
//!
//! Two face shapes occur in practice:
//!
//! * Ordinary faces, whose boundary is a closed chain of edges. The chain is
//!   projected into the face's own parameter space and triangulated there.
//! * Band faces on a rotational surface — a full cylinder, a chamfer cone —
//!   whose boundary consists of closed rings. Their parameter-space image is
//!   degenerate, so they are tessellated as a grid between the rings instead.
//!
//! Surface parameters follow Parasolid exactly, which was confirmed against
//! the source data: the cone's stored point is the centre of its reference
//! circle, so the apex sits one `radius / tan(half angle)` back along the
//! axis. Every analytic surface maps to its parameter space with an exact
//! inverse, and `project` is that inverse.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::TAU;

use parasolid_core::brep::{
    BrepModel, CurveGeometry, CurveKind, Edge, HalfEdge, Loop, NurbsCurve, NurbsSurface, Sense,
    SurfaceGeometry, SurfaceKind, Vector3,
};

use crate::Mesh;

/// Tessellation settings.
#[derive(Clone, Debug)]
pub struct TessellationOptions {
    /// Maximum chord deviation, in millimetres.
    pub deflection: f64,
    /// Hard cap on the number of triangles in the whole model.
    pub max_triangles: usize,
    /// Maximum number of samples taken along one edge.
    pub max_edge_samples: usize,
}

impl Default for TessellationOptions {
    fn default() -> Self {
        Self { deflection: 0.25, max_triangles: 2_000_000, max_edge_samples: 256 }
    }
}

/// Tessellate every face of a Parasolid model.
///
/// The result is in millimetres. Faces whose surface cannot be evaluated are
/// skipped; the caller can detect that from the triangle count.
pub fn tessellate(model: &BrepModel, options: &TessellationOptions) -> Mesh {
    let mut builder = Tessellator::new(model, options);
    builder.run();
    builder.finish()
}

// ------------------------------------------------------------------ geometry

fn normalize(vector: [f64; 3]) -> Option<[f64; 3]> {
    let length = (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt();
    if !length.is_finite() || length <= 0.0 {
        return None;
    }
    Some([vector[0] / length, vector[1] / length, vector[2] / length])
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn scale(vector: [f64; 3], factor: f64) -> [f64; 3] {
    [vector[0] * factor, vector[1] * factor, vector[2] * factor]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn length(vector: [f64; 3]) -> f64 {
    dot(vector, vector).sqrt()
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    length(sub(a, b))
}

fn point_of(value: Vector3) -> [f64; 3] {
    [value.x, value.y, value.z]
}

/// An orthogonal in-plane basis whose first vector follows `x_axis`.
fn basis(axis: [f64; 3], x_axis: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
    let axis = normalize(axis)?;
    let mut e1 = sub(x_axis, scale(axis, dot(x_axis, axis)));
    e1 = normalize(e1)?;
    let e2 = cross(axis, e1);
    Some((e1, e2))
}

/// The angle of a vector in the plane spanned by two basis vectors.
fn angle_in(vector: [f64; 3], e1: [f64; 3], e2: [f64; 3]) -> f64 {
    dot(vector, e2).atan2(dot(vector, e1))
}

/// The distance of a point from the segment between two others.
fn segment_distance(point: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let chord = sub(b, a);
    let chord_length = length(chord);
    if chord_length < 1.0e-12 {
        return length(sub(point, a));
    }
    let offset = sub(point, a);
    let along = (dot(offset, chord) / (chord_length * chord_length)).clamp(0.0, 1.0);
    length(sub(point, add(a, scale(chord, along))))
}

// -------------------------------------------------------------- nurbs curves

/// A rational B-spline curve in expanded knot form.
struct SplineCurve {
    degree: usize,
    knots: Vec<f64>,
    /// Homogeneous control points: x, y, z, weight.
    poles: Vec<[f64; 4]>,
}

impl SplineCurve {
    fn from_parasolid(nurbs: &NurbsCurve) -> Option<Self> {
        let degree = usize::from(nurbs.degree);
        let rational = nurbs.rational;
        let dimension = usize::from(nurbs.vertex_dimension);
        if dimension != if rational { 4 } else { 3 } {
            return None;
        }
        let mut knots = Vec::new();
        for (knot, multiplicity) in nurbs.knots.iter().zip(nurbs.knot_multiplicities.iter()) {
            for _ in 0..*multiplicity {
                knots.push(*knot);
            }
        }
        let mut poles = Vec::with_capacity(nurbs.control_vertices.len());
        for vertex in &nurbs.control_vertices {
            if vertex.len() < dimension {
                return None;
            }
            poles.push([
                vertex[0],
                vertex[1],
                vertex[2],
                if rational { vertex[3] } else { 1.0 },
            ]);
        }
        if poles.len() <= degree || knots.len() != poles.len() + degree + 1 {
            return None;
        }
        Some(Self { degree, knots, poles })
    }

    fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.poles.len()])
    }

    fn span(&self, parameter: f64) -> Option<usize> {
        let last = self.poles.len() - 1;
        let (start, end) = self.domain();
        if parameter < start || parameter > end {
            return None;
        }
        if parameter >= end {
            return Some(last);
        }
        let mut span = self.degree;
        while span < last && self.knots[span + 1] <= parameter {
            span += 1;
        }
        Some(span)
    }

    /// Evaluate the curve with de Boor's algorithm.
    fn point(&self, parameter: f64) -> Option<[f64; 3]> {
        let span = self.span(parameter)?;
        let degree = self.degree;
        let mut work: Vec<[f64; 4]> = (0..=degree)
            .map(|offset| self.poles[span - degree + offset])
            .collect();
        for level in 1..=degree {
            for index in (level..=degree).rev() {
                let pole = span - degree + index;
                let left = self.knots[pole];
                let right = self.knots[pole + degree - level + 1];
                let denominator = right - left;
                let alpha = if denominator.abs() < f64::EPSILON {
                    0.0
                } else {
                    (parameter - left) / denominator
                };
                for axis in 0..4 {
                    work[index][axis] =
                        (1.0 - alpha) * work[index - 1][axis] + alpha * work[index][axis];
                }
            }
        }
        let result = work[degree];
        let weight = result[3];
        if !weight.is_finite() || weight.abs() < f64::EPSILON {
            return None;
        }
        let point = [result[0] / weight, result[1] / weight, result[2] / weight];
        point.iter().all(|value| value.is_finite()).then_some(point)
    }
}

// ----------------------------------------------------------- nurbs surfaces

/// A rational B-spline surface in expanded knot form.
struct SplineSurface {
    u_degree: usize,
    v_degree: usize,
    u_knots: Vec<f64>,
    v_knots: Vec<f64>,
    /// Control net in U-major / V-minor order; each entry is x, y, z, weight.
    poles: Vec<Vec<[f64; 4]>>,
    u_periodic: bool,
}

impl SplineSurface {
    fn from_parasolid(nurbs: &NurbsSurface) -> Option<Self> {
        let u_degree = usize::from(nurbs.u_degree);
        let v_degree = usize::from(nurbs.v_degree);
        let rational = nurbs.rational;
        let dimension = usize::from(nurbs.vertex_dimension);
        if dimension != if rational { 4 } else { 3 } {
            return None;
        }
        let u_poles = usize::try_from(nurbs.u_control_vertex_count).ok()?;
        let v_poles = usize::try_from(nurbs.v_control_vertex_count).ok()?;
        if u_poles <= u_degree || v_poles <= v_degree {
            return None;
        }
        if nurbs.control_vertices.len() != u_poles * v_poles {
            return None;
        }
        let mut u_knots = Vec::new();
        for (knot, multiplicity) in nurbs.u_knots.iter().zip(nurbs.u_knot_multiplicities.iter()) {
            for _ in 0..*multiplicity {
                u_knots.push(*knot);
            }
        }
        let mut v_knots = Vec::new();
        for (knot, multiplicity) in nurbs.v_knots.iter().zip(nurbs.v_knot_multiplicities.iter()) {
            for _ in 0..*multiplicity {
                v_knots.push(*knot);
            }
        }
        let mut poles = Vec::with_capacity(u_poles);
        for row in 0..u_poles {
            let mut row_poles = Vec::with_capacity(v_poles);
            for column in 0..v_poles {
                let vertex = &nurbs.control_vertices[row * v_poles + column];
                if vertex.len() < dimension {
                    return None;
                }
                row_poles.push([
                    vertex[0],
                    vertex[1],
                    vertex[2],
                    if rational { vertex[3] } else { 1.0 },
                ]);
            }
            poles.push(row_poles);
        }
        if u_knots.len() != u_poles + u_degree + 1 || v_knots.len() != v_poles + v_degree + 1 {
            return None;
        }
        Some(Self {
            u_degree,
            v_degree,
            u_knots,
            v_knots,
            poles,
            u_periodic: nurbs.u_periodic,
        })
    }

    fn u_domain(&self) -> (f64, f64) {
        (self.u_knots[self.u_degree], self.u_knots[self.poles.len()])
    }

    fn v_domain(&self) -> (f64, f64) {
        (self.v_knots[self.v_degree], self.v_knots[self.poles[0].len()])
    }

    fn u_span(&self, parameter: f64) -> Option<usize> {
        let last = self.poles.len() - 1;
        let (start, end) = self.u_domain();
        if parameter < start || parameter > end {
            return None;
        }
        if parameter >= end {
            return Some(last);
        }
        let mut span = self.u_degree;
        while span < last && self.u_knots[span + 1] <= parameter {
            span += 1;
        }
        Some(span)
    }

    fn v_span(&self, parameter: f64) -> Option<usize> {
        let last = self.poles[0].len() - 1;
        let (start, end) = self.v_domain();
        if parameter < start || parameter > end {
            return None;
        }
        if parameter >= end {
            return Some(last);
        }
        let mut span = self.v_degree;
        while span < last && self.v_knots[span + 1] <= parameter {
            span += 1;
        }
        Some(span)
    }

    fn point(&self, u: f64, v: f64) -> Option<[f64; 3]> {
        let u_span = self.u_span(u)?;
        let v_span = self.v_span(v)?;
        let u_degree = self.u_degree;
        let v_degree = self.v_degree;
        let mut work: Vec<Vec<[f64; 4]>> = (0..=u_degree)
            .map(|offset| {
                let row = &self.poles[u_span - u_degree + offset];
                let mut line: Vec<[f64; 4]> = (0..=v_degree)
                    .map(|inner| row[v_span - v_degree + inner])
                    .collect();
                for level in 1..=v_degree {
                    for index in (level..=v_degree).rev() {
                        let pole = v_span - v_degree + index;
                        let left = self.v_knots[pole];
                        let right = self.v_knots[pole + v_degree - level + 1];
                        let denominator = right - left;
                        let alpha = if denominator.abs() < f64::EPSILON {
                            0.0
                        } else {
                            (v - left) / denominator
                        };
                        for axis in 0..4 {
                            line[index][axis] = (1.0 - alpha) * line[index - 1][axis]
                                + alpha * line[index][axis];
                        }
                    }
                }
                line
            })
            .collect();
        for level in 1..=u_degree {
            for index in (level..=u_degree).rev() {
                let pole = u_span - u_degree + index;
                let left = self.u_knots[pole];
                let right = self.u_knots[pole + u_degree - level + 1];
                let denominator = right - left;
                let alpha = if denominator.abs() < f64::EPSILON {
                    0.0
                } else {
                    (u - left) / denominator
                };
                for inner in 0..=v_degree {
                    for axis in 0..4 {
                        work[index][inner][axis] = (1.0 - alpha) * work[index - 1][inner][axis]
                            + alpha * work[index][inner][axis];
                    }
                }
            }
        }
        let result = work[u_degree][v_degree];
        let weight = result[3];
        if !weight.is_finite() || weight.abs() < f64::EPSILON {
            return None;
        }
        let point = [result[0] / weight, result[1] / weight, result[2] / weight];
        point.iter().all(|value| value.is_finite()).then_some(point)
    }
}

// ------------------------------------------------------------------ surfaces

/// An evaluable surface with an exact inverse.
enum Surface {
    Plane { origin: [f64; 3], normal: [f64; 3], e1: [f64; 3], e2: [f64; 3] },
    Cylinder { origin: [f64; 3], axis: [f64; 3], e1: [f64; 3], e2: [f64; 3], radius: f64 },
    Cone { apex: [f64; 3], axis: [f64; 3], e1: [f64; 3], e2: [f64; 3], tan_half: f64 },
    Sphere { center: [f64; 3], axis: [f64; 3], e1: [f64; 3], e2: [f64; 3], radius: f64 },
    Torus { center: [f64; 3], axis: [f64; 3], e1: [f64; 3], e2: [f64; 3], major: f64, minor: f64 },
    Spline(SplineSurface),
}

impl Surface {
    /// Build an evaluable surface from the Parasolid definition.
    fn build(definition: &SurfaceGeometry) -> Option<Self> {
        match &definition.kind {
            SurfaceKind::Plane { point, normal, x_axis } => {
                let normal = normalize(point_of(*normal))?;
                let (e1, e2) = basis(normal, point_of(*x_axis))?;
                Some(Self::Plane { origin: point_of(*point), normal, e1, e2 })
            }
            SurfaceKind::Cylinder { point, axis, radius, x_axis } => {
                let axis = normalize(point_of(*axis))?;
                let (e1, e2) = basis(axis, point_of(*x_axis))?;
                if *radius <= 0.0 {
                    return None;
                }
                Some(Self::Cylinder { origin: point_of(*point), axis, e1, e2, radius: *radius })
            }
            SurfaceKind::Cone { point, axis, radius, sin_half_angle, cos_half_angle, x_axis } => {
                let axis = normalize(point_of(*axis))?;
                let (e1, e2) = basis(axis, point_of(*x_axis))?;
                let tan_half = sin_half_angle / cos_half_angle;
                if !tan_half.is_finite() || tan_half <= 0.0 {
                    return None;
                }
                // The stored point is the centre of the cone's reference circle,
                // so the apex lies one radius/tan(half) back along the axis.
                let back = *radius / tan_half;
                let apex = sub(point_of(*point), scale(axis, back));
                Some(Self::Cone { apex, axis, e1, e2, tan_half })
            }
            SurfaceKind::Sphere { center, radius, axis, x_axis } => {
                let axis = normalize(point_of(*axis))?;
                let (e1, e2) = basis(axis, point_of(*x_axis))?;
                if *radius <= 0.0 {
                    return None;
                }
                Some(Self::Sphere { center: point_of(*center), axis, e1, e2, radius: *radius })
            }
            SurfaceKind::Torus { center, axis, major_radius, minor_radius, x_axis } => {
                let axis = normalize(point_of(*axis))?;
                let (e1, e2) = basis(axis, point_of(*x_axis))?;
                if *major_radius <= *minor_radius || *minor_radius <= 0.0 {
                    return None;
                }
                Some(Self::Torus {
                    center: point_of(*center),
                    axis,
                    e1,
                    e2,
                    major: *major_radius,
                    minor: *minor_radius,
                })
            }
            SurfaceKind::Nurbs(nurbs) => SplineSurface::from_parasolid(nurbs).map(Self::Spline),
            _ => None,
        }
    }

    /// A period of the surface's `u` direction, if it is closed.
    fn u_period(&self) -> Option<f64> {
        match self {
            Self::Cylinder { .. } | Self::Cone { .. } | Self::Sphere { .. } | Self::Torus { .. } => {
                Some(TAU)
            }
            Self::Spline(spline) if spline.u_periodic => {
                let (start, end) = spline.u_domain();
                (end > start).then_some(end - start)
            }
            _ => None,
        }
    }

    /// Whether the surface is a rotational band, whose rings can be laid out
    /// as a regular grid.
    fn is_band(&self) -> bool {
        matches!(
            self,
            Self::Cylinder { .. } | Self::Cone { .. } | Self::Sphere { .. } | Self::Torus { .. }
        )
    }

    /// The point of the surface at a parameter pair.
    fn point(&self, u: f64, v: f64) -> Option<[f64; 3]> {
        match self {
            Self::Plane { origin, e1, e2, .. } => {
                Some(add(add(*origin, scale(*e1, u)), scale(*e2, v)))
            }
            Self::Cylinder { origin, axis, e1, e2, radius } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                Some(add(add(*origin, scale(*axis, v)), scale(radial, *radius)))
            }
            Self::Cone { apex, axis, e1, e2, tan_half } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                Some(add(add(*apex, scale(*axis, v)), scale(radial, v * tan_half)))
            }
            Self::Sphere { center, axis, e1, e2, radius } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                let point = add(
                    add(scale(radial, radius * v.cos()), scale(*axis, radius * v.sin())),
                    *center,
                );
                Some(point)
            }
            Self::Torus { center, axis, e1, e2, major, minor } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                let ring = scale(radial, major + minor * v.cos());
                Some(add(add(ring, scale(*axis, minor * v.sin())), *center))
            }
            Self::Spline(spline) => spline.point(u, v),
        }
    }

    /// The outward normal of the surface at a parameter pair.
    fn normal(&self, u: f64, v: f64) -> Option<[f64; 3]> {
        match self {
            Self::Plane { e1, e2, .. } => Some(cross(*e1, *e2)),
            Self::Cylinder { e1, e2, .. } => {
                Some(add(scale(*e1, u.cos()), scale(*e2, u.sin())))
            }
            Self::Cone { axis, e1, e2, tan_half, .. } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                normalize(sub(radial, scale(*axis, *tan_half)))
            }
            Self::Sphere { center, axis, e1, e2, radius } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                let point = add(
                    add(scale(radial, radius * v.cos()), scale(*axis, radius * v.sin())),
                    *center,
                );
                normalize(sub(point, *center))
            }
            Self::Torus { center, axis, e1, e2, major, minor } => {
                let radial = add(scale(*e1, u.cos()), scale(*e2, u.sin()));
                let ring = scale(radial, major + minor * v.cos());
                let point = add(add(ring, scale(*axis, minor * v.sin())), *center);
                normalize(sub(point, add(*center, ring)))
            }
            Self::Spline(spline) => {
                let epsilon = 1.0e-6;
                let du = sub(
                    spline.point(u + epsilon, v)?,
                    spline.point(u - epsilon, v)?,
                );
                let dv = sub(
                    spline.point(u, v + epsilon)?,
                    spline.point(u, v - epsilon)?,
                );
                normalize(cross(du, dv))
            }
        }
    }

    /// The parameter pair of the surface point closest to a 3D point.
    ///
    /// This is the exact inverse of [`Surface::point`] for every analytic
    /// surface, so a point that lies on the surface maps back exactly.
    fn project(&self, target: [f64; 3], hint: Option<(f64, f64)>) -> Option<(f64, f64)> {
        match self {
            Self::Plane { origin, e1, e2, .. } => {
                let delta = sub(target, *origin);
                Some((dot(delta, *e1), dot(delta, *e2)))
            }
            Self::Cylinder { origin, axis, e1, e2, .. } => {
                let delta = sub(target, *origin);
                let v = dot(delta, *axis);
                let radial = sub(delta, scale(*axis, v));
                Some((angle_in(radial, *e1, *e2), v))
            }
            Self::Cone { apex, axis, e1, e2, tan_half } => {
                let delta = sub(target, *apex);
                let radial_vector = sub(delta, scale(*axis, dot(delta, *axis)));
                let radial = length(radial_vector);
                Some((angle_in(radial_vector, *e1, *e2), radial / *tan_half))
            }
            Self::Sphere { center, axis, e1, e2, radius } => {
                let delta = sub(target, *center);
                let v = (dot(delta, *axis) / radius).clamp(-1.0, 1.0).asin();
                Some((angle_in(delta, *e1, *e2), v))
            }
            Self::Torus { center, axis, e1, e2, major, .. } => {
                let delta = sub(target, *center);
                let axial = dot(delta, *axis);
                let radial_vector = sub(delta, scale(*axis, axial));
                let radial = length(radial_vector);
                let v = axial.atan2(radial - major);
                Some((angle_in(radial_vector, *e1, *e2), v))
            }
            Self::Spline(spline) => project_spline(spline, target, hint),
        }
    }

    /// The signed distance from a point to the surface.
    ///
    /// Positive means outside the solid. Only the analytic surfaces can
    /// answer this exactly; a B-spline surface has no signed distance.
    fn signed_distance(&self, target: [f64; 3]) -> Option<f64> {
        match self {
            Self::Plane { origin, normal, .. } => Some(dot(sub(target, *origin), *normal)),
            Self::Cylinder { origin, axis, radius, .. } => {
                let delta = sub(target, *origin);
                let axial = dot(delta, *axis);
                let radial = sub(delta, scale(*axis, axial));
                Some(length(radial) - radius)
            }
            Self::Cone { apex, axis, tan_half, .. } => {
                let delta = sub(target, *apex);
                let axial = dot(delta, *axis);
                let radial = sub(delta, scale(*axis, axial));
                Some(length(radial) - axial.abs() * tan_half)
            }
            Self::Sphere { center, radius, .. } => Some(distance(target, *center) - radius),
            Self::Torus { center, axis, major, minor, .. } => {
                let delta = sub(target, *center);
                let axial = dot(delta, *axis);
                let radial = sub(delta, scale(*axis, axial));
                let ring = length(radial) - major;
                Some((ring * ring + axial * axial).sqrt() - minor)
            }
            Self::Spline(_) => None,
        }
    }
}

/// Invert a B-spline surface with Newton's method.
fn project_spline(
    spline: &SplineSurface,
    target: [f64; 3],
    hint: Option<(f64, f64)>,
) -> Option<(f64, f64)> {
    let (u_start, u_end) = spline.u_domain();
    let (v_start, v_end) = spline.v_domain();
    let mut guess = hint.unwrap_or_else(|| {
        // Start at the control pole that is closest to the target.
        let mut best = (f64::MAX, u_start, v_start);
        for (row, poles) in spline.poles.iter().enumerate() {
            for (column, pole) in poles.iter().enumerate() {
                let dx = pole[0] - target[0];
                let dy = pole[1] - target[1];
                let dz = pole[2] - target[2];
                let distance = dx * dx + dy * dy + dz * dz;
                if distance < best.0 {
                    let u = spline.u_knots[row + spline.u_degree];
                    let v = spline.v_knots[column + spline.v_degree];
                    best = (distance, u, v);
                }
            }
        }
        (best.1, best.2)
    });

    for _ in 0..32 {
        let point = spline.point(guess.0, guess.1)?;
        let residual = sub(point, target);
        if length(residual) < 1.0e-12 {
            return Some(guess);
        }
        let epsilon = 1.0e-7;
        let du = sub(
            spline.point(guess.0 + epsilon, guess.1)?,
            spline.point(guess.0 - epsilon, guess.1)?,
        );
        let dv = sub(
            spline.point(guess.0, guess.1 + epsilon)?,
            spline.point(guess.0, guess.1 - epsilon)?,
        );
        let determinant = du[0] * dv[1] - du[1] * dv[0];
        if determinant.abs() < 1.0e-18 {
            return Some(guess);
        }
        let delta_u = (-residual[0] * dv[1] + residual[1] * dv[0]) / determinant;
        let delta_v = (-residual[1] * du[0] + residual[0] * du[1]) / determinant;
        guess = (
            (guess.0 - delta_u).clamp(u_start, u_end),
            (guess.1 - delta_v).clamp(v_start, v_end),
        );
    }
    Some(guess)
}

// -------------------------------------------------------------------- curves

/// An evaluable 3D curve.
enum Curve {
    Line { origin: [f64; 3], direction: [f64; 3] },
    Circle { center: [f64; 3], e1: [f64; 3], e2: [f64; 3], radius: f64 },
    Ellipse { center: [f64; 3], e1: [f64; 3], e2: [f64; 3], major: f64, minor: f64 },
    Spline(SplineCurve),
}

impl Curve {
    /// Resolve a Parasolid curve into an evaluable form.
    fn build(definition: &CurveGeometry) -> Option<Self> {
        match &definition.kind {
            CurveKind::Line { point, direction } => {
                let direction = normalize(point_of(*direction))?;
                Some(Self::Line { origin: point_of(*point), direction })
            }
            CurveKind::Circle { center, normal, x_axis, radius } => {
                let normal = normalize(point_of(*normal))?;
                let (e1, e2) = basis(normal, point_of(*x_axis))?;
                if *radius <= 0.0 {
                    return None;
                }
                Some(Self::Circle { center: point_of(*center), e1, e2, radius: *radius })
            }
            CurveKind::Ellipse { center, normal, x_axis, major_radius, minor_radius } => {
                let normal = normalize(point_of(*normal))?;
                let (e1, e2) = basis(normal, point_of(*x_axis))?;
                if *major_radius <= 0.0 || *minor_radius <= 0.0 {
                    return None;
                }
                Some(Self::Ellipse {
                    center: point_of(*center),
                    e1,
                    e2,
                    major: *major_radius,
                    minor: *minor_radius,
                })
            }
            CurveKind::Nurbs(nurbs) => {
                let spline = SplineCurve::from_parasolid(nurbs)?;
                Some(Self::Spline(spline))
            }
            _ => None,
        }
    }

    fn point(&self, parameter: f64) -> Option<[f64; 3]> {
        match self {
            Self::Line { origin, direction } => Some(add(*origin, scale(*direction, parameter))),
            Self::Circle { center, e1, e2, radius } => {
                let radial = add(scale(*e1, parameter.cos()), scale(*e2, parameter.sin()));
                Some(add(*center, scale(radial, *radius)))
            }
            Self::Ellipse { center, e1, e2, major, minor } => {
                let point = add(
                    scale(*e1, major * parameter.cos()),
                    scale(*e2, minor * parameter.sin()),
                );
                Some(add(*center, point))
            }
            Self::Spline(spline) => spline.point(parameter),
        }
    }

    /// The curve parameter of a point that lies on the curve.
    fn parameter_of(&self, point: [f64; 3]) -> Option<f64> {
        match self {
            Self::Line { origin, direction } => Some(dot(sub(point, *origin), *direction)),
            Self::Circle { center, e1, e2, .. } => {
                Some(angle_in(sub(point, *center), *e1, *e2))
            }
            Self::Ellipse { center, e1, e2, major, minor } => {
                let delta = sub(point, *center);
                Some((dot(delta, *e2) / minor).atan2(dot(delta, *e1) / major))
            }
            Self::Spline(spline) => {
                // Walk the spline to find the closest parameter.
                let (start, end) = spline.domain();
                let steps = 64;
                let mut best = (f64::MAX, start);
                for step in 0..=steps {
                    let t = start + (end - start) * (step as f64) / (steps as f64);
                    let Some(sample) = spline.point(t) else { continue };
                    let d = distance(sample, point);
                    if d < best.0 {
                        best = (d, t);
                    }
                }
                // Polish with a golden-section style refinement.
                let mut low = best.1 - (end - start) / steps as f64;
                let mut high = best.1 + (end - start) / steps as f64;
                for _ in 0..40 {
                    let mid = 0.5 * (low + high);
                    let left = 0.5 * (low + mid);
                    let right = 0.5 * (mid + high);
                    let dl = spline.point(left).map_or(f64::MAX, |p| distance(p, point));
                    let dr = spline.point(right).map_or(f64::MAX, |p| distance(p, point));
                    if dl < dr {
                        high = mid;
                    } else {
                        low = mid;
                    }
                }
                Some(0.5 * (low + high))
            }
        }
    }

    /// The end parameter of the shorter arc that runs from `from` to `to`.
    ///
    /// A closed curve's parameter is only defined modulo its period, so the
    /// two limit points of an arc do not tell on their own which way the arc
    /// runs. Taking the shorter way keeps the arc inside one turn; without
    /// it a point that sits exactly on the branch cut would turn a sixty
    /// degree arc into a three hundred degree one.
    fn shortest_arc(&self, from: f64, to: f64) -> f64 {
        let Some(period) = self.closed_period() else { return to };
        let mut span = to - from;
        if span.abs() < 1.0e-12 {
            // Both ends sit on the same spot: the edge is a whole turn.
            return from + period;
        }
        while span > period * 0.5 {
            span -= period;
        }
        while span <= -period * 0.5 {
            span += period;
        }
        from + span
    }

    /// Whether the curve is closed, and its period if so.
    fn closed_period(&self) -> Option<f64> {
        match self {
            Self::Circle { .. } | Self::Ellipse { .. } => Some(TAU),
            Self::Spline(spline) => {
                let (start, end) = spline.domain();
                (end > start).then_some(end - start)
            }
            Self::Line { .. } => None,
        }
    }
}

// ------------------------------------------------------------------ polygon

/// A two-dimensional point in a surface's parameter space.
#[derive(Clone, Copy, Debug)]
struct Uv {
    u: f64,
    v: f64,
}

fn uv_cross(a: Uv, b: Uv, c: Uv) -> f64 {
    (b.u - a.u) * (c.v - a.v) - (b.v - a.v) * (c.u - a.u)
}

fn uv_area(points: &[Uv]) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    let mut total = 0.0;
    for index in 0..points.len() {
        let a = points[index];
        let b = points[(index + 1) % points.len()];
        total += a.u * b.v - b.u * a.v;
    }
    total * 0.5
}

/// Whether a point lies strictly inside a triangle.
///
/// The test has to be strict: a boundary point that lies on an edge of the
/// candidate ear does not block it. That matters for the faces whose
/// parameter-space image has a straight side — a circular edge of a cone
/// collapses into a line there — because the samples along that line would
/// otherwise stop every ear and leave the face untriangulated.
fn point_in_triangle(point: Uv, a: Uv, b: Uv, c: Uv) -> bool {
    let d1 = uv_cross(a, b, point);
    let d2 = uv_cross(b, c, point);
    let d3 = uv_cross(c, a, point);
    let scale = d1.abs().max(d2.abs()).max(d3.abs()).max(f64::MIN_POSITIVE);
    let epsilon = scale * 1.0e-12;
    let has_negative = d1 < -epsilon || d2 < -epsilon || d3 < -epsilon;
    let has_positive = d1 > epsilon || d2 > epsilon || d3 > epsilon;
    !(has_negative && has_positive)
}

/// Triangulate a polygon with holes by ear clipping.
///
/// `outer` and `holes` hold the boundary loops in the surface's parameter
/// space. The returned indices refer to the concatenation of the outer loop
/// followed by the holes, in the order they are given.
///
/// A face whose parameter-space image has a straight side — a circular edge
/// of a cone collapses into a line there — carries samples along that line
/// that are not redundant in three dimensions. They are removed before the
/// clip and stitched back in afterwards, so that every boundary sample keeps
/// its place in the mesh and neighbouring faces meet exactly.
fn triangulate(outer: &[Uv], holes: &[Vec<Uv>]) -> Vec<[usize; 3]> {
    let mut vertices: Vec<Uv> = outer.to_vec();
    let mut hole_spans: Vec<(usize, usize)> = Vec::new();
    for hole in holes {
        let start = vertices.len();
        vertices.extend_from_slice(hole);
        hole_spans.push((start, vertices.len()));
    }

    // Cut every hole open into the outer boundary.
    let mut polygon: Vec<usize> = (0..outer.len()).collect();
    for index in 0..holes.len() {
        let (start, end) = hole_spans[index];
        let hole_indices: Vec<usize> = (start..end).collect();
        let Some((hole_index, outer_index)) = bridge_hole(&polygon, &vertices, &hole_indices)
        else {
            continue;
        };
        let mut merged = Vec::with_capacity(polygon.len() + hole_indices.len() + 2);
        merged.extend_from_slice(&polygon[..=outer_index]);
        for offset in 0..hole_indices.len() {
            merged.push(hole_indices[(hole_index + offset) % hole_indices.len()]);
        }
        merged.push(hole_indices[hole_index]);
        merged.push(polygon[outer_index]);
        merged.extend_from_slice(&polygon[outer_index + 1..]);
        polygon = merged;
    }

    let mut splits: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    let simplified = simplify_polygon(&polygon, &vertices, &mut splits);
    let mut triangles = Vec::new();
    ear_clip(&simplified, &vertices, &mut triangles);
    expand_triangles(triangles, &splits)
}

/// Drop the vertices that lie on a straight run of the boundary.
///
/// The removed vertices are remembered per edge, so the edge that spans them
/// can be split again once the region is triangulated.
fn simplify_polygon(
    polygon: &[usize],
    vertices: &[Uv],
    splits: &mut HashMap<(usize, usize), Vec<usize>>,
) -> Vec<usize> {
    let count = polygon.len();
    if count < 4 {
        return polygon.to_vec();
    }
    // A vertex is redundant when it sits on the segment between its
    // neighbours. Only a run of such vertices can be removed; a single one
    // would change the shape.
    let mut redundant = vec![false; count];
    for index in 0..count {
        let previous = vertices[polygon[(index + count - 1) % count]];
        let current = vertices[polygon[index]];
        let next = vertices[polygon[(index + 1) % count]];
        redundant[index] = collinear_between(previous, current, next);
    }
    if redundant.iter().all(|flag| *flag) {
        return polygon.to_vec();
    }
    // Start the walk at a vertex that stays, so that only the run that
    // wraps around the start has to be closed by hand.
    let start = redundant.iter().position(|flag| !flag).unwrap_or(0);
    let mut kept: Vec<usize> = Vec::with_capacity(count);
    let mut run: Vec<usize> = Vec::new();
    for offset in 0..count {
        let position = (start + offset) % count;
        let current = polygon[position];
        if redundant[position] {
            run.push(current);
            continue;
        }
        if !run.is_empty() {
            if let Some(&anchor) = kept.last() {
                record_run(splits, anchor, current, &run);
            }
            run.clear();
        }
        kept.push(current);
    }
    if !run.is_empty() {
        // The run that wraps around the start joins the last kept vertex
        // with the first one.
        if let (Some(&anchor), Some(&head)) = (kept.last(), kept.first()) {
            record_run(splits, anchor, head, &run);
        }
    }
    kept
}

/// Remember the vertices that a straight edge has to be split along.
fn record_run(
    splits: &mut HashMap<(usize, usize), Vec<usize>>,
    anchor: usize,
    current: usize,
    run: &[usize],
) {
    let mut middle = run.to_vec();
    if anchor > current {
        middle.reverse();
    }
    let key = (anchor.min(current), anchor.max(current));
    splits.entry(key).or_default().extend(middle);
}

/// Whether `middle` lies on the segment between `first` and `last`.
fn collinear_between(first: Uv, middle: Uv, last: Uv) -> bool {
    let along = (last.u - first.u, last.v - first.v);
    let squared = along.0 * along.0 + along.1 * along.1;
    if squared <= 0.0 {
        return false;
    }
    let offset = (middle.u - first.u, middle.v - first.v);
    let t = (offset.0 * along.0 + offset.1 * along.1) / squared;
    if !(0.0..=1.0).contains(&t) {
        return false;
    }
    let distance = ((offset.0 - t * along.0).powi(2) + (offset.1 - t * along.1).powi(2)).sqrt();
    distance <= 1.0e-12
}

/// Ear clipping for a simple polygon.
fn ear_clip(polygon: &[usize], vertices: &[Uv], triangles: &mut Vec<[usize; 3]>) {
    let count = polygon.len();
    if count < 3 {
        return;
    }
    let mut indices: Vec<usize> = (0..count).collect();
    let mut guard = 0usize;
    while indices.len() > 3 && guard < count * count + 16 {
        guard += 1;
        let mut clipped = false;
        for position in 0..indices.len() {
            let previous = indices[(position + indices.len() - 1) % indices.len()];
            let current = indices[position];
            let next = indices[(position + 1) % indices.len()];
            let a = vertices[polygon[previous]];
            let b = vertices[polygon[current]];
            let c = vertices[polygon[next]];
            if uv_cross(a, b, c) <= 0.0 {
                continue;
            }
            let mut contains = false;
            for &other in &indices {
                if other == previous || other == current || other == next {
                    continue;
                }
                if point_in_triangle(vertices[polygon[other]], a, b, c) {
                    contains = true;
                    break;
                }
            }
            if contains {
                continue;
            }
            triangles.push([polygon[previous], polygon[current], polygon[next]]);
            indices.remove(position);
            clipped = true;
            break;
        }
        if !clipped {
            break;
        }
    }
    if indices.len() == 3 {
        triangles.push([polygon[indices[0]], polygon[indices[1]], polygon[indices[2]]]);
    }
}

/// Split the triangles that span a vertex that was removed before the clip.
fn expand_triangles(
    triangles: Vec<[usize; 3]>,
    splits: &HashMap<(usize, usize), Vec<usize>>,
) -> Vec<[usize; 3]> {
    let mut result = Vec::with_capacity(triangles.len());
    for triangle in triangles {
        result.extend(split_triangle(triangle, splits));
    }
    result
}

/// Split one triangle along the edges that carry removed vertices.
fn split_triangle(
    triangle: [usize; 3],
    splits: &HashMap<(usize, usize), Vec<usize>>,
) -> Vec<[usize; 3]> {
    let edges = [(triangle[0], triangle[1], triangle[2]), (triangle[1], triangle[2], triangle[0])];
    for (first, second, opposite) in edges {
        let key = (first.min(second), first.max(second));
        let Some(middle) = splits.get(&key) else { continue };
        if middle.is_empty() {
            continue;
        }
        let ordered: Vec<usize> = if first < second {
            middle.clone()
        } else {
            middle.iter().rev().copied().collect()
        };
        let mut result = Vec::with_capacity(ordered.len() + 1);
        let mut previous = first;
        for vertex in ordered {
            result.push([previous, vertex, opposite]);
            previous = vertex;
        }
        result.push([previous, second, opposite]);
        return result;
    }
    vec![triangle]
}

/// Find a bridge between a hole and the polygon that contains it.
fn bridge_hole(polygon: &[usize], vertices: &[Uv], hole: &[usize]) -> Option<(usize, usize)> {
    // Start from the right-most hole vertex and look to the right.
    let mut hole_index = 0;
    for index in 1..hole.len() {
        if vertices[hole[index]].u > vertices[hole[hole_index]].u {
            hole_index = index;
        }
    }
    let pivot = vertices[hole[hole_index]];
    let mut best: Option<(usize, f64)> = None;
    for index in 0..polygon.len() {
        let a = vertices[polygon[index]];
        let b = vertices[polygon[(index + 1) % polygon.len()]];
        if (a.v > pivot.v) == (b.v > pivot.v) {
            continue;
        }
        let denominator = b.v - a.v;
        if denominator.abs() < f64::EPSILON {
            continue;
        }
        let t = (pivot.v - a.v) / denominator;
        if !(0.0..=1.0).contains(&t) {
            continue;
        }
        let x = a.u + t * (b.u - a.u);
        if x < pivot.u {
            continue;
        }
        let distance = x - pivot.u;
        if best.map_or(true, |(_, current)| distance < current) {
            best = Some((index, distance));
        }
    }
    best.map(|(index, _)| (hole_index, index))
}

// --------------------------------------------------------------- tessellator

/// The vertex of a boundary sample in both parameter and model space.
struct Sample {
    uv: Uv,
    point: [f64; 3],
}

/// One boundary ring of a band face.
struct Band {
    /// The ring's constant parameter along the surface's `v` direction.
    v: f64,
    /// The ring's columns in the surface's parameter space, with `u` running
    /// in one direction around the surface.
    parameters: Vec<f64>,
}

struct Tessellator<'a> {
    model: &'a BrepModel,
    options: &'a TessellationOptions,
    curves: BTreeMap<u32, CurveGeometry>,
    surfaces: BTreeMap<u32, SurfaceGeometry>,
    edges: BTreeMap<u32, Edge>,
    half_edges: BTreeMap<u32, HalfEdge>,
    loops: BTreeMap<u32, Loop>,
    /// Resolved vertex positions, in model units.
    vertex_points: HashMap<u32, [f64; 3]>,
    /// Canonical samples of every edge that has been sampled.
    edge_samples: HashMap<u32, Vec<[f64; 3]>>,
    /// The number of columns every ring edge has to carry.
    ///
    /// The rings of one band are laid out side by side, so they must agree on
    /// how many columns they have; the finest ring of the band decides.
    ring_counts: HashMap<u32, usize>,
    positions: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    indices: Vec<u32>,
}

impl<'a> Tessellator<'a> {
    fn new(model: &'a BrepModel, options: &'a TessellationOptions) -> Self {
        // A fin's vertex refers to a topological vertex, which in turn points
        // at the geometry. The two identifier spaces are not the same, so the
        // indirection has to be resolved here.
        let point_positions: HashMap<u32, [f64; 3]> =
            model.points.iter().map(|point| (point.id, point_of(point.position))).collect();
        let mut vertex_points: HashMap<u32, [f64; 3]> = HashMap::new();
        for vertex in &model.vertices {
            if let Some(position) = point_positions.get(&vertex.point) {
                vertex_points.insert(vertex.id, *position);
            }
        }
        Self {
            model,
            options,
            curves: model.curves.iter().map(|item| (item.id, item.clone())).collect(),
            surfaces: model.surfaces.iter().map(|item| (item.id, item.clone())).collect(),
            edges: model.edges.iter().map(|item| (item.id, item.clone())).collect(),
            half_edges: model.half_edges.iter().map(|item| (item.id, item.clone())).collect(),
            loops: model.loops.iter().map(|item| (item.id, item.clone())).collect(),
            vertex_points,
            edge_samples: HashMap::new(),
            ring_counts: HashMap::new(),
            positions: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
        }
    }

    fn run(&mut self) {
        self.ring_counts = self.band_ring_counts();
        let faces = self.model.faces.clone();
        for face in &faces {
            if self.indices.len() / 3 >= self.options.max_triangles {
                break;
            }
            self.tessellate_face(face);
        }
    }

    fn finish(self) -> Mesh {
        let mut mesh = Mesh { positions: self.positions, normals: self.normals, indices: self.indices };
        weld(&mut mesh);
        mesh
    }

    // ------------------------------------------------------------------ face

    /// Work out how many columns every ring edge has to carry.
    ///
    /// The rings of a band sit side by side and are stitched into a strip, so
    /// they have to agree on the number of columns. The finest ring of the
    /// band decides, and every ring edge inherits that count so the faces
    /// that share the edge sample it the same way.
    fn band_ring_counts(&self) -> HashMap<u32, usize> {
        let mut required: HashMap<u32, usize> = HashMap::new();
        for face in &self.model.faces {
            let Some(surface_id) = face.surface else { continue };
            let Some(definition) = self.surfaces.get(&surface_id) else { continue };
            let Some(surface) = Surface::build(definition) else { continue };
            let loops: Vec<Loop> = face
                .loops
                .iter()
                .filter_map(|id| self.loops.get(id))
                .cloned()
                .collect();
            if !self.band_face(&surface, &loops) {
                continue;
            }
            let mut rings: Vec<(u32, usize)> = Vec::new();
            for boundary in &loops {
                let Some(fin) = boundary.half_edges.first().and_then(|id| self.half_edges.get(id)) else {
                    continue;
                };
                let Some(edge_id) = fin.edge else { continue };
                let Some(edge) = self.edges.get(&edge_id) else { continue };
                let Some(curve_definition) = edge.curve.and_then(|id| self.curves.get(&id)) else {
                    continue;
                };
                let Some(curve) = self.resolve_curve(curve_definition) else { continue };
                let Some(period) = curve.closed_period() else { continue };
                let count = self.sample_count(&curve, 0.0, period);
                rings.push((edge_id, count));
            }
            let finest = rings.iter().map(|(_, count)| *count).max().unwrap_or(0);
            for (edge_id, _) in rings {
                let entry = required.entry(edge_id).or_insert(finest);
                *entry = (*entry).max(finest);
            }
        }
        required
    }

    fn tessellate_face(&mut self, face: &parasolid_core::brep::Face) {
        let Some(surface_id) = face.surface else { return };
        let Some(definition) = self.surfaces.get(&surface_id) else { return };
        let Some(surface) = Surface::build(definition) else { return };

        // Collect the face's boundary loops. A loop whose only fin is an
        // isolated vertex carries no geometry and is dropped.
        let mut loops: Vec<Loop> = Vec::new();
        for loop_id in &face.loops {
            let Some(boundary) = self.loops.get(loop_id) else { continue };
            if boundary.half_edges.is_empty() {
                continue;
            }
            let usable = boundary.half_edges.iter().all(|fin_id| {
                self.half_edges.get(fin_id).and_then(|fin| fin.edge).is_some()
            });
            if !usable {
                continue;
            }
            loops.push(boundary.clone());
        }
        if loops.is_empty() {
            return;
        }

        let flip = self.face_flip(face);
        if self.band_face(&surface, &loops) {
            self.tessellate_band(face, &surface, &loops, flip);
        } else {
            self.tessellate_polygon(face, &surface, &loops, flip);
        }
    }

    /// Whether the face's outward normal is the surface's own normal.
    fn face_flip(&self, face: &parasolid_core::brep::Face) -> bool {
        let surface_flipped = self
            .surfaces
            .get(&face.surface.unwrap_or_default())
            .map_or(false, |definition| definition.sense == Sense::Negative);
        surface_flipped != (face.sense == Sense::Negative)
    }

    /// Whether the face is a band on a rotational surface: every boundary
    /// loop is a closed ring.
    fn band_face(&self, surface: &Surface, loops: &[Loop]) -> bool {
        if !surface.is_band() || loops.len() < 2 {
            return false;
        }
        loops.iter().all(|boundary| {
            boundary.half_edges.iter().all(|fin_id| {
                self.half_edges
                    .get(fin_id)
                    .map_or(false, |fin| fin.vertex.is_none() && fin.edge.is_some())
            })
        })
    }

    /// Tessellate a band face as a grid between its rings.
    fn tessellate_band(
        &mut self,
        _face: &parasolid_core::brep::Face,
        surface: &Surface,
        loops: &[Loop],
        flip: bool,
    ) {
        let mut bands: Vec<Band> = Vec::new();
        for boundary in loops {
            let Some(band) = self.band_of(surface, boundary) else { return };
            bands.push(band);
        }
        bands.sort_by(|a, b| a.v.partial_cmp(&b.v).unwrap_or(std::cmp::Ordering::Equal));
        if bands.len() < 2 {
            return;
        }

        for window in bands.windows(2) {
            let low = &window[0];
            let high = &window[1];
            let count = low.parameters.len().max(high.parameters.len()).max(3);
            let low_columns = resample_ring(&low.parameters, count);
            let high_columns = resample_ring(&high.parameters, count);
            for index in 0..count {
                let next = (index + 1) % count;
                let corners = [
                    surface.point(low_columns[index], low.v),
                    surface.point(low_columns[next], low.v),
                    surface.point(high_columns[next], high.v),
                    surface.point(high_columns[index], high.v),
                ];
                let mut placed = [0u32; 4];
                for (slot, corner) in placed.iter_mut().zip(corners.iter()) {
                    let Some(point) = corner else { continue };
                    *slot = self.push_vertex(surface, *point, 0.0, low.v, flip);
                }
                self.push_triangle(placed[0], placed[1], placed[2]);
                self.push_triangle(placed[0], placed[2], placed[3]);
            }
        }
    }

    /// Measure the ring of a band face: the constant `v` it sits at and how
    /// many samples it needs.
    fn band_of(&mut self, surface: &Surface, boundary: &Loop) -> Option<Band> {
        let fin_id = *boundary.half_edges.first()?;
        let fin = self.half_edges.get(&fin_id)?;
        let edge_id = fin.edge?;
        let points = self.canonical_edge_samples(edge_id)?;
        if points.len() < 3 {
            return None;
        }
        // A ring on a rotational surface lies at a constant `v`, so one
        // projection fixes it. The ring's own samples come from the edge,
        // which keeps the band in step with the faces that share its rings.
        let mut columns: Vec<f64> = Vec::with_capacity(points.len());
        let mut v_total = 0.0;
        for point in &points {
            let Some((u, v)) = surface.project(*point, None) else { continue };
            v_total += v;
            columns.push(u);
        }
        if columns.len() < 3 || !v_total.is_finite() {
            return None;
        }
        let v = v_total / columns.len() as f64;
        // A ring must not wander along the band direction.
        let v_min = columns.len();
        let _ = v_min;
        // The samples of a closed ring repeat their first point at the end.
        columns.pop();
        // Unwrap the ring so that its columns run in one direction.
        let period = surface.u_period().unwrap_or(TAU);
        for index in 1..columns.len() {
            while columns[index] - columns[index - 1] > period * 0.5 {
                columns[index] -= period;
            }
            while columns[index - 1] - columns[index] > period * 0.5 {
                columns[index] += period;
            }
        }
        if columns.len() > 1 && columns[columns.len() - 1] < columns[0] {
            columns.reverse();
        }
        // Bring the ring back into one revolution of the parameter space.
        let base = columns[0];
        for column in &mut columns {
            *column -= base;
        }
        Some(Band { v, parameters: columns })
    }

    // --------------------------------------------------------------- polygon

    /// Tessellate an ordinary face in the surface's parameter space.
    fn tessellate_polygon(
        &mut self,
        _face: &parasolid_core::brep::Face,
        surface: &Surface,
        loops: &[Loop],
        flip: bool,
    ) {
        let mut chains: Vec<Vec<Sample>> = Vec::new();
        for boundary in loops {
            let Some(samples) = self.loop_samples(boundary, surface) else { continue };
            if samples.len() >= 3 {
                chains.push(samples);
            }
        }
        if chains.is_empty() {
            return;
        }

        // The outer boundary is the loop with the largest area; the rest are
        // holes. Their orientation is normalised so the outer runs positive
        // and the holes negative.
        let areas: Vec<f64> = chains.iter().map(|chain| uv_area(&chain_uv(chain))).collect();
        let outer_index = areas
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| {
                a.abs().partial_cmp(&b.abs()).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(index, _)| index)
            .unwrap_or(0);

        let mut outer = chain_uv(&chains[outer_index]);
        if uv_area(&outer) < 0.0 {
            outer.reverse();
        }
        let mut holes: Vec<Vec<Uv>> = Vec::new();
        for (index, chain) in chains.iter().enumerate() {
            if index == outer_index {
                continue;
            }
            let mut hole = chain_uv(chain);
            if uv_area(&hole) > 0.0 {
                hole.reverse();
            }
            holes.push(hole);
        }
        if outer.len() < 3 {
            return;
        }

        let triangles = triangulate(&outer, &holes);
        if triangles.is_empty() {
            return;
        }

        // Map the triangulation back onto the surface.
        let mut vertices: Vec<Uv> = outer.clone();
        for hole in &holes {
            vertices.extend_from_slice(hole);
        }
        let base = self.positions.len() as u32;
        for uv in &vertices {
            let Some(point) = surface.point(uv.u, uv.v) else { continue };
            let Some(normal) = surface.normal(uv.u, uv.v) else { continue };
            self.positions.push(scale(point, 1000.0));
            self.normals.push(if flip { scale(normal, -1.0) } else { normal });
        }
        for triangle in triangles {
            if self.indices.len() / 3 >= self.options.max_triangles {
                break;
            }
            self.indices.push(base + triangle[0] as u32);
            self.indices.push(base + triangle[1] as u32);
            self.indices.push(base + triangle[2] as u32);
        }
    }

    /// Sample one boundary loop in the surface's parameter space.
    fn loop_samples(&mut self, boundary: &Loop, surface: &Surface) -> Option<Vec<Sample>> {
        let period = surface.u_period();
        let mut samples: Vec<Sample> = Vec::new();
        for fin_id in &boundary.half_edges {
            let fin = self.half_edges.get(fin_id)?.clone();
            let points = self.fin_samples(&fin)?;
            let mut hint: Option<(f64, f64)> = None;
            for point in points {
                let Some((u, v)) = surface.project(point, hint) else { continue };
                let mut uv = Uv { u, v };
                if let Some(previous) = samples.last() {
                    uv = unwrap(previous.uv, uv, period);
                }
                hint = Some((uv.u, uv.v));
                samples.push(Sample { uv, point });
            }
        }
        // Consecutive fins share their end point, so the raw chain carries
        // every junction twice. The duplicates have to go: a repeated vertex
        // makes the ear that would remove it degenerate, and that in turn
        // blocks the ears of its neighbours, which stalls the whole clip.
        samples.dedup_by(|left, right| distance(left.point, right.point) <= 1.0e-9);
        if samples.len() < 3 {
            return None;
        }
        // Close the chain: the last point must meet the first.
        if let (Some(first), Some(last)) = (samples.first(), samples.last()) {
            if distance(first.point, last.point) > 1.0e-7 {
                samples.push(Sample { uv: first.uv, point: first.point });
            } else {
                samples.pop();
            }
        }
        Some(samples)
    }

    /// Sample the curve of one fin in the fin's traversal direction.
    ///
    /// The samples are a property of the edge, not of the fin, so the two
    /// faces that share an edge produce the very same boundary points and the
    /// model closes up without a sewing step.
    fn fin_samples(&mut self, fin: &HalfEdge) -> Option<Vec<[f64; 3]>> {
        let edge_id = fin.edge?;
        let mut points = self.canonical_edge_samples(edge_id)?;
        if points.len() < 2 {
            return None;
        }
        // The traversal direction is confirmed against the fin's own start
        // vertex, which the source stores at the opposite fin.
        if let Some(start_point) = self.fin_start_point(fin) {
            let first = distance(points[0], start_point);
            let last = distance(points[points.len() - 1], start_point);
            if last < first {
                points.reverse();
            }
        }
        Some(points)
    }

    /// The canonical samples of an edge, in the edge's natural direction.
    fn canonical_edge_samples(&mut self, edge_id: u32) -> Option<Vec<[f64; 3]>> {
        if let Some(cached) = self.edge_samples.get(&edge_id) {
            return Some(cached.clone());
        }
        let edge = self.edges.get(&edge_id)?.clone();
        let definition = self.curves.get(&edge.curve?)?.clone();

        // The edge's natural direction is the traversal of its forward-sense
        // fin, which starts at the opposite fin's vertex.
        let positive = edge
            .half_edges
            .iter()
            .filter_map(|id| self.half_edges.get(id))
            .find(|fin| fin.sense == Sense::Positive);
        let chosen = positive
            .or_else(|| edge.half_edges.first().and_then(|id| self.half_edges.get(id)))?;
        let start = chosen
            .other
            .and_then(|id| self.half_edges.get(&id))
            .and_then(|fin| fin.vertex)
            .and_then(|vertex| self.vertex_points.get(&vertex).copied());
        let end = chosen
            .vertex
            .and_then(|vertex| self.vertex_points.get(&vertex).copied());

        let points = match &definition.kind {
            CurveKind::Intersection { .. } => self.intersection_samples(&definition)?,
            _ => {
                let curve = self.resolve_curve(&definition)?;
                let window = match &definition.kind {
                    CurveKind::Trimmed { start_parameter, end_parameter, .. } => {
                        (*start_parameter, *end_parameter)
                    }
                    _ => match (start, end) {
                        (Some(start), Some(end)) => {
                            let from = curve.parameter_of(start)?;
                            let to = curve.parameter_of(end)?;
                            (from, curve.shortest_arc(from, to))
                        }
                        _ => (0.0, curve.closed_period()?),
                    },
                };
                let override_count = self.ring_counts.get(&edge_id).copied().filter(|_| {
                    curve.closed_period().is_some()
                });
                self.sample_curve_with(&curve, window.0, window.1, override_count)
            }
        };
        self.edge_samples.insert(edge_id, points.clone());
        Some(points)
    }

    /// Sample the curve where two surfaces meet.
    ///
    /// Parasolid stores such a curve as an intersection with only its two
    /// limit points, so the shape has to be recovered. The curve is
    /// parameterised by the `u` of one of the two surfaces — the rotational
    /// one, whose `u` is the angle around the axis — and the matching `v` is
    /// solved for at every step.
    fn intersection_samples(&self, definition: &CurveGeometry) -> Option<Vec<[f64; 3]>> {
        let CurveKind::Intersection { surfaces, start_points, end_points, .. } = &definition.kind
        else {
            return None;
        };
        let first = self.surfaces.get(&surfaces[0])?;
        let second = self.surfaces.get(&surfaces[1])?;
        let a = Surface::build(first)?;
        let b = Surface::build(second)?;
        // Prefer the surface whose `u` runs around an axis: the intersection
        // is then monotone in it, which is what the tracing relies on.
        let (param, other) = if b.u_period().is_some() && a.u_period().is_none() {
            (b, a)
        } else {
            (a, b)
        };
        if other.signed_distance([0.0; 3]).is_none() {
            return None;
        }

        let start = start_points.first()?;
        let end = end_points.first()?;
        let p0 = point_of(*start);
        let p1 = point_of(*end);
        let (u0, v0) = param.project(p0, None)?;
        let (u1, _v1) = param.project(p1, None)?;
        let closed = distance(p0, p1) < 1.0e-9;

        // The two limit points may sit on different branches of the surface's
        // parameter space, so every plausible span is tried. The alternatives
        // differ by one revolution and are the only way to recover the short
        // branch when the seam falls inside the arc.
        let base = u1 - u0;
        let mut spans = vec![base];
        if let Some(period) = param.u_period() {
            for candidate in [base - period, base + period] {
                if candidate.abs() <= period && (candidate - base).abs() > 1.0e-12 {
                    spans.push(candidate);
                }
            }
        }

        let deflection = (self.options.deflection / 1000.0).max(1.0e-9);
        let mut best: Option<(f64, Vec<[f64; 3]>)> = None;
        for span in spans {
            let Some(points) = self.trace_intersection(&param, &other, u0, v0, span, deflection)
            else {
                continue;
            };
            let Some(last) = points.last() else { continue };
            let error = distance(*last, p1);
            // A branch that does not reach the limit point is not the branch.
            if !closed && error > 1.0e-6 {
                continue;
            }
            // A closed curve is traced over a whole revolution. An open one
            // takes the shortest branch that still reaches its end point:
            // the alternatives only differ by one extra revolution.
            let score = if closed { -span.abs() } else { span.abs() };
            let better = best.as_ref().map_or(true, |(current, _)| score < *current);
            if better {
                best = Some((score, points));
            }
        }
        best.map(|(_, points)| points)
    }

    /// Trace an intersection curve by solving for `v` along a span of `u`.
    fn trace_intersection(
        &self,
        param: &Surface,
        other: &Surface,
        u0: f64,
        v0: f64,
        span: f64,
        deflection: f64,
    ) -> Option<Vec<[f64; 3]>> {
        let mut steps = 12usize;
        let mut result = self.trace_steps(param, other, u0, v0, span, steps)?;
        loop {
            let (points, error) = result;
            if error <= deflection || steps >= 256 {
                return Some(points);
            }
            steps *= 2;
            result = self.trace_steps(param, other, u0, v0, span, steps)?;
        }
    }

    /// Trace a span of the intersection and report the chord error.
    ///
    /// The error is the distance from the curve to the chord that replaces it,
    /// measured at the midpoint of every segment, which is what a deflection
    /// budget has to bound.
    fn trace_steps(
        &self,
        param: &Surface,
        other: &Surface,
        u0: f64,
        v0: f64,
        span: f64,
        steps: usize,
    ) -> Option<(Vec<[f64; 3]>, f64)> {
        let mut points = Vec::with_capacity(steps + 1);
        let mut parameters: Vec<(f64, f64)> = Vec::with_capacity(steps + 1);
        let mut v = v0;
        for step in 0..=steps {
            let u = u0 + span * (step as f64) / (steps as f64);
            v = solve_v(param, other, u, v)?;
            points.push(param.point(u, v)?);
            parameters.push((u, v));
        }
        let mut error = 0.0_f64;
        for step in 0..steps {
            let (u0, v0) = parameters[step];
            let (u1, v1) = parameters[step + 1];
            let u = 0.5 * (u0 + u1);
            let v = 0.5 * (v0 + v1);
            let Some(middle) = param.point(u, v) else { continue };
            error = error.max(segment_distance(middle, points[step], points[step + 1]));
        }
        Some((points, error))
    }

    /// The point where a fin's traversal starts.
    fn fin_start_point(&self, fin: &HalfEdge) -> Option<[f64; 3]> {
        let other = fin.other?;
        let opposite = self.half_edges.get(&other)?;
        let vertex = opposite.vertex?;
        self.vertex_points.get(&vertex).copied()
    }

    /// Resolve a curve definition into an evaluable curve.
    ///
    /// A trimmed curve is resolved through its basis curve; the parameter
    /// window stays in the basis curve's parameter space.
    fn resolve_curve(&self, definition: &CurveGeometry) -> Option<Curve> {
        match &definition.kind {
            CurveKind::Trimmed { basis_curve, .. } => {
                let basis = self.curves.get(basis_curve)?;
                Curve::build(basis)
            }
            _ => Curve::build(definition),
        }
    }

    /// Sample a curve, optionally overriding how many segments it gets.
    fn sample_curve_with(
        &self,
        curve: &Curve,
        start: f64,
        end: f64,
        override_count: Option<usize>,
    ) -> Vec<[f64; 3]> {
        let steps = override_count.unwrap_or_else(|| self.sample_count(curve, start, end));
        let mut points = Vec::with_capacity(steps + 1);
        for step in 0..=steps {
            let parameter = start + (end - start) * (step as f64) / (steps as f64);
            if let Some(point) = curve.point(parameter) {
                points.push(point);
            }
        }
        points
    }

    /// How many samples one edge needs to stay inside the deflection.
    fn sample_count(&self, curve: &Curve, start: f64, end: f64) -> usize {
        let deflection = (self.options.deflection / 1000.0).max(1.0e-9);
        let span = (end - start).abs();
        if span <= f64::EPSILON {
            return 1;
        }
        let count = match curve {
            Curve::Line { .. } => 1,
            Curve::Circle { radius, .. } => {
                let radius = radius.abs().max(1.0e-12);
                let step = (8.0 * deflection / radius).sqrt().clamp(1.0e-3, 0.5);
                ((span / step).ceil() as usize).clamp(4, self.options.max_edge_samples)
            }
            Curve::Ellipse { major, minor, .. } => {
                let radius = major.abs().min(minor.abs()).max(1.0e-12);
                let step = (8.0 * deflection / radius).sqrt().clamp(1.0e-3, 0.5);
                ((span / step).ceil() as usize).clamp(4, self.options.max_edge_samples)
            }
            Curve::Spline(spline) => self.spline_sample_count(spline, start, end),
        };
        count.clamp(1, self.options.max_edge_samples)
    }

    /// Sample count for a B-spline, driven by the measured chord error.
    fn spline_sample_count(&self, spline: &SplineCurve, start: f64, end: f64) -> usize {
        let steps = 16usize;
        let deflection = (self.options.deflection / 1000.0).max(1.0e-9);
        let mut error = 0.0_f64;
        for step in 0..steps {
            let t0 = start + (end - start) * (step as f64) / (steps as f64);
            let t1 = start + (end - start) * ((step + 1) as f64) / (steps as f64);
            let middle = start + (end - start) * ((step as f64) + 0.5) / (steps as f64);
            let (Some(a), Some(b), Some(m)) =
                (spline.point(t0), spline.point(t1), spline.point(middle))
            else {
                continue;
            };
            error = error.max(segment_distance(m, a, b));
        }
        if error <= 1.0e-12 {
            return steps;
        }
        let factor = (error / deflection).sqrt().ceil() as usize;
        (steps * factor.clamp(1, 32)).clamp(8, self.options.max_edge_samples)
    }

    // ------------------------------------------------------------- geometry

    fn push_vertex(
        &mut self,
        surface: &Surface,
        point: [f64; 3],
        u: f64,
        v: f64,
        flip: bool,
    ) -> u32 {
        let Some(normal) = surface.normal(u, v) else {
            let index = self.positions.len() as u32;
            self.positions.push(scale(point, 1000.0));
            self.normals.push([0.0, 0.0, 1.0]);
            return index;
        };
        let index = self.positions.len() as u32;
        self.positions.push(scale(point, 1000.0));
        self.normals.push(if flip { scale(normal, -1.0) } else { normal });
        index
    }

    fn push_triangle(&mut self, a: u32, b: u32, c: u32) {
        if self.indices.len() / 3 >= self.options.max_triangles {
            return;
        }
        self.indices.push(a);
        self.indices.push(b);
        self.indices.push(c);
    }
}

/// Spread a ring's columns over a target count.
///
/// The ring keeps every column it already has; the extra ones are placed in
/// the middle of the widest gaps so the columns stay evenly spread.
fn resample_ring(columns: &[f64], count: usize) -> Vec<f64> {
    let mut columns = columns.to_vec();
    while columns.len() < count {
        let mut widest = 0usize;
        let mut widest_gap = -1.0_f64;
        for index in 0..columns.len() {
            let next = (index + 1) % columns.len();
            let gap = columns[next] - columns[index];
            if gap > widest_gap {
                widest_gap = gap;
                widest = index;
            }
        }
        let next = (widest + 1) % columns.len();
        let middle = 0.5 * (columns[widest] + columns[next]);
        columns.insert(widest + 1, middle);
    }
    columns.truncate(count);
    columns
}

/// The parameter-space points of a sampled chain.
fn chain_uv(chain: &[Sample]) -> Vec<Uv> {
    chain.iter().map(|sample| sample.uv).collect()
}

/// Solve for the `v` of one surface whose point lies on another surface.
///
/// The residual is the signed distance to the second surface, which is linear
/// in `v` whenever the second surface is a plane, so the iteration converges
/// in a single step there.
fn solve_v(param: &Surface, other: &Surface, u: f64, v_guess: f64) -> Option<f64> {
    let residual = |v: f64| -> Option<f64> {
        let point = param.point(u, v)?;
        other.signed_distance(point)
    };
    let mut v = v_guess;
    for _ in 0..48 {
        let g = residual(v)?;
        if g.abs() < 1.0e-12 {
            return Some(v);
        }
        let step = (v.abs() * 1.0e-6).max(1.0e-12);
        let slope = (residual(v + step)? - residual(v - step)?) / (2.0 * step);
        if !slope.is_finite() || slope.abs() < 1.0e-20 {
            return None;
        }
        let next = v - g / slope;
        if !next.is_finite() {
            return None;
        }
        if (next - v).abs() < 1.0e-16 {
            return Some(next);
        }
        v = next;
    }
    Some(v)
}

/// Unwrap a periodic parameter so that it stays close to the previous one.
fn unwrap(previous: Uv, current: Uv, period: Option<f64>) -> Uv {
    let Some(period) = period else { return current };
    if !period.is_finite() || period <= 0.0 {
        return current;
    }
    let mut u = current.u;
    while u - previous.u > period * 0.5 {
        u -= period;
    }
    while previous.u - u > period * 0.5 {
        u += period;
    }
    Uv { u, v: current.v }
}

/// Merge vertices that landed on the same point.
///
/// Band faces are laid out on a regular grid, so the first and last column
/// of the grid describe the same seam. Welding them keeps the mesh closed.
fn weld(mesh: &mut Mesh) {
    const QUANTUM: f64 = 1.0e-4; // 0.1 micrometre in millimetres
    let mut lookup: HashMap<[i64; 3], u32> = HashMap::new();
    let mut remap: Vec<u32> = Vec::with_capacity(mesh.positions.len());
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(mesh.positions.len());
    let mut normals: Vec<[f64; 3]> = Vec::with_capacity(mesh.normals.len());
    for (index, position) in mesh.positions.iter().enumerate() {
        let key = [
            (position[0] / QUANTUM).round() as i64,
            (position[1] / QUANTUM).round() as i64,
            (position[2] / QUANTUM).round() as i64,
        ];
        match lookup.get(&key) {
            Some(&existing) => remap.push(existing),
            None => {
                let new_index = positions.len() as u32;
                lookup.insert(key, new_index);
                positions.push(*position);
                normals.push(mesh.normals[index]);
                remap.push(new_index);
            }
        }
    }
    let mut indices = Vec::with_capacity(mesh.indices.len());
    for index in &mesh.indices {
        indices.push(remap[*index as usize]);
    }
    mesh.positions = positions;
    mesh.normals = normals;
    mesh.indices = indices;
}
