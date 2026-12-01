//! Unofficial JavaScript/WebAssembly bindings for the `parry3d` collision-detection crate.

use parry3d::bounding_volume::{Aabb as PAabb, BoundingSphere as PBoundingSphere};
// glam comes through parry3d's re-export so it always matches the version parry3d uses;
// a separate `glam` dependency at another version would give incompatible types.
use parry3d::glamx::EulerRot;
use parry3d::math::{Pose as PPose, Real, Rotation as PRot, Vector as PVec};
use parry3d::query::{self, ClosestPoints as PClosestPoints};
use parry3d::shape::{ShapeType as PShapeType, SharedShape};
use parry3d::utils::Array2;
use wasm_bindgen::prelude::*;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn unsupported(_: query::Unsupported) -> JsError {
    JsError::new("parry3d: this query is not supported for the given pair of shapes")
}

fn points_from_flat(data: &[f32], what: &str) -> Result<Vec<PVec>, JsError> {
    if !data.len().is_multiple_of(3) {
        return Err(JsError::new(&format!(
            "{what}: expected a flat array of xyz triples (length multiple of 3), got length {}",
            data.len()
        )));
    }
    Ok(data
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| PVec::new(x, y, z))
        .collect())
}

fn indices_from_flat<const N: usize>(data: &[u32], what: &str) -> Result<Vec<[u32; N]>, JsError> {
    if !data.len().is_multiple_of(N) {
        return Err(JsError::new(&format!(
            "{what}: index array length must be a multiple of {N}, got {}",
            data.len()
        )));
    }
    Ok(data.as_chunks::<N>().0.to_vec())
}

/// Normalizes a rotation, rejecting ones that can't be normalized (zero length, NaN, infinite).
fn unit_rotation(q: PRot, what: &str) -> Result<PRot, JsError> {
    let len2 = q.length_squared();
    if !len2.is_finite() || len2 == 0.0 {
        return Err(JsError::new(&format!(
            "{what}: rotation quaternion must have a finite, non-zero length"
        )));
    }
    Ok(q.normalize())
}

fn check_indices(indices: &[u32], n_vertices: usize, what: &str) -> Result<(), JsError> {
    if let Some(&bad) = indices.iter().find(|&&i| i as usize >= n_vertices) {
        return Err(JsError::new(&format!(
            "{what}: index {bad} out of bounds for {n_vertices} vertices"
        )));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Vec3 / Quat / Pose
// ---------------------------------------------------------------------------

/// A 3D vector / point.
#[wasm_bindgen]
#[derive(Clone, Copy, Debug, Default)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[wasm_bindgen]
impl Vec3 {
    #[wasm_bindgen(constructor)]
    pub fn new(x: f32, y: f32, z: f32) -> Vec3 {
        Vec3 { x, y, z }
    }

    pub fn zero() -> Vec3 {
        Vec3::default()
    }

    pub fn length(&self) -> f32 {
        self.raw().length()
    }

    pub fn normalize(&self) -> Vec3 {
        self.raw().normalize_or_zero().into()
    }

    pub fn add(&self, o: &Vec3) -> Vec3 {
        (self.raw() + o.raw()).into()
    }

    pub fn sub(&self, o: &Vec3) -> Vec3 {
        (self.raw() - o.raw()).into()
    }

    pub fn scale(&self, s: f32) -> Vec3 {
        (self.raw() * s).into()
    }

    pub fn dot(&self, o: &Vec3) -> f32 {
        self.raw().dot(o.raw())
    }

    pub fn cross(&self, o: &Vec3) -> Vec3 {
        self.raw().cross(o.raw()).into()
    }

    #[wasm_bindgen(js_name = toArray)]
    pub fn to_array(&self) -> Vec<f32> {
        vec![self.x, self.y, self.z]
    }

    #[wasm_bindgen(js_name = toString)]
    pub fn to_js_string(&self) -> String {
        format!("Vec3({}, {}, {})", self.x, self.y, self.z)
    }
}

impl Vec3 {
    fn raw(&self) -> PVec {
        PVec::new(self.x, self.y, self.z)
    }
}

impl From<PVec> for Vec3 {
    fn from(v: PVec) -> Self {
        Vec3 { x: v.x, y: v.y, z: v.z }
    }
}

/// A unit quaternion representing a 3D rotation.
#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct Quat {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

#[wasm_bindgen]
impl Quat {
    /// Builds a quaternion from raw components. It is normalized automatically; a zero or
    /// non-finite quaternion throws.
    #[wasm_bindgen(constructor)]
    pub fn new(x: f32, y: f32, z: f32, w: f32) -> Result<Quat, JsError> {
        unit_rotation(PRot::from_xyzw(x, y, z, w), "Quat").map(Into::into)
    }

    pub fn identity() -> Quat {
        PRot::IDENTITY.into()
    }

    /// Rotation of `angle` radians around `axis` (which is normalized automatically).
    #[wasm_bindgen(js_name = fromAxisAngle)]
    pub fn from_axis_angle(axis: &Vec3, angle: f32) -> Quat {
        PRot::from_axis_angle(axis.raw().normalize_or_zero(), angle).into()
    }

    /// Rotation from Euler angles in radians, applied in XYZ order.
    #[wasm_bindgen(js_name = fromEuler)]
    pub fn from_euler(x: f32, y: f32, z: f32) -> Quat {
        PRot::from_euler(EulerRot::XYZ, x, y, z).into()
    }

    pub fn mul(&self, o: &Quat) -> Quat {
        (self.raw() * o.raw()).into()
    }

    pub fn inverse(&self) -> Quat {
        self.raw().inverse().into()
    }

    #[wasm_bindgen(js_name = rotateVector)]
    pub fn rotate_vector(&self, v: &Vec3) -> Vec3 {
        (self.raw() * v.raw()).into()
    }

    #[wasm_bindgen(js_name = toString)]
    pub fn to_js_string(&self) -> String {
        format!("Quat({}, {}, {}, {})", self.x, self.y, self.z, self.w)
    }
}

impl Quat {
    fn raw(&self) -> PRot {
        PRot::from_xyzw(self.x, self.y, self.z, self.w)
    }
}

impl From<PRot> for Quat {
    fn from(q: PRot) -> Self {
        Quat { x: q.x, y: q.y, z: q.z, w: q.w }
    }
}

/// A rigid transform: rotation followed by translation.
#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    inner: PPose,
}

#[wasm_bindgen]
impl Pose {
    #[wasm_bindgen(constructor)]
    /// Pose from a translation and a rotation. Use `identity`, `fromTranslation` or
    /// `fromRotation` when you only need one part.
    // Arguments are borrowed: taking a wasm-bindgen struct by value would consume, and free,
    // the caller's JS object (and wasm-bindgen 0.2.130 can't borrow through `Option`).
    pub fn new(translation: &Vec3, rotation: &Quat) -> Result<Pose, JsError> {
        let r = unit_rotation(rotation.raw(), "Pose")?;
        Ok(Pose { inner: PPose::from_parts(translation.raw(), r) })
    }

    pub fn identity() -> Pose {
        Pose { inner: PPose::IDENTITY }
    }

    #[wasm_bindgen(js_name = fromTranslation)]
    pub fn from_translation(x: f32, y: f32, z: f32) -> Pose {
        Pose { inner: PPose::from_translation(PVec::new(x, y, z)) }
    }

    #[wasm_bindgen(js_name = fromRotation)]
    pub fn from_rotation(rotation: &Quat) -> Result<Pose, JsError> {
        Ok(Pose { inner: PPose::from_rotation(unit_rotation(rotation.raw(), "Pose.fromRotation")?) })
    }

    #[wasm_bindgen(getter)]
    pub fn translation(&self) -> Vec3 {
        self.inner.translation.into()
    }

    #[wasm_bindgen(setter)]
    pub fn set_translation(&mut self, t: &Vec3) {
        self.inner.translation = t.raw();
    }

    #[wasm_bindgen(getter)]
    pub fn rotation(&self) -> Quat {
        self.inner.rotation.into()
    }

    #[wasm_bindgen(setter)]
    pub fn set_rotation(&mut self, r: &Quat) -> Result<(), JsError> {
        self.inner.rotation = unit_rotation(r.raw(), "Pose.rotation")?;
        Ok(())
    }

    /// Returns `this * other` (apply `other` first, then `this`).
    pub fn mul(&self, other: &Pose) -> Pose {
        Pose { inner: self.inner * other.inner }
    }

    pub fn inverse(&self) -> Pose {
        Pose { inner: self.inner.inverse() }
    }

    #[wasm_bindgen(js_name = transformPoint)]
    pub fn transform_point(&self, p: &Vec3) -> Vec3 {
        self.inner.transform_point(p.raw()).into()
    }

    #[wasm_bindgen(js_name = transformVector)]
    pub fn transform_vector(&self, v: &Vec3) -> Vec3 {
        self.inner.transform_vector(v.raw()).into()
    }

    #[wasm_bindgen(js_name = inverseTransformPoint)]
    pub fn inverse_transform_point(&self, p: &Vec3) -> Vec3 {
        self.inner.inverse_transform_point(p.raw()).into()
    }

    #[wasm_bindgen(js_name = inverseTransformVector)]
    pub fn inverse_transform_vector(&self, v: &Vec3) -> Vec3 {
        self.inner.inverse_transform_vector(v.raw()).into()
    }
}

// ---------------------------------------------------------------------------
// Bounding volumes, mass properties
// ---------------------------------------------------------------------------

/// Axis-aligned bounding box.
#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct Aabb {
    #[wasm_bindgen(readonly)]
    pub mins: Vec3,
    #[wasm_bindgen(readonly)]
    pub maxs: Vec3,
}

#[wasm_bindgen]
impl Aabb {
    #[wasm_bindgen(constructor)]
    pub fn new(mins: &Vec3, maxs: &Vec3) -> Aabb {
        Aabb { mins: *mins, maxs: *maxs }
    }

    pub fn center(&self) -> Vec3 {
        self.raw().center().into()
    }

    #[wasm_bindgen(js_name = halfExtents)]
    pub fn half_extents(&self) -> Vec3 {
        self.raw().half_extents().into()
    }

    pub fn intersects(&self, other: &Aabb) -> bool {
        use parry3d::bounding_volume::BoundingVolume;
        self.raw().intersects(&other.raw())
    }

    #[wasm_bindgen(js_name = containsPoint)]
    pub fn contains_point(&self, p: &Vec3) -> bool {
        self.raw().contains_local_point(p.raw())
    }
}

impl Aabb {
    fn raw(&self) -> PAabb {
        PAabb::new(self.mins.raw(), self.maxs.raw())
    }
}

impl From<PAabb> for Aabb {
    fn from(a: PAabb) -> Self {
        Aabb { mins: a.mins.into(), maxs: a.maxs.into() }
    }
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct BoundingSphere {
    #[wasm_bindgen(readonly)]
    pub center: Vec3,
    pub radius: f32,
}

impl From<PBoundingSphere> for BoundingSphere {
    fn from(b: PBoundingSphere) -> Self {
        BoundingSphere { center: b.center.into(), radius: b.radius }
    }
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct MassProperties {
    pub mass: f32,
    /// Center of mass in the shape's local frame.
    #[wasm_bindgen(readonly, js_name = localCenterOfMass)]
    pub local_com: Vec3,
    #[wasm_bindgen(readonly, js_name = principalInertia)]
    pub principal_inertia: Vec3,
    #[wasm_bindgen(readonly, js_name = principalInertiaLocalFrame)]
    pub principal_inertia_local_frame: Quat,
}

// ---------------------------------------------------------------------------
// Ray & query results
// ---------------------------------------------------------------------------

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct Ray {
    #[wasm_bindgen(readonly)]
    pub origin: Vec3,
    #[wasm_bindgen(readonly)]
    pub dir: Vec3,
}

#[wasm_bindgen]
impl Ray {
    #[wasm_bindgen(constructor)]
    pub fn new(origin: &Vec3, dir: &Vec3) -> Ray {
        Ray { origin: *origin, dir: *dir }
    }

    #[wasm_bindgen(js_name = pointAt)]
    pub fn point_at(&self, t: f32) -> Vec3 {
        self.raw().point_at(t).into()
    }
}

impl Ray {
    fn raw(&self) -> query::Ray {
        query::Ray::new(self.origin.raw(), self.dir.raw())
    }
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct RayIntersection {
    #[wasm_bindgen(js_name = timeOfImpact)]
    pub time_of_impact: f32,
    #[wasm_bindgen(readonly)]
    pub normal: Vec3,
    #[wasm_bindgen(readonly)]
    pub point: Vec3,
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct PointProjection {
    #[wasm_bindgen(js_name = isInside)]
    pub is_inside: bool,
    #[wasm_bindgen(readonly)]
    pub point: Vec3,
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    /// Contact point on shape 1, in world space.
    #[wasm_bindgen(readonly)]
    pub point1: Vec3,
    /// Contact point on shape 2, in world space.
    #[wasm_bindgen(readonly)]
    pub point2: Vec3,
    /// Contact normal on shape 1 (pointing outward), in world space.
    #[wasm_bindgen(readonly)]
    pub normal1: Vec3,
    /// Contact normal on shape 2 (pointing outward), in world space.
    #[wasm_bindgen(readonly)]
    pub normal2: Vec3,
    /// Signed distance: negative when penetrating.
    pub dist: f32,
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClosestPointsStatus {
    Intersecting = "intersecting",
    WithinMargin = "withinMargin",
    Disjoint = "disjoint",
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct ClosestPoints {
    pub status: ClosestPointsStatus,
    /// Only set when `status === "withinMargin"`.
    #[wasm_bindgen(readonly)]
    pub point1: Option<Vec3>,
    /// Only set when `status === "withinMargin"`.
    #[wasm_bindgen(readonly)]
    pub point2: Option<Vec3>,
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShapeCastStatus {
    OutOfIterations = "outOfIterations",
    Converged = "converged",
    Failed = "failed",
    PenetratingOrWithinTargetDist = "penetratingOrWithinTargetDist",
}

#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct ShapeCastHit {
    #[wasm_bindgen(js_name = timeOfImpact)]
    pub time_of_impact: f32,
    #[wasm_bindgen(readonly)]
    pub witness1: Vec3,
    #[wasm_bindgen(readonly)]
    pub witness2: Vec3,
    #[wasm_bindgen(readonly)]
    pub normal1: Vec3,
    #[wasm_bindgen(readonly)]
    pub normal2: Vec3,
    pub status: ShapeCastStatus,
}

/// Options for [`castShapes`].
#[wasm_bindgen]
#[derive(Clone, Copy, Debug)]
pub struct ShapeCastOptions {
    #[wasm_bindgen(js_name = maxTimeOfImpact)]
    pub max_time_of_impact: f32,
    #[wasm_bindgen(js_name = targetDistance)]
    pub target_distance: f32,
    #[wasm_bindgen(js_name = stopAtPenetration)]
    pub stop_at_penetration: bool,
    #[wasm_bindgen(js_name = computeImpactGeometryOnPenetration)]
    pub compute_impact_geometry_on_penetration: bool,
}

#[wasm_bindgen]
impl ShapeCastOptions {
    #[wasm_bindgen(constructor)]
    pub fn new(max_time_of_impact: Option<f32>) -> ShapeCastOptions {
        let d = query::ShapeCastOptions::default();
        ShapeCastOptions {
            max_time_of_impact: max_time_of_impact.unwrap_or(d.max_time_of_impact),
            target_distance: d.target_distance,
            stop_at_penetration: d.stop_at_penetration,
            compute_impact_geometry_on_penetration: d.compute_impact_geometry_on_penetration,
        }
    }
}

impl From<ShapeCastOptions> for query::ShapeCastOptions {
    fn from(o: ShapeCastOptions) -> Self {
        query::ShapeCastOptions {
            max_time_of_impact: o.max_time_of_impact,
            target_distance: o.target_distance,
            stop_at_penetration: o.stop_at_penetration,
            compute_impact_geometry_on_penetration: o.compute_impact_geometry_on_penetration,
        }
    }
}

// ---------------------------------------------------------------------------
// Shape
// ---------------------------------------------------------------------------

/// The concrete kind of a [`Shape`].
#[wasm_bindgen]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShapeType {
    Ball = "ball",
    Cuboid = "cuboid",
    Capsule = "capsule",
    Segment = "segment",
    Triangle = "triangle",
    Voxels = "voxels",
    TriMesh = "trimesh",
    Polyline = "polyline",
    HalfSpace = "halfspace",
    HeightField = "heightfield",
    Compound = "compound",
    ConvexPolyhedron = "convexPolyhedron",
    Cylinder = "cylinder",
    Cone = "cone",
    RoundCuboid = "roundCuboid",
    RoundTriangle = "roundTriangle",
    RoundCylinder = "roundCylinder",
    RoundCone = "roundCone",
    RoundConvexPolyhedron = "roundConvexPolyhedron",
    Custom = "custom",
}

impl From<PShapeType> for ShapeType {
    fn from(t: PShapeType) -> Self {
        match t {
            PShapeType::Ball => ShapeType::Ball,
            PShapeType::Cuboid => ShapeType::Cuboid,
            PShapeType::Capsule => ShapeType::Capsule,
            PShapeType::Segment => ShapeType::Segment,
            PShapeType::Triangle => ShapeType::Triangle,
            PShapeType::Voxels => ShapeType::Voxels,
            PShapeType::TriMesh => ShapeType::TriMesh,
            PShapeType::Polyline => ShapeType::Polyline,
            PShapeType::HalfSpace => ShapeType::HalfSpace,
            PShapeType::HeightField => ShapeType::HeightField,
            PShapeType::Compound => ShapeType::Compound,
            PShapeType::ConvexPolyhedron => ShapeType::ConvexPolyhedron,
            PShapeType::Cylinder => ShapeType::Cylinder,
            PShapeType::Cone => ShapeType::Cone,
            PShapeType::RoundCuboid => ShapeType::RoundCuboid,
            PShapeType::RoundTriangle => ShapeType::RoundTriangle,
            PShapeType::RoundCylinder => ShapeType::RoundCylinder,
            PShapeType::RoundCone => ShapeType::RoundCone,
            PShapeType::RoundConvexPolyhedron => ShapeType::RoundConvexPolyhedron,
            _ => ShapeType::Custom,
        }
    }
}

/// A reference-counted, immutable collision shape.
#[wasm_bindgen]
#[derive(Clone)]
pub struct Shape {
    inner: SharedShape,
}

impl Shape {
    fn wrap(inner: SharedShape) -> Shape {
        Shape { inner }
    }
}

#[wasm_bindgen]
impl Shape {
    // ----- primitive constructors -----

    pub fn ball(radius: f32) -> Shape {
        Shape::wrap(SharedShape::ball(radius))
    }

    pub fn cuboid(hx: f32, hy: f32, hz: f32) -> Shape {
        Shape::wrap(SharedShape::cuboid(hx, hy, hz))
    }

    #[wasm_bindgen(js_name = roundCuboid)]
    pub fn round_cuboid(hx: f32, hy: f32, hz: f32, border_radius: f32) -> Shape {
        Shape::wrap(SharedShape::round_cuboid(hx, hy, hz, border_radius))
    }

    /// Capsule between the two endpoints `a` and `b`.
    pub fn capsule(a: &Vec3, b: &Vec3, radius: f32) -> Shape {
        Shape::wrap(SharedShape::capsule(a.raw(), b.raw(), radius))
    }

    #[wasm_bindgen(js_name = capsuleX)]
    pub fn capsule_x(half_height: f32, radius: f32) -> Shape {
        Shape::wrap(SharedShape::capsule_x(half_height, radius))
    }

    #[wasm_bindgen(js_name = capsuleY)]
    pub fn capsule_y(half_height: f32, radius: f32) -> Shape {
        Shape::wrap(SharedShape::capsule_y(half_height, radius))
    }

    #[wasm_bindgen(js_name = capsuleZ)]
    pub fn capsule_z(half_height: f32, radius: f32) -> Shape {
        Shape::wrap(SharedShape::capsule_z(half_height, radius))
    }

    /// Cylinder aligned with the Y axis.
    pub fn cylinder(half_height: f32, radius: f32) -> Shape {
        Shape::wrap(SharedShape::cylinder(half_height, radius))
    }

    #[wasm_bindgen(js_name = roundCylinder)]
    pub fn round_cylinder(half_height: f32, radius: f32, border_radius: f32) -> Shape {
        Shape::wrap(SharedShape::round_cylinder(half_height, radius, border_radius))
    }

    /// Cone aligned with the Y axis.
    pub fn cone(half_height: f32, radius: f32) -> Shape {
        Shape::wrap(SharedShape::cone(half_height, radius))
    }

    #[wasm_bindgen(js_name = roundCone)]
    pub fn round_cone(half_height: f32, radius: f32, border_radius: f32) -> Shape {
        Shape::wrap(SharedShape::round_cone(half_height, radius, border_radius))
    }

    pub fn segment(a: &Vec3, b: &Vec3) -> Shape {
        Shape::wrap(SharedShape::segment(a.raw(), b.raw()))
    }

    pub fn triangle(a: &Vec3, b: &Vec3, c: &Vec3) -> Shape {
        Shape::wrap(SharedShape::triangle(a.raw(), b.raw(), c.raw()))
    }

    #[wasm_bindgen(js_name = roundTriangle)]
    pub fn round_triangle(a: &Vec3, b: &Vec3, c: &Vec3, border_radius: f32) -> Shape {
        Shape::wrap(SharedShape::round_triangle(a.raw(), b.raw(), c.raw(), border_radius))
    }

    /// Infinite half-space; `outwardNormal` is normalized automatically.
    pub fn halfspace(outward_normal: &Vec3) -> Result<Shape, JsError> {
        let n = outward_normal.raw();
        if n.length_squared() == 0.0 {
            return Err(JsError::new("halfspace: normal must be non-zero"));
        }
        Ok(Shape::wrap(SharedShape::halfspace(n.normalize())))
    }

    // ----- mesh-like constructors (flat typed arrays) -----

    /// Convex hull of a point cloud. `points` is a flat `[x0,y0,z0, x1,y1,z1, ...]` array.
    #[wasm_bindgen(js_name = convexHull)]
    pub fn convex_hull(points: &[f32]) -> Result<Shape, JsError> {
        let pts = points_from_flat(points, "convexHull")?;
        SharedShape::convex_hull(&pts)
            .map(Shape::wrap)
            .ok_or_else(|| JsError::new("convexHull: failed to compute hull (degenerate input?)"))
    }

    #[wasm_bindgen(js_name = roundConvexHull)]
    pub fn round_convex_hull(points: &[f32], border_radius: f32) -> Result<Shape, JsError> {
        let pts = points_from_flat(points, "roundConvexHull")?;
        SharedShape::round_convex_hull(&pts, border_radius)
            .map(Shape::wrap)
            .ok_or_else(|| JsError::new("roundConvexHull: failed to compute hull"))
    }

    /// Convex mesh from vertices + triangle indices, assumed to already be convex.
    #[wasm_bindgen(js_name = convexMesh)]
    pub fn convex_mesh(vertices: &[f32], indices: &[u32]) -> Result<Shape, JsError> {
        let pts = points_from_flat(vertices, "convexMesh")?;
        check_indices(indices, pts.len(), "convexMesh")?;
        let idx = indices_from_flat::<3>(indices, "convexMesh")?;
        SharedShape::convex_mesh(pts, &idx)
            .map(Shape::wrap)
            .ok_or_else(|| JsError::new("convexMesh: input mesh is not a valid convex polyhedron"))
    }

    /// Triangle mesh. `vertices` is flat xyz, `indices` is flat triangle indices.
    pub fn trimesh(vertices: &[f32], indices: &[u32]) -> Result<Shape, JsError> {
        let pts = points_from_flat(vertices, "trimesh")?;
        check_indices(indices, pts.len(), "trimesh")?;
        let idx = indices_from_flat::<3>(indices, "trimesh")?;
        SharedShape::trimesh(pts, idx)
            .map(Shape::wrap)
            .map_err(|e| JsError::new(&format!("trimesh: {e:?}")))
    }

    /// Polyline. If `indices` is omitted, consecutive vertices are connected.
    pub fn polyline(vertices: &[f32], indices: Option<Vec<u32>>) -> Result<Shape, JsError> {
        let pts = points_from_flat(vertices, "polyline")?;
        let idx = match indices {
            Some(i) => {
                check_indices(&i, pts.len(), "polyline")?;
                Some(indices_from_flat::<2>(&i, "polyline")?)
            }
            None => None,
        };
        Ok(Shape::wrap(SharedShape::polyline(pts, idx)))
    }

    /// Height field on the XZ plane. `heights` is column-major with `nrows * ncols` entries
    /// (`heights[i + j * nrows]` is the height at row `i`, column `j`), and `scale` sizes the
    /// whole field.
    pub fn heightfield(
        nrows: usize,
        ncols: usize,
        heights: &[f32],
        scale: &Vec3,
    ) -> Result<Shape, JsError> {
        if nrows < 2 || ncols < 2 {
            return Err(JsError::new("heightfield: need at least 2 rows and 2 columns"));
        }
        if heights.len() != nrows * ncols {
            return Err(JsError::new(&format!(
                "heightfield: expected {} heights, got {}",
                nrows * ncols,
                heights.len()
            )));
        }
        let arr = Array2::new(nrows, ncols, heights.to_vec());
        Ok(Shape::wrap(SharedShape::heightfield(arr, scale.raw())))
    }

    /// Approximate convex decomposition (V-HACD) of a triangle mesh, returned as a compound shape.
    #[wasm_bindgen(js_name = convexDecomposition)]
    pub fn convex_decomposition(vertices: &[f32], indices: &[u32]) -> Result<Shape, JsError> {
        let pts = points_from_flat(vertices, "convexDecomposition")?;
        check_indices(indices, pts.len(), "convexDecomposition")?;
        let idx = indices_from_flat::<3>(indices, "convexDecomposition")?;
        Ok(Shape::wrap(SharedShape::convex_decomposition(&pts, &idx)))
    }

    // ----- introspection -----

    #[wasm_bindgen(getter, js_name = shapeType)]
    pub fn shape_type(&self) -> ShapeType {
        self.inner.shape_type().into()
    }

    #[wasm_bindgen(js_name = isConvex)]
    pub fn is_convex(&self) -> bool {
        self.inner.is_convex()
    }

    /// Returns another handle to the same underlying (immutable) shape.
    #[wasm_bindgen(js_name = clone)]
    pub fn js_clone(&self) -> Shape {
        self.clone()
    }

    #[wasm_bindgen(js_name = computeLocalAabb)]
    pub fn compute_local_aabb(&self) -> Aabb {
        self.inner.compute_local_aabb().into()
    }

    #[wasm_bindgen(js_name = computeAabb)]
    pub fn compute_aabb(&self, pose: &Pose) -> Aabb {
        self.inner.compute_aabb(&pose.inner).into()
    }

    #[wasm_bindgen(js_name = computeBoundingSphere)]
    pub fn compute_bounding_sphere(&self, pose: &Pose) -> BoundingSphere {
        self.inner.compute_bounding_sphere(&pose.inner).into()
    }

    #[wasm_bindgen(js_name = massProperties)]
    pub fn mass_properties(&self, density: f32) -> MassProperties {
        let m = self.inner.mass_properties(density);
        MassProperties {
            mass: m.mass(),
            local_com: m.local_com.into(),
            principal_inertia: m.principal_inertia().into(),
            principal_inertia_local_frame: m.principal_inertia_local_frame.into(),
        }
    }

    // ----- ray casting -----

    /// Time of impact of the ray, or `undefined` if it misses.
    #[wasm_bindgen(js_name = castRay)]
    pub fn cast_ray(&self, pose: &Pose, ray: &Ray, max_toi: f32, solid: bool) -> Option<f32> {
        self.inner.cast_ray(&pose.inner, &ray.raw(), max_toi, solid)
    }

    #[wasm_bindgen(js_name = castRayAndGetNormal)]
    pub fn cast_ray_and_get_normal(
        &self,
        pose: &Pose,
        ray: &Ray,
        max_toi: f32,
        solid: bool,
    ) -> Option<RayIntersection> {
        let r = ray.raw();
        self.inner
            .cast_ray_and_get_normal(&pose.inner, &r, max_toi, solid)
            .map(|hit| RayIntersection {
                time_of_impact: hit.time_of_impact,
                normal: hit.normal.into(),
                point: r.point_at(hit.time_of_impact).into(),
            })
    }

    #[wasm_bindgen(js_name = intersectsRay)]
    pub fn intersects_ray(&self, pose: &Pose, ray: &Ray, max_toi: f32) -> bool {
        self.inner.intersects_ray(&pose.inner, &ray.raw(), max_toi)
    }

    // ----- point queries -----

    #[wasm_bindgen(js_name = projectPoint)]
    pub fn project_point(&self, pose: &Pose, point: &Vec3, solid: bool) -> PointProjection {
        let p = self.inner.project_point(&pose.inner, point.raw(), solid);
        PointProjection { is_inside: p.is_inside, point: p.point.into() }
    }

    #[wasm_bindgen(js_name = containsPoint)]
    pub fn contains_point(&self, pose: &Pose, point: &Vec3) -> bool {
        self.inner.contains_point(&pose.inner, point.raw())
    }

    #[wasm_bindgen(js_name = distanceToPoint)]
    pub fn distance_to_point(&self, pose: &Pose, point: &Vec3, solid: bool) -> f32 {
        self.inner.distance_to_point(&pose.inner, point.raw(), solid)
    }
}

/// Incrementally builds a compound shape out of posed sub-shapes.
#[wasm_bindgen]
#[derive(Default)]
pub struct CompoundBuilder {
    parts: Vec<(PPose, SharedShape)>,
}

#[wasm_bindgen]
impl CompoundBuilder {
    #[wasm_bindgen(constructor)]
    pub fn new() -> CompoundBuilder {
        CompoundBuilder::default()
    }

    /// Adds `shape` at `pose` (relative to the compound's origin).
    pub fn add(&mut self, pose: &Pose, shape: &Shape) {
        self.parts.push((pose.inner, shape.inner.clone()));
    }

    #[wasm_bindgen(getter)]
    pub fn length(&self) -> usize {
        self.parts.len()
    }

    /// Builds the compound. Sub-shapes must not themselves be compounds.
    pub fn build(&self) -> Result<Shape, JsError> {
        if self.parts.is_empty() {
            return Err(JsError::new("CompoundBuilder: cannot build an empty compound"));
        }
        if self.parts.iter().any(|(_, s)| s.shape_type() == PShapeType::Compound) {
            return Err(JsError::new("CompoundBuilder: nested compounds are not supported"));
        }
        Ok(Shape::wrap(SharedShape::compound(self.parts.clone())))
    }
}

// ---------------------------------------------------------------------------
// Pairwise queries
// ---------------------------------------------------------------------------

/// Minimum distance between two shapes (0 if they intersect).
#[wasm_bindgen]
pub fn distance(pose1: &Pose, shape1: &Shape, pose2: &Pose, shape2: &Shape) -> Result<f32, JsError> {
    query::distance(&pose1.inner, &*shape1.inner, &pose2.inner, &*shape2.inner)
        .map(|d| d.distance)
        .map_err(unsupported)
}

/// Whether two shapes overlap.
#[wasm_bindgen(js_name = intersectionTest)]
pub fn intersection_test(
    pose1: &Pose,
    shape1: &Shape,
    pose2: &Pose,
    shape2: &Shape,
) -> Result<bool, JsError> {
    query::intersection_test(&pose1.inner, &*shape1.inner, &pose2.inner, &*shape2.inner)
        .map(|r| r.intersecting)
        .map_err(unsupported)
}

/// Contact between two shapes if they are closer than `prediction`, else `undefined`.
#[wasm_bindgen]
pub fn contact(
    pose1: &Pose,
    shape1: &Shape,
    pose2: &Pose,
    shape2: &Shape,
    prediction: Real,
) -> Result<Option<Contact>, JsError> {
    query::contact(&pose1.inner, &*shape1.inner, &pose2.inner, &*shape2.inner, prediction)
        .map(|c| {
            c.map(|c| Contact {
                point1: c.point1.into(),
                point2: c.point2.into(),
                normal1: c.normal1.into(),
                normal2: c.normal2.into(),
                dist: c.dist,
            })
        })
        .map_err(unsupported)
}

/// Closest points between two shapes, searched up to `maxDist`.
#[wasm_bindgen(js_name = closestPoints)]
pub fn closest_points(
    pose1: &Pose,
    shape1: &Shape,
    pose2: &Pose,
    shape2: &Shape,
    max_dist: Real,
) -> Result<ClosestPoints, JsError> {
    query::closest_points(&pose1.inner, &*shape1.inner, &pose2.inner, &*shape2.inner, max_dist)
        .map(|r| match r {
            PClosestPoints::Intersecting => ClosestPoints {
                status: ClosestPointsStatus::Intersecting,
                point1: None,
                point2: None,
            },
            PClosestPoints::WithinMargin(a, b) => ClosestPoints {
                status: ClosestPointsStatus::WithinMargin,
                point1: Some(a.into()),
                point2: Some(b.into()),
            },
            PClosestPoints::Disjoint => ClosestPoints {
                status: ClosestPointsStatus::Disjoint,
                point1: None,
                point2: None,
            },
        })
        .map_err(unsupported)
}

/// Linear shape cast (sweep): finds when two shapes moving at constant velocities first touch.
/// Pass `new ShapeCastOptions()` for the defaults.
#[wasm_bindgen(js_name = castShapes)]
#[allow(clippy::too_many_arguments)]
pub fn cast_shapes(
    pose1: &Pose,
    vel1: &Vec3,
    shape1: &Shape,
    pose2: &Pose,
    vel2: &Vec3,
    shape2: &Shape,
    options: &ShapeCastOptions,
) -> Result<Option<ShapeCastHit>, JsError> {
    let opts: query::ShapeCastOptions = (*options).into();
    query::cast_shapes(
        &pose1.inner,
        vel1.raw(),
        &*shape1.inner,
        &pose2.inner,
        vel2.raw(),
        &*shape2.inner,
        opts,
    )
    .map(|hit| {
        hit.map(|h| ShapeCastHit {
            time_of_impact: h.time_of_impact,
            witness1: h.witness1.into(),
            witness2: h.witness2.into(),
            normal1: h.normal1.into(),
            normal2: h.normal2.into(),
            status: match h.status {
                query::ShapeCastStatus::OutOfIterations => ShapeCastStatus::OutOfIterations,
                query::ShapeCastStatus::Converged => ShapeCastStatus::Converged,
                query::ShapeCastStatus::Failed => ShapeCastStatus::Failed,
                query::ShapeCastStatus::PenetratingOrWithinTargetDist => {
                    ShapeCastStatus::PenetratingOrWithinTargetDist
                }
            },
        })
    })
    .map_err(unsupported)
}
