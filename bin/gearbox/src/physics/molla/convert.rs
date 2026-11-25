use super::*;

pub(super) fn transform(pose: Pose) -> Transform {
    Transform::new(pose.translation, pose.rotation)
}
pub(super) fn pose(value: Transform) -> Pose {
    Pose::new(value.position, value.rotation)
}
pub(super) fn bounds(value: molla_geometry::Aabb) -> Aabb {
    Aabb {
        mins: value.min,
        maxs: value.max,
    }
}

pub(super) fn mass(props: MassProps) -> sim::MassProperties {
    sim::MassProperties {
        mass: props.mass,
        local_com: props.local_com,
        inertia: match props.inertia {
            Inertia::Principal(moments) => DMat3::from_diagonal(moments),
            Inertia::Tensor(tensor) => tensor,
        },
    }
}

pub(super) fn body_kind(kind: BodyKind) -> rt::BodyKind {
    match kind {
        BodyKind::Dynamic => rt::BodyKind::Dynamic,
        BodyKind::Fixed => rt::BodyKind::Fixed,
        BodyKind::Kinematic => rt::BodyKind::Kinematic,
    }
}

pub(super) fn combine(rule: CombineRule) -> sim::CoefficientCombineRule {
    match rule {
        CombineRule::Average => sim::CoefficientCombineRule::Average,
        CombineRule::Min => sim::CoefficientCombineRule::Min,
        CombineRule::Multiply => sim::CoefficientCombineRule::Multiply,
        CombineRule::Max => sim::CoefficientCombineRule::Max,
    }
}

pub(super) fn axis(axis: JointAxis) -> jc::JointAxis {
    match axis {
        JointAxis::LinX => jc::JointAxis::LinX,
        JointAxis::LinY => jc::JointAxis::LinY,
        JointAxis::LinZ => jc::JointAxis::LinZ,
        JointAxis::AngX => jc::JointAxis::AngX,
        JointAxis::AngY => jc::JointAxis::AngY,
        JointAxis::AngZ => jc::JointAxis::AngZ,
    }
}

pub(super) fn friction_coefficients(value: FrictionCoefficients) -> sim::FrictionCoefficients {
    sim::FrictionCoefficients {
        mu_static: value.mu_static,
        mu_dynamic: value.mu_dynamic,
    }
}

pub(super) fn friction_coefficients_back(value: sim::FrictionCoefficients) -> FrictionCoefficients {
    FrictionCoefficients {
        mu_static: value.mu_static,
        mu_dynamic: value.mu_dynamic,
    }
}

pub(super) fn distance_limits(value: DistanceLimits) -> jc::DistanceLimits {
    jc::DistanceLimits { min: value.min, max: value.max }
}

pub(super) fn distance_limits_back(value: jc::DistanceLimits) -> DistanceLimits {
    DistanceLimits { min: value.min, max: value.max }
}

pub(super) fn cone_limits(value: ConeLimits) -> jc::SphericalConeLimits {
    jc::SphericalConeLimits { angle0: value.angle0, angle1: value.angle1 }
}

pub(super) fn cone_limits_back(value: jc::SphericalConeLimits) -> ConeLimits {
    ConeLimits { angle0: value.angle0, angle1: value.angle1 }
}

pub(super) fn break_limits(value: BreakLimits) -> jc::JointBreakLimits {
    jc::JointBreakLimits { force: value.force, torque: value.torque }
}

pub(super) fn break_limits_back(value: jc::JointBreakLimits) -> BreakLimits {
    BreakLimits { force: value.force, torque: value.torque }
}

pub(super) fn wrench_back(v: SpatialVector) -> SpatialWrench {
    SpatialWrench { linear: v.linear, angular: v.angular }
}

pub(super) fn reaction_back(r: &molla_solvers::rigid_world::JointReaction) -> JointReaction {
    JointReaction {
        child: wrench_back(r.child),
        parent: wrench_back(r.parent),
        sample_dt: r.sample_dt,
        peak_force: r.peak_force,
        peak_torque: r.peak_torque,
    }
}

pub(super) fn reaction_sample_back(s: &molla_solvers::rigid_world::JointReactionSample) -> JointReactionSample {
    JointReactionSample {
        joint: JointId(s.joint.to_bits()),
        child: wrench_back(s.child),
        parent: wrench_back(s.parent),
        anchors: s.anchors,
        substep: s.substep,
        time_offset: s.time_offset,
        sample_dt: s.sample_dt,
    }
}

pub(super) fn distance_reading_back(r: &molla_solvers::rigid_world::DistanceReading) -> DistanceReading {
    use molla_solvers::rigid_world::DistanceBound as Mb;
    DistanceReading {
        separation: r.separation,
        violation: r.violation,
        active: match r.active {
            Mb::Inactive => DistanceBound::Inactive,
            Mb::Minimum => DistanceBound::Minimum,
            Mb::Maximum => DistanceBound::Maximum,
            Mb::Equality => DistanceBound::Equality,
        },
        force: r.force,
        sample_dt: r.sample_dt,
    }
}

pub(super) fn cone_reading_back(r: &molla_solvers::rigid_world::ConeReading) -> ConeReading {
    ConeReading {
        swing: r.swing,
        violation: r.violation,
        active: r.active,
        torque: r.torque,
        sample_dt: r.sample_dt,
    }
}

pub(super) fn break_event_back(e: &molla_solvers::rigid_world::JointBreakEvent) -> JointBreakEvent {
    JointBreakEvent {
        frame: e.frame,
        joint: JointId(e.joint.to_bits()),
        parent: e.parent.map(|b| BodyId(b.to_bits())),
        child: BodyId(e.child.to_bits()),
        trigger: match e.trigger {
            jc::JointBreakTrigger::Force => JointBreakTrigger::Force,
            jc::JointBreakTrigger::Torque => JointBreakTrigger::Torque,
            jc::JointBreakTrigger::Both => JointBreakTrigger::Both,
        },
        limits: break_limits_back(e.limits),
        sample: reaction_sample_back(&e.sample),
    }
}

pub(super) fn geometry(shape: Shape) -> molla_core::Result<rt::ColliderGeometry> {
    Ok(match shape {
        Shape::Cuboid { half_extents } => rt::ColliderGeometry::Cuboid { half_extents },
        Shape::Ball { radius } => rt::ColliderGeometry::Ball { radius },
        Shape::Capsule { a, b, radius } => rt::ColliderGeometry::CapsuleEndpoints { a, b, radius },
        Shape::Cylinder {
            half_height,
            radius,
        } => rt::ColliderGeometry::Cylinder {
            half_height,
            radius,
        },
        Shape::RoundCylinder {
            half_height,
            radius,
            border_radius,
        } => rt::ColliderGeometry::RoundCylinder {
            half_height,
            radius,
            border_radius,
        },
        Shape::ConvexHull { points } => rt::ColliderGeometry::ConvexHull(points),
        Shape::ConvexDecomposition { vertices, indices } => {
            molla_geometry::decomposition::convex_decomposition(
                &vertices,
                &indices,
                Default::default(),
            )?
        }
        Shape::TriMesh { vertices, indices } => {
            rt::ColliderGeometry::TriMesh(sim::TriMesh { vertices, indices })
        }
        Shape::Heightfield {
            rows,
            cols,
            heights,
            scale,
        } => rt::ColliderGeometry::Heightfield(sim::Heightfield::from_scaled(
            rows, cols, heights, scale,
        )?),
    })
}

pub(super) fn shape_view(shape: molla_geometry::collider_query::ColliderShapeView) -> ShapeView {
    use molla_geometry::collider_query::ColliderShapeView as View;
    match shape {
        View::Cuboid { half_extents } => ShapeView::Cuboid { half_extents },
        View::Ball { radius } => ShapeView::Ball { radius },
        View::Capsule { a, b, radius } => ShapeView::Capsule { a, b, radius },
        View::Cylinder {
            half_height,
            radius,
        } => ShapeView::Cylinder {
            half_height,
            radius,
        },
        View::RoundCylinder {
            half_height,
            radius,
            border_radius,
        } => ShapeView::RoundCylinder {
            half_height,
            radius,
            border_radius,
        },
        View::ConvexPolyhedron { points, edges } => ShapeView::ConvexPolyhedron { points, edges },
        View::Other => ShapeView::Other,
    }
}
