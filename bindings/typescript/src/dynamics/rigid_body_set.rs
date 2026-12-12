use crate::dynamics::{RawImpulseJointSet, RawIslandManager, RawMultibodyJointSet, RawSoftBodySet};
use crate::geometry::RawColliderSet;
use crate::math::{RawRotation, RawVector};
use crate::utils::{self, FlatHandle};
use rapier::dynamics::{
    MassProperties, RigidBody, RigidBodyBuilder, RigidBodyHandle, RigidBodySet, RigidBodyType,
};
use rapier::math::Pose;
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
pub enum RawRigidBodyType {
    Dynamic,
    Fixed,
    KinematicPositionBased,
    KinematicVelocityBased,
    SoftFrame,
}

impl Into<RigidBodyType> for RawRigidBodyType {
    fn into(self) -> RigidBodyType {
        match self {
            RawRigidBodyType::Dynamic => RigidBodyType::Dynamic,
            RawRigidBodyType::Fixed => RigidBodyType::Fixed,
            RawRigidBodyType::KinematicPositionBased => RigidBodyType::KinematicPositionBased,
            RawRigidBodyType::KinematicVelocityBased => RigidBodyType::KinematicVelocityBased,
            RawRigidBodyType::SoftFrame => RigidBodyType::SoftFrame,
        }
    }
}

impl Into<RawRigidBodyType> for RigidBodyType {
    fn into(self) -> RawRigidBodyType {
        match self {
            RigidBodyType::Dynamic => RawRigidBodyType::Dynamic,
            RigidBodyType::Fixed => RawRigidBodyType::Fixed,
            RigidBodyType::KinematicPositionBased => RawRigidBodyType::KinematicPositionBased,
            RigidBodyType::KinematicVelocityBased => RawRigidBodyType::KinematicVelocityBased,
            RigidBodyType::SoftFrame => RawRigidBodyType::SoftFrame,
        }
    }
}

#[wasm_bindgen]
pub struct RawRigidBodySet(pub(crate) RigidBodySet);

#[cfg(feature = "dim2")]
const STATE_SIZE: usize = 8;
#[cfg(feature = "dim3")]
const STATE_SIZE: usize = 16;

impl RawRigidBodySet {
    pub(crate) fn map<T>(&self, handle: FlatHandle, f: impl FnOnce(&RigidBody) -> T) -> T {
        let body = self.0.get(utils::body_handle(handle)).expect(
            "Invalid RigidBody reference. It may have been removed from the physics World.",
        );
        f(body)
    }

    pub(crate) fn map_mut<T>(
        &mut self,
        handle: FlatHandle,
        f: impl FnOnce(&mut RigidBody) -> T,
    ) -> T {
        let body = self.0.get_mut(utils::body_handle(handle)).expect(
            "Invalid RigidBody reference. It may have been removed from the physics World.",
        );
        f(body)
    }

    fn pack_state(&self, handle: RigidBodyHandle, out: &mut Vec<f32>) -> bool {
        let Some(body) = self.0.get(handle) else {
            out.extend([f32::NAN; STATE_SIZE]);
            return false;
        };

        let pose = body.position();
        out.extend_from_slice(&pose.translation.to_array());
        #[cfg(feature = "dim2")]
        out.push(pose.rotation.angle());
        #[cfg(feature = "dim3")]
        out.extend_from_slice(&pose.rotation.to_array());
        out.extend_from_slice(&body.linvel().to_array());
        #[cfg(feature = "dim2")]
        out.push(body.angvel());
        #[cfg(feature = "dim3")]
        out.extend_from_slice(&body.angvel().to_array());
        out.extend_from_slice(&body.mass_properties().world_com.to_array());
        true
    }
}

#[wasm_bindgen]
impl RawRigidBodySet {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        RawRigidBodySet(RigidBodySet::new())
    }

    pub fn readStates(
        &self,
        handles: &js_sys::Float64Array,
        out: &js_sys::Float32Array,
        valid: &js_sys::Uint8Array,
        write_validity: bool,
    ) -> u32 {
        let rows = handles.length();
        if rows == 0
            || out.length() / (STATE_SIZE as u32) < rows
            || (write_validity && valid.length() < rows)
        {
            return rows;
        }

        let mut states = Vec::with_capacity(rows as usize * STATE_SIZE);
        let mut validity = Vec::with_capacity(if write_validity { rows as usize } else { 0 });
        for handle in handles.to_vec() {
            let exists = self.pack_state(utils::body_handle(handle), &mut states);
            if write_validity {
                validity.push(u8::from(exists));
            }
        }
        out.subarray(0, states.len() as u32).copy_from(&states);
        if write_validity {
            valid.subarray(0, rows).copy_from(&validity);
        }
        rows
    }

    pub fn readActiveStates(
        &self,
        islands: &RawIslandManager,
        handles: &js_sys::Float64Array,
        out: &js_sys::Float32Array,
    ) -> u32 {
        let rows = islands.0.num_active_bodies() as u32;
        if rows == 0 || handles.length() < rows || out.length() / (STATE_SIZE as u32) < rows {
            return rows;
        }

        let mut active_handles = Vec::with_capacity(rows as usize);
        let mut states = Vec::with_capacity(rows as usize * STATE_SIZE);
        for handle in islands.0.active_bodies() {
            active_handles.push(utils::flat_handle(handle.0));
            self.pack_state(handle, &mut states);
        }
        handles.subarray(0, rows).copy_from(&active_handles);
        out.subarray(0, states.len() as u32).copy_from(&states);
        rows
    }

    #[cfg(feature = "dim3")]
    pub fn createRigidBody(
        &mut self,
        enabled: bool,
        translation: &RawVector,
        rotation: &RawRotation,
        gravityScale: f32,
        mass: f32,
        massOnly: bool,
        centerOfMass: &RawVector,
        linvel: &RawVector,
        angvel: &RawVector,
        principalAngularInertia: &RawVector,
        angularInertiaFrame: &RawRotation,
        translationEnabledX: bool,
        translationEnabledY: bool,
        translationEnabledZ: bool,
        rotationEnabledX: bool,
        rotationEnabledY: bool,
        rotationEnabledZ: bool,
        linearDamping: f32,
        angularDamping: f32,
        rb_type: RawRigidBodyType,
        canSleep: bool,
        sleeping: bool,
        softCcdPrediction: f32,
        ccdEnabled: bool,
        dominanceGroup: i8,
        additional_solver_iterations: usize,
        additional_pgs_iterations: usize,
    ) -> FlatHandle {
        let pos = Pose::from_parts(translation.0, rotation.0);

        let mut rigid_body = RigidBodyBuilder::new(rb_type.into())
            .enabled(enabled)
            .pose(pos)
            .gravity_scale(gravityScale)
            .enabled_translations(
                translationEnabledX,
                translationEnabledY,
                translationEnabledZ,
            )
            .enabled_rotations(rotationEnabledX, rotationEnabledY, rotationEnabledZ)
            .linvel(linvel.0)
            .angvel(angvel.0)
            .linear_damping(linearDamping)
            .angular_damping(angularDamping)
            .can_sleep(canSleep)
            .sleeping(sleeping)
            .ccd_enabled(ccdEnabled)
            .dominance_group(dominanceGroup)
            .additional_solver_iterations(additional_solver_iterations)
            .additional_pgs_iterations(additional_pgs_iterations)
            .soft_ccd_prediction(softCcdPrediction);

        rigid_body = if massOnly {
            rigid_body.additional_mass(mass)
        } else {
            let props = MassProperties::with_principal_inertia_frame(
                centerOfMass.0.into(),
                mass,
                principalAngularInertia.0,
                angularInertiaFrame.0,
            );
            rigid_body.additional_mass_properties(props)
        };

        utils::flat_handle(self.0.insert(rigid_body.build()).0)
    }

    #[cfg(feature = "dim2")]
    pub fn createRigidBody(
        &mut self,
        enabled: bool,
        translation: &RawVector,
        rotation: &RawRotation,
        gravityScale: f32,
        mass: f32,
        massOnly: bool,
        centerOfMass: &RawVector,
        linvel: &RawVector,
        angvel: f32,
        principalAngularInertia: f32,
        translationEnabledX: bool,
        translationEnabledY: bool,
        rotationsEnabled: bool,
        linearDamping: f32,
        angularDamping: f32,
        rb_type: RawRigidBodyType,
        canSleep: bool,
        sleeping: bool,
        softCcdPrediction: f32,
        ccdEnabled: bool,
        dominanceGroup: i8,
        additional_solver_iterations: usize,
        additional_pgs_iterations: usize,
    ) -> FlatHandle {
        let pos = Pose::from_parts(translation.0, rotation.0);
        let mut rigid_body = RigidBodyBuilder::new(rb_type.into())
            .enabled(enabled)
            .pose(pos)
            .gravity_scale(gravityScale)
            .enabled_translations(translationEnabledX, translationEnabledY)
            .linvel(linvel.0)
            .angvel(angvel)
            .linear_damping(linearDamping)
            .angular_damping(angularDamping)
            .can_sleep(canSleep)
            .sleeping(sleeping)
            .ccd_enabled(ccdEnabled)
            .dominance_group(dominanceGroup)
            .additional_solver_iterations(additional_solver_iterations)
            .additional_pgs_iterations(additional_pgs_iterations)
            .soft_ccd_prediction(softCcdPrediction);

        rigid_body = if massOnly {
            rigid_body.additional_mass(mass)
        } else {
            let props = MassProperties::new(centerOfMass.0.into(), mass, principalAngularInertia);
            rigid_body.additional_mass_properties(props)
        };

        if !rotationsEnabled {
            rigid_body = rigid_body.lock_rotations();
        }

        utils::flat_handle(self.0.insert(rigid_body.build()).0)
    }

    pub fn remove(
        &mut self,
        handle: FlatHandle,
        islands: &mut RawIslandManager,
        colliders: &mut RawColliderSet,
        softBodies: &mut RawSoftBodySet,
        joints: &mut RawImpulseJointSet,
        articulations: &mut RawMultibodyJointSet,
    ) {
        let handle = utils::body_handle(handle);
        self.0.remove(
            handle,
            &mut islands.0,
            &mut colliders.0,
            &mut joints.0,
            &mut articulations.0,
            &mut softBodies.0,
            true,
        );
    }

    /// The number of rigid-bodies on this set.
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// Checks if a rigid-body with the given integer handle exists.
    pub fn contains(&self, handle: FlatHandle) -> bool {
        self.0.get(utils::body_handle(handle)).is_some()
    }

    /// Applies the given JavaScript function to the integer handle of each rigid-body managed by this set.
    ///
    /// # Parameters
    /// - `f(handle)`: the function to apply to the integer handle of each rigid-body managed by this set. Called as `f(collider)`.
    pub fn forEachRigidBodyHandle(&self, f: &js_sys::Function) {
        let this = JsValue::null();
        for (handle, _) in self.0.iter() {
            let _ = f.call1(&this, &JsValue::from(utils::flat_handle(handle.0)));
        }
    }

    pub fn propagateModifiedBodyPositionsToColliders(&mut self, colliders: &mut RawColliderSet) {
        self.0
            .propagate_modified_body_positions_to_colliders(&mut colliders.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier::math::Vector;
    use rapier::pipeline::PhysicsWorld;

    #[test]
    fn packed_state_matches_body_accessors_and_checks_generation() {
        let mut world = PhysicsWorld::new();
        let stale = world.insert_body(RigidBodyBuilder::fixed());
        world.remove_body(stale).unwrap();
        #[cfg(feature = "dim2")]
        let angular = 0.25;
        #[cfg(feature = "dim3")]
        let angular = Vector::new(0.25, -0.5, 0.75);
        let handle = world.insert_body(
            RigidBodyBuilder::dynamic()
                .translation(Vector::Y * 4.0)
                .rotation(angular)
                .linvel(Vector::X * -2.0)
                .angvel(angular),
        );
        assert_eq!(handle.into_raw_parts().0, stale.into_raw_parts().0);
        let raw = RawRigidBodySet(world.bodies);
        let body = &raw.0[handle];
        let mut expected = Vec::new();
        expected.extend(body.translation().to_array());
        #[cfg(feature = "dim2")]
        expected.push(body.rotation().angle());
        #[cfg(feature = "dim3")]
        expected.extend(body.rotation().to_array());
        expected.extend(body.linvel().to_array());
        #[cfg(feature = "dim2")]
        expected.push(body.angvel());
        #[cfg(feature = "dim3")]
        expected.extend(body.angvel().to_array());
        expected.extend(body.center_of_mass().to_array());

        let mut packed = Vec::new();
        assert!(raw.pack_state(handle, &mut packed));
        assert!(!raw.pack_state(stale, &mut packed));
        assert!(raw.pack_state(handle, &mut packed));
        assert_eq!(&packed[..STATE_SIZE], expected);
        assert!(packed[STATE_SIZE..2 * STATE_SIZE].iter().all(|v| v.is_nan()));
        assert_eq!(&packed[2 * STATE_SIZE..], expected);
    }
}
