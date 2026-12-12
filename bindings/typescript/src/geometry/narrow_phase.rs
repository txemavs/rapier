use crate::dynamics::RawRigidBodySet;
use crate::utils::{self, FlatHandle};
use rapier::dynamics::RigidBodySet;
use rapier::geometry::{
    ContactManifold, ContactManifoldData, ContactPair, NarrowPhase, SolverContact,
};
use rapier::math::{Real, Vector, DIM};
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
pub struct RawNarrowPhase(pub(crate) NarrowPhase);

#[derive(Default, Debug, PartialEq, Eq)]
struct ContactCounts {
    pairs: usize,
    manifolds: usize,
    contacts: usize,
    solver_contacts: usize,
}

struct PackedContacts {
    collider_handles: Vec<FlatHandle>,
    pair_manifold_offsets: Vec<u32>,
    manifold_contact_offsets: Vec<u32>,
    manifold_solver_offsets: Vec<u32>,
    normals: Vec<f32>,
    impulses: Vec<f32>,
    solver_points: Vec<f32>,
}

fn solver_point(data: &ContactManifoldData, contact: &SolverContact, bodies: &RigidBodySet) -> Vector {
    let (p1, p2) = data.solver_contact_world_points(contact, bodies);
    (p1 + p2) / 2.0
}

impl RawNarrowPhase {
    fn active_contact_pairs(&self) -> impl Iterator<Item = &ContactPair> {
        self.0
            .contact_pairs()
            .filter(|pair| !pair.manifolds().is_empty() && pair.has_any_active_contact())
    }

    fn active_contact_counts(&self) -> ContactCounts {
        let mut counts = ContactCounts::default();
        for pair in self.active_contact_pairs() {
            counts.pairs += 1;
            counts.manifolds += pair.manifolds().len();
            for manifold in pair.manifolds() {
                counts.contacts += manifold.points.len();
                counts.solver_contacts += manifold.data.solver_contacts.len();
            }
        }
        counts
    }

    fn pack_contacts(&self, bodies: &RigidBodySet, counts: &ContactCounts) -> PackedContacts {
        let mut out = PackedContacts {
            collider_handles: Vec::with_capacity(counts.pairs * 2),
            pair_manifold_offsets: Vec::with_capacity(counts.pairs + 1),
            manifold_contact_offsets: Vec::with_capacity(counts.manifolds + 1),
            manifold_solver_offsets: Vec::with_capacity(counts.manifolds + 1),
            normals: Vec::with_capacity(counts.manifolds * DIM),
            impulses: Vec::with_capacity(counts.contacts),
            solver_points: Vec::with_capacity(counts.solver_contacts * DIM),
        };
        out.pair_manifold_offsets.push(0);
        out.manifold_contact_offsets.push(0);
        out.manifold_solver_offsets.push(0);

        for pair in self.active_contact_pairs() {
            out.collider_handles.extend([
                utils::flat_handle(pair.collider1.0),
                utils::flat_handle(pair.collider2.0),
            ]);
            for manifold in pair.manifolds() {
                out.normals.extend_from_slice(&manifold.data.normal.to_array());
                out.impulses.extend(manifold.points.iter().map(|p| p.data.impulse));
                for contact in &manifold.data.solver_contacts {
                    let point = solver_point(&manifold.data, contact, bodies);
                    out.solver_points.extend_from_slice(&point.to_array());
                }
                out.manifold_contact_offsets.push(out.impulses.len() as u32);
                out.manifold_solver_offsets.push((out.solver_points.len() / DIM) as u32);
            }
            out.pair_manifold_offsets.push((out.normals.len() / DIM) as u32);
        }
        out
    }
}

#[wasm_bindgen]
impl RawNarrowPhase {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        RawNarrowPhase(NarrowPhase::new())
    }

    #[allow(clippy::too_many_arguments)]
    pub fn readContactPairs(
        &self,
        bodies: &RawRigidBodySet,
        collider_handles: &js_sys::Float64Array,
        pair_manifold_offsets: &js_sys::Uint32Array,
        manifold_contact_offsets: &js_sys::Uint32Array,
        manifold_solver_offsets: &js_sys::Uint32Array,
        normals: &js_sys::Float32Array,
        impulses: &js_sys::Float32Array,
        solver_points: &js_sys::Float32Array,
        counts_out: &js_sys::Uint32Array,
    ) -> bool {
        let counts = self.active_contact_counts();
        let fits = collider_handles.length() as usize / 2 >= counts.pairs
            && pair_manifold_offsets.length() as usize > counts.pairs
            && manifold_contact_offsets.length() as usize > counts.manifolds
            && manifold_solver_offsets.length() as usize > counts.manifolds
            && normals.length() as usize / DIM >= counts.manifolds
            && impulses.length() as usize >= counts.contacts
            && solver_points.length() as usize / DIM >= counts.solver_contacts;
        if fits {
            let packed = self.pack_contacts(&bodies.0, &counts);
            collider_handles
                .subarray(0, packed.collider_handles.len() as u32)
                .copy_from(&packed.collider_handles);
            pair_manifold_offsets
                .subarray(0, packed.pair_manifold_offsets.len() as u32)
                .copy_from(&packed.pair_manifold_offsets);
            manifold_contact_offsets
                .subarray(0, packed.manifold_contact_offsets.len() as u32)
                .copy_from(&packed.manifold_contact_offsets);
            manifold_solver_offsets
                .subarray(0, packed.manifold_solver_offsets.len() as u32)
                .copy_from(&packed.manifold_solver_offsets);
            normals
                .subarray(0, packed.normals.len() as u32)
                .copy_from(&packed.normals);
            impulses
                .subarray(0, packed.impulses.len() as u32)
                .copy_from(&packed.impulses);
            solver_points
                .subarray(0, packed.solver_points.len() as u32)
                .copy_from(&packed.solver_points);
        }
        counts_out.copy_from(&[
            counts.pairs as u32,
            counts.manifolds as u32,
            counts.contacts as u32,
            counts.solver_contacts as u32,
        ]);
        fits
    }

    pub fn contact_pairs_with(&self, handle1: FlatHandle, f: js_sys::Function) {
        let this = JsValue::null();
        let handle1 = utils::collider_handle(handle1);
        for pair in self.0.contact_pairs_with(handle1) {
            let handle2 = if pair.collider1 == handle1 {
                utils::flat_handle(pair.collider2.0)
            } else {
                utils::flat_handle(pair.collider1.0)
            };

            let _ = f.call1(&this, &JsValue::from(handle2));
        }
    }

    pub fn contact_pair(&self, handle1: FlatHandle, handle2: FlatHandle) -> Option<RawContactPair> {
        let handle1 = utils::collider_handle(handle1);
        let handle2 = utils::collider_handle(handle2);
        self.0
            .contact_pair(handle1, handle2)
            .map(|p| RawContactPair(p as *const ContactPair))
    }

    pub fn intersection_pairs_with(&self, handle1: FlatHandle, f: js_sys::Function) {
        let this = JsValue::null();
        let handle1 = utils::collider_handle(handle1);
        for (h1, h2, inter) in self.0.intersection_pairs_with(handle1) {
            if inter {
                let handle2 = if h1 == handle1 {
                    utils::flat_handle(h2.0)
                } else {
                    utils::flat_handle(h1.0)
                };

                let _ = f.call1(&this, &JsValue::from(handle2));
            }
        }
    }

    pub fn intersection_pair(&self, handle1: FlatHandle, handle2: FlatHandle) -> bool {
        let handle1 = utils::collider_handle(handle1);
        let handle2 = utils::collider_handle(handle2);
        self.0.intersection_pair(handle1, handle2) == Some(true)
    }
}

#[wasm_bindgen]
pub struct RawContactPair(*const ContactPair);
#[wasm_bindgen]
pub struct RawContactManifold(*const ContactManifold);

// SAFETY: the use of a raw pointer is very unsafe.
//         We need this because wasm-bindgen doesn't support
//         lifetimes. So for the moment, we have to make sure
//         that our TypeScript wrapper properly free the pair
//         before the user has a chance to invalidate this pointer.
#[wasm_bindgen]
impl RawContactPair {
    pub fn collider1(&self) -> FlatHandle {
        unsafe { utils::flat_handle((*self.0).collider1.0) }
    }

    pub fn collider2(&self) -> FlatHandle {
        unsafe { utils::flat_handle((*self.0).collider2.0) }
    }

    pub fn numContactManifolds(&self) -> usize {
        unsafe { (*self.0).manifolds().len() }
    }
    pub fn contactManifold(&self, i: usize) -> Option<RawContactManifold> {
        unsafe {
            (*self.0)
                .manifolds()
                .get(i)
                .map(|m| RawContactManifold(m as *const ContactManifold))
        }
    }
}

#[wasm_bindgen]
impl RawContactManifold {
    #[cfg(feature = "dim2")]
    pub fn normal(&self, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (*self.0).data.normal;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
        }
    }

    #[cfg(feature = "dim3")]
    pub fn normal(&self, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (*self.0).data.normal;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
            scratch_buffer.set_index(2, u.z);
        }
    }

    // pub fn user_data(&self) -> u32 {
    //     unsafe { (*self.0).data.user_data }
    // }

    #[cfg(feature = "dim2")]
    pub fn local_n1(&self, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (*self.0).local_n1;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
        }
    }

    #[cfg(feature = "dim3")]
    pub fn local_n1(&self, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (*self.0).local_n1;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
            scratch_buffer.set_index(2, u.z);
        }
    }

    #[cfg(feature = "dim2")]
    pub fn local_n2(&self, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (*self.0).local_n2;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
        }
    }

    #[cfg(feature = "dim3")]
    pub fn local_n2(&self, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (*self.0).local_n2;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
            scratch_buffer.set_index(2, u.z);
        }
    }

    pub fn subshape1(&self) -> u32 {
        unsafe { (*self.0).subshape1 }
    }

    pub fn subshape2(&self) -> u32 {
        unsafe { (*self.0).subshape2 }
    }

    pub fn num_contacts(&self) -> usize {
        unsafe { (*self.0).points.len() }
    }

    #[cfg(feature = "dim2")]
    pub fn contact_local_p1(&self, i: usize, scratch_buffer: &js_sys::Float32Array) -> bool {
        unsafe {
            (&(*self.0).points).get(i).map_or(false, |c| {
                let u = c.local_p1;
                scratch_buffer.set_index(0, u.x);
                scratch_buffer.set_index(1, u.y);
                true
            })
        }
    }

    #[cfg(feature = "dim3")]
    pub fn contact_local_p1(&self, i: usize, scratch_buffer: &js_sys::Float32Array) -> bool {
        unsafe {
            (&(*self.0).points).get(i).map_or(false, |c| {
                let u = c.local_p1;
                scratch_buffer.set_index(0, u.x);
                scratch_buffer.set_index(1, u.y);
                scratch_buffer.set_index(2, u.z);
                true
            })
        }
    }

    #[cfg(feature = "dim2")]
    pub fn contact_local_p2(&self, i: usize, scratch_buffer: &js_sys::Float32Array) -> bool {
        unsafe {
            (&(*self.0).points).get(i).map_or(false, |c| {
                let u = c.local_p2;
                scratch_buffer.set_index(0, u.x);
                scratch_buffer.set_index(1, u.y);
                true
            })
        }
    }

    #[cfg(feature = "dim3")]
    pub fn contact_local_p2(&self, i: usize, scratch_buffer: &js_sys::Float32Array) -> bool {
        unsafe {
            (&(*self.0).points).get(i).map_or(false, |c| {
                let u = c.local_p2;
                scratch_buffer.set_index(0, u.x);
                scratch_buffer.set_index(1, u.y);
                scratch_buffer.set_index(2, u.z);
                true
            })
        }
    }

    pub fn contact_dist(&self, i: usize) -> Real {
        unsafe { (&(*self.0).points).get(i).map(|c| c.dist).unwrap_or(0.0) }
    }

    pub fn contact_fid1(&self, i: usize) -> u32 {
        unsafe { (&(*self.0).points).get(i).map(|c| c.fid1.0).unwrap_or(0) }
    }

    pub fn contact_fid2(&self, i: usize) -> u32 {
        unsafe { (&(*self.0).points).get(i).map(|c| c.fid2.0).unwrap_or(0) }
    }

    pub fn contact_impulse(&self, i: usize) -> Real {
        unsafe {
            (&(*self.0).points)
                .get(i)
                .map(|c| c.data.impulse)
                .unwrap_or(0.0)
        }
    }

    #[cfg(feature = "dim2")]
    pub fn contact_tangent_impulse(&self, i: usize) -> Real {
        unsafe {
            (&(*self.0).points)
                .get(i)
                .map(|c| c.data.tangent_impulse.x)
                .unwrap_or(0.0)
        }
    }

    #[cfg(feature = "dim3")]
    pub fn contact_tangent_impulse_x(&self, i: usize) -> Real {
        unsafe {
            (&(*self.0).points)
                .get(i)
                .map(|c| c.data.tangent_impulse.x)
                .unwrap_or(0.0)
        }
    }

    #[cfg(feature = "dim3")]
    pub fn contact_tangent_impulse_y(&self, i: usize) -> Real {
        unsafe {
            (&(*self.0).points)
                .get(i)
                .map(|c| c.data.tangent_impulse.y)
                .unwrap_or(0.0)
        }
    }

    pub fn num_solver_contacts(&self) -> usize {
        unsafe { (*self.0).data.solver_contacts.len() }
    }

    // Solver contacts store one body-local anchor per body surface (the two differ by the
    // current separation along the normal), so resolving the point the solver acts on
    // needs the bodies they are anchored to.
    #[cfg(feature = "dim2")]
    pub fn solver_contact_point(
        &self,
        bodies: &RawRigidBodySet,
        i: usize,
        scratch_buffer: &js_sys::Float32Array,
    ) -> bool {
        unsafe {
            let data = &(*self.0).data;
            data.solver_contacts.get(i).map_or(false, |c| {
                let u = solver_point(data, c, &bodies.0);
                scratch_buffer.set_index(0, u.x);
                scratch_buffer.set_index(1, u.y);
                true
            })
        }
    }

    #[cfg(feature = "dim3")]
    pub fn solver_contact_point(
        &self,
        bodies: &RawRigidBodySet,
        i: usize,
        scratch_buffer: &js_sys::Float32Array,
    ) -> bool {
        unsafe {
            let data = &(*self.0).data;
            data.solver_contacts.get(i).map_or(false, |c| {
                let u = solver_point(data, c, &bodies.0);
                scratch_buffer.set_index(0, u.x);
                scratch_buffer.set_index(1, u.y);
                scratch_buffer.set_index(2, u.z);
                true
            })
        }
    }

    pub fn solver_contact_dist(&self, i: usize) -> Real {
        unsafe {
            (&(*self.0).data)
                .solver_contacts
                .get(i)
                .map(|c| c.dist)
                .unwrap_or(0.0)
        }
    }

    // Friction and restitution are combined once per manifold, so they are read for the
    // whole manifold rather than per solver contact.
    pub fn friction(&self) -> Real {
        unsafe { (*self.0).data.friction }
    }

    pub fn restitution(&self) -> Real {
        unsafe { (*self.0).data.restitution }
    }

    #[cfg(feature = "dim2")]
    pub fn solver_contact_tangent_velocity(&self, i: usize, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (&(*self.0).data).solver_contacts[i].tangent_velocity;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
        }
    }

    #[cfg(feature = "dim3")]
    pub fn solver_contact_tangent_velocity(&self, i: usize, scratch_buffer: &js_sys::Float32Array) {
        unsafe {
            let u = (&(*self.0).data).solver_contacts[i].tangent_velocity;
            scratch_buffer.set_index(0, u.x);
            scratch_buffer.set_index(1, u.y);
            scratch_buffer.set_index(2, u.z);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier::dynamics::RigidBodyBuilder;
    use rapier::geometry::ColliderBuilder;
    use rapier::pipeline::PhysicsWorld;

    #[test]
    fn packed_contacts_match_manifold_accessors() {
        let mut world = PhysicsWorld::new();
        let removed = world.insert_collider(ColliderBuilder::ball(0.5), None);
        world.remove_collider(removed).unwrap();
        let floor = world.insert_collider(ColliderBuilder::ball(0.5), None);
        let body = world.insert_body(RigidBodyBuilder::dynamic().translation(Vector::Y * 0.9));
        let ball = world.insert_collider(ColliderBuilder::ball(0.5), Some(body));
        world.insert_collider(ColliderBuilder::ball(2.0).sensor(true), None);
        world.step();

        let narrow = RawNarrowPhase(world.narrow_phase);
        let pair = narrow.0.contact_pair(floor, ball).unwrap();
        let manifold = &pair.manifolds()[0];
        let counts = narrow.active_contact_counts();
        assert_eq!(counts.pairs, 1);
        assert_eq!(counts.manifolds, 1);
        assert_eq!(counts.contacts, manifold.points.len());
        assert_eq!(counts.solver_contacts, manifold.data.solver_contacts.len());
        assert!(counts.solver_contacts > 0);

        let packed = narrow.pack_contacts(&world.bodies, &counts);
        assert_eq!(
            packed.collider_handles,
            [
                utils::flat_handle(pair.collider1.0),
                utils::flat_handle(pair.collider2.0),
            ]
        );
        assert_eq!(packed.pair_manifold_offsets, [0, 1]);
        assert_eq!(packed.manifold_contact_offsets, [0, counts.contacts as u32]);
        assert_eq!(
            packed.manifold_solver_offsets,
            [0, counts.solver_contacts as u32]
        );
        assert_eq!(packed.normals, manifold.data.normal.to_array());
        let scalar = RawContactManifold(manifold);
        for (i, &impulse) in packed.impulses.iter().enumerate() {
            assert_eq!(impulse.to_bits(), scalar.contact_impulse(i).to_bits());
        }
        for (contact, point) in manifold
            .data
            .solver_contacts
            .iter()
            .zip(packed.solver_points.chunks_exact(DIM))
        {
            let (point1, point2) = manifold
                .data
                .solver_contact_world_points(contact, &world.bodies);
            assert_eq!(point, ((point1 + point2) / 2.0).to_array());
        }
    }
}
