const assert = require("node:assert/strict");
const {before, test} = require("node:test");
const RAPIER = require("../builds/3d-simd/pkg");

const vec = (x, y, z) => ({x, y, z});
const xyz = ({x, y, z}) => [x, y, z];
const identity = {x: 0, y: 0, z: 0, w: 1};

before(async () => {
    await RAPIER.init();
});

function state(body) {
    const rotation = body.rotation();
    return [
        ...xyz(body.translation()),
        ...xyz(rotation),
        rotation.w,
        ...xyz(body.linvel()),
        ...xyz(body.angvel()),
        ...xyz(body.worldCom()),
    ];
}

test("selected and active rows match individual body getters exactly", (t) => {
    const world = new RAPIER.World(vec(0, -9.81, 0));
    t.after(() => world.free());
    const body = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic()
            .setTranslation(1, 2, 3)
            .setRotation({x: 0.5, y: -0.5, z: 0.5, w: 0.5})
            .setLinvel(-1, 4, 0.25)
            .setAngvel(vec(0.25, -0.5, 0.75)),
    );
    world.createCollider(
        RAPIER.ColliderDesc.ball(0.5).setTranslation(0.25, 0.5, 0.75),
        body,
    );
    const removed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    world.removeRigidBody(removed);
    const fixed = world.createRigidBody(
        RAPIER.RigidBodyDesc.fixed().setTranslation(20, 2, 3),
    );
    assert.notEqual(fixed.handle, removed.handle);
    const handleWords = new Uint32Array(
        Float64Array.of(fixed.handle, removed.handle).buffer,
    );
    assert.equal(handleWords[0], handleWords[2]);
    assert.notEqual(handleWords[1], handleWords[3]);
    const sleeping = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic().setSleeping(true),
    );
    const kinematic = world.createRigidBody(
        RAPIER.RigidBodyDesc.kinematicVelocityBased()
            .setTranslation(10, 0, 0)
            .setLinvel(0, 1, 0),
    );
    world.step();
    assert.ok(sleeping.isSleeping());
    assert.notDeepEqual(body.worldCom(), body.translation());

    const handles = Float64Array.of(
        0,
        body.handle,
        removed.handle,
        fixed.handle,
        sleeping.handle,
        kinematic.handle,
        body.handle,
    ).subarray(1);
    const stride = RAPIER.RIGID_BODY_STATE_STRIDE;
    assert.equal(stride, 16);
    const storage = new Float32Array(2 + handles.length * stride).fill(99);
    const out = storage.subarray(1);
    const valid = new Uint8Array(handles.length + 1).fill(7);
    assert.equal(
        world.bodies.readStates(handles, out, valid.subarray(1, 2)),
        handles.length,
    );
    assert.ok(storage.every((value) => value === 99));
    assert.ok(valid.every((value) => value === 7));
    assert.equal(
        world.bodies.readStates(handles, out, valid.subarray(1)),
        handles.length,
    );
    assert.deepEqual([...valid], [7, 1, 0, 1, 1, 1, 1]);
    assert.deepEqual(
        [...storage],
        [
            99,
            ...state(body),
            ...Array(stride).fill(NaN),
            ...state(fixed),
            ...state(sleeping),
            ...state(kinematic),
            ...state(body),
            99,
        ],
    );
    assert.equal(world.bodies.readStates(handles, out), handles.length);
    assert.equal(world.bodies.readStates(new Float64Array(0), out), 0);

    const active = [];
    world.forEachActiveRigidBody((rb) => active.push(rb));
    assert.deepEqual(new Set(active), new Set([body, kinematic]));
    const activeHandles = new Float64Array(active.length + 1).fill(-1);
    const activeStates = new Float32Array(active.length * stride + 1).fill(99);
    assert.equal(
        world.bodies.readActiveStates(
            world.islands,
            activeHandles.subarray(0, 0),
            activeStates,
        ),
        active.length,
    );
    assert.equal(activeStates[0], 99);
    assert.equal(
        world.bodies.readActiveStates(
            world.islands,
            activeHandles,
            activeStates,
        ),
        active.length,
    );
    assert.deepEqual(
        [...activeHandles],
        [...active.map((rb) => rb.handle), -1],
    );
    assert.deepEqual([...activeStates], [...active.flatMap(state), 99]);
});

test("wrapper reconciliation tracks creation, step tears, and removal of the final proxy", (t) => {
    const world = new RAPIER.World(vec(0, 0, 0));
    const events = new RAPIER.EventQueue(true);
    t.after(() => {
        events.free();
        world.free();
    });
    let reconciliations = 0;
    const map = world.mapNewSoftBodies.bind(world);
    world.mapNewSoftBodies = () => {
        ++reconciliations;
        map();
    };
    world.step();
    world.step(events);
    assert.equal(reconciliations, 0);

    const soft = world.createSoftBody(
        RAPIER.SoftBodyDesc.rope(vec(0, 0, 0), vec(8, 0, 0), 9),
    );
    const root = soft.rootBody();
    const collider = world.createCollider(RAPIER.ColliderDesc.ball(0.1), root);
    assert.equal(world.getSoftBody(soft.handle), soft);
    assert.equal(world.getRigidBody(root.handle), root);
    world.step();
    assert.equal(reconciliations, 1);
    world.step();
    assert.equal(reconciliations, 1);

    soft.tearEdge(4);
    assert.ok(soft.hasPendingTears());
    world.step(events);
    assert.equal(reconciliations, 2);
    const pieces = [];
    events.drainSoftBodyTearEvents((event) => {
        assert.equal(event.softBody(), soft.handle);
        for (let i = 0; i < event.numPieces(); ++i) {
            const piece = world.getSoftBody(event.pieceSoftBody(i));
            assert.ok(piece?.isValid());
            assert.ok(piece.rootBody()?.isValid());
            if (piece !== soft) pieces.push(piece);
        }
    });
    assert.equal(pieces.length, 1);
    world.removeSoftBody(pieces[0]);
    assert.equal(world.getSoftBody(pieces[0].handle), null);
    const lastProxy = soft.rootBody();
    world.removeRigidBody(lastProxy);
    assert.equal(world.softBodies.raw.len(), 0);
    world.step(events);
    assert.equal(reconciliations, 3);
    assert.equal(world.softBodies.len(), 0);
    assert.equal(world.getSoftBody(soft.handle), null);
    assert.equal(world.getRigidBody(lastProxy.handle), null);
    assert.equal(world.getCollider(collider.handle), null);
    world.step();
    assert.equal(reconciliations, 3);
});

function contactBuffers(
    {pairs, manifolds, contacts, solverContacts},
    extra = 0,
) {
    return {
        colliderHandles: new Float64Array(2 * pairs + extra).fill(-9),
        pairManifoldOffsets: new Uint32Array(pairs + 1 + extra).fill(9),
        manifoldContactOffsets: new Uint32Array(manifolds + 1 + extra).fill(9),
        manifoldSolverContactOffsets: new Uint32Array(
            manifolds + 1 + extra,
        ).fill(9),
        normals: new Float32Array(3 * manifolds + extra).fill(-9),
        impulses: new Float32Array(contacts + extra).fill(-9),
        solverContactPoints: new Float32Array(3 * solverContacts + extra).fill(
            -9,
        ),
    };
}

test("bulk contacts match scalar pair orientation, impulses, and solver point rows", (t) => {
    const world = new RAPIER.World(vec(0, -9.81, 0));
    t.after(() => world.free());
    const empty = {pairs: 0, manifolds: 0, contacts: 0, solverContacts: 0};
    const emptyOut = contactBuffers(empty);
    assert.deepEqual(world.readContactPairs(emptyOut), {
        ...empty,
        written: true,
    });
    assert.deepEqual([...emptyOut.manifoldSolverContactOffsets], [0]);

    const removed = world.createCollider(RAPIER.ColliderDesc.ball(1));
    world.removeCollider(removed, false);
    const floor = world.createCollider(
        RAPIER.ColliderDesc.cuboid(4, 0.5, 4).setTranslation(0, -0.5, 0),
    );
    const sensor = world.createCollider(
        RAPIER.ColliderDesc.ball(6).setSensor(true),
    );
    const body = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic().setTranslation(0, 0.49, 0),
    );
    const compound = world.createCollider(
        RAPIER.ColliderDesc.compound(
            [
                new RAPIER.Cuboid(0.35, 0.5, 0.35),
                new RAPIER.Cuboid(0.35, 0.5, 0.35),
            ],
            [vec(-0.75, 0, 0), vec(0.75, 0, 0)],
            [identity, identity],
        ),
        body,
    );
    const ball = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic().setTranslation(2.5, 0.49, 0),
    );
    const ballCollider = world.createCollider(
        RAPIER.ColliderDesc.ball(0.5),
        ball,
    );
    const nearby = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic().setTranslation(3.4, 1.39, 0),
    );
    const nearbyCollider = world.createCollider(
        RAPIER.ColliderDesc.ball(0.5),
        nearby,
    );
    world.step();
    assert.ok(world.intersectionPair(sensor, compound));
    let inactiveCandidate = false;
    world.contactPairsWith(ballCollider, (other) => {
        inactiveCandidate ||= other === nearbyCollider;
    });
    assert.ok(inactiveCandidate);

    const undersized = contactBuffers(empty);
    const counts = world.readContactPairs(undersized);
    assert.equal(counts.written, false);
    assert.equal(counts.pairs, 2);
    assert.ok(counts.manifolds > counts.pairs);
    assert.ok(counts.contacts > counts.pairs);
    assert.ok(counts.solverContacts > 0);
    assert.notEqual(counts.solverContacts, counts.contacts);
    assert.deepEqual(undersized, contactBuffers(empty));

    const out = contactBuffers(counts, 1);
    const tooSmall = {
        ...out,
        solverContactPoints: out.solverContactPoints.subarray(1, 2),
    };
    assert.deepEqual(
        world.narrowPhase.readContactPairs(world.bodies, tooSmall),
        counts,
    );
    assert.deepEqual(out, contactBuffers(counts, 1));
    assert.deepEqual(world.readContactPairs(out), {...counts, written: true});
    const found = new Set();
    let nonzeroImpulse = false;
    for (let pair = 0; pair < counts.pairs; ++pair) {
        const a = world.getCollider(out.colliderHandles[2 * pair]);
        const b = world.getCollider(out.colliderHandles[2 * pair + 1]);
        assert.ok(a && b);
        assert.ok(a === floor || b === floor);
        found.add(a === floor ? b : a);
        let i = out.pairManifoldOffsets[pair];
        world.contactPair(a, b, (manifold, flipped) => {
            assert.equal(flipped, false);
            assert.deepEqual(
                [...out.normals.subarray(i * 3, (i + 1) * 3)],
                xyz(manifold.normal()),
            );
            const offset = out.manifoldContactOffsets[i];
            const solverOffset = out.manifoldSolverContactOffsets[i];
            assert.equal(
                out.manifoldContactOffsets[i + 1] - offset,
                manifold.numContacts(),
            );
            assert.equal(
                out.manifoldSolverContactOffsets[i + 1] - solverOffset,
                manifold.numSolverContacts(),
            );
            for (let j = 0; j < manifold.numContacts(); ++j) {
                assert.equal(
                    out.impulses[offset + j],
                    manifold.contactImpulse(j),
                );
                nonzeroImpulse ||= out.impulses[offset + j] > 0;
            }
            for (let j = 0; j < manifold.numSolverContacts(); ++j) {
                const k = 3 * (solverOffset + j);
                assert.deepEqual(
                    [...out.solverContactPoints.subarray(k, k + 3)],
                    xyz(manifold.solverContactPoint(j)),
                );
            }
            ++i;
        });
        assert.equal(i, out.pairManifoldOffsets[pair + 1]);
    }
    assert.deepEqual(found, new Set([compound, ballCollider]));
    assert.ok(nonzeroImpulse);
    assert.equal(out.pairManifoldOffsets[counts.pairs], counts.manifolds);
    assert.equal(out.manifoldContactOffsets[counts.manifolds], counts.contacts);
    assert.equal(
        out.manifoldSolverContactOffsets[counts.manifolds],
        counts.solverContacts,
    );
    for (const [name, buffer] of Object.entries(out)) {
        assert.equal(buffer.at(-1), name.endsWith("Offsets") ? 9 : -9);
    }
});
