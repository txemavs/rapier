// Run with Node and a path to the unpacked pre-change 3d-simd compat package.
const assert = require("node:assert/strict");
const {resolve} = require("node:path");
const {performance} = require("node:perf_hooks");
const {cpus} = require("node:os");
const current = require("../builds/3d-simd/pkg");

const vec = (x, y, z) => ({x, y, z});
const origin = vec(0, 0, 0);
const identity = {x: 0, y: 0, z: 0, w: 1};

function stateFixture(rapier) {
    const world = new rapier.World(origin);
    const bodies = Array.from({length: 195}, (_, i) => {
        return world.createRigidBody(
            rapier.RigidBodyDesc.dynamic()
                .setTranslation(i, 1, 0)
                .setLinvel(0, 1, 0)
                .setCanSleep(false),
        );
    });
    world.step();
    const handles = Float64Array.from(bodies, (body) => body.handle);
    const activeHandles = new Float64Array(bodies.length);
    const out = new Float32Array(bodies.length * 16);
    const scratch = vec(0, 0, 0);
    const rotation = {...identity};
    let next = 0;
    function pack(body) {
        let i = next * 16;
        body.translation(scratch);
        i = writeXYZ(out, i, scratch);
        body.rotation(rotation);
        i = writeXYZ(out, i, rotation);
        out[i++] = rotation.w;
        body.linvel(scratch);
        i = writeXYZ(out, i, scratch);
        body.angvel(scratch);
        i = writeXYZ(out, i, scratch);
        body.worldCom(scratch);
        writeXYZ(out, i, scratch);
        ++next;
    }
    function packActive(body) {
        activeHandles[next] = body.handle;
        pack(body);
    }
    return {
        world,
        rows: bodies.length,
        selectedScalar() {
            next = 0;
            for (const body of bodies) pack(body);
        },
        selectedBulk() {
            return world.bodies.readStates(handles, out);
        },
        selectedBulkWithHandles() {
            for (let i = 0; i < bodies.length; ++i)
                handles[i] = bodies[i].handle;
            return world.bodies.readStates(handles, out);
        },
        activeScalar() {
            next = 0;
            world.forEachActiveRigidBody(packActive);
        },
        activeBulk() {
            return world.bodies.readActiveStates(
                world.islands,
                activeHandles,
                out,
            );
        },
    };
}

function writeXYZ(out, index, vector) {
    out[index] = vector.x;
    out[index + 1] = vector.y;
    out[index + 2] = vector.z;
    return index + 3;
}

function contactFixture(rapier) {
    const world = new rapier.World(vec(0, -9.81, 0));
    const floor = world.createCollider(
        rapier.ColliderDesc.cuboid(18, 0.5, 18).setTranslation(8, -0.5, 8),
    );
    const boxes = Array.from({length: 128}, (_, i) => {
        const body = world.createRigidBody(
            rapier.RigidBodyDesc.dynamic()
                .setTranslation(i % 16, 0.49, Math.floor(i / 16))
                .setCanSleep(false),
        );
        return world.createCollider(
            rapier.ColliderDesc.cuboid(0.35, 0.5, 0.35),
            body,
        );
    });
    for (let step = 0; step < 15; ++step) world.step();
    const out = {
        colliderHandles: new Float64Array(256),
        pairManifoldOffsets: new Uint32Array(129),
        manifoldContactOffsets: new Uint32Array(129),
        manifoldSolverContactOffsets: new Uint32Array(129),
        normals: new Float32Array(384),
        impulses: new Float32Array(512),
        solverContactPoints: new Float32Array(1536),
    };
    let pair, manifold, contact, solverContact, box;
    const scratch = vec(0, 0, 0);
    function pack(data, flipped) {
        out.colliderHandles[2 * pair] = (flipped ? box : floor).handle;
        out.colliderHandles[2 * pair + 1] = (flipped ? floor : box).handle;
        writeXYZ(out.normals, manifold * 3, data.normal(scratch));
        for (let i = 0, n = data.numContacts(); i < n; ++i) {
            out.impulses[contact++] = data.contactImpulse(i);
        }
        for (let i = 0, n = data.numSolverContacts(); i < n; ++i) {
            writeXYZ(
                out.solverContactPoints,
                3 * solverContact++,
                data.solverContactPoint(i, scratch),
            );
        }
        out.manifoldContactOffsets[++manifold] = contact;
        out.manifoldSolverContactOffsets[manifold] = solverContact;
    }
    function packPair() {
        world.contactPair(floor, box, pack);
        out.pairManifoldOffsets[++pair] = manifold;
    }
    return {
        world,
        scalar() {
            pair = manifold = contact = solverContact = 0;
            for (const collider of boxes) {
                box = collider;
                packPair();
            }
            return {
                pairs: pair,
                manifolds: manifold,
                contacts: contact,
                solverContacts: solverContact,
                written: true,
            };
        },
        bulk() {
            return world.readContactPairs(out);
        },
    };
}

function stepFixture(rapier) {
    const world = new rapier.World(origin);
    const events = new rapier.EventQueue(true);
    let previous;
    for (let i = 0; i < 195; ++i) {
        const body = world.createRigidBody(
            rapier.RigidBodyDesc.fixed().setTranslation(2 * i, 0, 0),
        );
        for (let j = 0; j < (i < 159 ? 3 : 2); ++j) {
            world.createCollider(
                rapier.ColliderDesc.ball(0.05).setTranslation(0, j, 0),
                body,
            );
        }
        if (i > 0 && i <= 191) {
            world.createImpulseJoint(
                rapier.JointData.fixed(origin, identity, origin, identity),
                previous,
                body,
                false,
            );
        }
        previous = body;
    }
    return {world, events, step: () => world.step(events)};
}

function elapsed(run, iterations) {
    const start = performance.now();
    for (let i = 0; i < iterations; ++i) run();
    return performance.now() - start;
}

function measure(cases) {
    const samples = 9;
    const runs = cases.map(([name, run]) => {
        elapsed(run, 250);
        let iterations = 256;
        while (elapsed(run, iterations) < 25) iterations *= 2;
        return {name, run, iterations, times: []};
    });
    for (let sample = 0; sample < samples; ++sample) {
        for (let i = 0; i < runs.length; ++i) {
            const {run, iterations, times} = runs[(sample + i) % runs.length];
            times.push((1000 * elapsed(run, iterations)) / iterations);
        }
    }
    return Object.fromEntries(
        runs.map(({name, times}) => {
            times.sort((a, b) => a - b);
            return [name, {median: times[4], p20: times[1], p80: times[7]}];
        }),
    );
}

async function main() {
    const baseline = require(resolve(process.argv[2]));
    await baseline.init();
    await current.init();
    const before = {
        state: stateFixture(baseline),
        contact: contactFixture(baseline),
        step: stepFixture(baseline),
    };
    const after = {
        state: stateFixture(current),
        contact: contactFixture(current),
        step: stepFixture(current),
    };
    const contacts = before.contact.scalar();
    assert.deepEqual(after.contact.scalar(), contacts);
    assert.deepEqual(after.contact.bulk(), contacts);
    assert.equal(after.state.selectedBulk(), before.state.rows);
    assert.equal(after.state.activeBulk(), before.state.rows);
    const results = measure([
        ["stepBefore", before.step.step],
        ["stepAfter", after.step.step],
        ["selectedScalarBefore", before.state.selectedScalar],
        ["selectedScalarAfter", after.state.selectedScalar],
        ["selectedBulk", after.state.selectedBulk],
        ["selectedBulkWithHandles", after.state.selectedBulkWithHandles],
        ["activeScalarBefore", before.state.activeScalar],
        ["activeScalarAfter", after.state.activeScalar],
        ["activeBulk", after.state.activeBulk],
        ["contactScalarBefore", before.contact.scalar],
        ["contactScalarAfter", after.contact.scalar],
        ["contactBulk", after.contact.bulk],
    ]);
    console.log(
        JSON.stringify(
            {
                node: process.version,
                cpu: cpus()[0].model,
                before: baseline.version(),
                after: current.version(),
                bodyRows: before.state.rows,
                contacts,
                microsecondsPerBatch: results,
            },
            null,
            2,
        ),
    );
    for (const {state, contact, step} of [before, after]) {
        step.events.free();
        for (const {world} of [state, contact, step]) world.free();
    }
}

main().catch((error) => {
    console.error(error);
    process.exitCode = 1;
});
