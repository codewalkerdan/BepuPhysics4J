package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class SimulationTest {
    private static StaticHandle addGround(Simulation simulation) {
        return addGround(simulation, 200);
    }

    private static StaticHandle addGround(Simulation simulation, float size) {
        TypedIndex ground = simulation.shapes.add(new Box(size, 1, size));
        return simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), ground));
    }

    private static void step(Simulation simulation, int count) {
        for (int i = 0; i < count; ++i)
            simulation.timestep(1 / 60f);
    }

    @Test
    void freeFallMatchesGravity() {
        Simulation simulation = TestCallbacks.create(8, 1);
        BodyHandle handle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 100, 0)), 1, simulation.shapes, new Sphere(0.5f)));
        step(simulation, 60);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(-10, body.getVelocity().linear.y, 1e-3f);
        // Semi-implicit Euler: y = 100 - g * dt^2 * n(n+1)/2
        float dt = 1 / 60f;
        assertEquals(100 - 10 * dt * dt * 60 * 61 / 2, body.getPose().position.y, 1e-2f);
    }

    @Test
    void sphereRestsOnGround() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle handle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 3, 0)), 1, simulation.shapes, new Sphere(0.5f)));
        step(simulation, 240);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
        assertTrue(body.getVelocity().linear.length() < 0.05f, "sphere should be at rest: " + body.getVelocity().linear);
        // One contact constraint (it may be asleep along with the sphere).
        assertEquals(2, body.getConstraints().count);
    }

    @Test
    void boxRestsFlatOnGround() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle handle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 2, 0)), 1, simulation.shapes, new Box(1, 1, 1)));
        step(simulation, 240);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
        assertTrue(body.getVelocity().linear.length() < 0.05f);
        assertTrue(body.getVelocity().angular.length() < 0.05f);
        Quaternion q = body.getPose().orientation;
        assertEquals(1, Math.abs(q.w), 1e-3f, "box should not rotate: " + q);
    }

    @Test
    void tiltedBoxSettlesFlat() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        Quaternion tilt = Quaternion.createFromAxisAngle(new Vector3(1, 0, 1).normalize(), 0.6f);
        BodyHandle handle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 2, 0), tilt), 1, simulation.shapes, new Box(1, 1, 1)));
        step(simulation, 600);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.03f);
        // Some local axis must be aligned with world up.
        Vector3 up = new Vector3(0, 1, 0);
        Quaternion q = body.getPose().orientation;
        float best = 0;
        for (Vector3 axis : new Vector3[]{Vector3.unitX(), Vector3.unitY(), Vector3.unitZ()})
            best = Math.max(best, Math.abs(Vector3.dot(Quaternion.transform(axis, q), up)));
        assertEquals(1, best, 1e-3f);
    }

    @Test
    void capsuleRestsOnItsSide() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        Quaternion lying = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);
        BodyHandle handle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 2, 0), lying), 1, simulation.shapes, new Capsule(0.5f, 2)));
        step(simulation, 300);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
        assertTrue(body.getVelocity().linear.length() < 0.05f);
    }

    @Test
    void boxStackIsStable() {
        Simulation simulation = TestCallbacks.create(8, 4);
        addGround(simulation);
        TypedIndex boxShape = simulation.shapes.add(new Box(1, 1, 1));
        Box box = new Box(1, 1, 1);
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 8; ++i) {
            BodyDescription description = BodyDescription.createDynamic(new RigidPose(new Vector3(0, 0.5f + i * 1.0f, 0)), box.computeInertia(1),
                    new com.codewalker.bepu.physics.collidables.CollidableDescription(boxShape, 0.1f), new BodyActivityDescription(0.01f));
            handles.add(simulation.bodies.add(description));
        }
        step(simulation, 600);
        for (int i = 0; i < handles.size(); ++i) {
            RigidPose pose = simulation.bodies.getBodyReference(handles.get(i)).getPose();
            assertEquals(0.5f + i, pose.position.y, 0.05f, "box " + i);
            assertEquals(0, pose.position.x, 0.05f, "box " + i + " drifted");
            assertEquals(0, pose.position.z, 0.05f, "box " + i + " drifted");
        }
    }

    @Test
    void pileOfMixedShapesSettlesWithoutExploding() {
        Simulation simulation = TestCallbacks.create(8, 2);
        addGround(simulation, 5000);
        Random random = new Random(5);
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 150; ++i) {
            var pose = new RigidPose(new Vector3(random.nextFloat() * 6 - 3, 1 + i * 0.4f, random.nextFloat() * 6 - 3),
                    Quaternion.createFromAxisAngle(new Vector3(random.nextFloat(), random.nextFloat(), random.nextFloat()).add(0.01f, 0, 0).normalize(), random.nextFloat() * 6));
            var shape = switch (i % 3) {
                case 0 -> new Sphere(0.3f + random.nextFloat() * 0.3f);
                case 1 -> new Capsule(0.2f + random.nextFloat() * 0.2f, 0.4f + random.nextFloat());
                default -> new Box(0.4f + random.nextFloat(), 0.4f + random.nextFloat(), 0.4f + random.nextFloat());
            };
            handles.add(simulation.bodies.add(BodyDescription.createConvexDynamic(pose, 1, simulation.shapes, shape)));
        }
        step(simulation, 900);
        for (BodyHandle handle : handles) {
            BodyReference body = simulation.bodies.getBodyReference(handle);
            Vector3 p = body.getPose().position;
            assertTrue(p.isFinite(), "position must be finite");
            assertTrue(p.y > 0 && p.y < 20, "body ended up at " + p);
            // Spheres and capsules may keep rolling (there is no rolling resistance), but nothing may bounce or fly.
            assertTrue(Math.abs(body.getVelocity().linear.y) < 0.2f, "vertical velocity " + body.getVelocity().linear);
            if (simulation.shapes.getShape(body.getCollidable().shape) instanceof Box)
                assertTrue(body.getVelocity().linear.length() < 0.2f, "boxes should settle, velocity " + body.getVelocity().linear);
        }
    }

    @Test
    void removingBodiesWhileSimulatingKeepsBookkeepingConsistent() {
        Simulation simulation = TestCallbacks.create(4, 1);
        addGround(simulation);
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 40; ++i)
            handles.add(simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3((i % 5) * 1.1f, 0.5f + (i / 5) * 1.1f, 0)), 1, simulation.shapes, new Box(1, 1, 1))));
        Random random = new Random(1);
        for (int frame = 0; frame < 200; ++frame) {
            simulation.timestep(1 / 60f);
            if (frame % 5 == 0 && !handles.isEmpty()) {
                BodyHandle removed = handles.remove(random.nextInt(handles.size()));
                simulation.bodies.remove(removed);
            }
        }
        assertEquals(handles.size(), simulation.bodies.getActiveCount());
        for (BodyHandle handle : handles) {
            BodyReference body = simulation.bodies.getBodyReference(handle);
            assertTrue(body.getPose().position.isFinite());
            assertTrue(body.getPose().position.y > 0);
        }
        simulation.broadPhase.activeTree.validate();
    }

    @Test
    void kinematicBodyPushesDynamicBody() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle kinematic = simulation.bodies.add(BodyDescription.createConvexKinematic(new RigidPose(new Vector3(-3, 0.5f, 0)),
                new BodyVelocity(new Vector3(2, 0, 0)), simulation.shapes, new Box(1, 1, 1)));
        BodyHandle dynamic = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 0.5f, 0)), 1, simulation.shapes, new Box(1, 1, 1)));
        step(simulation, 180);
        float kx = simulation.bodies.getBodyReference(kinematic).getPose().position.x;
        float dx = simulation.bodies.getBodyReference(dynamic).getPose().position.x;
        assertEquals(3, kx, 1e-3f, "kinematic bodies follow their velocity exactly");
        assertTrue(dx > kx + 0.9f, "dynamic box should have been pushed ahead, dx=" + dx + " kx=" + kx);
    }

    @Test
    void rayCastFindsClosestHit() {
        Simulation simulation = TestCallbacks.create(4, 1);
        addGround(simulation);
        BodyHandle near = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 5, 0)), 1, simulation.shapes, new Sphere(1)));
        simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 10, 0)), 1, simulation.shapes, new Sphere(1)));
        float[] closest = {Float.MAX_VALUE};
        int[] hitHandle = {-1};
        simulation.rayCast(new Vector3(0, 20, 0), new Vector3(0, -1, 0), 100, (origin, direction, maximumT, t, normal, collidable, childIndex) -> {
            if (t < closest[0]) {
                closest[0] = t;
                hitHandle[0] = collidable.rawHandleValue();
                maximumT.value = t;
            }
        });
        assertEquals(9, closest[0], 1e-3f);
        assertNotEquals(near.value(), hitHandle[0]);
        closest[0] = Float.MAX_VALUE;
        simulation.rayCast(new Vector3(0, 7.5f, 0), new Vector3(0, -1, 0), 100, (origin, direction, maximumT, t, normal, collidable, childIndex) -> {
            closest[0] = Math.min(closest[0], t);
            maximumT.value = Math.min(maximumT.value, t);
        });
        assertEquals(1.5f, closest[0], 1e-3f);
        assertNotNull(new FloatRef());
    }

    @Test
    void switchingBetweenKinematicAndDynamicWhileInContact() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        Box box = new Box(1, 1, 1);
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 4; ++i)
            handles.add(simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 0.5f + i, 0)), 1, simulation.shapes, box)));
        step(simulation, 60);
        // Freeze the second box in place; the boxes above it must keep resting on it.
        BodyReference frozen = simulation.bodies.getBodyReference(handles.get(1));
        frozen.setLocalInertia(new BodyInertia());
        frozen.getVelocity().setZero();
        step(simulation, 60);
        assertTrue(frozen.isKinematic());
        assertEquals(1.5f, frozen.getPose().position.y, 0.02f);
        // Make it dynamic again; the stack should stay put.
        frozen.setLocalInertia(box.computeInertia(1));
        step(simulation, 120);
        for (int i = 0; i < handles.size(); ++i)
            assertEquals(0.5f + i, simulation.bodies.getBodyReference(handles.get(i)).getPose().position.y, 0.05f, "box " + i);
    }
}
