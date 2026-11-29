package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Cylinders in full simulations: resting, stacking, mixed piles. */
class CylinderSimulationTest {
    private static Simulation withGround(int iterations, int substeps) {
        Simulation simulation = TestCallbacks.create(iterations, substeps);
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(100, 1, 100))));
        return simulation;
    }

    private static BodyHandle add(Simulation simulation, IConvexShape shape, Vector3 position, Quaternion orientation) {
        return simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(position, orientation), 1, simulation.shapes, shape));
    }

    private static void step(Simulation simulation, int count) {
        for (int i = 0; i < count; ++i)
            simulation.timestep(1 / 60f);
    }

    @Test
    void uprightCylinderRestsOnItsCap() {
        Simulation simulation = withGround(8, 1);
        BodyHandle handle = add(simulation, new Cylinder(0.5f, 2), new Vector3(0, 3, 0), Quaternion.identity());
        step(simulation, 240);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(1, body.getPose().position.y, 0.02f);
        assertEquals(1, Quaternion.transformUnitY(body.getPose().orientation, new Vector3()).y, 1e-3f, "stays upright");
        assertTrue(body.getConstraints().count >= 2, "has a contact constraint");
    }

    @Test
    void lyingCylinderRestsOnItsSide() {
        Simulation simulation = withGround(8, 1);
        Quaternion lying = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);
        BodyHandle handle = add(simulation, new Cylinder(0.5f, 2), new Vector3(0, 2, 0), lying);
        step(simulation, 300);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
        assertEquals(0, Quaternion.transformUnitY(body.getPose().orientation, new Vector3()).y, 1e-2f, "axis stays horizontal");
        assertTrue(body.getVelocity().linear.length() < 0.05f);
    }

    @Test
    void lyingCylinderRolls() {
        Simulation simulation = withGround(8, 1);
        // Axis along z; push along x: friction converts sliding to rolling.
        Quaternion lying = Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), (float) Math.PI / 2);
        BodyHandle handle = add(simulation, new Cylinder(0.5f, 1), new Vector3(0, 0.5f, 0), lying);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        body.getVelocity().linear.set(3, 0, 0);
        step(simulation, 60);
        float vx = body.getVelocity().linear.x;
        float wz = body.getVelocity().angular.z;
        assertTrue(vx > 1, "keeps moving: " + vx);
        // Rolling without slipping: v = -w * r around z.
        assertEquals(vx, -wz * 0.5f, 0.05f);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
    }

    @Test
    void stackOfCylindersStaysUp() {
        Simulation simulation = withGround(8, 4);
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 6; ++i)
            handles.add(add(simulation, new Cylinder(0.6f, 0.8f), new Vector3(0, 0.4f + i * 0.81f, 0), Quaternion.identity()));
        step(simulation, 600);
        for (int i = 0; i < handles.size(); ++i) {
            Vector3 p = simulation.bodies.getBodyReference(handles.get(i)).getPose().position;
            assertEquals(0.4f + i * 0.8f, p.y, 0.05f, "level " + i);
            assertTrue(Math.abs(p.x) < 0.05f && Math.abs(p.z) < 0.05f, "level " + i + " drifted: " + p);
        }
    }

    @Test
    void mixedPileWithCylindersSettles() {
        Simulation simulation = withGround(8, 2);
        // Walls keep rolling bodies in the arena.
        var wallX = simulation.shapes.add(new Box(1, 3, 13));
        var wallZ = simulation.shapes.add(new Box(13, 3, 1));
        simulation.statics.add(new StaticDescription(new Vector3(-6.5f, 1.5f, 0), wallX));
        simulation.statics.add(new StaticDescription(new Vector3(6.5f, 1.5f, 0), wallX));
        simulation.statics.add(new StaticDescription(new Vector3(0, 1.5f, -6.5f), wallZ));
        simulation.statics.add(new StaticDescription(new Vector3(0, 1.5f, 6.5f), wallZ));
        Random random = new Random(5);
        IConvexShape[] shapes = {new Cylinder(0.4f, 0.9f), new Cylinder(0.3f, 1.4f), new Box(0.8f, 0.6f, 0.9f), new Sphere(0.4f), new Capsule(0.3f, 0.8f)};
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 120; ++i) {
            Vector3 position = new Vector3((random.nextFloat() - 0.5f) * 4, 1 + i * 0.25f, (random.nextFloat() - 0.5f) * 4);
            Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).normalize();
            handles.add(add(simulation, shapes[i % shapes.length], position, Quaternion.createFromAxisAngle(axis, random.nextFloat() * 6)));
        }
        step(simulation, 900);
        for (int i = 0; i < handles.size(); ++i) {
            BodyReference body = simulation.bodies.getBodyReference(handles.get(i));
            Vector3 p = body.getPose().position;
            assertTrue(p.isFinite(), "finite");
            assertTrue(p.y > 0.1f && p.y < 3 && Math.abs(p.x) < 6 && Math.abs(p.z) < 6, "inside the arena: " + p);
            // Spheres, capsules and cylinders on their side can roll forever (no rolling resistance); boxes must come to rest.
            if (shapes[i % shapes.length].typeId() == Box.ID)
                assertTrue(body.getVelocity().linear.length() < 0.5f, "settled: " + body.getVelocity().linear);
        }
    }
}
