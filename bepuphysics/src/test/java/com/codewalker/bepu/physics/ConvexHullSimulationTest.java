package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.ConvexHull;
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

/** Convex hulls in full simulations. */
class ConvexHullSimulationTest {
    private static Simulation withGround(int substeps) {
        Simulation simulation = TestCallbacks.create(8, substeps);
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

    private static ConvexHull cube(float halfExtent) {
        List<Vector3> points = new ArrayList<>();
        for (int i = 0; i < 8; ++i)
            points.add(new Vector3((i & 1) == 0 ? -halfExtent : halfExtent, (i & 2) == 0 ? -halfExtent : halfExtent, (i & 4) == 0 ? -halfExtent : halfExtent));
        return new ConvexHull(points.toArray(new Vector3[0]));
    }

    /** A rough rock: random points on a squashed sphere. */
    static ConvexHull rock(Random random, float size) {
        Vector3[] points = new Vector3[24];
        for (int i = 0; i < points.length; ++i)
            points[i] = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).normalize().mul(new Vector3(size, size * 0.6f, size * 0.8f));
        return new ConvexHull(points);
    }

    @Test
    void cubeHullRestsFlat() {
        Simulation simulation = withGround(1);
        BodyHandle handle = add(simulation, cube(0.5f), new Vector3(0, 2, 0), Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 0.3f));
        step(simulation, 240);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
        assertEquals(1, Quaternion.transformUnitY(body.getPose().orientation, new Vector3()).y, 1e-3f, "stays flat");
        assertTrue(body.getVelocity().linear.length() < 0.02f);
    }

    @Test
    void tetrahedronSettlesOnAFace() {
        Simulation simulation = withGround(1);
        // Regular tetrahedron; its center of mass is 1/4 of the height above a face.
        Vector3[] points = {new Vector3(1, 1, 1), new Vector3(1, -1, -1), new Vector3(-1, 1, -1), new Vector3(-1, -1, 1)};
        ConvexHull tetrahedron = new ConvexHull(points);
        BodyHandle handle = add(simulation, tetrahedron, new Vector3(0, 3, 0), Quaternion.createFromAxisAngle(new Vector3(1, 0, 0.3f).normalize(), 0.7f));
        step(simulation, 600);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        // Height of a regular tetrahedron with edge 2*sqrt(2) is 4/sqrt(3); the centroid is a quarter of that above a face.
        assertEquals(1 / (float) Math.sqrt(3), body.getPose().position.y, 0.02f);
        assertTrue(body.getVelocity().linear.length() < 0.02f && body.getVelocity().angular.length() < 0.05f);
    }

    @Test
    void stackOfHullCubesStaysUp() {
        Simulation simulation = withGround(4);
        ConvexHull cube = cube(0.5f);
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 8; ++i)
            handles.add(add(simulation, cube, new Vector3(0, 0.5f + i * 1.01f, 0), Quaternion.identity()));
        step(simulation, 600);
        for (int i = 0; i < handles.size(); ++i) {
            Vector3 p = simulation.bodies.getBodyReference(handles.get(i)).getPose().position;
            assertEquals(0.5f + i, p.y, 0.05f, "level " + i);
            assertTrue(Math.abs(p.x) < 0.05f && Math.abs(p.z) < 0.05f, "level " + i + " drifted: " + p);
        }
    }

    @Test
    void pileOfRocksSettles() {
        Simulation simulation = withGround(2);
        var wallX = simulation.shapes.add(new Box(1, 3, 13));
        var wallZ = simulation.shapes.add(new Box(13, 3, 1));
        simulation.statics.add(new StaticDescription(new Vector3(-6.5f, 1.5f, 0), wallX));
        simulation.statics.add(new StaticDescription(new Vector3(6.5f, 1.5f, 0), wallX));
        simulation.statics.add(new StaticDescription(new Vector3(0, 1.5f, -6.5f), wallZ));
        simulation.statics.add(new StaticDescription(new Vector3(0, 1.5f, 6.5f), wallZ));
        // A static hull in the middle as an obstacle.
        Random random = new Random(7);
        simulation.statics.add(new StaticDescription(new Vector3(0, 0.3f, 0), simulation.shapes.add(rock(random, 2))));
        IConvexShape[] shapes = {rock(random, 0.5f), rock(random, 0.7f), cube(0.35f), new Box(0.6f, 0.4f, 0.8f), new Sphere(0.35f), new Cylinder(0.3f, 0.6f)};
        List<BodyHandle> handles = new ArrayList<>();
        List<IConvexShape> used = new ArrayList<>();
        for (int i = 0; i < 120; ++i) {
            Vector3 position = new Vector3((random.nextFloat() - 0.5f) * 8, 2 + i * 0.25f, (random.nextFloat() - 0.5f) * 8);
            Vector3 axis = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f).normalize();
            IConvexShape shape = shapes[i % shapes.length];
            handles.add(add(simulation, shape, position, Quaternion.createFromAxisAngle(axis, random.nextFloat() * 6)));
            used.add(shape);
        }
        step(simulation, 900);
        for (int i = 0; i < handles.size(); ++i) {
            BodyReference body = simulation.bodies.getBodyReference(handles.get(i));
            Vector3 p = body.getPose().position;
            assertTrue(p.isFinite(), "finite");
            assertTrue(p.y > 0.1f && p.y < 4 && Math.abs(p.x) < 6 && Math.abs(p.z) < 6, "inside the arena: " + used.get(i) + " at " + p);
            if (used.get(i) instanceof ConvexHull || used.get(i) instanceof Box)
                assertTrue(body.getVelocity().linear.length() < 0.5f, "settled: " + used.get(i) + " v " + body.getVelocity().linear);
        }
    }
}
