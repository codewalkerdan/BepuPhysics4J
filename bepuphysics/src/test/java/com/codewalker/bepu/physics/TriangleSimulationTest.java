package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Triangles in full simulations: a floor made of two static triangles, one sidedness, dynamic triangles. */
class TriangleSimulationTest {
    /** A 40x40 floor at y = 0 made of two static triangles facing up. */
    private static Simulation withTriangleFloor(int iterations, int substeps) {
        Simulation simulation = TestCallbacks.create(iterations, substeps);
        Vector3 a = new Vector3(-20, 0, -20), b = new Vector3(20, 0, -20), c = new Vector3(20, 0, 20), d = new Vector3(-20, 0, 20);
        // Solid side along cross(ac, ab): (a, b, d) and (b, c, d) both face +y.
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Triangle(a, b, d))));
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Triangle(b, c, d))));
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
    void shapesRestOnTriangleFloor() {
        Simulation simulation = withTriangleFloor(8, 1);
        Quaternion lying = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);
        // Each shape with the height its center rests at. Placed on both triangles and across their shared diagonal.
        Object[][] cases = {
                {new Sphere(0.5f), Quaternion.identity(), 0.5f},
                {new Capsule(0.3f, 1), lying, 0.3f},
                {new Box(1, 0.6f, 1.4f), Quaternion.identity(), 0.3f},
                {new Cylinder(0.4f, 1), Quaternion.identity(), 0.5f},
                {ConvexHullTestShapes.box(0.5f, 0.35f, 0.5f), Quaternion.identity(), 0.35f},
        };
        float[][] spots = {{-8, -8}, {8, 8}, {0, 0}, {5, -5}};
        BodyHandle[][] handles = new BodyHandle[cases.length][spots.length];
        for (int i = 0; i < cases.length; ++i)
            for (int j = 0; j < spots.length; ++j)
                handles[i][j] = add(simulation, (IConvexShape) cases[i][0], new Vector3(spots[j][0] + 2.5f * i, 1.5f + i * 0.3f, spots[j][1]), (Quaternion) cases[i][1]);
        step(simulation, 300);
        for (int i = 0; i < cases.length; ++i) {
            for (int j = 0; j < spots.length; ++j) {
                BodyReference body = simulation.bodies.getBodyReference(handles[i][j]);
                String what = cases[i][0] + " at " + spots[j][0] + ", " + spots[j][1];
                assertEquals((float) cases[i][2], body.getPose().position.y, 0.02f, what);
                assertTrue(body.getVelocity().linear.length() < 0.05f, what + " at rest: " + body.getVelocity().linear);
            }
        }
    }

    /** Triangles are one sided: a body starting just below the floor falls through it. */
    @Test
    void bodiesFallThroughTheBackFace() {
        Simulation simulation = withTriangleFloor(8, 1);
        BodyHandle sphere = add(simulation, new Sphere(0.5f), new Vector3(0, -0.3f, 0), Quaternion.identity());
        BodyHandle box = add(simulation, new Box(1, 1, 1), new Vector3(4, -0.3f, 4), Quaternion.identity());
        step(simulation, 60);
        assertTrue(simulation.bodies.getBodyReference(sphere).getPose().position.y < -4, "sphere fell through");
        assertTrue(simulation.bodies.getBodyReference(box).getPose().position.y < -4, "box fell through");
    }

    /** Boxes stacked on a triangle floor stay stacked. */
    @Test
    void stackOnTriangleFloorStaysUp() {
        Simulation simulation = withTriangleFloor(8, 4);
        BodyHandle[] handles = new BodyHandle[8];
        for (int i = 0; i < handles.length; ++i)
            handles[i] = add(simulation, new Box(1, 1, 1), new Vector3(0.5f, 0.5f + i * 1.01f, 0.5f), Quaternion.identity());
        step(simulation, 400);
        for (int i = 0; i < handles.length; ++i) {
            Vector3 p = simulation.bodies.getBodyReference(handles[i]).getPose().position;
            assertEquals(0.5f + i, p.y, 0.05f, "box " + i);
            assertEquals(0.5f, p.x, 0.05f, "box " + i);
            assertEquals(0.5f, p.z, 0.05f, "box " + i);
        }
    }

    /**
     * A dynamic triangle with its solid side facing down lands flat on a box ground. One sidedness doesn't depend on
     * which body is static: with its solid side up, the ground is behind it and it falls through (as in bepu).
     */
    @Test
    void dynamicTriangleLandsOnlyOnItsSolidSide() {
        Simulation simulation = TestCallbacks.create(8, 1);
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(100, 1, 100))));
        // Solid side along cross(ac, ab) = +y locally.
        Triangle triangle = new Triangle(new Vector3(-0.5f, 0, -0.3f), new Vector3(0.6f, 0, -0.3f), new Vector3(0, 0, 0.7f));
        Quaternion tilt = Quaternion.createFromAxisAngle(new Vector3(1, 0, 0.3f).normalize(), 0.4f);
        BodyHandle solidUp = add(simulation, triangle, new Vector3(-3, 1, 0), tilt);
        BodyHandle solidDown = add(simulation, triangle, new Vector3(3, 1, 0),
                Quaternion.concatenate(Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), (float) Math.PI), tilt));
        step(simulation, 300);
        BodyReference down = simulation.bodies.getBodyReference(solidDown);
        assertEquals(0, down.getPose().position.y, 0.02f, "lies flat on the ground");
        Vector3 normal = Quaternion.transformUnitY(down.getPose().orientation, new Vector3());
        assertEquals(-1, normal.y, 1e-2f, "flat, solid side down: " + normal);
        assertTrue(down.getVelocity().linear.length() < 0.05f);
        assertTrue(simulation.bodies.getBodyReference(solidUp).getPose().position.y < -10, "solid side up falls through");
    }

    private static final class ConvexHullTestShapes {
        static ConvexHull box(float hx, float hy, float hz) {
            Vector3[] points = new Vector3[8];
            for (int i = 0; i < 8; ++i)
                points[i] = new Vector3((i & 1) == 0 ? -hx : hx, (i & 2) == 0 ? -hy : hy, (i & 4) == 0 ? -hz : hz);
            return new ConvexHull(points);
        }
    }
}
