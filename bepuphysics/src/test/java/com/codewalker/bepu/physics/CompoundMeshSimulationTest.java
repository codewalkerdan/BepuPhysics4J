package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Compounds and meshes in full simulations: resting, sliding over mesh edges, dynamic meshes, child filtering and ray casts. */
class CompoundMeshSimulationTest {
    private static final Quaternion LYING = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2);

    private static Simulation create(TestCallbacks.NarrowPhase callbacks, int iterations, int substeps) {
        return Simulation.create(callbacks, new TestCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(iterations, substeps));
    }

    private static void addBoxGround(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(100, 1, 100))));
    }

    /** A 20x20 flat static mesh floor at y = 0 made of 1x1 cells (800 triangles), optionally scaled. */
    private static void addMeshFloor(Simulation simulation, int cells, float cellSize, Vector3 scale) {
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Mesh(TestMeshes.flatGrid(cells, cellSize), scale))));
    }

    private static void step(Simulation simulation, int count) {
        for (int i = 0; i < count; ++i)
            simulation.timestep(1 / 60f);
    }

    /** Dumbbell: two spheres (radius 0.5) at x = ±1 joined by a thin bar; the center rests at y = 0.5. */
    private static CompoundBuilder.Result dumbbell(Simulation simulation) {
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        builder.add(new Sphere(0.5f), new RigidPose(new Vector3(-1, 0, 0)), 1);
        builder.add(new Sphere(0.5f), new RigidPose(new Vector3(1, 0, 0)), 1);
        builder.add(new Box(2, 0.3f, 0.3f), new RigidPose(new Vector3()), 0.5f);
        return builder.buildDynamicCompound();
    }

    private static BodyHandle addCompoundBody(Simulation simulation, IShape compound, BodyInertia inertia, Vector3 position, Quaternion orientation) {
        return simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position, orientation), inertia,
                new CollidableDescription(simulation.shapes.add(compound)), new BodyActivityDescription(0.01f)));
    }

    private static Vector3 childWorldPosition(BodyReference body, CompoundChild child) {
        return Quaternion.transform(child.localPosition, body.getPose().orientation).add(body.getPose().position);
    }

    @Test
    void compoundsRestOnGround() {
        Simulation simulation = create(new TestCallbacks.NarrowPhase(), 8, 1);
        addBoxGround(simulation);
        CompoundBuilder.Result result = dumbbell(simulation);
        BodyHandle compound = addCompoundBody(simulation, new Compound(result.children), result.inertia, new Vector3(0, 2, 0), Quaternion.identity());
        BodyHandle big = addCompoundBody(simulation, new BigCompound(result.children, simulation.shapes), result.inertia, new Vector3(5, 2, 0),
                Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 0.6f));
        step(simulation, 240);
        for (BodyHandle handle : new BodyHandle[]{compound, big}) {
            BodyReference body = simulation.bodies.getBodyReference(handle);
            assertEquals(0.5f, body.getPose().position.y, 0.02f, "center height");
            for (CompoundChild child : result.children)
                assertEquals(0.5f, childWorldPosition(body, child).y, 0.03f, "level: both ends on the ground");
            assertTrue(body.getVelocity().linear.length() < 0.05f, "at rest: " + body.getVelocity().linear);
            assertTrue(body.getVelocity().angular.length() < 0.05f, "not rolling: " + body.getVelocity().angular);
        }
    }

    @Test
    void shapesRestOnMeshFloor() {
        Simulation simulation = create(new TestCallbacks.NarrowPhase(), 8, 1);
        // 20x20 cells of 1x1, scaled by (2, 1, 2) to a 40x40 floor of 2x2 cells.
        addMeshFloor(simulation, 20, 1, new Vector3(2, 1, 2));
        Object[][] cases = {
                {new Sphere(0.5f), Quaternion.identity(), 0.5f},
                {new Capsule(0.3f, 1), LYING, 0.3f},
                {new Box(1, 0.6f, 1.4f), Quaternion.identity(), 0.3f},
                {new Cylinder(0.4f, 1), Quaternion.identity(), 0.5f},
                {ConvexHullTestShapes.box(0.5f, 0.35f, 0.5f), Quaternion.identity(), 0.35f},
        };
        // Spots inside cells, on cell edges and on cell corners (multiples of 2 after scaling).
        float[][] spots = {{-7.3f, -5.1f}, {4, 3.3f}, {0, 0}, {6, -6}};
        BodyHandle[][] handles = new BodyHandle[cases.length][spots.length];
        for (int i = 0; i < cases.length; ++i)
            for (int j = 0; j < spots.length; ++j)
                handles[i][j] = simulation.bodies.add(BodyDescription.createConvexDynamic(
                        new RigidPose(new Vector3(spots[j][0] + 2.5f * i, 1.5f + i * 0.3f, spots[j][1]), (Quaternion) cases[i][1]), 1, simulation.shapes, (IConvexShape) cases[i][0]));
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

    /**
     * A box sliding across a fine mesh grid crosses many internal triangle edges. Without the mesh boundary smoothing,
     * the edges' contacts would make it bump and tip; with it, the box glides flat.
     */
    @Test
    void boxSlidesAcrossInternalEdgesWithoutBumping() {
        TestCallbacks.NarrowPhase callbacks = new TestCallbacks.NarrowPhase();
        callbacks.frictionCoefficient = 0.1f;
        Simulation simulation = create(callbacks, 8, 1);
        addMeshFloor(simulation, 40, 0.5f, new Vector3(1, 1, 1));
        BodyHandle handle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(-6, 0.5f, 0.13f)), 1, simulation.shapes, new Box(1, 1, 1)));
        step(simulation, 30);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        body.getVelocity().linear.set(6, 0, 3);
        body.setAwake(true);
        float maximumVerticalSpeed = 0, maximumAngularSpeed = 0, minimumY = Float.MAX_VALUE, maximumY = -Float.MAX_VALUE;
        for (int i = 0; i < 90; ++i) {
            simulation.timestep(1 / 60f);
            maximumVerticalSpeed = Math.max(maximumVerticalSpeed, Math.abs(body.getVelocity().linear.y));
            maximumAngularSpeed = Math.max(maximumAngularSpeed, body.getVelocity().angular.length());
            minimumY = Math.min(minimumY, body.getPose().position.y);
            maximumY = Math.max(maximumY, body.getPose().position.y);
        }
        assertTrue(body.getPose().position.x > 0, "slid across many cells: " + body.getPose().position);
        assertTrue(maximumVerticalSpeed < 0.05f, "no bumps: vertical speed up to " + maximumVerticalSpeed);
        assertTrue(maximumAngularSpeed < 0.1f, "no tipping: angular speed up to " + maximumAngularSpeed);
        assertTrue(minimumY > 0.48f && maximumY < 0.52f, "stays on the surface: y in [" + minimumY + ", " + maximumY + "]");
    }

    @Test
    void compoundRestsOnMesh() {
        Simulation simulation = create(new TestCallbacks.NarrowPhase(), 8, 1);
        addMeshFloor(simulation, 20, 1, new Vector3(1, 1, 1));
        CompoundBuilder.Result result = dumbbell(simulation);
        BodyHandle handle = addCompoundBody(simulation, new Compound(result.children), result.inertia, new Vector3(0.3f, 2, 0.4f),
                Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 0.9f));
        step(simulation, 240);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertEquals(0.5f, body.getPose().position.y, 0.02f);
        assertTrue(body.getVelocity().linear.length() < 0.05f, "at rest: " + body.getVelocity().linear);
    }

    /** A closed box mesh as a dynamic body, on a box and on a mesh (mesh-mesh pairs). */
    @Test
    void dynamicMeshRestsOnBoxAndOnMesh() {
        Simulation simulation = create(new TestCallbacks.NarrowPhase(), 8, 1);
        addBoxGround(simulation);
        // A second floor: a static mesh raised to y = 3, off to the side.
        simulation.statics.add(new StaticDescription(new Vector3(30, 3, 0), simulation.shapes.add(new Mesh(TestMeshes.flatGrid(10, 1), new Vector3(1, 1, 1)))));
        BodyHandle[] handles = new BodyHandle[2];
        Vector3[] starts = {new Vector3(0, 1.5f, 0), new Vector3(30.2f, 4.5f, 0.3f)};
        for (int i = 0; i < 2; ++i) {
            Mesh mesh = new Mesh(TestMeshes.box(1, 0.5f, 1, new Vector3()), new Vector3(1, 1, 1));
            BodyInertia inertia = mesh.computeClosedInertia(2);
            handles[i] = addCompoundBody(simulation, mesh, inertia, starts[i], Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 0.4f));
        }
        step(simulation, 240);
        float[] restHeights = {0.5f, 3.5f};
        for (int i = 0; i < 2; ++i) {
            BodyReference body = simulation.bodies.getBodyReference(handles[i]);
            assertEquals(restHeights[i], body.getPose().position.y, 0.03f, (i == 0 ? "on the box" : "on the mesh") + ": " + body.getPose().position);
            assertTrue(body.getVelocity().linear.length() < 0.05f, "at rest: " + body.getVelocity().linear);
        }
    }

    /** Child callbacks can veto child pairs: with one end's sphere filtered out, that end sinks through the ground. */
    @Test
    void childFilterDisablesChildContacts() {
        TestCallbacks.NarrowPhase callbacks = new TestCallbacks.NarrowPhase();
        // The ground (static) is always B of a body-static pair, so the compound's child index is A's.
        callbacks.childFilter = (childA, childB) -> childA != 1;
        Simulation simulation = create(callbacks, 8, 1);
        addBoxGround(simulation);
        CompoundBuilder.Result result = dumbbell(simulation);
        // Only the spheres: without the bar, the filtered end has nothing touching the ground.
        CompoundChild[] spheres = {result.children[0], result.children[1]};
        BodyHandle handle = addCompoundBody(simulation, new Compound(spheres), result.inertia, new Vector3(0, 0.6f, 0), Quaternion.identity());
        step(simulation, 60);
        BodyReference body = simulation.bodies.getBodyReference(handle);
        assertTrue(callbacks.childTests > 0, "child callbacks invoked");
        assertEquals(0.5f, childWorldPosition(body, spheres[0]).y, 0.1f, "unfiltered end supported");
        assertTrue(childWorldPosition(body, spheres[1]).y < 0, "filtered end sank: " + childWorldPosition(body, spheres[1]));
    }

    @Test
    void rayCastsReportChildIndices() {
        Simulation simulation = create(new TestCallbacks.NarrowPhase(), 8, 1);
        addMeshFloor(simulation, 4, 1, new Vector3(1, 1, 1));
        CompoundBuilder.Result result = dumbbell(simulation);
        addCompoundBody(simulation, new Compound(result.children), result.inertia, new Vector3(10, 1, 0), Quaternion.identity());
        int[] child = new int[1];
        float[] closest = new float[1];
        IRayHitHandler handler = (origin, direction, maximumT, t, normal, collidable, childIndex) -> {
            if (t < closest[0]) {
                closest[0] = t;
                child[0] = childIndex;
                maximumT.value = t;
            }
        };
        // Down onto the mesh at (1.2, 1.3): cell (i = 3, j = 3), 0.2 and 0.3 into it, so the cell's first triangle
        // (p00, p10, p01), which covers the half nearer p00. Triangle index = (i * cells + j) * 2.
        closest[0] = Float.MAX_VALUE;
        simulation.rayCast(new Vector3(1.2f, 5, 1.3f), new Vector3(0, -1, 0), 100, handler);
        assertEquals(5, closest[0], 1e-4f);
        assertEquals((3 * 4 + 3) * 2, child[0], "first triangle of the corner cell");
        // Down onto the dumbbell's +x sphere (child 1 of the recentered compound).
        closest[0] = Float.MAX_VALUE;
        simulation.rayCast(new Vector3(11, 5, 0), new Vector3(0, -1, 0), 100, handler);
        assertEquals(3.5f, closest[0], 1e-3f);
        assertEquals(1, child[0]);
    }
}
