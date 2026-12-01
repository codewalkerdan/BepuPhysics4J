package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepFilter;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepResult;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTask;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTaskRegistry;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Sweep tests and continuous collision detection in simulations. */
class ContinuousDetectionTest {
    private static final SweepTaskRegistry REGISTRY = SweepTaskRegistry.createDefault();

    private static boolean sweep(Shapes shapes, IShape a, Vector3 positionA, Quaternion orientationA, BodyVelocity velocityA,
                                 IShape b, Vector3 positionB, Quaternion orientationB, BodyVelocity velocityB, float maximumT, SweepResult result) {
        SweepTask task = REGISTRY.getTask(a.typeId(), b.typeId());
        assertNotNull(task, "task for " + a.typeId() + ", " + b.typeId());
        return task.sweep(a, orientationA, velocityA, b, new Vector3().sub(positionB, positionA), orientationB, velocityB, maximumT, 1e-4f, 1e-5f, 25,
                SweepFilter.ALLOW_ALL, shapes, REGISTRY, result);
    }

    private static BodyVelocity linear(float x, float y, float z) {
        return new BodyVelocity(new Vector3(x, y, z));
    }

    @Test
    void headOnConvexSweepsFindTheAnalyticTimeOfImpact() {
        Shapes shapes = new Shapes();
        // Each pair approaches along x at 100 units/s, with the surfaces 9 units apart: impact at t = 0.09.
        IConvexShape[] shapesA = {new Sphere(0.5f), new Box(1, 1, 1), new Capsule(0.5f, 1), new Cylinder(0.5f, 1), new Box(1, 1, 1)};
        IConvexShape[] shapesB = {new Sphere(0.5f), new Box(1, 1, 1), new Box(1, 1, 1), new Sphere(0.5f), ConvexHullBox.create()};
        for (int i = 0; i < shapesA.length; ++i) {
            SweepResult result = new SweepResult();
            boolean hit = sweep(shapes, shapesA[i], new Vector3(), Quaternion.identity(), linear(50, 0, 0),
                    shapesB[i], new Vector3(10, 0, 0), Quaternion.identity(), linear(-50, 0, 0), 1, result);
            String label = shapesA[i].getClass().getSimpleName() + "/" + shapesB[i].getClass().getSimpleName();
            assertTrue(hit, label);
            assertTrue(result.t0 <= 0.09f + 1e-4f && result.t1 >= 0.09f - 1e-3f && result.t1 < 0.0915f, label + " " + result);
            assertEquals(-1, result.hitNormal.x, 1e-2f, label + " normal points from B to A: " + result);
            // The hit location is relative to A's position at time zero: the contact is at x = 0.5 + 50 * 0.09.
            assertEquals(5, result.hitLocation.x, 0.05f, label + " " + result);
        }
    }

    @Test
    void flippedPairsReportNormalsInTheCallersOrder() {
        Shapes shapes = new Shapes();
        SweepResult result = new SweepResult();
        // Box is the task's B type for sphere-box; passing the box as A flips the pair internally.
        assertTrue(sweep(shapes, new Box(1, 1, 1), new Vector3(), Quaternion.identity(), linear(0, 0, 0),
                new Sphere(0.5f), new Vector3(0, 5, 0), Quaternion.identity(), linear(0, -100, 0), 1, result));
        assertEquals(0.04f, result.t1, 1e-3f);
        assertEquals(-1, result.hitNormal.y, 1e-3f, result.toString());
        assertEquals(0.5f, result.hitLocation.y, 0.02f, result.toString());
    }

    @Test
    void missesAndOutOfRangeImpactsReportNoHit() {
        Shapes shapes = new Shapes();
        SweepResult result = new SweepResult();
        // Passes beside.
        assertFalse(sweep(shapes, new Sphere(0.5f), new Vector3(), Quaternion.identity(), linear(0, 0, 0),
                new Box(1, 1, 1), new Vector3(10, 2, 0), Quaternion.identity(), linear(-100, 0, 0), 1, result));
        // Would hit, but after maximumT.
        assertFalse(sweep(shapes, new Sphere(0.5f), new Vector3(), Quaternion.identity(), linear(0, 0, 0),
                new Box(1, 1, 1), new Vector3(10, 0, 0), Quaternion.identity(), linear(-1, 0, 0), 1, result));
    }

    @Test
    void spinningBoxSweepsHitWhatTheStillBoxMisses() {
        Shapes shapes = new Shapes();
        SweepResult spinning = new SweepResult(), still = new SweepResult();
        // A vertical bar (4 long) at x = 1.5 is out of a falling sphere's path at x = 0, but spinning about z its ends sweep
        // a disk of radius 2 that the path crosses (where |y| < 1.32).
        Box bar = new Box(0.2f, 4, 0.2f);
        BodyVelocity fall = linear(0, -10, 0);
        assertFalse(sweep(shapes, new Sphere(0.25f), new Vector3(0, 3, 0), Quaternion.identity(), fall,
                bar, new Vector3(1.5f, 0, 0), Quaternion.identity(), linear(0, 0, 0), 1, still));
        assertTrue(sweep(shapes, new Sphere(0.25f), new Vector3(0, 3, 0), Quaternion.identity(), fall,
                bar, new Vector3(1.5f, 0, 0), Quaternion.identity(), new BodyVelocity(new Vector3(), new Vector3(0, 0, 20)), 1, spinning));
        // The sphere can't be hit before it nears the disk, and passes through it within 0.6 time units.
        assertTrue(spinning.t1 > (3 - 1.33f - 0.25f - 0.15f) / 10 && spinning.t1 < 0.6f, spinning.toString());
        assertTrue(spinning.t0 <= spinning.t1 && spinning.t1 - spinning.t0 < 1e-3f, spinning.toString());
    }

    @Test
    void compoundAndMeshSweepsReturnTheEarliestChildHit() {
        Shapes shapes = new Shapes();
        // A compound with two spheres; the nearer one (x = -2) is hit first by a sphere coming from -x.
        CompoundChild[] children = {
                new CompoundChild(new RigidPose(new Vector3(-2, 0, 0)), shapes.add(new Sphere(0.5f))),
                new CompoundChild(new RigidPose(new Vector3(2, 0, 0)), shapes.add(new Sphere(0.5f)))};
        for (IShape compound : new IShape[]{new Compound(children), new BigCompound(children, shapes)}) {
            SweepResult result = new SweepResult();
            assertTrue(sweep(shapes, new Sphere(0.5f), new Vector3(-10, 0, 0), Quaternion.identity(), linear(100, 0, 0),
                    compound, new Vector3(), Quaternion.identity(), linear(0, 0, 0), 1, result), compound.getClass().getSimpleName());
            assertEquals(0.07f, result.t1, 1e-3f, compound.getClass().getSimpleName());
            assertEquals(-1, result.hitNormal.x, 1e-2f);
            // Compound pairs: the same compound moving into the other.
            assertTrue(sweep(shapes, compound, new Vector3(-10, 0, 0), Quaternion.identity(), linear(100, 0, 0),
                    compound, new Vector3(), Quaternion.identity(), linear(0, 0, 0), 1, result));
            // The right sphere of the moving compound (x = -8) meets the left sphere of the other (x = -2) after 5 units.
            assertEquals(0.05f, result.t1, 1e-3f);
        }
        // A sphere and a compound falling onto a flat mesh floor at y = 0.
        Mesh floor = new Mesh(TestMeshes.flatGrid(10, 1), new Vector3(1, 1, 1));
        SweepResult result = new SweepResult();
        assertTrue(sweep(shapes, new Sphere(0.5f), new Vector3(0.3f, 10.5f, 0.2f), Quaternion.identity(), linear(0, -100, 0),
                floor, new Vector3(), Quaternion.identity(), linear(0, 0, 0), 1, result));
        assertEquals(0.1f, result.t1, 1e-3f);
        assertEquals(1, result.hitNormal.y, 1e-3f, "the normal points from the mesh (B) up to the sphere (A): " + result);
        assertTrue(sweep(shapes, new Compound(children), new Vector3(0.3f, 10.5f, 0.2f), Quaternion.identity(), linear(0, -100, 0),
                floor, new Vector3(), Quaternion.identity(), linear(0, 0, 0), 1, result));
        assertEquals(0.1f, result.t1, 1e-3f);
        // Mesh versus mesh has no sweep task, as in bepu.
        assertNull(REGISTRY.getTask(Mesh.ID, Mesh.ID));
    }

    /** A cube as a convex hull, to cover the GJK distance tester. */
    private static final class ConvexHullBox {
        static ConvexHull create() {
            List<Vector3> points = new ArrayList<>();
            for (int i = 0; i < 8; ++i)
                points.add(new Vector3((i & 1) == 0 ? -0.5f : 0.5f, (i & 2) == 0 ? -0.5f : 0.5f, (i & 4) == 0 ? -0.5f : 0.5f));
            return new ConvexHull(points.toArray(new Vector3[0]));
        }
    }

    // Simulations: a fast projectile against a thin wall. The default sweep convergence threshold (1e-3 time units) lets
    // t1 land up to 0.3 units past first contact at 300 units/s, which is the whole thickness of these walls (and puts a
    // sphere's center on a one sided triangle), so the projectiles use tighter thresholds, like bepu's CCD demo.
    private static final ContinuousDetection PRECISE = ContinuousDetection.continuous(1e-4f, 1e-4f);
    // CCD stops a projectile on the first frame, but a soft contact (30 Hz at one 1/60 substep) leaves a few percent of the
    // approach speed for the next frame. A one sided, zero thickness mesh wall loses the contact once the center crosses
    // it, so the mesh wall projectiles fly slower (2 units per frame, still far past the wall in one discrete step).

    private static float fireAtWall(IShape projectileShape, BodyInertia inertia, ContinuousDetection continuity, boolean meshWall) {
        Simulation simulation = TestCallbacks.create(8, 1, new Vector3());
        TypedIndex wall;
        if (meshWall) {
            // Two triangles in the plane x = 5 whose fronts (cross(c - a, b - a)) face -x, toward the projectile.
            Triangle[] triangles = {
                    new Triangle(new Vector3(5, -5, -5), new Vector3(5, 5, -5), new Vector3(5, 5, 5)),
                    new Triangle(new Vector3(5, -5, -5), new Vector3(5, 5, 5), new Vector3(5, -5, 5))};
            wall = simulation.shapes.add(new Mesh(triangles, new Vector3(1, 1, 1)));
            simulation.statics.add(new StaticDescription(new Vector3(), wall));
        } else {
            wall = simulation.shapes.add(new Box(0.1f, 10, 10));
            simulation.statics.add(new StaticDescription(new Vector3(5, 0, 0), wall));
        }
        TypedIndex shape = simulation.shapes.add(projectileShape);
        // 300 units/s moves 5 units per frame: the projectile would cross the wall between two frames.
        float speed = meshWall ? 120 : 300;
        BodyHandle projectile = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(0, 0, 0)), new BodyVelocity(new Vector3(speed, 0, 0)),
                inertia, new CollidableDescription(shape, 0.01f, continuity), new BodyActivityDescription(0.01f)));
        float maximumX = -Float.MAX_VALUE;
        for (int i = 0; i < 30; ++i) {
            simulation.timestep(1 / 60f);
            maximumX = Math.max(maximumX, simulation.bodies.getBodyReference(projectile).getPose().position.x);
        }
        return maximumX;
    }

    @Test
    void continuousProjectilesDoNotTunnelThroughThinWalls() {
        Sphere sphere = new Sphere(0.25f);
        Box box = new Box(0.5f, 0.5f, 0.5f);
        for (boolean meshWall : new boolean[]{false, true}) {
            String wall = meshWall ? "mesh wall" : "box wall";
            assertTrue(fireAtWall(sphere, sphere.computeInertia(1), ContinuousDetection.DISCRETE, meshWall) > 6, "discrete sphere tunnels through the " + wall);
            assertTrue(fireAtWall(sphere, sphere.computeInertia(1), PRECISE, meshWall) < 5, "continuous sphere stops at the " + wall);
            assertTrue(fireAtWall(box, box.computeInertia(1), ContinuousDetection.DISCRETE, meshWall) > 6, "discrete box tunnels through the " + wall);
            assertTrue(fireAtWall(box, box.computeInertia(1), PRECISE, meshWall) < 5, "continuous box stops at the " + wall);
        }
    }

    @Test
    void continuousCompoundDoesNotTunnelThroughAThinWall() {
        // Two spheres side by side reach the wall together. (Contacts are generated at the time of first impact, so a child
        // trailing the first by more than the speculative margin would get no contact and could cross a thin wall.)
        for (ContinuousDetection continuity : new ContinuousDetection[]{ContinuousDetection.DISCRETE, PRECISE}) {
            Simulation simulation = TestCallbacks.create(8, 1, new Vector3());
            simulation.statics.add(new StaticDescription(new Vector3(5, 0, 0), simulation.shapes.add(new Box(0.1f, 10, 10))));
            TypedIndex sphere = simulation.shapes.add(new Sphere(0.25f));
            Compound compound = new Compound(new CompoundChild[]{
                    new CompoundChild(new RigidPose(new Vector3(0, -0.5f, 0)), sphere),
                    new CompoundChild(new RigidPose(new Vector3(0, 0.5f, 0)), sphere)});
            BodyInertia inertia = new Sphere(0.75f).computeInertia(2);
            BodyHandle projectile = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3()), new BodyVelocity(new Vector3(300, 0, 0)),
                    inertia, new CollidableDescription(simulation.shapes.add(compound), 0.01f, continuity), new BodyActivityDescription(0.01f)));
            float maximumX = -Float.MAX_VALUE;
            for (int i = 0; i < 30; ++i) {
                simulation.timestep(1 / 60f);
                maximumX = Math.max(maximumX, simulation.bodies.getBodyReference(projectile).getPose().position.x);
            }
            if (continuity == ContinuousDetection.DISCRETE)
                assertTrue(maximumX > 6, "discrete compound tunnels: " + maximumX);
            else
                assertTrue(maximumX < 5, "continuous compound stops at the wall: " + maximumX);
        }
    }
}
