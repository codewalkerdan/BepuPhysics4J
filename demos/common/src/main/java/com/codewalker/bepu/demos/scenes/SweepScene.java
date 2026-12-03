package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.LineSink;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.ISweepHitHandler;
import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepFilter;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepResult;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTask;
import com.codewalker.bepu.physics.constraints.Helpers;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Sweep tests: every pair of shape types (spheres, capsules, boxes, triangles, cylinders, hulls, compounds, big compounds
 * and meshes) swept against each other while tumbling, drawn green when they hit (with the impact plane) and red when
 * they miss, plus 16 boxes swept through a pile of bodies with {@code Simulation.sweep}. Port of bepu's SweepDemo (each
 * sweep is drawn with 20 steps instead of 100).
 */
public final class SweepScene extends DemoScene {
    private static final int PAIR_STEPS = 20, SCENE_STEPS = 20, SCENE_SWEEP_COUNT = 16;

    /** One sweep and its last result. */
    private static final class PairSweep {
        final IShape a, b;
        final RigidPose poseA = new RigidPose(), poseB = new RigidPose();
        final BodyVelocity velocityA = new BodyVelocity(), velocityB = new BodyVelocity();
        final SweepResult result = new SweepResult();
        boolean intersected;

        PairSweep(IShape a, IShape b, Vector3 position) {
            this.a = a;
            this.b = b;
            poseA.position.set(position).add(-10, 0, 0);
            poseB.position.set(position).add(10, 0, 0);
            velocityA.linear.set(1, -1, 0);
            velocityA.angular.set(1, 0, 1);
            velocityB.linear.set(-1, -1, 0);
            velocityB.angular.set(0, 1, 0);
        }
    }

    private final List<PairSweep> pairSweeps = new ArrayList<>();
    private final Box sceneSweepShape = new Box(1, 2, 1.5f);
    private final RigidPose[] sceneSweepPoses = new RigidPose[SCENE_SWEEP_COUNT];
    private final BodyVelocity[] sceneSweepVelocities = new BodyVelocity[SCENE_SWEEP_COUNT];
    private final float[] sceneSweepTs = new float[SCENE_SWEEP_COUNT];
    private final Vector3[] sceneHitLocations = new Vector3[SCENE_SWEEP_COUNT], sceneHitNormals = new Vector3[SCENE_SWEEP_COUNT];
    private float animationT;

    @Override
    public String name() {
        return "Sweeps";
    }

    @Override
    public String controlsText() {
        return "every shape pair swept while tumbling (green: hit, red: miss), plus box sweeps through the scene";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 10, 40);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 10, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        IConvexShape[] bodyShapes = {new Box(2, 2, 2), new Capsule(1, 1), new Sphere(1.5f)};
        TypedIndex[] bodyShapeIndices = new TypedIndex[3];
        for (int i = 0; i < 3; ++i)
            bodyShapeIndices[i] = simulation.shapes.add(bodyShapes[i]);
        int width = 12, height = 3, length = 12;
        for (int i = 0; i < width; ++i) {
            for (int j = 0; j < height; ++j) {
                for (int k = 0; k < length; ++k) {
                    Vector3 location = new Vector3(5 * i - width * 2.5f, 5 * j + 2.5f, 5 * k - length * 2.5f);
                    simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(location), bodyShapes[j % 3].computeInertia(1),
                            new CollidableDescription(bodyShapeIndices[j % 3]), new BodyActivityDescription(0.1f)));
                }
            }
        }
        Random random = new Random(5);
        Vector3[] points = new Vector3[32];
        for (int i = 0; i < points.length; ++i)
            points[i] = new Vector3(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f);
        ConvexHull hull = new ConvexHull(points);
        int planeWidth = 64, planeHeight = 64;
        simulation.statics.add(new StaticDescription(new Vector3(-64, -10, -64), simulation.shapes.add(DemoMeshHelper.createDeformedPlane(planeWidth, planeHeight,
                (x, y) -> new Vector3(x, (float) (StrictMath.cos(x / 4f) * StrictMath.sin(y / 4f)), y), new Vector3(2, 3, 2)))));

        // The query shapes (built once; bepu rebuilds them every frame).
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        builder.addForKinematic(new Box(1, 0.5f, 0.75f), new RigidPose(new Vector3(-0.5f, 0, 0)), 1);
        builder.addForKinematic(new Sphere(0.5f), new RigidPose(new Vector3(0.5f, 0, 0)), 1);
        CompoundChild[] compoundChildren = builder.buildKinematicCompound().children;
        Compound compound = new Compound(compoundChildren);
        BigCompound bigCompound = new BigCompound(compoundChildren, simulation.shapes);
        Mesh mesh = DemoMeshHelper.createDeformedPlane(3, 3, (x, y) -> new Vector3(x - 1.5f, 0.1f * (float) (StrictMath.cos(x) * StrictMath.sin(y)), y - 1.5f),
                new Vector3(1, 2, 1));
        Vector3 a = new Vector3(0, 0, 0), b = new Vector3(2, 0, -1), c = new Vector3(-1, 0, 1.5f);
        Vector3 triangleCenter = new Vector3().add(a, b).add(c).scale(1 / 3f);
        Triangle triangle = new Triangle(a.sub(triangleCenter), b.sub(triangleCenter), c.sub(triangleCenter));

        IShape[][] columns = {
                {new Sphere(0.5f), new Sphere(0.25f), new Capsule(0.25f, 1), new Box(0.5f, 1, 1.5f), triangle, new Cylinder(0.25f, 1), hull, compound, bigCompound, mesh},
                {new Capsule(0.5f, 1), new Capsule(0.25f, 1.5f), new Box(0.5f, 1, 1.5f), triangle, new Cylinder(0.25f, 1.5f), hull, compound, bigCompound, mesh},
                {new Box(0.5f, 0.5f, 0.5f), new Box(0.5f, 1, 1.5f), triangle, new Cylinder(0.25f, 1.5f), hull, compound, bigCompound, mesh},
                {triangle, triangle, new Cylinder(0.5f, 1), hull, compound, bigCompound, mesh},
                {new Cylinder(0.5f, 1), new Cylinder(0.25f, 1.5f), hull, compound, bigCompound, mesh},
                {hull, hull, compound, bigCompound, mesh},
                {compound, compound, bigCompound, mesh},
                {bigCompound, bigCompound, mesh}};
        for (int column = 0; column < columns.length; ++column) {
            Vector3 position = new Vector3(-90 + 30 * column, 60, -75);
            for (int i = 1; i < columns[column].length; ++i) {
                pairSweeps.add(new PairSweep(columns[column][0], columns[column][i], position));
                position.y -= 5;
            }
        }
        for (int i = 0; i < SCENE_SWEEP_COUNT; ++i) {
            Quaternion rotation = Quaternion.createFromAxisAngle(Vector3.unitY(), i * 2 * (float) Math.PI / SCENE_SWEEP_COUNT);
            sceneSweepPoses[i] = new RigidPose(Quaternion.transform(new Vector3(-25, 15, 0), rotation, new Vector3()));
            sceneSweepVelocities[i] = new BodyVelocity();
            Quaternion.transform(new Vector3(7, -10, 0), rotation, sceneSweepVelocities[i].linear);
            sceneHitLocations[i] = new Vector3();
            sceneHitNormals[i] = new Vector3();
        }
    }

    /** Keeps the earliest hit of a simulation sweep. */
    private static final class SceneHitHandler implements ISweepHitHandler {
        final Vector3 hitLocation = new Vector3(), hitNormal = new Vector3();
        float t;

        @Override
        public void onHit(FloatRef maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable) {
            // Lowering maximumT stops the traversal from visiting anything farther; fine when only the first impact matters.
            if (t < maximumT.value)
                maximumT.value = t;
            if (t < this.t) {
                this.t = t;
                this.hitLocation.set(hitLocation);
                this.hitNormal.set(hitNormal);
            }
        }

        @Override
        public void onHitAtZeroT(FloatRef maximumT, CollidableReference collidable) {
            maximumT.value = 0;
            t = 0;
            hitLocation.set(0, 0, 0);
            hitNormal.set(0, 0, 0);
        }
    }

    private final SceneHitHandler sceneHitHandler = new SceneHitHandler();

    @Override
    public void update(Simulation simulation, float dt) {
        animationT = (animationT + dt) % 128;
        float pi = (float) Math.PI;
        Quaternion xRotation = Quaternion.createFromAxisAngle(Vector3.unitX(), 0.02f * animationT * pi);
        Quaternion yRotation = Quaternion.createFromAxisAngle(Vector3.unitY(), 0.04f * animationT * pi);
        Quaternion zRotation = Quaternion.createFromAxisAngle(Vector3.unitZ(), 0.06f * animationT * pi);
        Quaternion worldA = Quaternion.concatenate(xRotation, Quaternion.concatenate(yRotation, zRotation));
        Quaternion worldB = Quaternion.concatenate(yRotation, Quaternion.concatenate(zRotation, xRotation));
        Vector3 offsetB = new Vector3();
        for (PairSweep sweep : pairSweeps) {
            sweep.poseA.orientation.set(worldA);
            sweep.poseB.orientation.set(worldB);
            SweepTask task = simulation.narrowPhase.sweepTaskRegistry.getTask(sweep.a.typeId(), sweep.b.typeId());
            if (task == null) {
                sweep.intersected = false;
                continue;
            }
            sweep.intersected = task.sweep(sweep.a, sweep.poseA.orientation, sweep.velocityA, sweep.b, offsetB.sub(sweep.poseB.position, sweep.poseA.position),
                    sweep.poseB.orientation, sweep.velocityB, 50, 1e-2f, 1e-5f, 25, SweepFilter.ALLOW_ALL, simulation.shapes,
                    simulation.narrowPhase.sweepTaskRegistry, sweep.result);
            sweep.result.hitLocation.add(sweep.poseA.position);
        }
        for (int i = 0; i < SCENE_SWEEP_COUNT; ++i) {
            sceneHitHandler.t = Float.MAX_VALUE;
            simulation.sweep(sceneSweepShape, sceneSweepPoses[i], sceneSweepVelocities[i], 10, sceneHitHandler);
            sceneSweepTs[i] = sceneHitHandler.t;
            sceneHitLocations[i].set(sceneHitHandler.hitLocation);
            sceneHitNormals[i].set(sceneHitHandler.hitNormal);
        }
    }

    private static int pack(float r, float g, float b) {
        return (Math.round(Math.min(1, r) * 255) << 16) | (Math.round(Math.min(1, g) * 255) << 8) | Math.round(Math.min(1, b) * 255);
    }

    private final RigidPose stepPose = new RigidPose();

    /** Draws the shape at {@code steps} poses along its sweep up to t, brightening towards the end. */
    private void drawSweep(ShapeSink shapes, IShape shape, RigidPose pose, BodyVelocity velocity, int steps, float t, float r, float g, float b) {
        if (steps == 1) {
            shapes.shape(shape, pose, pack(r, g, b));
            return;
        }
        float inverse = 1f / (steps - 1);
        for (int i = steps - 1; i >= 0; --i) {
            float stepProgression = i * inverse;
            PoseIntegration.integrate(pose, velocity, stepProgression * t, stepPose);
            float scale = 0.2f + 0.8f * stepProgression;
            shapes.shape(shape, stepPose, pack(r * scale, g * scale, b * scale));
        }
    }

    @Override
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
        for (PairSweep sweep : pairSweeps) {
            float tintR = sweep.intersected ? 0.5f : 1, tintG = sweep.intersected ? 1 : 0.5f, tintB = 0.5f;
            // Bepu draws a single pose when the shapes already touch at t = 0; drawing them all keeps the cache slots stable.
            float visualizedT = sweep.intersected ? sweep.result.t1 : 50;
            drawSweep(shapes, sweep.a, sweep.poseA, sweep.velocityA, PAIR_STEPS, visualizedT, 0.75f * tintR, 0.75f * tintG, tintB);
            drawSweep(shapes, sweep.b, sweep.poseB, sweep.velocityB, PAIR_STEPS, visualizedT, 0.75f * tintR, tintG, tintB);
        }
        for (int i = 0; i < SCENE_SWEEP_COUNT; ++i) {
            boolean hit = sceneSweepTs[i] < Float.MAX_VALUE;
            drawSweep(shapes, sceneSweepShape, sceneSweepPoses[i], sceneSweepVelocities[i], SCENE_STEPS, hit ? sceneSweepTs[i] : 10,
                    hit ? 0.25f : 1, hit ? 1 : 0.25f, 0.25f);
        }
    }

    /** The normal itself tends to be hidden by the shapes, so draw two lines across the impact plane. */
    private static void drawImpact(LineSink lines, Vector3 hitLocation, Vector3 hitNormal) {
        Vector3 tangent1 = new Vector3(), tangent2 = new Vector3();
        Helpers.buildOrthonormalBasis(hitNormal, tangent1, tangent2);
        lines.line(hitLocation.copy().sub(tangent1), hitLocation.copy().add(tangent1), 0x00FF00);
        lines.line(hitLocation.copy().sub(tangent2), hitLocation.copy().add(tangent2), 0x00FF00);
    }

    @Override
    public void drawLines(Simulation simulation, LineSink lines) {
        for (PairSweep sweep : pairSweeps)
            if (sweep.intersected && sweep.result.t1 > 0)
                drawImpact(lines, sweep.result.hitLocation, sweep.result.hitNormal);
        for (int i = 0; i < SCENE_SWEEP_COUNT; ++i)
            if (sceneSweepTs[i] < Float.MAX_VALUE && sceneSweepTs[i] > 0)
                drawImpact(lines, sceneHitLocations[i], sceneHitNormals[i]);
    }
}
