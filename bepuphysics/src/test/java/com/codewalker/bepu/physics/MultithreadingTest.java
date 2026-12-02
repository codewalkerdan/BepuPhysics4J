package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.threading.ThreadDispatcher;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Multithreaded timesteps must give exactly the single threaded results: the same scene is stepped both ways in
 * lockstep and every body's pose and velocity is compared bitwise after each step.
 */
class MultithreadingTest {
    private static final float DT = 1 / 60f;

    /**
     * Builds a scene that exercises every multithreaded path: piles, compounds, a mesh, dynamic meshes (shared child
     * tests), joints, sleeping, CCD and kinematics. With 400+ bodies the overlap search is split into jobs too.
     */
    private static Simulation createScene(int substeps, boolean kinematicVelocities) {
        TestCallbacks.PoseIntegrator integrator = new TestCallbacks.PoseIntegrator(new Vector3(0, -10, 0));
        integrator.kinematicVelocities = kinematicVelocities;
        Simulation simulation = Simulation.create(new TestCallbacks.NarrowPhase(), integrator, new SolveDescription(4, substeps));
        simulation.statics.add(new StaticDescription(new Vector3(0, 0, 0), simulation.shapes.add(
                new Mesh(TestMeshes.grid(24, 2, (x, z) -> 0.6f * (float) (Math.sin(0.4f * x) * Math.cos(0.3f * z))), new Vector3(1, 1, 1)))));
        simulation.statics.add(new StaticDescription(new Vector3(0, 3, -22), simulation.shapes.add(new Box(40, 6, 1))));
        IConvexShape[] shapes = {new Sphere(0.4f), new Box(0.8f, 0.6f, 0.7f), new Capsule(0.3f, 0.6f), new Cylinder(0.35f, 0.7f)};
        TypedIndex[] shapeIndices = new TypedIndex[shapes.length];
        for (int i = 0; i < shapes.length; ++i)
            shapeIndices[i] = simulation.shapes.add(shapes[i]);
        // A pile of mixed convexes.
        int n = 0;
        for (int y = 0; y < 5; ++y)
            for (int x = 0; x < 8; ++x)
                for (int z = 0; z < 8; ++z, ++n) {
                    IConvexShape shape = shapes[n % shapes.length];
                    simulation.bodies.add(BodyDescription.createDynamic(
                            new RigidPose(new Vector3(-8 + x * 1.1f, 2 + y * 1.1f, -8 + z * 1.1f), Quaternion.createFromAxisAngle(new Vector3(0.3f, 1, 0.2f).normalize(), n * 0.7f)),
                            shape.computeInertia(1), new CollidableDescription(shapeIndices[n % shapes.length]), new BodyActivityDescription(0.01f)));
                }
        // Compounds.
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        builder.add(new Sphere(0.4f), new RigidPose(new Vector3(-0.8f, 0, 0)), 1);
        builder.add(new Box(0.5f, 0.5f, 1.2f), new RigidPose(new Vector3(0.8f, 0, 0)), 1);
        CompoundBuilder.Result compound = builder.buildDynamicCompound();
        TypedIndex compoundShape = simulation.shapes.add(new Compound(compound.children));
        for (int i = 0; i < 12; ++i)
            simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(4 + (i % 4) * 2.5f, 3 + (i / 4) * 1.5f, 4)),
                    compound.inertia, new CollidableDescription(compoundShape), new BodyActivityDescription(0.01f)));
        // Chains hanging from kinematic anchors that move.
        TypedIndex link = simulation.shapes.add(new Box(0.3f, 0.3f, 0.3f));
        for (int c = 0; c < 6; ++c) {
            BodyHandle previous = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(new Vector3(-10 + c * 4, 12, 8)),
                    new BodyVelocity(new Vector3(0.5f, 0, 0), new Vector3()), new CollidableDescription(link), new BodyActivityDescription(-1)));
            for (int i = 1; i <= 10; ++i) {
                BodyHandle body = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(-10 + c * 4, 12 - i * 0.5f, 8)),
                        new Box(0.3f, 0.3f, 0.3f).computeInertia(0.5f), new CollidableDescription(link), new BodyActivityDescription(0.01f)));
                simulation.solver.add(previous, body, new BallSocket(new Vector3(0, -0.25f, 0), new Vector3(0, 0.25f, 0), new SpringSettings(30, 1)));
                previous = body;
            }
        }
        // Dynamic closed meshes landing on the mesh: mesh-mesh pairs have many child tests, so workers share them.
        for (int i = 0; i < 4; ++i) {
            Mesh crate = new Mesh(TestMeshes.box(0.8f, 0.5f, 0.6f, new Vector3()), new Vector3(1, 1, 1));
            simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(-6 + i * 4, 5, -4),
                            Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), 0.3f * i)), crate.computeClosedInertia(2),
                    new CollidableDescription(simulation.shapes.add(crate)), new BodyActivityDescription(0.01f)));
        }
        return simulation;
    }

    /** Fast continuous spheres fired into the wall (and through the pile) partway through. */
    private static void shoot(Simulation simulation, int index) {
        TypedIndex bullet = simulation.shapes.add(new Sphere(0.15f));
        simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(-6 + index * 3, 3, 10)),
                new BodyVelocity(new Vector3(0, -0.5f, -120), new Vector3()), new Sphere(0.15f).computeInertia(0.2f),
                new CollidableDescription(bullet, ContinuousDetection.continuous()), new BodyActivityDescription(0.01f)));
    }

    private static List<float[]> state(Simulation simulation) {
        List<float[]> state = new ArrayList<>();
        for (BodySet set : simulation.bodies.sets) {
            if (set == null)
                continue;
            for (int i = 0; i < set.count; ++i) {
                RigidPose p = set.poses[i];
                BodyVelocity v = set.velocities[i];
                state.add(new float[]{p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w,
                        v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z});
            }
        }
        return state;
    }

    private static void assertSameState(Simulation expected, Simulation actual, int frame) {
        List<float[]> a = state(expected), b = state(actual);
        assertEquals(a.size(), b.size(), "body count at frame " + frame);
        for (int i = 0; i < a.size(); ++i)
            for (int j = 0; j < a.get(i).length; ++j)
                assertEquals(Float.floatToRawIntBits(a.get(i)[j]), Float.floatToRawIntBits(b.get(i)[j]),
                        () -> "frame " + frame + ": body state differs");
        assertEquals(expected.solver.countConstraints(), actual.solver.countConstraints(), "constraints at frame " + frame);
    }

    private static void runLockstep(int threads, int substeps, int frames, boolean expectSleep) {
        runLockstep(threads, substeps, frames, expectSleep, false);
    }

    private static void runLockstep(int threads, int substeps, int frames, boolean expectSleep, boolean kinematicVelocities) {
        Simulation single = createScene(substeps, kinematicVelocities), multi = createScene(substeps, kinematicVelocities);
        int sleptMax = 0;
        try (ThreadDispatcher dispatcher = new ThreadDispatcher(threads)) {
            for (int frame = 0; frame < frames; ++frame) {
                if (frame % 60 == 30) {
                    shoot(single, frame / 60);
                    shoot(multi, frame / 60);
                }
                single.timestep(DT);
                multi.timestep(DT, dispatcher);
                assertSameState(single, multi, frame);
                int sleeping = 0;
                for (int s = 1; s < single.bodies.sets.length; ++s)
                    if (single.bodies.sets[s] != null)
                        sleeping += single.bodies.sets[s].count;
                sleptMax = Math.max(sleptMax, sleeping);
            }
        }
        if (expectSleep)
            assertTrue(sleptMax > 0, "some bodies should fall asleep so sleeping and waking are exercised");
    }

    @Test
    void multithreadedStepsMatchSingleThreaded() {
        runLockstep(4, 1, 400, true);
    }

    @Test
    void multithreadedSubstepsMatchSingleThreaded() {
        runLockstep(7, 3, 200, false);
    }

    /** Integrating kinematic velocities moves the kinematic prepass into a stage of its own (its velocities change). */
    @Test
    void multithreadedSubstepsWithKinematicVelocitiesMatchSingleThreaded() {
        runLockstep(5, 4, 150, false, true);
    }
}
