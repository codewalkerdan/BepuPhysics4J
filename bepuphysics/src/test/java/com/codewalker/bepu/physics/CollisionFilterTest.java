package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

import static org.junit.jupiter.api.Assertions.*;

/** {@link CollidableProperty} and its main use: per-body collision filtering in the narrow phase callbacks. */
class CollisionFilterTest {
    private static Simulation create(TestCallbacks.NarrowPhase callbacks, Vector3 gravity) {
        return Simulation.create(callbacks, new TestCallbacks.PoseIntegrator(gravity), new SolveDescription(8, 1));
    }

    private static BodyHandle addBox(Simulation simulation, float x, float y, float z) {
        return simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(x, y, z)), 1, simulation.shapes, new Box(1, 1, 1)));
    }

    @Test
    void propertyStoresBodyAndStaticValuesSeparately() {
        Simulation simulation = create(new TestCallbacks.NarrowPhase(), new Vector3());
        CollidableProperty<String> property = new CollidableProperty<>();
        property.initialize(simulation);
        assertThrows(IllegalStateException.class, () -> property.initialize(simulation));
        TypedIndex shape = simulation.shapes.add(new Box(1, 1, 1));
        StaticHandle ground = simulation.statics.add(new StaticDescription(new Vector3(0, -10, 0), shape));
        BodyHandle body = addBox(simulation, 0, 0, 0);
        // Body and static handle spaces overlap: both are handle 0 here, yet hold separate values.
        assertEquals(ground.value(), body.value());
        assertNull(property.get(body));
        property.set(body, "body");
        property.set(CollidableReference.ofStatic(ground), "ground");
        assertEquals("body", property.get(body));
        assertEquals("ground", property.get(ground));
        assertEquals("body", property.get(CollidableReference.ofBody(CollidableMobility.DYNAMIC, body)));
        assertEquals("ground", property.get(CollidableReference.ofStatic(ground)));

        // Storage grows past the simulation's initial handle capacity and keeps earlier values.
        List<BodyHandle> handles = new ArrayList<>();
        for (int i = 0; i < 3000; ++i) {
            BodyHandle handle = addBox(simulation, i * 2, 50, 0);
            handles.add(handle);
            property.set(handle, "b" + handle.value());
        }
        for (BodyHandle handle : handles)
            assertEquals("b" + handle.value(), property.get(handle));
        assertEquals("body", property.get(body));

        // Removed bodies keep their slot until overwritten, as in bepu.
        simulation.bodies.remove(handles.get(10));
        BodyHandle reused = addBox(simulation, 0, 100, 0);
        assertEquals(handles.get(10), reused);
        assertEquals("b" + reused.value(), property.get(reused));

        property.compactBodies();
        for (int i = 0; i < handles.size(); ++i)
            assertEquals("b" + handles.get(i).value(), property.get(handles.get(i)));
    }

    /**
     * Two overlapping boxes joined by a ball socket in the same group generate no contacts, so the joint holds them
     * still; a third body in another group still collides with them. Without the filter the boxes push on each other.
     */
    @Test
    void groupFilterSkipsJointedPairs() {
        for (boolean filtered : new boolean[]{true, false}) {
            TestCallbacks.NarrowPhase callbacks = new TestCallbacks.NarrowPhase();
            CollidableProperty<Integer> groups = new CollidableProperty<>();
            if (filtered)
                callbacks.pairFilter = (a, b) -> b.mobility() == CollidableMobility.STATIC
                        || groups.get(a) == null || !Objects.equals(groups.get(a), groups.get(b));
            Simulation simulation = create(callbacks, new Vector3());
            groups.initialize(simulation);
            BodyHandle a = addBox(simulation, 0, 0, 0);
            BodyHandle b = addBox(simulation, 0.6f, 0, 0);
            groups.set(a, 1);
            groups.set(b, 1);
            simulation.solver.add(a, b, new BallSocket(new Vector3(0.3f, 0, 0), new Vector3(-0.3f, 0, 0), new SpringSettings(30, 1)));
            for (int i = 0; i < 60; ++i)
                simulation.timestep(1 / 60f);
            if (filtered) {
                assertEquals(0, simulation.narrowPhase.pairCache.count(), "same group pair should be skipped");
                assertEquals(0, simulation.bodies.getBodyReference(a).getPose().position.length(), 1e-4f);
                assertEquals(0.6f, simulation.bodies.getBodyReference(b).getPose().position.x, 1e-4f);
            } else {
                assertEquals(1, simulation.narrowPhase.pairCache.count(), "unfiltered overlapping pair should have a contact constraint");
            }

            // A body in another group touching box a (and clear of box b) still gets a contact.
            BodyHandle sphere = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(-0.95f, 0, 0)), 1, simulation.shapes, new Sphere(0.5f)));
            groups.set(sphere, 2);
            simulation.timestep(1 / 60f);
            assertEquals(filtered ? 1 : 2, simulation.narrowPhase.pairCache.count());
            for (int i = 0; i < 30; ++i)
                simulation.timestep(1 / 60f);
            assertTrue(simulation.bodies.getBodyReference(sphere).getPose().position.x < -0.99f, "the sphere should be pushed out of box a");
        }
    }
}
