package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class SleepingTest {
    private static StaticHandle addGround(Simulation simulation) {
        TypedIndex ground = simulation.shapes.add(new Box(200, 1, 200));
        return simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), ground));
    }

    private static BodyHandle addBox(Simulation simulation, float x, float y, float z) {
        return simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(x, y, z)), 1, simulation.shapes, new Box(1, 1, 1)));
    }

    private static void step(Simulation simulation, int count) {
        for (int i = 0; i < count; ++i) {
            simulation.timestep(1 / 60f);
            assertConsistent(simulation);
        }
    }

    /** Steps until the body sleeps; fails if it does not within the frame budget. */
    private static void stepUntilAsleep(Simulation simulation, BodyHandle handle, int maximumFrames) {
        for (int i = 0; i < maximumFrames; ++i) {
            if (!simulation.bodies.isAwake(handle))
                return;
            simulation.timestep(1 / 60f);
            assertConsistent(simulation);
        }
        fail("body " + handle + " did not fall asleep within " + maximumFrames + " frames");
    }

    /** Checks the mapping between handles, sets, broad phase leaves and constraints. */
    private static void assertConsistent(Simulation simulation) {
        Bodies bodies = simulation.bodies;
        int bodyLeaves = 0;
        for (int setIndex = 0; setIndex < bodies.sets.length; ++setIndex) {
            BodySet set = bodies.sets[setIndex];
            if (set == null)
                continue;
            for (int i = 0; i < set.count; ++i) {
                int handle = set.indexToHandle[i];
                assertEquals(setIndex, bodies.handleToSetIndex[handle], "set of body " + handle);
                assertEquals(i, bodies.handleToIndex[handle], "index of body " + handle);
                Collidable collidable = set.collidables[i];
                if (collidable.shape.exists()) {
                    ++bodyLeaves;
                    int[] leaves = setIndex == 0 ? simulation.broadPhase.activeLeaves : simulation.broadPhase.staticLeaves;
                    int packed = leaves[collidable.broadPhaseIndex];
                    assertNotEquals(CollidableMobility.STATIC, CollidableReference.mobilityOf(packed));
                    assertEquals(handle, CollidableReference.rawHandleOf(packed), "leaf of body " + handle);
                }
                for (int k = 0; k < set.constraints[i].count; k += 2) {
                    int constraint = set.constraints[i].span[k];
                    assertEquals(setIndex, simulation.solver.getConstraintSetIndex(constraint), "constraint set of body " + handle);
                }
            }
        }
        Statics statics = simulation.statics;
        for (int i = 0; i < statics.count; ++i) {
            int packed = simulation.broadPhase.staticLeaves[statics.broadPhaseIndices[i]];
            assertEquals(CollidableMobility.STATIC, CollidableReference.mobilityOf(packed));
            assertEquals(statics.indexToHandle[i], CollidableReference.rawHandleOf(packed));
        }
        assertEquals(bodyLeaves + statics.count, simulation.broadPhase.activeTree.leafCount + simulation.broadPhase.staticTree.leafCount);
        simulation.broadPhase.activeTree.validate();
        simulation.broadPhase.staticTree.validate();
    }

    @Test
    void restingBoxFallsAsleep() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle box = addBox(simulation, 0, 0.6f, 0);
        stepUntilAsleep(simulation, box, 600);
        BodyReference body = simulation.bodies.getBodyReference(box);
        assertFalse(body.isAwake());
        assertEquals(0, simulation.bodies.getActiveSet().count);
        assertEquals(1, simulation.bodies.getSleepingCount());
        assertEquals(0, simulation.solver.countConstraints(), "contact constraint should sleep with the box");
        assertEquals(1, simulation.solver.getSleepingConstraintCount(simulation.bodies.handleToSetIndex[box.value()]));
        assertEquals(0, simulation.narrowPhase.pairCache.count());
        assertEquals(1, simulation.narrowPhase.getSleepingPairCount());
        assertEquals(0, simulation.broadPhase.activeTree.leafCount);
        assertEquals(2, simulation.broadPhase.staticTree.leafCount);
        // Sleeping bodies do not move.
        float y = body.getPose().position.y;
        step(simulation, 120);
        assertFalse(body.isAwake());
        assertEquals(y, body.getPose().position.y);
        assertEquals(0.5f, y, 0.02f);
    }

    @Test
    void wakingRestoresContactAndBoxStaysPut() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle box = addBox(simulation, 0, 0.6f, 0);
        stepUntilAsleep(simulation, box, 600);
        BodyReference body = simulation.bodies.getBodyReference(box);
        Vector3 sleptAt = new Vector3().set(body.getPose().position);
        body.setAwake(true);
        assertTrue(body.isAwake());
        assertEquals(1, simulation.solver.countConstraints());
        assertEquals(1, simulation.narrowPhase.pairCache.count());
        assertEquals(0, simulation.narrowPhase.getSleepingPairCount());
        assertEquals(1, simulation.broadPhase.activeTree.leafCount);
        assertConsistent(simulation);
        step(simulation, 10);
        assertTrue(body.isAwake());
        assertEquals(sleptAt.y, body.getPose().position.y, 0.01f);
        assertTrue(body.getVelocity().linear.length() < 0.05f);
        // It goes back to sleep.
        stepUntilAsleep(simulation, box, 600);
    }

    @Test
    void stackSleepsAsOneIslandAndSurvivesWake() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        List<BodyHandle> stack = new ArrayList<>();
        for (int i = 0; i < 5; ++i)
            stack.add(addBox(simulation, 0, 0.5f + i * 1.01f, 0));
        stepUntilAsleep(simulation, stack.get(0), 900);
        int set = simulation.bodies.handleToSetIndex[stack.get(0).value()];
        for (BodyHandle h : stack)
            assertEquals(set, simulation.bodies.handleToSetIndex[h.value()], "the whole stack is one island");
        assertEquals(5, simulation.solver.getSleepingConstraintCount(set));
        float[] heights = new float[5];
        for (int i = 0; i < 5; ++i)
            heights[i] = simulation.bodies.getBodyReference(stack.get(i)).getPose().position.y;
        // Waking any member wakes the island.
        simulation.bodies.getBodyReference(stack.get(4)).setAwake(true);
        for (BodyHandle h : stack)
            assertTrue(simulation.bodies.isAwake(h));
        step(simulation, 60);
        for (int i = 0; i < 5; ++i)
            assertEquals(heights[i], simulation.bodies.getBodyReference(stack.get(i)).getPose().position.y, 0.02f, "box " + i);
    }

    @Test
    void droppedBodyWakesSleepingBody() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle box = addBox(simulation, 0, 0.6f, 0);
        stepUntilAsleep(simulation, box, 600);
        BodyHandle ball = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0.2f, 3, 0)), 1, simulation.shapes, new Sphere(0.5f)));
        boolean woke = false;
        for (int i = 0; i < 120 && !woke; ++i) {
            step(simulation, 1);
            woke = simulation.bodies.isAwake(box);
        }
        assertTrue(woke, "the falling ball should wake the box");
        // The contact between them exists in the same frame the box woke (deferred pair retested after waking).
        assertEquals(2, simulation.solver.countConstraints());
        BodyReference ballBody = simulation.bodies.getBodyReference(ball);
        assertTrue(ballBody.getPose().position.y > 1.2f, "ball must not tunnel into the box: " + ballBody.getPose().position);
        step(simulation, 240);
        assertEquals(0.5f, simulation.bodies.getBodyReference(box).getPose().position.y, 0.05f);
    }

    @Test
    void removingSleepingBodyWakesIslandAndCleansUp() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle bottom = addBox(simulation, 0, 0.5f, 0);
        BodyHandle top = addBox(simulation, 0, 1.51f, 0);
        stepUntilAsleep(simulation, bottom, 900);
        simulation.bodies.remove(bottom);
        assertFalse(simulation.bodies.bodyExists(bottom));
        assertTrue(simulation.bodies.isAwake(top));
        assertEquals(0, simulation.bodies.getSleepingCount());
        assertEquals(0, simulation.narrowPhase.getSleepingPairCount());
        assertConsistent(simulation);
        // The top box falls onto the ground.
        step(simulation, 180);
        assertEquals(0.5f, simulation.bodies.getBodyReference(top).getPose().position.y, 0.05f);
    }

    @Test
    void removingStaticWakesBodiesRestingOnIt() {
        Simulation simulation = TestCallbacks.create(8, 1);
        StaticHandle ground = addGround(simulation);
        BodyHandle box = addBox(simulation, 0, 0.6f, 0);
        stepUntilAsleep(simulation, box, 600);
        simulation.statics.remove(ground);
        assertTrue(simulation.bodies.isAwake(box));
        assertConsistent(simulation);
        step(simulation, 60);
        assertTrue(simulation.bodies.getBodyReference(box).getPose().position.y < -1, "box should fall once the ground is gone");
    }

    @Test
    void addingStaticWakesOverlappingSleepingBodies() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle box = addBox(simulation, 0, 0.6f, 0);
        BodyHandle farBox = addBox(simulation, 50, 0.6f, 0);
        stepUntilAsleep(simulation, box, 600);
        stepUntilAsleep(simulation, farBox, 600);
        simulation.statics.add(new StaticDescription(new Vector3(0, 1.05f, 0), simulation.shapes.add(new Box(2, 0.2f, 2))));
        assertTrue(simulation.bodies.isAwake(box));
        assertFalse(simulation.bodies.isAwake(farBox));
        assertConsistent(simulation);
    }

    @Test
    void forcedSleepFreezesBodyAndWakePreservesVelocity() {
        Simulation simulation = TestCallbacks.create(8, 1);
        BodyHandle ball = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 50, 0)), 1, simulation.shapes, new Sphere(0.5f)));
        step(simulation, 30);
        BodyReference body = simulation.bodies.getBodyReference(ball);
        float y = body.getPose().position.y;
        float vy = body.getVelocity().linear.y;
        body.setAwake(false);
        assertFalse(body.isAwake());
        step(simulation, 30);
        assertEquals(y, body.getPose().position.y);
        body.setAwake(true);
        assertEquals(vy, body.getVelocity().linear.y);
        step(simulation, 1);
        assertTrue(body.getPose().position.y < y);
    }

    @Test
    void manySleepingIslandsWakeIndependently() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        List<BodyHandle> boxes = new ArrayList<>();
        for (int i = 0; i < 40; ++i)
            boxes.add(addBox(simulation, (i % 8) * 3, 0.6f, (i / 8) * 3));
        for (int frame = 0; frame < 2000 && simulation.bodies.getActiveSet().count > 0; ++frame)
            step(simulation, 1);
        assertEquals(0, simulation.bodies.getActiveSet().count, "all boxes should sleep eventually");
        // Separate boxes are separate islands.
        java.util.Set<Integer> sets = new java.util.HashSet<>();
        for (BodyHandle h : boxes)
            sets.add(simulation.bodies.handleToSetIndex[h.value()]);
        assertEquals(40, sets.size());
        simulation.bodies.getBodyReference(boxes.get(17)).setAwake(true);
        assertEquals(1, simulation.bodies.getActiveSet().count);
        assertConsistent(simulation);
        // Set indices are recycled.
        simulation.bodies.getBodyReference(boxes.get(17)).setAwake(false);
        assertEquals(0, simulation.bodies.getActiveSet().count);
        assertConsistent(simulation);
    }

    @Test
    void addingConstraintToSleepingBodyWakesIt() {
        Simulation simulation = TestCallbacks.create(8, 1);
        addGround(simulation);
        BodyHandle box = addBox(simulation, 0, 0.6f, 0);
        BodyHandle other = addBox(simulation, 0, 0.6f, 0.99f);
        stepUntilAsleep(simulation, box, 600);
        // Changing a sleeping body's description wakes it.
        simulation.bodies.applyDescription(other, BodyDescription.createConvexDynamic(new RigidPose(new Vector3(5, 0.6f, 0)), 1, simulation.shapes, new Box(1, 1, 1)));
        assertTrue(simulation.bodies.isAwake(other));
        assertConsistent(simulation);
    }

    @Test
    void becomingKinematicRemovesKinematicOnlyConstraints() {
        Simulation simulation = TestCallbacks.create(8, 1);
        BodyHandle base = simulation.bodies.add(BodyDescription.createConvexKinematic(new RigidPose(new Vector3(0, 0, 0)), simulation.shapes, new Box(1, 1, 1)));
        BodyHandle top = addBox(simulation, 0, 1.0f, 0);
        step(simulation, 10);
        assertEquals(1, simulation.solver.countConstraints());
        simulation.bodies.applyDescription(top, BodyDescription.createConvexKinematic(new RigidPose(new Vector3(0, 1.0f, 0)), simulation.shapes, new Box(1, 1, 1)));
        assertEquals(0, simulation.solver.countConstraints());
        assertTrue(simulation.bodies.getBodyReference(top).getConstraints().count == 0);
        assertTrue(simulation.bodies.getBodyReference(base).getConstraints().count == 0);
        step(simulation, 10);
        assertEquals(0, simulation.solver.countConstraints());
    }
}
