package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

/**
 * Port of BepuPhysics.DefaultTimestepper: sleep, predict bounding boxes, collision detection, solve (with integration),
 * incremental data structure optimization.
 */
public final class DefaultTimestepper implements ITimestepper {
    /** Optional hook invoked after sleeping and bounding box prediction, before collision detection. */
    public Runnable beforeCollisionDetection;
    /** Optional hook invoked after collision detection and before solving. */
    public Runnable collisionsDetected;
    /** Optional hook invoked after the solver and integration. */
    public Runnable constraintsSolved;

    @Override
    public void timestep(Simulation simulation, float dt, IThreadDispatcher dispatcher) {
        simulation.sleep(dt);
        simulation.predictBoundingBoxes(dt, dispatcher);
        if (beforeCollisionDetection != null)
            beforeCollisionDetection.run();
        simulation.collisionDetection(dt, dispatcher);
        if (collisionsDetected != null)
            collisionsDetected.run();
        simulation.solve(dt, dispatcher);
        if (constraintsSolved != null)
            constraintsSolved.run();
        simulation.incrementallyOptimizeDataStructures();
    }
}
