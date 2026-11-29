package com.codewalker.bepu.physics;

/**
 * Port of BepuPhysics.DefaultTimestepper: sleep, predict bounding boxes, collision detection, solve (with integration),
 * incremental data structure optimization.
 */
public final class DefaultTimestepper implements ITimestepper {
    /** Optional hook invoked after collision detection and before solving. */
    public Runnable collisionsDetected;
    /** Optional hook invoked after the solver and integration. */
    public Runnable constraintsSolved;

    @Override
    public void timestep(Simulation simulation, float dt) {
        simulation.sleep(dt);
        simulation.predictBoundingBoxes(dt);
        simulation.collisionDetection(dt);
        if (collisionsDetected != null)
            collisionsDetected.run();
        simulation.solve(dt);
        if (constraintsSolved != null)
            constraintsSolved.run();
        simulation.incrementallyOptimizeDataStructures();
    }
}
