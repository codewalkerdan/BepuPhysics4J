package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

/** Defines the order of stages in a simulation timestep. Port of BepuPhysics.ITimestepper. */
public interface ITimestepper {
    /** Runs the stages of one timestep; {@code dispatcher} may be null for a single threaded step. */
    void timestep(Simulation simulation, float dt, IThreadDispatcher dispatcher);
}
