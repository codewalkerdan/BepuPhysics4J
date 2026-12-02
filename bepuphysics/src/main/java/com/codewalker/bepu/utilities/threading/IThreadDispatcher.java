package com.codewalker.bepu.utilities.threading;

import java.util.function.IntConsumer;

/**
 * Runs a worker function on several threads and waits for all of them. Port of BepuUtilities.IThreadDispatcher; pass
 * one to {@code Simulation.timestep(dt, dispatcher)} to run the simulation's stages on multiple threads.
 */
public interface IThreadDispatcher {
    /** Number of workers available, including the calling thread. */
    int threadCount();

    /**
     * Calls {@code workerBody.accept(workerIndex)} for worker indices {@code 0 .. min(threadCount, maximumWorkerCount) - 1},
     * each on its own thread (worker 0 may be the calling thread), and returns once all have finished. An exception
     * thrown by a worker is rethrown on the calling thread after all workers finish.
     */
    void dispatchWorkers(IntConsumer workerBody, int maximumWorkerCount);

    default void dispatchWorkers(IntConsumer workerBody) {
        dispatchWorkers(workerBody, Integer.MAX_VALUE);
    }
}
