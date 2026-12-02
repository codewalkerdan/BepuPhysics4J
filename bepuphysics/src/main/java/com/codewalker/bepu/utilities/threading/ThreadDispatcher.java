package com.codewalker.bepu.utilities.threading;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicIntegerArray;
import java.util.concurrent.locks.LockSupport;
import java.util.function.IntConsumer;

/**
 * A simple {@link IThreadDispatcher} with a fixed set of daemon worker threads. Port of BepuUtilities.ThreadDispatcher.
 * The calling thread is worker 0. After finishing a dispatch, workers spin for a short time (so the back to back
 * dispatches of a timestep start quickly) and then park until the next dispatch. Dispatches must not overlap: use one
 * dispatcher per thread that dispatches. Close it to stop the worker threads.
 */
public final class ThreadDispatcher implements IThreadDispatcher, AutoCloseable {
    private final int threadCount;
    private final Thread[] threads;
    private final long spinNanos;
    private final AtomicIntegerArray parked;
    private volatile Job job = new Job(0, null, 0);
    private volatile boolean closed;

    /** One dispatch, published as a whole so a worker never mixes the fields of two dispatches. */
    private static final class Job {
        final int generation;
        final IntConsumer workerBody;
        final int workerCount;
        final AtomicInteger remaining;
        volatile Throwable failure;

        Job(int generation, IntConsumer workerBody, int workerCount) {
            this.generation = generation;
            this.workerBody = workerBody;
            this.workerCount = workerCount;
            remaining = new AtomicInteger(Math.max(0, workerCount - 1));
        }
    }

    /**
     * @param threadCount number of workers, including the calling thread. More isn't always faster: small simulations
     *                    can't keep many workers busy, and on SMT or multi die processors the extra workers compete
     *                    with the busy ones. Measure; the physical core count or less is a good start.
     */
    public ThreadDispatcher(int threadCount) {
        this(threadCount, 200_000);
    }

    /**
     * @param threadCount number of workers, including the calling thread
     * @param spinNanos   how long idle workers spin before parking
     */
    public ThreadDispatcher(int threadCount, long spinNanos) {
        if (threadCount < 1)
            throw new IllegalArgumentException("Thread count must be at least 1.");
        this.threadCount = threadCount;
        this.spinNanos = spinNanos;
        parked = new AtomicIntegerArray(threadCount);
        threads = new Thread[threadCount];
        for (int i = 1; i < threadCount; ++i) {
            int workerIndex = i;
            Thread thread = new Thread(() -> workerLoop(workerIndex), "bepu-worker-" + i);
            thread.setDaemon(true);
            threads[i] = thread;
            thread.start();
        }
    }

    @Override
    public int threadCount() {
        return threadCount;
    }

    private void workerLoop(int workerIndex) {
        int seenGeneration = 0;
        while (true) {
            long idleStart = System.nanoTime();
            Job current;
            while ((current = job).generation == seenGeneration) {
                if (closed)
                    return;
                if (System.nanoTime() - idleStart < spinNanos) {
                    Thread.onSpinWait();
                } else {
                    // Announce the park, then recheck: a dispatcher that published before seeing the flag is caught by
                    // the recheck, and one that publishes afterwards unparks this thread.
                    parked.set(workerIndex, 1);
                    if (job.generation == seenGeneration && !closed)
                        LockSupport.park(this);
                    parked.set(workerIndex, 0);
                }
            }
            // A worker that slept through a dispatch it wasn't part of just moves on to the latest one; a dispatch that
            // needs this worker can't complete (and be replaced) without it.
            seenGeneration = current.generation;
            if (workerIndex < current.workerCount) {
                try {
                    current.workerBody.accept(workerIndex);
                } catch (Throwable t) {
                    current.failure = t;
                } finally {
                    current.remaining.decrementAndGet();
                }
            }
        }
    }

    @Override
    public void dispatchWorkers(IntConsumer workerBody, int maximumWorkerCount) {
        if (closed)
            throw new IllegalStateException("The dispatcher is closed.");
        int workerCount = Math.max(1, Math.min(threadCount, maximumWorkerCount));
        if (workerCount == 1) {
            workerBody.accept(0);
            return;
        }
        Job dispatch = new Job(job.generation + 1, workerBody, workerCount);
        job = dispatch;
        for (int i = 1; i < workerCount; ++i)
            if (parked.get(i) != 0)
                LockSupport.unpark(threads[i]);
        Throwable failure = null;
        try {
            workerBody.accept(0);
        } catch (Throwable t) {
            failure = t;
        }
        while (dispatch.remaining.get() != 0)
            Thread.onSpinWait();
        if (failure == null)
            failure = dispatch.failure;
        if (failure instanceof RuntimeException e)
            throw e;
        if (failure instanceof Error e)
            throw e;
        if (failure != null)
            throw new RuntimeException(failure);
    }

    @Override
    public void close() {
        closed = true;
        for (int i = 1; i < threadCount; ++i)
            LockSupport.unpark(threads[i]);
    }
}
