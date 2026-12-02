package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.trees.OverlapJobs;
import com.codewalker.bepu.physics.trees.Tree;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

import java.util.Arrays;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Finds broad phase overlaps and dispatches them to the narrow phase. Port of CollidableOverlapFinder. With a
 * dispatcher, the active tree's self test and its test against the static tree are split into jobs
 * ({@link OverlapJobs}) that run in parallel; their results are concatenated in job order, which is the sequential
 * traversal's order, and handed to {@link NarrowPhase#handleOverlaps}.
 */
public final class CollidableOverlapFinder {
    /** Below this many active leaves the traversal stays on the calling thread. */
    private static final int MINIMUM_PARALLEL_LEAF_COUNT = 256;

    private final NarrowPhase narrowPhase;
    private final BroadPhase broadPhase;
    private long[] overlaps = new long[256];
    private int overlapCount;

    private final OverlapJobs jobs = new OverlapJobs();
    private int[] jobWorker = new int[64], jobStart = new int[64], jobEnd = new int[64];
    private Collector[] collectors = new Collector[0];

    /** Gathers one worker's overlaps as packed collidable pairs. */
    private final class Collector implements Tree.OverlapHandler {
        long[] buffer = new long[256];
        int count;
        boolean intertree;

        @Override
        public void handle(int indexA, int indexB) {
            int packedA = broadPhase.activeLeaves[indexA];
            int packedB = intertree ? broadPhase.staticLeaves[indexB] : broadPhase.activeLeaves[indexB];
            if (count == buffer.length)
                buffer = Arrays.copyOf(buffer, count * 2);
            buffer[count++] = CollidablePair.pack(packedA, packedB);
        }
    }

    public CollidableOverlapFinder(NarrowPhase narrowPhase, BroadPhase broadPhase) {
        this.narrowPhase = narrowPhase;
        this.broadPhase = broadPhase;
    }

    public void dispatchOverlaps(float dt) {
        dispatchOverlaps(dt, null);
    }

    public void dispatchOverlaps(float dt, IThreadDispatcher dispatcher) {
        narrowPhase.prepare(dt);
        if (dispatcher == null || dispatcher.threadCount() == 1) {
            broadPhase.activeTree.getSelfOverlaps((a, b) -> narrowPhase.handleOverlap(0, broadPhase.activeLeaves[a], broadPhase.activeLeaves[b]));
            broadPhase.activeTree.getOverlaps(broadPhase.staticTree, (a, b) -> narrowPhase.handleOverlap(0, broadPhase.activeLeaves[a], broadPhase.staticLeaves[b]));
        } else {
            overlapCount = 0;
            if (broadPhase.activeTree.leafCount < MINIMUM_PARALLEL_LEAF_COUNT) {
                broadPhase.activeTree.getSelfOverlaps((a, b) -> addOverlap(broadPhase.activeLeaves[a], broadPhase.activeLeaves[b]));
                broadPhase.activeTree.getOverlaps(broadPhase.staticTree, (a, b) -> addOverlap(broadPhase.activeLeaves[a], broadPhase.staticLeaves[b]));
            } else {
                findOverlapsInParallel(dispatcher);
            }
            narrowPhase.handleOverlaps(overlaps, overlapCount, dispatcher);
        }
        narrowPhase.flush();
    }

    private void addOverlap(int packedA, int packedB) {
        if (overlapCount == overlaps.length)
            overlaps = Arrays.copyOf(overlaps, overlapCount * 2);
        overlaps[overlapCount++] = CollidablePair.pack(packedA, packedB);
    }

    private void findOverlapsInParallel(IThreadDispatcher dispatcher) {
        int threadCount = dispatcher.threadCount();
        // Several jobs per worker so uneven jobs balance out.
        int targetLeafCount = Math.max(16, broadPhase.activeTree.leafCount / (threadCount * 8));
        jobs.clear();
        broadPhase.activeTree.collectSelfOverlapJobs(jobs, targetLeafCount);
        broadPhase.activeTree.collectOverlapJobs(broadPhase.staticTree, jobs, targetLeafCount);
        int jobCount = jobs.count();
        if (jobWorker.length < jobCount) {
            jobWorker = new int[Math.max(jobCount, jobWorker.length * 2)];
            jobStart = new int[jobWorker.length];
            jobEnd = new int[jobWorker.length];
        }
        int workerCount = Math.min(threadCount, jobCount);
        if (collectors.length < workerCount) {
            int old = collectors.length;
            collectors = Arrays.copyOf(collectors, workerCount);
            for (int i = old; i < workerCount; ++i)
                collectors[i] = new Collector();
        }
        for (int i = 0; i < workerCount; ++i)
            collectors[i].count = 0;
        AtomicInteger nextJob = new AtomicInteger();
        dispatcher.dispatchWorkers(worker -> {
            Collector collector = collectors[worker];
            int job;
            while ((job = nextJob.getAndIncrement()) < jobCount) {
                collector.intertree = jobs.isIntertree(job);
                jobWorker[job] = worker;
                jobStart[job] = collector.count;
                jobs.execute(job, collector);
                jobEnd[job] = collector.count;
            }
        }, workerCount);
        // Concatenate in job order: the sequential traversal's order.
        int total = 0;
        for (int i = 0; i < workerCount; ++i)
            total += collectors[i].count;
        if (overlaps.length < total)
            overlaps = new long[Math.max(total, overlaps.length * 2)];
        for (int job = 0; job < jobCount; ++job) {
            int length = jobEnd[job] - jobStart[job];
            System.arraycopy(collectors[jobWorker[job]].buffer, jobStart[job], overlaps, overlapCount, length);
            overlapCount += length;
        }
    }
}
