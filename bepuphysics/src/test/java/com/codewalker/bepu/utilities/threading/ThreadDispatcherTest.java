package com.codewalker.bepu.utilities.threading;

import org.junit.jupiter.api.Test;

import java.util.concurrent.atomic.AtomicIntegerArray;

import static org.junit.jupiter.api.Assertions.*;

class ThreadDispatcherTest {
    @Test
    void everyWorkerRunsOncePerDispatch() {
        try (ThreadDispatcher dispatcher = new ThreadDispatcher(6, 1000)) {
            for (int round = 0; round < 2000; ++round) {
                // Alternate worker counts so workers left out of one dispatch must join the next one correctly.
                int maximum = 1 + round % 6;
                AtomicIntegerArray runs = new AtomicIntegerArray(6);
                dispatcher.dispatchWorkers(runs::incrementAndGet, maximum);
                for (int i = 0; i < 6; ++i)
                    assertEquals(i < maximum ? 1 : 0, runs.get(i), "round " + round + " worker " + i);
            }
        }
    }

    @Test
    void workerExceptionsReachTheCaller() {
        try (ThreadDispatcher dispatcher = new ThreadDispatcher(4)) {
            IllegalStateException e = assertThrows(IllegalStateException.class, () -> dispatcher.dispatchWorkers(worker -> {
                if (worker == 2)
                    throw new IllegalStateException("worker 2");
            }));
            assertEquals("worker 2", e.getMessage());
            // The dispatcher still works afterwards.
            AtomicIntegerArray runs = new AtomicIntegerArray(4);
            dispatcher.dispatchWorkers(runs::incrementAndGet);
            for (int i = 0; i < 4; ++i)
                assertEquals(1, runs.get(i));
        }
    }
}
