package com.codewalker.bepu.utilities;

import com.codewalker.bepu.utilities.collections.LongIntMap;
import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.Map;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class LongIntMapTest {
    @Test
    void behavesLikeHashMapUnderRandomOperations() {
        Random random = new Random(42);
        LongIntMap map = new LongIntMap(4);
        Map<Long, Integer> reference = new HashMap<>();
        for (int i = 0; i < 100_000; ++i) {
            long key = random.nextInt(2000) * 0x100000001L;
            int op = random.nextInt(3);
            if (op < 2) {
                int value = random.nextInt();
                map.put(key, value);
                reference.put(key, value);
            } else {
                assertEquals(reference.remove(key) != null, map.remove(key));
            }
            if (i % 997 == 0) {
                assertEquals(reference.size(), map.count);
                for (var entry : reference.entrySet())
                    assertEquals(entry.getValue().intValue(), map.get(entry.getKey(), -1));
                for (int d = 0; d < map.count; ++d)
                    assertEquals(d, map.indexOf(map.keys[d]));
            }
        }
    }
}
