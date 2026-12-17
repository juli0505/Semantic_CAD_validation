package com.example.occ;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.atomic.LongAdder;

/** Optional counters for a benchmark process. Disabled until explicitly enabled. */
public final class GeometryMetrics {
    private static final LongAdder count = new LongAdder(), total = new LongAdder(), decode = new LongAdder(),
            construct = new LongAdder(), map = new LongAdder(), pmi = new LongAdder(), query = new LongAdder();
    private GeometryMetrics() {}
    private static volatile boolean enabled;
    public static void enable() { enabled = true; }

    private static final LongAdder operations = new LongAdder();
    private static final LongAdder fallbacks = new LongAdder();
    // Each concurrent use case runs on its own executor thread. Check the
    // phase totals against the independent group counter before publication.
    private static final ThreadLocal<long[]> threadOperations = ThreadLocal.withInitial(() -> new long[1]);
    public static long threadOperations() { return threadOperations.get()[0]; }
    static void operation() {
        if (!enabled) return;
        operations.increment();
        threadOperations.get()[0]++;
    }
    static void nominalFallback() { if (enabled) fallbacks.increment(); }
    static void record(long totalNs, long decodeNs, long constructNs, long mapNs, long pmiNs, long queryNs) {
        if (!enabled) return;
        count.increment(); total.add(totalNs); decode.add(decodeNs); construct.add(constructNs);
        map.add(mapNs); pmi.add(pmiNs); query.add(queryNs);
    }
    public static void reset() { fallbacks.reset(); operations.reset(); count.reset(); total.reset(); decode.reset(); construct.reset(); map.reset(); pmi.reset(); query.reset(); }
    public static Map<String,Object> snapshot() {
        var result = new LinkedHashMap<String,Object>();
        result.put("kernel_calls", operations.sum());
        result.put("nominal_distance_fallbacks", fallbacks.sum());
        result.put("successful_constructions", count.sum());
        result.put("total_s", total.sum() / 1e9); result.put("decode_s", decode.sum() / 1e9);
        result.put("native_construct_s", construct.sum() / 1e9); result.put("map_s", map.sum() / 1e9);
        result.put("pmi_snapshot_s", pmi.sum() / 1e9); result.put("dataset_query_s", query.sum() / 1e9);
        return result;
    }
}
