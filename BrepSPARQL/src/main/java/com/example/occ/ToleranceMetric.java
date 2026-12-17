package com.example.occ;

import com.example.pmi.ToleranceInterval;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.IOException;
import java.math.BigDecimal;
import java.util.List;
import static com.example.occ.VtdlmDistance.*;

/** Source-supported face metrics for the dimensional first-order model. */
final class ToleranceMetric {
    private static final ObjectMapper JSON = new ObjectMapper();

    /** Round endpoints outwards when reducing the affine expression to xsd:double. */
    static double endpoint(BigDecimal value, boolean upper) {
        double d = value.doubleValue();
        if (!Double.isFinite(d)) throw new IllegalArgumentException("Nonfinite tolerance limit");
        int cmp = new BigDecimal(d).compareTo(value);
        if (upper && cmp < 0) return Math.nextUp(d);
        if (!upper && cmp > 0) return Math.nextDown(d);
        return d;
    }

    static JsonNode geometry(GeometryInstance model, String operation, String... ids) {
        long[] owners = new long[ids.length];
        java.util.Arrays.fill(owners, model.nativeOwner());
        try {
            GeometryMetrics.operation();
            return JSON.readTree(GeometryNative.evaluate(operation, owners, ids, 1));
        } catch (IOException e) {
            throw new IllegalStateException("Invalid native tolerance response", e);
        }
    }

    static ToleranceInterval evaluate(GeometryInstance model, String left, String right, boolean angle) {
        if (!model.preservesDimensionIdentity)
            throw new IllegalArgumentException("Source dimension identities unavailable in legacy literal; reconvert source");
        var a = model.resolve(left);
        var b = model.resolve(right);
        if (!a.kind().equals("Face") || !b.kind().equals("Face"))
            throw new IllegalArgumentException("TypeError: tolerance-aware metrics require two faces");
        var supports = geometry(model, angle ? "taAngleGeometry" : "taDistanceGeometry", a.id(), b.id());
        String family = supports.required("family").asText();
        Estimate estimate;
        double nominal;
        if (family.equals("planes") && !angle) {
            estimate = DimensionalChain.resolve(model.pmiFacts(), a.id(), b.id(),
                    (from,to) -> geometry(model,"taSignedPlanarGap",a.id(),from,to).required("value").doubleValue());
            nominal = estimate.nominalMm().doubleValue();
        } else if (family.equals("cylinders")) {
            double r1 = supports.required("radiusLeft").doubleValue(), r2 = supports.required("radiusRight").doubleValue();
            nominal = supports.required("nominal").doubleValue();
            var pair = RadialDimensions.resolve(model.pmiFacts(), a.id(), b.id(), r1, r2);
            // In the supported size model the axes stay fixed for every admitted radial change.
            if (angle) return new ToleranceInterval(nominal, nominal, nominal);
            // Common radial half-line through a certified overlapping patch. Its local
            // coordinates eliminate rigid placement while retaining both diameter factors.
            var origin = new Vec(0,0,0);
            var axis = new Vec(0,0,1);
            estimate = linearizeAtWitnesses(new Vec(r1,0,0), new Vec(r2,0,0), List.of(
                    new CylinderSize(pair.left(), Side.LEFT, origin, axis),
                    new CylinderSize(pair.right(), Side.RIGHT, origin, axis)));
        } else {
            throw new IllegalStateException("Unexpected tolerance geometry family: " + family);
        }
        // Anchor the affine changes to the measured nominal value, including its binary precision.
        BigDecimal anchor = new BigDecimal(nominal).subtract(estimate.nominalMm());
        return new ToleranceInterval(endpoint(anchor.add(estimate.upperMm()), true),
                endpoint(anchor.add(estimate.lowerMm()), false), nominal);
    }
}
