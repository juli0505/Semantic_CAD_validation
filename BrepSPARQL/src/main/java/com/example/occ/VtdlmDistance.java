package com.example.occ;

import java.math.BigDecimal;
import java.math.MathContext;
import java.util.*;

/**
 * Internal distance arithmetic for guide Equations (3)/(4), NOT a geometry or PMI validator.
 * Inputs are already interpreted, source-backed dimensional parameters and point derivatives.
 * A caller must establish a differentiable nominal minimum (or equal derivatives at all minima),
 * real face membership, directions, physical parameter identity and applicable source coverage.
 * No RDF interpretation, minimum search, native ownership or SPARQL registration occurs here.
 */
public final class VtdlmDistance {
    private VtdlmDistance() {}
    public enum Kind { DIAMETER_SIZE, RADIUS_SIZE, OPPOSITE_PLANE_SIZE, DIRECTED_LOCATION }
    public enum Side { LEFT, RIGHT }
    public enum LengthUnit {
        MILLIMETRE("1"), METRE("1000"), INCH("25.4");
        private final BigDecimal mm;
        LengthUnit(String scale) { mm=new BigDecimal(scale); }
    }
    /** Physical identity must be supplied by a reviewed dependency adapter, not a source-value hash. */
    public record ParameterId(String scope, String id) {
        public ParameterId { nonblank(scope,"parameter scope"); nonblank(id,"parameter id"); }
    }
    public record Parameter(ParameterId id, Kind kind, BigDecimal lowerMm, BigDecimal upperMm,
                            Set<String> sourceRecords) {
        public Parameter {
            Objects.requireNonNull(id); Objects.requireNonNull(kind);
            Objects.requireNonNull(lowerMm); Objects.requireNonNull(upperMm);
            if(lowerMm.compareTo(upperMm)>0) throw invalid("reversed deviation bounds");
            sourceRecords=Set.copyOf(Objects.requireNonNull(sourceRecords));
            if(sourceRecords.isEmpty()) throw invalid("source provenance is required");
            sourceRecords.forEach(s->nonblank(s,"source record"));
        }
        public static Parameter in(ParameterId id, Kind kind, BigDecimal lower, BigDecimal upper,
                                   LengthUnit unit, Set<String> sources) {
            Objects.requireNonNull(unit);
            return new Parameter(id,kind,Objects.requireNonNull(lower).multiply(unit.mm),
                    Objects.requireNonNull(upper).multiply(unit.mm),sources);
        }
    }
    /** Points use millimetres; direction vectors have no length unit. */
    public record Vec(double x, double y, double z) {
        public Vec {
            if(!Double.isFinite(x)||!Double.isFinite(y)||!Double.isFinite(z))
                throw invalid("nonfinite vector component");
        }
        public Vec minus(Vec other) { return new Vec(x-other.x,y-other.y,z-other.z); }
        public Vec times(double scale) { return new Vec(x*scale,y*scale,z*scale); }
        double norm() {
            double value=Math.hypot(Math.hypot(x,y),z);
            if(!Double.isFinite(value)) throw invalid("distance overflow");
            return value;
        }
        Vec unit() {
            double scale=Math.max(Math.abs(x),Math.max(Math.abs(y),Math.abs(z)));
            if(scale==0) throw invalid("missing/zero direction or radial vector");
            double sx=x/scale,sy=y/scale,sz=z/scale;
            if((x!=0&&sx==0)||(y!=0&&sy==0)||(z!=0&&sz==0)) throw invalid("direction normalization underflow");
            double norm=Math.sqrt(sx*sx+sy*sy+sz*sz);
            Vec result=new Vec(sx/norm,sy/norm,sz/norm);
            if((sx!=0&&result.x==0)||(sy!=0&&result.y==0)||(sz!=0&&result.z==0))
                throw invalid("direction normalization underflow");
            return result;
        }
        BigDecimal dot(Vec other) {
            // Do not lose small products or order-dependent cancellation in interval propagation.
            return decimal(x).multiply(decimal(other.x)).add(decimal(y).multiply(decimal(other.y)))
                    .add(decimal(z).multiply(decimal(other.z)));
        }
    }
    /** Each entry is one physical dependency contribution, not one RDF traversal witness. */
    public sealed interface Effect permits Location, PlaneSize, CylinderSize {
        Parameter parameter();
        Side side();
        Vec directionAt(Vec witness);
        default BigDecimal rate() { return BigDecimal.ONE; }
    }
    /** One signed location deviation translates a feature along its established dimension direction. */
    public record Location(Parameter parameter, Side side, Vec direction) implements Effect {
        public Location {
            requireKind(parameter,Kind.DIRECTED_LOCATION); Objects.requireNonNull(side);
            direction=Objects.requireNonNull(direction).unit();
        }
        @Override public Vec directionAt(Vec witness) { return direction; }
    }
    /**
     * Explicit one-moving-plane allocation of a size dimension. The direction includes its sign.
     * Symmetric allocation/unknown fixed reference is NOT inferred from an opposite-plane pair.
     */
    public record PlaneSize(Parameter parameter, Side side, Vec direction) implements Effect {
        public PlaneSize {
            requireKind(parameter,Kind.OPPOSITE_PLANE_SIZE); Objects.requireNonNull(side);
            direction=Objects.requireNonNull(direction).unit();
        }
        @Override public Vec directionAt(Vec witness) { return direction; }
    }
    /** Cylinder radius motion at a witness, with diameter-to-radius factor 1/2 where required. */
    public record CylinderSize(Parameter parameter, Side side, Vec axisPoint, Vec axisDirection) implements Effect {
        public CylinderSize {
            Objects.requireNonNull(parameter); Objects.requireNonNull(side); Objects.requireNonNull(axisPoint);
            if(parameter.kind()!=Kind.DIAMETER_SIZE && parameter.kind()!=Kind.RADIUS_SIZE)
                throw invalid("cylinder size requires a diameter or radius dimension");
            // Validate nonzero, but keep the ORIGINAL vector for exact projection arithmetic.
            Objects.requireNonNull(axisDirection);
            if(axisDirection.x()==0&&axisDirection.y()==0&&axisDirection.z()==0)
                throw invalid("missing/zero cylinder axis direction");
        }
        @Override public Vec directionAt(Vec witness) {
            Objects.requireNonNull(witness);
            BigDecimal ax=decimal(axisDirection.x()),ay=decimal(axisDirection.y()),az=decimal(axisDirection.z());
            BigDecimal ox=decimal(witness.x()).subtract(decimal(axisPoint.x()));
            BigDecimal oy=decimal(witness.y()).subtract(decimal(axisPoint.y()));
            BigDecimal oz=decimal(witness.z()).subtract(decimal(axisPoint.z()));
            BigDecimal aa=ax.multiply(ax).add(ay.multiply(ay)).add(az.multiply(az));
            BigDecimal oa=ox.multiply(ax).add(oy.multiply(ay)).add(oz.multiply(az));
            // (a.a)o - (o.a)a is a positive multiple of the radial vector. Exact decimal
            // subtraction avoids axial cancellation and a rounded unit-axis length assumption.
            BigDecimal rx=aa.multiply(ox).subtract(oa.multiply(ax));
            BigDecimal ry=aa.multiply(oy).subtract(oa.multiply(ay));
            BigDecimal rz=aa.multiply(oz).subtract(oa.multiply(az));
            BigDecimal scale=rx.abs().max(ry.abs()).max(rz.abs());
            if(scale.signum()==0) throw invalid("cylinder witness lies on its axis");
            return new Vec(radialRatio(rx,scale),radialRatio(ry,scale),radialRatio(rz,scale)).unit();
        }
        @Override public BigDecimal rate() {
            return parameter.kind()==Kind.DIAMETER_SIZE ? new BigDecimal("0.5") : BigDecimal.ONE;
        }
    }
    /**
     * Limits belong to the linearized Cartesian parameter-box expression, not a physical enclosure.
     * The nominal reference can lie outside them for positive-only/negative-only deviations.
     * Negative estimates are retained, never clipped into physically plausible distances.
     */
    public static final class Estimate {
        private final BigDecimal nominalMm,lowerMm,upperMm;
        private final Map<ParameterId,Parameter> parameters;
        private final Map<ParameterId,BigDecimal> sensitivities;
        private Estimate(BigDecimal nominalMm, BigDecimal lowerMm, BigDecimal upperMm,
                         Map<ParameterId,Parameter> parameters, Map<ParameterId,BigDecimal> sensitivities) {
            this.nominalMm=nominalMm;this.lowerMm=lowerMm;this.upperMm=upperMm;
            this.parameters=Collections.unmodifiableMap(new LinkedHashMap<>(parameters));
            this.sensitivities=Collections.unmodifiableMap(new LinkedHashMap<>(sensitivities));
        }
        public BigDecimal nominalMm() { return nominalMm; }
        public BigDecimal lowerMm() { return lowerMm; }
        public BigDecimal upperMm() { return upperMm; }
        public Map<ParameterId,Parameter> parameters() { return parameters; }
        public Map<ParameterId,BigDecimal> sensitivities() { return sensitivities; }
        public String method() { return "first-order-VTDLM-distance"; }
        public String coverage() { return "supplied-dimensional-parameters-only"; }
    }

    /**
     * Linearizes a positive nominal witness separation under the supplied effects. This does not
     * certify that the witnesses minimize face distance or that their minimum is differentiable.
     * Source/geometry adapters must establish those prerequisites before exposing a ta-* result.
     */
    public static Estimate linearizeAtWitnesses(Vec leftMm, Vec rightMm, List<? extends Effect> effects) {
        Objects.requireNonNull(leftMm); Objects.requireNonNull(rightMm); Objects.requireNonNull(effects);
        if(effects.isEmpty()) throw invalid("empty contributions do not establish zero uncertainty");
        Vec separation=rightMm.minus(leftMm);
        double nominal=separation.norm();
        if(nominal==0) throw invalid("nominal contact has no regular separation-normal derivative");
        Vec normal=separation.unit();
        Map<ParameterId,Parameter> parameters=new LinkedHashMap<>();
        Map<ParameterId,BigDecimal> coefficients=new LinkedHashMap<>();
        for(Effect effect:effects) {
            Objects.requireNonNull(effect); Parameter p=effect.parameter();
            Parameter prior=parameters.get(p.id());
            if(prior!=null) {
                if(prior.kind()!=p.kind() || prior.lowerMm().compareTo(p.lowerMm())!=0
                        || prior.upperMm().compareTo(p.upperMm())!=0)
                    throw invalid("conflicting definitions for physical parameter "+p.id());
                Set<String> sources=new LinkedHashSet<>(prior.sourceRecords());sources.addAll(p.sourceRecords());
                p=new Parameter(p.id(),p.kind(),p.lowerMm(),p.upperMm(),sources);
            }
            parameters.put(p.id(),p);
            Vec witness=effect.side()==Side.LEFT?leftMm:rightMm;
            BigDecimal coefficient=normal.dot(effect.directionAt(witness)).multiply(effect.rate());
            if(effect.side()==Side.LEFT) coefficient=coefficient.negate();
            coefficients.merge(p.id(),coefficient,BigDecimal::add);
        }
        BigDecimal lower=decimal(nominal),upper=lower;
        for(var entry:coefficients.entrySet()) {
            Parameter p=parameters.get(entry.getKey());
            BigDecimal a=entry.getValue().multiply(p.lowerMm()),b=entry.getValue().multiply(p.upperMm());
            lower=lower.add(a.min(b));upper=upper.add(a.max(b));
        }
        return new Estimate(decimal(nominal),lower,upper,parameters,coefficients);
    }
    private static BigDecimal decimal(double value) { return BigDecimal.valueOf(value); }
    private static double radialRatio(BigDecimal value, BigDecimal scale) {
        // DECIMAL128 exceeds double significant precision; coefficients remain rounded estimates.
        double ratio=value.divide(scale,MathContext.DECIMAL128).doubleValue();
        if(value.signum()!=0 && ratio==0) throw invalid("radial direction conversion underflow");
        return ratio;
    }
    private static void requireKind(Parameter p,Kind kind) {
        if(Objects.requireNonNull(p).kind()!=kind) throw invalid("unsupported dimension/effect combination: "+p.kind());
    }
    private static void nonblank(String value,String name) {
        if(Objects.requireNonNull(value).isBlank()) throw invalid("empty "+name);
    }
    private static IllegalArgumentException invalid(String message) {
        return new IllegalArgumentException("UnsupportedVtdlmInput: "+message);
    }
}
