package com.example.occ;

import com.example.pmi.ToleranceInterval;
import com.fasterxml.jackson.databind.JsonNode;
import java.util.*;

/** Exact difference constraints for the stated ordered axial-station family.
 * Extrema use the closure x[i] <= x[i+1]; a zero gap can be a limit rather than
 * an attained shape. No claim is made for other deformations. */
final class AxialEdgeChain {
    private record Arc(int from,int to,double bound) {}
    static Optional<ToleranceInterval> interval(JsonNode descriptor,Map<String,EdgeLengthPolicy.Limit> selected,double nominal) {
        JsonNode stations=descriptor.path("stationHeightsMm");int n=stations.size();
        if(!stations.isArray()||n<2||!Double.isFinite(nominal)||nominal<0)return Optional.empty();
        double[] heights=new double[n];
        for(int i=0;i<n;i++) {
            heights[i]=stations.get(i).asDouble(Double.NaN);
            if(!Double.isFinite(heights[i])||(i>0&&heights[i]<=heights[i-1]))return Optional.empty();
        }
        int left=descriptor.path("leftStation").asInt(-1),right=descriptor.path("rightStation").asInt(-1);
        double lateral=descriptor.path("inPlaneGapMm").asDouble(Double.NaN);
        if(left<0||left>=n||right<0||right>=n||!Double.isFinite(lateral)||lateral<0)return Optional.empty();
        double expected=Math.hypot(lateral,heights[right]-heights[left]);
        if(Math.abs(expected-nominal)>64*Math.max(Math.ulp(expected),Math.ulp(nominal)))return Optional.empty();
        List<Arc> arcs=new ArrayList<>();
        for(int i=1;i<n;i++)arcs.add(new Arc(i,i-1,heights[i]-heights[i-1]));
        for(var edge:descriptor.path("axialEdges")) {
            var limit=selected.get(edge.path("edgeId").asText());if(limit==null)continue;
            if(!limit.supported())return Optional.empty();
            int a=edge.path("fromStation").asInt(-1),b=edge.path("toStation").asInt(-1);
            if(a<0||b<0||a>=n||b>=n)return Optional.empty();
            if(a>b){int swap=a;a=b;b=swap;}
            double lo=limit.lowerDeviationMm(),hi=limit.upperDeviationMm();
            if(!Double.isFinite(lo)||!Double.isFinite(hi)||lo>0||hi<0)return Optional.empty();
            if(a==b)continue; // In-plane edges retain their arclength.
            arcs.add(new Arc(a,b,hi));arcs.add(new Arc(b,a,-lo));
        }
        int low=Math.min(left,right),high=Math.max(left,right);
        double[] forward=shortest(n,arcs,low),reverse=shortest(n,arcs,high);
        if(forward==null||reverse==null||!Double.isFinite(forward[high])||!Double.isFinite(reverse[low]))return Optional.empty();
        double gap=heights[high]-heights[low];
        double minimum=Math.max(0,gap-reverse[low]),maximum=gap+forward[high];
        if(minimum>maximum||maximum<0)return Optional.empty();
        // Include the known identity despite roundoff in chained sums.
        double lower=Math.min(nominal,Math.hypot(lateral,minimum));
        double upper=Math.max(nominal,Math.hypot(lateral,maximum));
        return Optional.of(new ToleranceInterval(upper,lower,nominal));
    }
    private static double[] shortest(int n,List<Arc> arcs,int source) {
        double[] d=new double[n];Arrays.fill(d,Double.POSITIVE_INFINITY);d[source]=0;
        List<List<Arc>> outgoing=new ArrayList<>();for(int i=0;i<n;i++)outgoing.add(new ArrayList<>());
        for(var arc:arcs)outgoing.get(arc.from()).add(arc);
        record Visit(int station,double distance) {}
        PriorityQueue<Visit> queue=new PriorityQueue<>(Comparator.comparingDouble(Visit::distance));queue.add(new Visit(source,0));
        while(!queue.isEmpty()) {
            var visit=queue.remove();if(visit.distance()!=d[visit.station()])continue;
            for(var arc:outgoing.get(visit.station())) {
                double candidate=visit.distance()+arc.bound();
                if(candidate<d[arc.to()]){d[arc.to()]=candidate;queue.add(new Visit(arc.to(),candidate));}
            }
        }
        return d;
    }
}
