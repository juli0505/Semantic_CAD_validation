#include "backend/BrepLoader.h"
#include "backend/GeometryHierarchy.h"
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <iostream>
#include <cmath>

namespace {
const QString prefix="http://example.org/extrusion#";
QString id(const char* name) { return prefix+name; }
struct Source : BrepQuerySource {
    QString curve="circle", magnitude="7", dx="0", dy="0", dz="3";
    QString lineMagnitude="2", lineDx="4", knots="[0,1]", mults="[3,3]", weights="[1,2,1]";
    bool duplicate=false, missing=false, rational=false;
    bool missingLine=false, duplicateLine=false, revolution=false;
    SparqlResult query(const QString& q) override {
        if(revolution && q.contains("?u a brepp:SurfaceOfRevolution")) {
            SparqlRow row{{"u",id("surface")},{"curve",id(curve.toUtf8().constData())},{"axis",id("axis")},
                {"origin",id("origin")},{"direction",id("direction")},{"x","2"},{"y","0"},{"z","0"},
                {"dx",dx},{"dy",dy},{"dz",dz}};
            if(missing) row.remove("dx");
            if(duplicate) {auto other=row;other["dx"]="1";return {row,other};}
            return {row};
        }
        if(!revolution && q.contains("?u a brepp:SurfaceOfLinearExtrusion")) {
            SparqlRow row{{"u",id("surface")},{"curve",id(curve.toUtf8().constData())},
                {"vector",id("vector")},{"direction",id("direction")},
                {"magnitude",magnitude},{"dx",dx},{"dy",dy},{"dz",dz}};
            if(missing)row.remove("direction");
            if(duplicate){auto other=row;other["magnitude"]="11";return {row,other};}
            return {row};
        }
        if(q.contains("?surface brepp:sweptCurve ?u") && q.contains("?u a brepp:Line .")) {
            if(curve!="line")return {};
            SparqlRow row{{"u",id("line")},{"point",id("origin")},{"x","0"},{"y","0"},{"z","0"},
                {"vector",id("lineVector")},{"direction",id("x")},{"dx",lineDx},{"dy","0"},{"dz","0"},{"magnitude",lineMagnitude}};
            if(missingLine)row.remove("dz");
            if(duplicateLine){auto other=row;other["magnitude"]="12";return {row,other};}
            return {row};
        }
        if(q.contains("?surface brepp:sweptCurve ?u") && q.contains("?u a brepp:BSplineCurve .")) {
            if(curve!="spline")return {};
            SparqlRow row{{"u",id("spline")},{"deg","2"},{"cpts","[origin,p1,p2]"},{"mults",mults},{"knots",knots}};
            row["hasWeights"]=rational?"true":"false";
            row["weights"]=rational?weights:QString();
            return {row};
        }
        if(q.contains("?u a brepp:Point;"))return {
            {{"u",id("origin")},{"x","0"},{"y","0"},{"z","0"}},
            {{"u",id("p1")},{"x","1"},{"y","2"},{"z","0"}},
            {{"u",id("p2")},{"x","2"},{"y","0"},{"z","0"}}};
        if(q.contains("?u a brepp:Direction;"))return {
            {{"u",id("x")},{"dx","1"},{"dy","0"},{"dz","0"}}};
        if(q.contains("?u a brepp:Placement;"))return {
            {{"u",id("placement")},{"o",id("origin")}}};
        if(q.contains("?u a brepp:Line;"))return {
            {{"u",id("line")},{"pt",id("origin")},{"d",id("x")}}};
        if(q.contains("?u a brepp:Circle;"))return {
            {{"u",id("circle")},{"ax",id("placement")},{"r","2"}}};
        if(q.contains("?u a brepp:TrimmedCurve;"))return {
            {{"u",id("trim")},{"basis",id("circle")}}};
        if(q.contains("?u a brepp:BSplineCurve; brepp:degree"))return {
            {{"u",id("spline")},{"deg","2"},{"cpts","[origin,p1,p2]"},
             {"mults",mults},{"knots",knots}}};
        if(rational && q.contains("?u a brepp:BSplineCurve; brepp:weights"))return {
            {{"u",id("spline")},{"w",weights}}};
        return {};
    }
};
Handle(Geom_Surface) load(Source& source, BrepLoader& loader, GeometryHierarchy& hierarchy) {
    loader.load(source,id("model"));hierarchy.index(loader,source,loader.compound());
    auto found=hierarchy.objects.find(id("surface"));
    return found==hierarchy.objects.end()?Handle(Geom_Surface)():found->second->surface;
}
bool unavailable(const GeometryHierarchy& hierarchy) {
    for(const auto& row:hierarchy.unavailable)
        if(row.toObject()["id"].toString()==id("surface"))return true;
    return false;
}
}
int main() {
    int checks=0,failures=0;
    auto check=[&](bool result,const char* message){++checks;if(!result){++failures;std::cerr<<message<<'\n';}};
    Source source;BrepLoader loader;GeometryHierarchy hierarchy;
    auto surface=load(source,loader,hierarchy);
    check(!surface.IsNull(),"circle extrusion binds a source surface");
    if(!surface.IsNull()) {
        gp_Pnt p;gp_Vec du,dv;surface->D1(0.5,4,p,du,dv);
        check(p.Distance(gp_Pnt(2*std::cos(.5),2*std::sin(.5),4))<1e-12,"circle extrusion equation uses metric V, independent of vector magnitude");
        check((du-gp_Vec(-2*std::sin(.5),2*std::cos(.5),0)).Magnitude()<1e-12,"U derivative preserves circle chart");
        check((dv-gp_Vec(0,0,1)).Magnitude()<1e-12,"V derivative normalizes direction and magnitude");
        check(surface->IsUPeriodic() && std::abs(surface->UPeriod()-2*std::acos(-1.))<1e-12,"circle periodicity is retained");
    }
    source.dz="-3";surface=load(source,loader,hierarchy);
    check(!surface.IsNull() && surface->Value(.5,4).Z()==-4,"negative direction reverses extrusion like OCCT");
    source.dz="3";source.curve="spline";surface=load(source,loader,hierarchy);
    check(!surface.IsNull(),"polynomial spline extrusion is available");
    if(!surface.IsNull()) {
        gp_Pnt p;gp_Vec du,dv;surface->D1(.25,3,p,du,dv);
        check(p.Distance(gp_Pnt(.5,.75,3))<1e-12,"quadratic spline sweep agrees with independent Bernstein equation");
        check((du-gp_Vec(2,2,0)).Magnitude()<1e-12,"quadratic spline U derivative agrees with Bernstein derivative");
        double u1,u2,v1,v2;surface->Bounds(u1,u2,v1,v2);
        check(u1==0 && u2==1,"spline natural U interval is preserved");
    }
    source.rational=true;surface=load(source,loader,hierarchy);
    check(!surface.IsNull() && surface->Value(.5,2).Distance(gp_Pnt(1,4./3,2))<1e-12,"rational spline weights survive the sweep");
    source.curve="line";surface=load(source,loader,hierarchy);
    check(!surface.IsNull() && surface->Value(2,3).Distance(gp_Pnt(2,0,3))<1e-12,"transverse line sweep is available");
    source.dx="1";source.dz="0";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"parallel line sweep is withheld");
    source.dx="-1";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"antiparallel line sweep is withheld");
    source=Source();
    for(const QString& magnitude:{QString("0"),QString("-7"),QString("not-a-number"),QString("nan"),QString("inf"),QString("1e-200"),QString("1e200")}) {
        source.magnitude=magnitude;surface=load(source,loader,hierarchy);
        check(surface.IsNull() && unavailable(hierarchy),"invalid/degenerate extrusion vector must stay unavailable");
    }
    source=Source();source.dx="bad";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"invalid component cannot silently become zero");
    source=Source();source.dz="0";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"zero direction is withheld");
    source=Source();source.missing=true;surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"missing vector dependency remains diagnosed");
    source=Source();source.duplicate=true;surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"ambiguous vector is withheld");
    source=Source();source.curve="absent";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"unsupported swept curve stays unavailable");
    source=Source();source.curve="trim";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"trimmed curve cannot lose its trim through extrusion");
    source=Source();source.magnitude="1e-20";surface=load(source,loader,hierarchy);
    check(!surface.IsNull(),"small representable extrusion vector retains OCCT normalization semantics");
    source=Source();source.curve="line";source.lineDx="-4";surface=load(source,loader,hierarchy);
    check(!surface.IsNull() && surface->Value(2,3).Distance(gp_Pnt(-2,0,3))<1e-12,"swept line uses normalized source direction");
    for(const QString& magnitude:{QString("-2"),QString("0"),QString("1e-8"),QString("bad")}) {
        source=Source();source.curve="line";source.lineMagnitude=magnitude;surface=load(source,loader,hierarchy);
        check(surface.IsNull() && unavailable(hierarchy),"invalid or below-resolution swept line vector is withheld");
    }
    source=Source();source.curve="line";source.missingLine=true;surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"swept line missing direction coordinate is withheld");
    source=Source();source.curve="line";source.duplicateLine=true;surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"ambiguous swept line is withheld");
    source=Source();source.curve="line";source.lineDx="bad";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"nonnumeric swept line direction is withheld");
    source=Source();source.curve="spline";source.knots="[bad,1]";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"malformed spline knot must not become zero");
    source=Source();source.curve="spline";source.mults="[3,]";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"incomplete spline multiplicity tuple is withheld");
    source=Source();source.curve="spline";source.rational=true;source.weights="[1,bad,1]";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"nonnumeric spline weight is withheld");
    source.weights="";surface=load(source,loader,hierarchy);
    check(surface.IsNull() && unavailable(hierarchy),"explicit empty weights are withheld");
    source=Source();surface=load(source,loader,hierarchy);
    check(!surface.IsNull() && !unavailable(hierarchy),"loader reuse clears prior failures");
    source=Source();source.revolution=true;source.curve="line";source.dz="-3";
    surface=load(source,loader,hierarchy);
    check(!surface.IsNull(),"offset negative Z axis and line profile build");
    if(!surface.IsNull()) {
        gp_Pnt p;gp_Vec du,dv;surface->D1(std::acos(-1.)/2.,1.,p,du,dv);
        check(p.Distance(gp_Pnt(2,1,0))<1e-12,"rotation uses an oriented axis through the source origin");
        check((du-gp_Vec(1,0,0)).Magnitude()<1e-12 && (dv-gp_Vec(0,-1,0)).Magnitude()<1e-12,
              "angle is in radians and profile parameter is unchanged");
    }
    source.missing=true;check(load(source,loader,hierarchy).IsNull()&&unavailable(hierarchy),"missing axis component is withheld");
    source.missing=false;source.duplicate=true;check(load(source,loader,hierarchy).IsNull(),"ambiguous revolution axis is withheld");
    source.duplicate=false;source.dz="0";check(load(source,loader,hierarchy).IsNull(),"zero revolution axis is withheld");
    std::cout<<checks<<" checks, "<<failures<<" failures\n";
    return failures?1:0;
}
