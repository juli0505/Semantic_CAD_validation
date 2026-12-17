#include "ParallelRelation.h"
#include "SplineOffsetCertificate.h"
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <GeomConvert.hxx>
#include <Precision.hxx>
#include <TopoDS.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Lin.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <boost/multiprecision/cpp_int.hpp>
#include <array>
#include <exception>
#include <mutex>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace {
using Rational=boost::multiprecision::cpp_rational;
using Integer=boost::multiprecision::cpp_int;
using Vector=std::array<Rational,3>;
[[noreturn]] void unknown(const char* reason){throw std::runtime_error(std::string("IndeterminateGeometry: parallel: ")+reason);}
[[noreturn]] void invalid(const char* reason){throw std::invalid_argument(std::string("TypeError: parallel: ")+reason);}
Rational exact(double x){
    if(!std::isfinite(x))unknown("nonfinite carrier parameter");
    if(x==0)return Rational(0); // Keep zero canonical before power-of-two division.
    int exponent=0;double fraction=std::frexp(x,&exponent);
    Rational r=static_cast<std::int64_t>(std::ldexp(fraction,53));exponent-=53;
    if(exponent>=0)r*=Integer(1)<<exponent;else r/=Integer(1)<<(-exponent);return r;
}
Vector vector(const gp_XYZ& p){return {exact(p.X()),exact(p.Y()),exact(p.Z())};}
Vector subtract(const Vector& a,const Vector& b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
Vector cross(const Vector& a,const Vector& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
Rational dot(const Vector& a,const Vector& b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
bool zero(const Vector& a){return numerator(a[0])==0&&numerator(a[1])==0&&numerator(a[2])==0;}
bool collinear(const Vector& a,const Vector& b){return zero(cross(a,b));}
bool directionEqual(const Vector& a,const Vector& b){
    if(zero(a)||zero(b))unknown("zero carrier direction");
    auto c=cross(a,b);if(zero(c))return true;auto epsilon=exact(Precision::Angular());
    if(dot(c,c)<=epsilon*epsilon*dot(a,a)*dot(b,b))unknown("near-parallel directions lack exact equality");return false;
}
bool pointEqual(const Vector& a,const Vector& b){
    auto d=subtract(a,b);if(zero(d))return true;auto epsilon=exact(Precision::Confusion());
    if(dot(d,d)<=epsilon*epsilon)unknown("near-equal carrier centers lack exact equality");return false;
}
bool scalarEqual(double a,double b,double tolerance){
    Rational difference=exact(a)-exact(b);if(numerator(difference)==0)return true;auto epsilon=exact(tolerance);
    if(difference*difference<=epsilon*epsilon)unknown("near-equal carrier parameters lack exact equality");return false;
}
struct Carrier {
    std::string domain;
    GeomAbs_SurfaceType family=GeomAbs_OtherSurface;
    Vector direction{},origin{};
    double parameter=0;
    int opening=0;
    Handle(Geom_BSplineSurface) spline;
};
bool axisEqual(const Carrier& a,const Carrier& b){
    if(!directionEqual(a.direction,b.direction))return false;
    auto c=cross(a.direction,subtract(b.origin,a.origin));if(zero(c))return true;auto epsilon=exact(Precision::Confusion());
    if(dot(c,c)<=epsilon*epsilon*dot(a.direction,a.direction))unknown("near-equal axis lines lack exact equality");return false;
}
void positive(double value,const char* message){if(!std::isfinite(value)||value<=0)unknown(message);}
// Exact alternating Taylor bounds, |angle|<pi/2. Rounded sin evaluations never
// establish cone regularity. Twenty terms leave near-apex uncertainty explicit.
std::pair<Rational,Rational> sineBounds(double angle){
    Rational x=exact(std::abs(angle)),term=x,sum=x,lower=0,upper=x;
    for(int k=1;k<=20;++k){term*=x*x;term/=Rational((2*k)*(2*k+1));if(k%2){sum-=term;lower=sum;}else{sum+=term;upper=sum;}}
    if(angle<0)return {-upper,-lower};return {lower,upper};
}
int coneBranch(const TopoDS_Face& face,const gp_Cone& cone){
    if(face.IsNull())unknown("conical surface requires a certified regular face branch");
    double u0,u1,v0,v1;BRepTools::UVBounds(face,u0,u1,v0,v1);
    for(double x:{u0,u1,v0,v1})if(!std::isfinite(x)||Precision::IsInfinite(x))unknown("cone branch requires finite trim bounds");
    auto sine=sineBounds(cone.SemiAngle());Rational low,high;bool first=true;
    for(double v:{v0,v1}){
        Rational t=exact(v),a=exact(cone.RefRadius())+t*(t>=0?sine.first:sine.second),b=exact(cone.RefRadius())+t*(t>=0?sine.second:sine.first);
        if(first){low=a;high=b;first=false;}else{low=std::min(low,a);high=std::max(high,b);}
    }
    if(low>0)return 1;if(high<0)return -1;unknown("cone trim reaches or may cross an apex; regular nappe not certified");
}
template<class CurveHandle>std::optional<Vector> straightPoles(const CurveHandle& curve){
    const auto weight=exact(curve->Weight(1));if(weight<=0)return {};
    auto start=vector(curve->Pole(1).XYZ()),direction=subtract(vector(curve->Pole(curve->NbPoles()).XYZ()),start);if(zero(direction))return {};
    auto previous=start;
    for(int i=1;i<=curve->NbPoles();++i){
        if(exact(curve->Weight(i))!=weight)return {}; // Polynomial derivative certificate.
        auto p=vector(curve->Pole(i).XYZ());if(!collinear(direction,subtract(p,start)))return {};
        if(i>1&&dot(direction,subtract(p,previous))<=0)return {};previous=p;
    }
    // Positive derivative control coefficients and nonnegative B-spline basis
    // establish strict regularity on the complete clamped support.
    return direction;
}
std::optional<Vector> straightSpline(const Handle(Geom_BSplineCurve)& curve){
    if(curve.IsNull()||curve->IsPeriodic()||curve->NbPoles()<2||curve->NbPoles()>256)return {};
    const int degree=curve->Degree();
    if(degree<1||degree>8||curve->Multiplicity(1)!=degree+1||curve->Multiplicity(curve->NbKnots())!=degree+1)return {};
    for(int k=2;k<curve->NbKnots();++k)if(curve->Multiplicity(k)>degree-1)return {};
    return straightPoles(curve);
}
Carrier curveCarrier(const Handle(Geom_Curve)& curve){
    if(curve.IsNull())invalid("missing curve carrier");GeomAdaptor_Curve c(curve);Carrier result;
    switch(c.GetType()){
    case GeomAbs_Line:result.domain="line";result.direction=vector(c.Line().Direction().XYZ());result.origin=vector(c.Line().Location().XYZ());return result;
    case GeomAbs_Circle:positive(c.Circle().Radius(),"degenerate circle");result.domain="planarCurve";result.direction=vector(c.Circle().Axis().Direction().XYZ());result.origin=vector(c.Circle().Location().XYZ());return result;
    case GeomAbs_Ellipse:positive(c.Ellipse().MinorRadius(),"degenerate ellipse");positive(c.Ellipse().MajorRadius(),"degenerate ellipse");result.domain="planarCurve";result.direction=vector(c.Ellipse().Axis().Direction().XYZ());result.origin=vector(c.Ellipse().Location().XYZ());return result;
    case GeomAbs_BSplineCurve:case GeomAbs_BezierCurve:{
        std::optional<Vector> direction;
        if(c.GetType()==GeomAbs_BSplineCurve)direction=straightSpline(c.BSpline());
        else if(c.Bezier()->Degree()>=1&&c.Bezier()->Degree()<=8)direction=straightPoles(c.Bezier());
        if(direction){result.domain="line";result.direction=*direction;return result;}unknown("curve has no certified straight or circular/elliptic carrier role");
    }
    default:unknown("unsupported curve parallel family");
    }
}
Carrier surfaceCarrier(const Handle(Geom_Surface)& surface,const TopoDS_Face& face){
    if(surface.IsNull())invalid("missing surface carrier");GeomAdaptor_Surface s(surface);Carrier result;result.domain="surface";result.family=s.GetType();
    auto frame=[&](const gp_Ax3& axes){result.direction=vector(axes.Direction().XYZ());result.origin=vector(axes.Location().XYZ());};
    switch(s.GetType()){
    case GeomAbs_Plane:frame(s.Plane().Position());return result;
    case GeomAbs_Cylinder:positive(s.Cylinder().Radius(),"degenerate cylinder");frame(s.Cylinder().Position());return result;
    case GeomAbs_Sphere:positive(s.Sphere().Radius(),"degenerate sphere");frame(s.Sphere().Position());return result;
    case GeomAbs_Cone:{
        auto cone=s.Cone();exact(cone.RefRadius());const double angle=cone.SemiAngle();
        if(!std::isfinite(angle)||angle==0||std::abs(angle)>=std::acos(-1.0)/2)unknown("degenerate cone angle");
        frame(cone.Position());result.parameter=std::abs(angle);result.opening=coneBranch(face,cone)*(angle>0?1:-1);return result;
    }
    case GeomAbs_Torus:{
        auto torus=s.Torus();positive(torus.MinorRadius(),"degenerate torus");positive(torus.MajorRadius(),"degenerate torus");
        if(torus.MinorRadius()>=torus.MajorRadius())unknown("torus is not on the regular ring branch");frame(torus.Position());result.parameter=torus.MajorRadius();return result;
    }
    case GeomAbs_BSplineSurface:case GeomAbs_BezierSurface:{
        result.spline=s.GetType()==GeomAbs_BSplineSurface?s.BSpline():GeomConvert::SurfaceToBSplineSurface(s.Bezier());
        gp_Pln plane;std::array<std::string,3> normal;
        if(cadval::spline_offset::certifiedPlane(result.spline,plane,nullptr,&normal)){
            result.family=GeomAbs_Plane;result.direction={Rational(normal[0]),Rational(normal[1]),Rational(normal[2])};return result;
        }
        // Eligibility precedes cached answers: certify the whole support, not a trim sample.
        if(!cadval::spline_offset::certify(result.spline,result.spline).certified)unknown("whole spline carrier regularity is not certified");
        result.family=GeomAbs_OtherSurface;return result;
    }
    default:unknown("unsupported surface carrier regularity/family");
    }
}
Carrier classify(const GeometryObject& object){
    if(!object.shape.IsNull()){
        if(object.shape.ShapeType()==TopAbs_FACE){
            auto face=TopoDS::Face(object.shape);if(!BRepCheck_Analyzer(face).IsValid())invalid("invalid face");return surfaceCarrier(BRep_Tool::Surface(face),face);
        }
        if(object.shape.ShapeType()==TopAbs_EDGE||!object.sourceEdgeCarrier.IsNull()){
            auto edge=!object.sourceEdgeCarrier.IsNull()?object.sourceEdgeCarrier:TopoDS::Edge(object.shape);
            if(!BRepCheck_Analyzer(edge).IsValid()||!BRep_Tool::IsGeometric(edge))invalid("invalid edge carrier");
            double lo,hi;auto curve=BRep_Tool::Curve(edge,lo,hi);if(!std::isfinite(lo)||!std::isfinite(hi)||lo>=hi)invalid("invalid edge parameter interval");return curveCarrier(curve);
        }
        invalid("expected a direction, curve, edge, surface or face");
    }
    if(object.direction){Carrier c;c.domain="line";c.direction=vector(object.direction->XYZ());return c;}
    if(!object.surface.IsNull())return surfaceCarrier(object.surface,{});
    if(!object.curve.IsNull())return curveCarrier(object.curve);
    invalid("expected a direction, curve, edge, surface or face");
}
bool elementary(GeomAbs_SurfaceType family){return family==GeomAbs_Plane||family==GeomAbs_Cylinder||family==GeomAbs_Sphere||family==GeomAbs_Cone||family==GeomAbs_Torus;}
}

std::string parallelDomain(const GeometryObject& object){return classify(object).domain;}

static bool comparePrepared(const Carrier& a,const Carrier& b){if(a.domain!=b.domain)invalid("incompatible parallel comparison domains");
    if(a.domain!="surface")return directionEqual(a.direction,b.direction);
    if(a.family!=b.family&&elementary(a.family)&&elementary(b.family))return false;
    if(a.family==b.family)switch(a.family){
    case GeomAbs_Plane:return directionEqual(a.direction,b.direction);
    case GeomAbs_Cylinder:return axisEqual(a,b);
    case GeomAbs_Sphere:return pointEqual(a.origin,b.origin);
    case GeomAbs_Cone:
        if(!axisEqual(a,b))return false;
        if((dot(a.direction,b.direction)>0?1:-1)*a.opening!=b.opening)return false;
        return scalarEqual(a.parameter,b.parameter,Precision::Angular());
    case GeomAbs_Torus:
        if(!directionEqual(a.direction,b.direction)||!pointEqual(a.origin,b.origin))return false;
        return scalarEqual(a.parameter,b.parameter,Precision::Confusion());
    default:break;
    }
    if(a.spline.IsNull()||b.spline.IsNull())unknown("no certified common analytic/spline carrier family");
    // The eight affine maps form a group on normalized complete rectangles.
    // Whole-support normal-offset certificates have regular, positive tangent
    // maps and compose; isolated matching subpatches do not enter the relation.
    for(bool swap:{false,true})for(bool reverseU:{false,true})for(bool reverseV:{false,true}){
        cadval::spline_offset::ChartMap map{swap,reverseU,reverseV};if(cadval::spline_offset::certify(a.spline,b.spline,map).certified)return true;
    }
    unknown("no whole-domain regular normal-offset certificate in the supported chart group");
}

namespace {
struct CandidateDescriptor {
    int analytic=-1, zeros=-1;
    bool spline=false, clamped=false, nonplanar=false;
    std::array<Vector,4> corners{};
};
CandidateDescriptor describeCandidate(const GeometryObject& object) {
    CandidateDescriptor d;
    if(object.shape.IsNull() || object.shape.ShapeType()!=TopAbs_FACE)return d;
    try {
        // This overload applies TopLoc_Location, exactly as classify() does.
        GeomAdaptor_Surface surface(BRep_Tool::Surface(TopoDS::Face(object.shape)));
        const auto family=surface.GetType();
        if(elementary(family)) {
            d.analytic=int(family);
            if(family==GeomAbs_Plane || family==GeomAbs_Cylinder) {
                auto dir=family==GeomAbs_Plane?surface.Plane().Axis().Direction():surface.Cylinder().Axis().Direction();
                d.zeros=(dir.X()==0)+2*(dir.Y()==0)+4*(dir.Z()==0);
            }
            return d;
        }
        if(family!=GeomAbs_BSplineSurface)return d;
        d.spline=true;
        const auto s=surface.BSpline();const int nu=s->NbUPoles(),nv=s->NbVPoles();
        if(nu<2 || nv<2)return d;
        d.clamped=!s->IsUPeriodic()&&!s->IsVPeriodic()
            &&s->UMultiplicity(1)==s->UDegree()+1&&s->UMultiplicity(s->NbUKnots())==s->UDegree()+1
            &&s->VMultiplicity(1)==s->VDegree()+1&&s->VMultiplicity(s->NbVKnots())==s->VDegree()+1;
        if(!d.clamped)return d;
        for(int u=0;u<2;++u)for(int v=0;v<2;++v)
            d.corners[2*u+v]=vector(s->Pole(u?nu:1,v?nv:1).XYZ());
        // A noncoplanar subset rules out the existing all-poles plane certificate.
        // Failure to find one proves nothing and therefore never rejects a plane.
        Vector edge{},normal{};const auto origin=d.corners[0];
        for(int u:{1,(nu+1)/2,nu})for(int v:{1,(nv+1)/2,nv}) {
            auto delta=subtract(vector(s->Pole(u,v).XYZ()),origin);
            if(zero(edge)){edge=delta;continue;}
            if(zero(normal)){normal=cross(edge,delta);continue;}
            if(dot(normal,delta)!=0){d.nonplanar=true;return d;}
        }
        return d;
    } catch(const Standard_Failure&) {return {};}
      catch(const std::runtime_error&) {return {};}
      catch(const std::invalid_argument&) {return {};}
}
bool rejectDescriptors(const CandidateDescriptor& a,const CandidateDescriptor& b) {
    if(a.analytic>=0 && b.analytic>=0)
        return a.analytic!=b.analytic || a.zeros!=b.zeros;
    if(a.spline && b.analytic>=0)return b.analytic!=GeomAbs_Plane || a.nonplanar;
    if(b.spline && a.analytic>=0)return a.analytic!=GeomAbs_Plane || b.nonplanar;
    if(!a.spline || !b.spline || !a.clamped || !b.clamped || (!a.nonplanar && !b.nonplanar))return false;
    // Any supported whole-domain constant normal offset has equal squared gaps
    // at all four corners under one of the eight admitted chart maps. Clamping
    // makes these corner points exactly the corner poles (also for rational nets).
    // Exhausting the eight maps excludes a positive certificate, not a geometric
    // parallelism outside that supported family. All arithmetic is exact rational.
    for(int swap=0;swap<2;++swap)for(int ru=0;ru<2;++ru)for(int rv=0;rv<2;++rv) {
        std::optional<Rational> first;bool match=true;
        for(int u=0;u<2 && match;++u)for(int v=0;v<2;++v) {
            auto delta=subtract(a.corners[2*u+v],b.corners[2*((swap?v:u)^ru)+((swap?u:v)^rv)]);
            const auto distance=dot(delta,delta);
            if(first && *first!=distance){match=false;break;}first=distance;
        }
        if(match)return false;
    }
    return true;
}
}

struct PreparedParallelFace {
    std::once_flag classificationOnce,descriptorOnce;
    Carrier carrier;
    CandidateDescriptor descriptor;
    std::exception_ptr error;
    const Carrier& get(const GeometryObject& object) {
        std::call_once(classificationOnce,[&]{
            try{carrier=classify(object);}
            catch(const std::invalid_argument& e){
                if(std::string(e.what()).rfind("TypeError: parallel:",0)!=0)throw;
                error=std::current_exception();
            }catch(const std::runtime_error& e){
                if(std::string(e.what()).rfind("IndeterminateGeometry: parallel:",0)!=0)throw;
                error=std::current_exception();
            }
        });
        if(error)std::rethrow_exception(error);
        return carrier;
    }
    const CandidateDescriptor& candidate(const GeometryObject& object) {
        std::call_once(descriptorOnce,[&]{descriptor=describeCandidate(object);});
        return descriptor;
    }
};
void enableParallelFaceCache(GeometryObject& object) {
    object.parallelFaceCache.value.reset();
    object.parallelFaceCache.frozenShape.Nullify();
    if(!object.shape.IsNull() && object.shape.ShapeType()==TopAbs_FACE)
        object.parallelFaceCache.frozenShape=object.shape;
}
static PreparedParallelFace* cache(const GeometryObject& object) {
    const auto& slot=object.parallelFaceCache;
    if(slot.frozenShape.IsNull() || !slot.frozenShape.IsEqual(object.shape))return nullptr;
    auto entry=std::atomic_load(&slot.value);
    if(!entry) {
        auto created=std::make_shared<PreparedParallelFace>();
        if(std::atomic_compare_exchange_strong(&slot.value,&entry,created))entry=std::move(created);
    }
    return entry.get(); // Retained by this immutable query object's slot.
}
bool certifiedParallel(const GeometryObject& first,const GeometryObject& second) {
    const auto firstCache=cache(first),secondCache=cache(second);
    // Preserve left-to-right classification and original exception text/order.
    Carrier firstLocal,secondLocal;
    const auto& a=firstCache?firstCache->get(first):(firstLocal=classify(first));
    const auto& b=secondCache?secondCache->get(second):(secondLocal=classify(second));
    return comparePrepared(a,b);
}
bool rejectParallelCandidate(const GeometryObject& first,const GeometryObject& second) {
    const auto a=cache(first),b=cache(second);
    CandidateDescriptor firstLocal,secondLocal;
    const auto& firstDescriptor=a?a->candidate(first):(firstLocal=describeCandidate(first));
    const auto& secondDescriptor=b?b->candidate(second):(secondLocal=describeCandidate(second));
    return rejectDescriptors(firstDescriptor,secondDescriptor);
}
