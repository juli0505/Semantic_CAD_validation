#include "BrepOperations.h"
#include "ShapeMeasures.h"
#include <BRepBuilderAPI_Copy.hxx>
#include "ParallelRelation.h"
#include "ToleranceGeometry.h"
#include "SplineOffsetCertificate.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <atomic>
#include <memory>
#include <gp_Mat.hxx>
#include <gp_GTrsf.hxx>
#include <gp.hxx>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <QtGlobal>
#include <QElapsedTimer>
#include <QDebug>

namespace {
const double pi=std::acos(-1.0);
double linear(){return Precision::Confusion();}
double angular(){return Precision::Angular();}
[[noreturn]] void typeError(const char* text){throw std::invalid_argument(std::string("TypeError: ")+text);}
[[noreturn]] void unresolved(const char* text){throw std::runtime_error(std::string("IndeterminateGeometry: ")+text);}
void require(bool condition,const char* text){if(!condition)typeError(text);}
QJsonObject boolean(bool x){return {{"type","boolean"},{"value",x}};}
QJsonObject number(double x){if(!std::isfinite(x))unresolved("nonfinite numeric result");return {{"type","double"},{"value",x}};}
const GeometryObject& object(const BrepOperand& x){if(!x.object)typeError("missing object");return *x.object;}
bool isFace(const GeometryObject& x){return !x.shape.IsNull()&&x.shape.ShapeType()==TopAbs_FACE;}
bool hasEdgeCarrier(const GeometryObject& x){return (!x.shape.IsNull()&&x.shape.ShapeType()==TopAbs_EDGE)||!x.sourceEdgeCarrier.IsNull();}
// Carrier-only access: point-set operations continue to use the complete visible shape.
TopoDS_Edge carrierEdge(const GeometryObject& x){
    require(hasEdgeCarrier(x),"expected an edge or a certified segmented source edge");
    return !x.sourceEdgeCarrier.IsNull()?x.sourceEdgeCarrier:TopoDS::Edge(x.shape);
}
bool isPoint(const GeometryObject& x){return x.point.has_value()||(!x.shape.IsNull()&&x.shape.ShapeType()==TopAbs_VERTEX);}
gp_Pnt point(const GeometryObject& x){if(x.point)return *x.point;require(isPoint(x),"expected a point or vertex");return BRep_Tool::Pnt(TopoDS::Vertex(x.shape));}
TopoDS_Shape shape(const GeometryObject& x){if(!x.shape.IsNull())return x.shape;if(x.point)return BRepBuilderAPI_MakeVertex(*x.point).Shape();typeError("operation requires bounded topology or a point");}
TopoDS_Face face(const GeometryObject& x){require(isFace(x),"expected a face");return TopoDS::Face(x.shape);}
bool isUnion(const TopoDS_Shape& s){return !s.IsNull()&&(s.ShapeType()==TopAbs_COMPOUND||s.ShapeType()==TopAbs_COMPSOLID);}
bool nonemptyPointSet(const TopoDS_Shape& s){
    if(s.IsNull())return false;
    if(s.ShapeType()==TopAbs_VERTEX)return true;
    if(s.ShapeType()==TopAbs_FACE&&!BRep_Tool::Surface(TopoDS::Face(s)).IsNull())return true;
    if(s.ShapeType()==TopAbs_EDGE&&BRep_Tool::IsGeometric(TopoDS::Edge(s)))return true;
    for(TopoDS_Iterator child(s);child.More();child.Next())if(nonemptyPointSet(child.Value()))return true;
    return false;
}
void unionParts(const TopoDS_Shape& s,std::vector<TopoDS_Shape>& parts){
    if(!nonemptyPointSet(s))return;
    if(isUnion(s)){for(TopoDS_Iterator child(s);child.More();child.Next())unionParts(child.Value(),parts);}
    else parts.push_back(s); // A shell remains its surface point set; do not turn it into a solid.
}
double distance(const TopoDS_Shape& a,const TopoDS_Shape& b){
    require(nonemptyPointSet(a)&&nonemptyPointSet(b),"distance of an empty point set is undefined");
    if(isUnion(a)||isUnion(b)){
        // OCCT's compound extrema can miss child-solid interiors. For finite unions,
        // d(union A_i, union B_j) = min_ij d(A_i,B_j), with solid leaves kept intact.
        std::vector<TopoDS_Shape> left,right;unionParts(a,left);unionParts(b,right);
        require(!left.empty()&&!right.empty(),"distance of an empty point set is undefined");
        double best=std::numeric_limits<double>::infinity();
        for(const auto& x:left)for(const auto& y:right){best=std::min(best,distance(x,y));if(best==0)return 0;}
        return best;
    }
    if(a.IsSame(b))return 0;
    BRepExtrema_DistShapeShape d(a,b);if(!d.IsDone()||d.NbSolution()==0)unresolved("OCCT distance solver did not complete");return d.Value();
}
std::optional<gp_Pln> plane(const GeometryObject& x){
    Handle(Geom_Surface) s=x.surface;if(isFace(x))s=BRep_Tool::Surface(face(x));
    if(s.IsNull())return {};GeomLib_IsPlanarSurface test(s,linear());if(test.IsPlanar())return test.Plan();return {};
}
struct Carrier {
    std::optional<gp_Dir> direction;
    bool lineLike=false;
    std::optional<gp_Ax1> axis;
    std::optional<gp_Lin> line;
    GeomAbs_SurfaceType surfaceType=GeomAbs_OtherSurface;
};
Carrier carrier(const GeometryObject& x){
    Carrier out;
    if(x.direction){out.direction=*x.direction;out.lineLike=true;return out;}
    Handle(Geom_Surface) surface=x.surface;if(isFace(x))surface=BRep_Tool::Surface(face(x));
    if(!surface.IsNull()){
        GeomAdaptor_Surface a(surface);out.surfaceType=a.GetType();
        switch(a.GetType()){
        case GeomAbs_Plane:out.direction=a.Plane().Axis().Direction();break;
        case GeomAbs_Cylinder:require(a.Cylinder().Radius()>0,"degenerate cylinder");out.axis=a.Cylinder().Axis();out.lineLike=true;break;
        case GeomAbs_Cone:out.axis=a.Cone().Axis();out.lineLike=true;break;
        case GeomAbs_Torus:require(a.Torus().MinorRadius()>0&&a.Torus().MajorRadius()>0,"degenerate torus");out.axis=a.Torus().Axis();out.lineLike=true;break;
        case GeomAbs_Sphere:require(a.Sphere().Radius()>0,"degenerate sphere");break;
        default:if(auto p=plane(x))out.direction=p->Axis().Direction();break;
        }
        if(out.axis)out.direction=out.axis->Direction();return out;
    }
    Handle(Geom_Curve) c=x.curve;double first=0,last=0;
    if(hasEdgeCarrier(x))c=BRep_Tool::Curve(carrierEdge(x),first,last);
    if(!c.IsNull()){
        GeomAdaptor_Curve a(c);
        switch(a.GetType()){
        case GeomAbs_Line:out.line=a.Line();out.direction=a.Line().Direction();out.lineLike=true;break;
        case GeomAbs_Circle:require(a.Circle().Radius()>0,"degenerate circle");out.axis=a.Circle().Axis();out.direction=out.axis->Direction();break;
        case GeomAbs_Ellipse:require(a.Ellipse().MajorRadius()>0&&a.Ellipse().MinorRadius()>0,"degenerate ellipse");out.axis=a.Ellipse().Axis();out.direction=out.axis->Direction();break;
        default:out.lineLike=true;break;
        }
        return out;
    }
    typeError("direction operations require an edge, face, curve, surface or direction");
}
QString nativeAxisKey(const std::optional<gp_Ax1>& axis){
    if(!axis)return {};
    auto p=axis->Location();auto v=axis->Direction();
    auto bits=[](double x){
        quint64 raw;
        static_assert(sizeof(raw)==sizeof(x));
        std::memcpy(&raw,&x,sizeof(raw));
        return QString::number(raw,16);
    };
    // With |coord| <= sqrt(max)/8, all differences and their squared transverse norms fit.
    const double bound=std::sqrt(std::numeric_limits<double>::max())/8;
    for(int i=1;i<=3;++i)if(!(std::abs(p.Coord(i))<=bound) || !std::isfinite(v.Coord(i)))return {};
    for(int i=1;i<=3;++i){
        const int j=i%3+1,k=j%3+1;
        if(std::abs(v.Coord(i))!=1 || v.Coord(j)!=0 || v.Coord(k)!=0)continue;
        return QString::number(i)+":"+bits(p.Coord(j)==0 ? 0.0 : p.Coord(j))+":"+bits(p.Coord(k)==0 ? 0.0 : p.Coord(k));
    }
    return QString("r:")+bits(p.X())+":"+bits(p.Y())+":"+bits(p.Z())+":"+bits(v.X())+":"+bits(v.Y())+":"+bits(v.Z());
}
void addAxes(QJsonObject& result,const std::optional<gp_Ax1>& a,const std::optional<gp_Ax1>& b){
    auto x=nativeAxisKey(a),y=nativeAxisKey(b);
    if(!x.isEmpty())result["axisFirst"]=x;
    if(!y.isEmpty())result["axisSecond"]=y;
}
double minAngle(const GeometryObject& a,const GeometryObject& b,std::optional<int>* planeAngle=nullptr){
    auto x=carrier(a),y=carrier(b);
    if(planeAngle && x.surfaceType==GeomAbs_Plane && y.surfaceType==GeomAbs_Plane){
        const auto& u=*x.direction;const auto& v=*y.direction;
        // Compare stored components without multiplication, rounding or an angular tolerance.
        if((u.X()==v.X() && u.Y()==v.Y() && u.Z()==v.Z()) ||
           (u.X()==-v.X() && u.Y()==-v.Y() && u.Z()==-v.Z())) *planeAngle=0;
        else if((u.X()==0 || v.X()==0) && (u.Y()==0 || v.Y()==0) &&
                (u.Z()==0 || v.Z()==0)) *planeAngle=1; // units of pi/2
    }
    if(&a==&b){if(x.direction||x.surfaceType==GeomAbs_Sphere)return 0;unresolved("a regular nonempty direction field has not been established");}
    // The sphere's Gauss map is an exact translation and uniform scale.
    // Reduce its direction-field extrema to bounded OCCT distance problems.
    auto sphereOf=[](const GeometryObject& v){return GeomAdaptor_Surface(isFace(v)?BRep_Tool::Surface(face(v)):v.surface).Sphere();};
    if(x.surfaceType==GeomAbs_Sphere&&y.surfaceType==GeomAbs_Sphere&&isFace(a)&&isFace(b)){
        auto map=[&](const GeometryObject& v){auto s=sphereOf(v);gp_Trsf tr;tr.SetScale(gp_Pnt(0,0,0),1/s.Radius());tr.SetTranslationPart(gp_Vec(s.Location().XYZ()*(-1/s.Radius())));return BRepBuilderAPI_Transform(v.shape,tr,true).Shape();};
        auto first=map(a),second=map(b);gp_Trsf antipodal;antipodal.SetMirror(gp_Pnt(0,0,0));
        double chord=std::min(distance(first,second),distance(first,BRepBuilderAPI_Transform(second,antipodal,true).Shape()));
        return 2*std::asin(std::clamp(chord/2,0.0,1.0));
    }
    auto sphereAngle=[&](const GeometryObject& v,const Carrier& fixed){
        if(!isFace(v))return 0.0; // an untrimmed spherical support has every normal direction
        auto s=sphereOf(v);auto axis=*fixed.direction;double r=s.Radius();
        auto outer=[&](double sign){auto center=s.Location().Translated(gp_Vec(axis)*(sign*2*r));return BRepBuilderAPI_MakeFace(gp_Pln(center,axis)).Shape();};
        double maxDot=2*r-distance(v.shape,outer(1)),minDot=distance(v.shape,outer(-1))-2*r;
        if(!fixed.lineLike)return std::acos(std::clamp(std::max(std::abs(minDot),std::abs(maxDot))/r,0.0,1.0));
        require(BRepCheck_Analyzer(v.shape).IsValid(),"sphere face must have valid connected trims");
        double minimum=(minDot<=0&&maxDot>=0)?0:std::min(std::abs(minDot),std::abs(maxDot));
        return std::asin(std::clamp(minimum/r,0.0,1.0));
    };
    if(x.surfaceType==GeomAbs_Sphere&&y.direction)return sphereAngle(a,y);
    if(y.surfaceType==GeomAbs_Sphere&&x.direction)return sphereAngle(b,x);
    if(!x.direction||!y.direction)unresolved("global minimum of nonconstant tangent/normal fields is not established");
    double dot=std::clamp(std::abs(x.direction->Dot(*y.direction)),0.0,1.0);
    double cross=gp_Vec(*x.direction).Crossed(gp_Vec(*y.direction)).Magnitude();
    return x.lineLike==y.lineLike?std::atan2(cross,dot):std::atan2(dot,cross);
}
double area(const TopoDS_Shape& s){return ShapeMeasures::area(s);}
TopoDS_Solid solid(const TopoDS_Shape& s){
    if(s.ShapeType()==TopAbs_SOLID){
        require(BRepCheck_Analyzer(s).IsValid(),"solid is invalid");return TopoDS::Solid(s);
    }
    require(s.ShapeType()==TopAbs_SHELL,"volume/interior requires a solid or closed shell");
    require(BRep_Tool::IsClosed(s)&&BRepCheck_Analyzer(s).IsValid(),"shell must be valid and closed");
    // MakeSolid clears the shell's Free flag. Keep borrowed query objects
    // read-only by copying topology while sharing immutable geometry.
    BRepBuilderAPI_Copy copy(s,false,false);
    require(copy.IsDone(),"shell topology could not be copied for material classification");
    BRepBuilderAPI_MakeSolid builder(TopoDS::Shell(copy.Shape()));require(builder.IsDone(),"shell has no solid representation");
    auto result=builder.Solid();require(BRepLib::OrientClosedSolid(result)&&BRepCheck_Analyzer(result).IsValid(),"closed material region could not be established");return result;
}
TopoDS_Shape fusedUnion(const std::vector<TopoDS_Shape>& parts){
    require(!parts.empty(),"measure of an empty union is undefined");
    if(parts.size()==1)return parts.front();
    TopTools_ListOfShape arguments,tools;arguments.Append(parts.front());
    for(size_t i=1;i<parts.size();++i)tools.Append(parts[i]);
    BRepAlgoAPI_Fuse fuse;fuse.SetArguments(arguments);fuse.SetTools(tools);
    fuse.SetNonDestructive(true);fuse.Build();
    if(!fuse.IsDone()||fuse.HasErrors()||!BRepCheck_Analyzer(fuse.Shape()).IsValid())
        unresolved("OCCT measure union failed");
    return fuse.Shape();
}
std::vector<TopoDS_Shape> materialParts(const std::vector<TopoDS_Shape>& leaves){
    std::vector<TopoDS_Shape> parts;TopTools_IndexedMapOfShape seen;
    for(const auto& leaf:leaves){
        require(leaf.ShapeType()==TopAbs_SOLID,"material union requires solid leaves; aggregate shells are surfaces");
        auto region=solid(leaf);
        require(BRepLib::OrientClosedSolid(region),"solid material orientation could not be established");
        if(seen.Add(region)>int(parts.size()))parts.push_back(region);
    }
    return parts;
}
// Positive component sums retain small pieces without changing union semantics.
struct MeasureSum {
    double sum=0, correction=0;
    void add(double value){
        if(!std::isfinite(value)||value<0)unresolved("invalid component measure");
        const double next=sum+value;
        correction+=std::abs(sum)>=std::abs(value)?(sum-next)+value:(value-next)+sum;
        sum=next;
    }
    double value() const {
        const double result=sum+correction;
        if(!std::isfinite(result)||result<0)unresolved("nonfinite aggregate measure");
        return result;
    }
};
double topologyArea(const TopoDS_Shape& s){
    if(s.ShapeType()==TopAbs_WIRE){
        if(!BRep_Tool::IsClosed(s))unresolved("open boundary");
        BRepBuilderAPI_MakeFace fill(TopoDS::Wire(s),true);
        if(!fill.IsDone()||!BRepCheck_Analyzer(fill.Face()).IsValid())
            unresolved("no valid planar face bounded by the wire");
        return area(fill.Face());
    }
    if(s.ShapeType()==TopAbs_FACE)return area(s); // Preserve the original face-area contract.
    std::vector<TopoDS_Shape> leaves;unionParts(s,leaves);
    require(!leaves.empty(),"area of an empty union is undefined");
    const bool material=leaves.front().ShapeType()==TopAbs_SOLID;
    if(material){
        auto united=fusedUnion(materialParts(leaves));
        return ShapeMeasures::area(united,true);
    }
    std::vector<TopoDS_Shape> faces;TopTools_IndexedMapOfShape seen;
    for(const auto& leaf:leaves){
        require(leaf.ShapeType()==TopAbs_FACE||leaf.ShapeType()==TopAbs_SHELL,
                "area requires faces/shells or a homogeneous solid union");
        require(BRepCheck_Analyzer(leaf).IsValid(),"area surface topology is invalid");
        for(TopExp_Explorer f(leaf,TopAbs_FACE);f.More();f.Next())
            if(seen.Add(f.Current())>int(faces.size()))faces.push_back(f.Current());
    }
    // Area is additive between components with no positive-area overlap.
    // A global face fuse unnecessarily constructs every crossing edge in a CAD
    // shell. Classify candidate pairs instead, then fuse only overlapping groups.
    QElapsedTimer timer;timer.start();size_t candidatePairs=0,commonCalls=0;
    const int count=int(faces.size());std::vector<int> parent(count);
    std::vector<Bnd_Box> boxes(count);
    for(int i=0;i<count;++i){parent[i]=i;BRepBndLib::Add(faces[i],boxes[i],false);}
    auto root=[&](int i){while(parent[i]!=i){parent[i]=parent[parent[i]];i=parent[i];}return i;};
    for(int i=0;i<count;++i)for(int j=i+1;j<count;++j){
        if(root(i)==root(j)||boxes[i].IsOut(boxes[j]))continue;
        ++candidatePairs;
        // OCCT's inner free-form face/face solver has no cooperative progress
        // checks. Do not enter an unbounded, unproved overlap domain merely
        // because an aggregate topology signature is now accepted.
        auto analytic=[](const TopoDS_Shape& f){
            const auto type=BRepAdaptor_Surface(TopoDS::Face(f)).GetType();
            return type==GeomAbs_Plane||type==GeomAbs_Cylinder||type==GeomAbs_Cone
                   ||type==GeomAbs_Sphere||type==GeomAbs_Torus;
        };
        if(!analytic(faces[i])||!analytic(faces[j]))
            unresolved("aggregate surface area with potentially overlapping free-form supports is not established");
        BRepAlgoAPI_Common common;TopTools_ListOfShape args,tools;
        args.Append(faces[i]);tools.Append(faces[j]);common.SetArguments(args);common.SetTools(tools);
        common.SetNonDestructive(true);++commonCalls;common.Build();
        if(!common.IsDone()||common.HasErrors())unresolved("OCCT surface overlap classification failed");
        // Edge/point contact has zero surface measure; any common face keeps
        // the pair together. No sampled or tolerance-enlarged acceptance test.
        if(common.Shape().IsNull())unresolved("OCCT surface overlap result is null");
        if(common.HasWarnings()||!BRepCheck_Analyzer(common.Shape()).IsValid()
           ||TopExp_Explorer(common.Shape(),TopAbs_FACE).More())parent[root(j)]=root(i);
    }
    std::vector<std::vector<TopoDS_Shape>> groups(count);
    for(int i=0;i<count;++i)groups[root(i)].push_back(faces[i]);
    MeasureSum result;size_t components=0,largest=0;
    for(const auto& group:groups)if(!group.empty()){
        ++components;largest=std::max(largest,group.size());
        auto united=fusedUnion(group);
        result.add(ShapeMeasures::area(united,true));
    }
    if(qEnvironmentVariableIsSet("CADVAL_MEASURE_TRACE"))
        qInfo()<<"Surface union faces"<<count<<"candidate pairs"<<candidatePairs<<"Common calls"<<commonCalls
               <<"components"<<components<<"largest"<<largest<<"ms"<<timer.elapsed();
    return result.value();
}
double topologyVolume(const TopoDS_Shape& s){
    if(!isUnion(s)){auto region=solid(s);return std::abs(ShapeMeasures::signedVolume(region));}
    std::vector<TopoDS_Shape> leaves;unionParts(s,leaves);
    auto united=fusedUnion(materialParts(leaves));MeasureSum result;
    TopTools_IndexedMapOfShape seen;
    for(TopExp_Explorer part(united,TopAbs_SOLID);part.More();part.Next()){
        if(seen.Contains(part.Current()))continue;seen.Add(part.Current());
        auto region=solid(part.Current());
        result.add(std::abs(ShapeMeasures::signedVolume(region)));
    }
    if(seen.IsEmpty())unresolved("solid union produced no material solids");
    return result.value();
}
void validateContainmentSolids(const TopoDS_Shape& s){
    std::vector<TopoDS_Shape> leaves;unionParts(s,leaves);
    require(!leaves.empty(),"containment requires nonempty point sets");
    for(const auto& leaf:leaves)if(leaf.ShapeType()==TopAbs_SOLID)solid(leaf);
}
bool empty(const TopoDS_Shape& s){return !nonemptyPointSet(s);}
int dimension(const TopoDS_Shape& s){
    if(empty(s))return -1;
    switch(s.ShapeType()){
    case TopAbs_SOLID:case TopAbs_COMPSOLID:return 3;
    case TopAbs_FACE:case TopAbs_SHELL:return 2;
    case TopAbs_EDGE:case TopAbs_WIRE:return 1;
    case TopAbs_VERTEX:return 0;
    default:{int d=-1;for(TopoDS_Iterator i(s);i.More();i.Next())d=std::max(d,dimension(i.Value()));return d;}
    }
}
bool pointIn(const gp_Pnt& p,const GeometryObject& b){
    if(isPoint(b))return p.Distance(point(b))<=linear();
    auto target=shape(b);
    if(isUnion(target)){
        std::vector<TopoDS_Shape> parts;unionParts(target,parts);require(!parts.empty(),"containment requires nonempty point sets");
        bool contained=false;
        // Evaluate every leaf: wrapping an invalid solid must not bypass solid validation.
        for(const auto& part:parts){GeometryObject child;child.shape=part;contained=pointIn(p,child)||contained;}
        return contained;
    }
    if(target.ShapeType()==TopAbs_SOLID){
        BRepClass3d_SolidClassifier test(solid(target),p,linear());return test.State()==TopAbs_IN||test.State()==TopAbs_ON;
    }
    return distance(BRepBuilderAPI_MakeVertex(p).Shape(),target)<=linear();
}
bool inside(const GeometryObject& a,const GeometryObject& b){
    if(isPoint(a))return pointIn(point(a),b);
    auto first=shape(a),second=shape(b);
    require(!empty(first)&&!empty(second),"containment requires nonempty point sets");
    validateContainmentSolids(first);validateContainmentSolids(second);
    if(isUnion(first)){
        std::vector<TopoDS_Shape> parts;unionParts(first,parts);bool contained=true;
        for(const auto& part:parts){GeometryObject child;child.shape=part;contained=inside(child,b)&&contained;}
        return contained;
    }
    if(dimension(first)>dimension(second))return false;
    if(first.IsSame(second))return true;
    for(TopExp_Explorer e(second,first.ShapeType());e.More();e.Next())if(first.IsSame(e.Current()))return true;
    BRepAlgoAPI_Cut cut;cut.SetArguments(TopTools_ListOfShape());
    TopTools_ListOfShape args,tools;args.Append(first);tools.Append(second);cut.SetArguments(args);cut.SetTools(tools);cut.SetNonDestructive(true);cut.Build();
    if(!cut.IsDone()||cut.HasErrors())unresolved("OCCT containment difference failed");return empty(cut.Shape());
}
bool planarPoints(const GeometryObject& x,std::vector<gp_Pnt>& out,std::optional<gp_Ax1>* observed=nullptr){
    if(isPoint(x)){out.push_back(point(x));return true;}
    if(isFace(x)){
        auto p=plane(x);if(!p){
            auto t=carrier(x).surfaceType;
            if(t==GeomAbs_BSplineSurface||t==GeomAbs_BezierSurface||t==GeomAbs_OtherSurface)unresolved("planarity of trimmed free-form face is not established");
            return false;
        }
        out.push_back(p->Location());out.push_back(p->Location().Translated(gp_Vec(p->Position().XDirection())));out.push_back(p->Location().Translated(gp_Vec(p->Position().YDirection())));return true;
    }
    if(hasEdgeCarrier(x)){
        BRepAdaptor_Curve a(carrierEdge(x));
        if(a.GetType()==GeomAbs_Line){out.push_back(a.Line().Location());out.push_back(a.Line().Location().Translated(gp_Vec(a.Line().Direction())));return true;}
        if(a.GetType()==GeomAbs_Circle||a.GetType()==GeomAbs_Ellipse){
            auto ax=a.GetType()==GeomAbs_Circle?a.Circle().Position():a.Ellipse().Position();
            if (observed && a.GetType()==GeomAbs_Circle && !x.direction && x.surface.IsNull()) {
                // coplanar accepts a PCurve. concentric uses the actual 3D circle.
                try {
                    double first,last;
                    auto curve=BRep_Tool::Curve(carrierEdge(x),first,last);
                    if (!curve.IsNull()) {
                        GeomAdaptor_Curve native(curve);
                        if(native.GetType()==GeomAbs_Circle && native.Circle().Radius()>0)
                            *observed=native.Circle().Axis();
                    }
                } catch(const Standard_Failure&) {
                    // Failure of the optional read must preserve the coplanar answer.
                }
            }
            out.push_back(ax.Location());out.push_back(ax.Location().Translated(gp_Vec(ax.XDirection())));out.push_back(ax.Location().Translated(gp_Vec(ax.YDirection())));return true;
        }
        if(a.GetType()==GeomAbs_BSplineCurve){
            auto c=Handle(Geom_BSplineCurve)::DownCast(a.BSpline()->Copy());c->Segment(a.FirstParameter(),a.LastParameter());
            for(int i=1;i<=c->NbPoles();i++)out.push_back(c->Pole(i));return true;
        }
        unresolved("planarity of this curve carrier is not established");
    }
    auto s=shape(x);require(nonemptyPointSet(s),"coplanar requires nonempty point sets");
    // Complete recursive carrier constraints, including loose vertices/edges.
    // A shell remains a surface collection; no representative plane is guessed.
    for(TopoDS_Iterator child(s);child.More();child.Next()){
        if(!nonemptyPointSet(child.Value()))continue;
        GeometryObject v;v.shape=child.Value();if(!planarPoints(v,out))return false;
    }
    return true;
}
bool coplanar(const GeometryObject& a,const GeometryObject& b,std::optional<gp_Ax1>* left,std::optional<gp_Ax1>* right){
    require(nonemptyPointSet(shape(a))&&nonemptyPointSet(shape(b)),"coplanar requires nonempty point sets");
    std::vector<gp_Pnt> p;if(!planarPoints(a,p,left)||!planarPoints(b,p,right))return false;
    if(p.size()<3)return true;
    gp_Vec v;std::optional<gp_Dir> n;
    for(size_t i=1;i<p.size();i++){v=gp_Vec(p[0],p[i]);if(v.Magnitude()<=linear())continue;
        for(size_t j=i+1;j<p.size();j++){auto cross=v.Crossed(gp_Vec(p[0],p[j]));if(cross.Magnitude()>linear()*v.Magnitude()){n=gp_Dir(cross);break;}}if(n)break;
    }
    if(!n)return true;gp_Pln plane(p[0],*n);for(auto q:p)if(plane.Distance(q)>linear())return false;return true;
}
gp_Dir normal(const TopoDS_Face& f,const gp_Pnt& p){
    auto s=BRep_Tool::Surface(f);GeomAPI_ProjectPointOnSurf project(p,s);
    if(project.NbPoints()==0||project.LowerDistance()>std::max(linear(),BRep_Tool::Tolerance(f)))unresolved("shared boundary is inconsistent with face support");
    double u,v;project.LowerDistanceParameters(u,v);GeomLProp_SLProps props(s,u,v,1,linear());
    if(!props.IsNormalDefined())unresolved("normal is undefined at a singularity");auto n=props.Normal();if(f.Orientation()==TopAbs_REVERSED)n.Reverse();return n;
}
std::vector<TopoDS_Edge> shared(const TopoDS_Face& a,const TopoDS_Face& b){
    std::vector<TopoDS_Edge> result;
    for(TopExp_Explorer i(a,TopAbs_EDGE);i.More();i.Next())for(TopExp_Explorer j(b,TopAbs_EDGE);j.More();j.Next())if(i.Current().IsSame(j.Current())){
        bool seen=false;for(auto e:result)seen|=e.IsSame(i.Current());if(!seen)result.push_back(TopoDS::Edge(i.Current()));break;
    }return result;
}
bool invariantNormal(const GeometryObject& f,const BRepAdaptor_Curve& edge){
    auto c=carrier(f);if(c.surfaceType==GeomAbs_Plane||plane(f))return true;
    if(edge.GetType()==GeomAbs_Line){
        if(c.surfaceType==GeomAbs_Cone)return true;
        return c.surfaceType==GeomAbs_Cylinder&&c.axis->Direction().IsParallel(edge.Line().Direction(),angular());
    }
    if(edge.GetType()==GeomAbs_Circle){
        auto circle=edge.Circle();
        if(c.axis)return c.axis->Direction().IsParallel(circle.Axis().Direction(),angular())&&gp_Lin(*c.axis).Distance(circle.Location())<=linear();
        if(c.surfaceType==GeomAbs_Sphere){BRepAdaptor_Surface s(face(f));return gp_Lin(circle.Axis()).Distance(s.Sphere().Location())<=linear();}
    }
    return false;
}
std::vector<TopoDS_Edge> sourceSharedEdges(const SourceFaceBoundaries& boundaries,
        const QString& first,const QString& second,bool signedAngle,bool& signedTraversals){
    const auto left=boundaries.constFind(first),right=boundaries.constFind(second);
    if(left==boundaries.cend()||right==boundaries.cend()||!left->complete||!right->complete)
        unresolved("source face boundary is incomplete");
    std::vector<TopoDS_Edge> result;
    for(auto use=left->occurrences.cbegin();use!=left->occurrences.cend();++use){
        const auto other=right->occurrences.constFind(use.key());
        if(other==right->occurrences.cend())continue;
        const auto& edge=use->first();
        if(edge.IsNull()||BRep_Tool::Degenerated(edge))
            unresolved("shared source edge has no regular 3D tangent");
        if(first!=second&&(use->size()!=1||other->size()!=1||
                other->first().IsNull()||edge.Orientation()==other->first().Orientation())){
            signedTraversals=false;
            if(signedAngle)unresolved("shared source edge has no unique opposite face traversals");
        }
        result.push_back(edge);
    }
    return result;
}
bool dihedral(const BrepOperand& left,const BrepOperand& right,const QString& op,bool& signedTraversals,QString* turn){
    const auto& a=object(left);const auto& b=object(right);
    auto fa=face(a),fb=face(b);
    if(left.sourceBoundaries!=right.sourceBoundaries){if(turn)*turn="neither";return false;}
    signedTraversals=left.sourceBoundaries!=nullptr;
    auto edges=left.sourceBoundaries
        ? sourceSharedEdges(*left.sourceBoundaries,a.id,b.id,op!="tangent",signedTraversals)
        : shared(fa,fb);
    if(edges.empty()){if(turn)*turn="neither";return false;}
    for(auto edge:edges){
        BRepAdaptor_Curve c(edge);
        require(std::isfinite(c.FirstParameter())&&std::isfinite(c.LastParameter()),"shared edge must be bounded");
        if(!invariantNormal(a,c)||!invariantNormal(b,c))unresolved("dihedral variation along this shared edge is not established");
        gp_Pnt p;gp_Vec t;c.D1((c.FirstParameter()+c.LastParameter())/2,p,t);if(t.Magnitude()<=gp::Resolution())unresolved("singular shared-edge tangent");
        if(edge.Orientation()==TopAbs_REVERSED)t.Reverse();t.Normalize();auto n1=normal(fa,p),n2=normal(fb,p);
        // acos(dot) loses small bends: at 1e-12 rad, 1-cos(bend) is only 5e-25,
        // below binary64 resolution near one. The cross product retains the first-order
        // component; atan2 also preserves the full [0, pi] unsigned-angle range.
        auto cross=gp_Vec(n1).Crossed(gp_Vec(n2));
        double bend=std::atan2(cross.Magnitude(),n1.Dot(n2));
        if (turn && edges.size()==1 && (op!="tangent" || signedTraversals)) {
            const double sign=cross.Dot(t);
            if(std::isfinite(bend) && std::isfinite(sign))
                *turn=bend<=angular() ? "tangent" : (sign<0 ? "concave" : "convex");
        }
        if(op=="tangent"){if(bend>angular())return false;}
        else{
            // theta = pi +/- bend: compare the bend directly instead of adding it to
            // pi and losing precision at the strict angular boundary. Keep the existing
            // sign convention, including sign == 0 on the convex branch.
            double sign=cross.Dot(t);
            if(bend<=angular()||(op=="convex"?sign<0:sign>=0))return false;
        }
    }return true;
}
QString curvatureClass(const GeometryObject& x){
    auto f=face(x);BRepAdaptor_Surface s(f);if(plane(x))return "neither";
    auto t=s.GetType();if(t!=GeomAbs_Cylinder&&t!=GeomAbs_Sphere&&t!=GeomAbs_Cone)unresolved("global curvature sign over this trimmed face is not established");
    double u1,u2,v1,v2;BRepTools::UVBounds(f,u1,u2,v1,v2);
    if(t==GeomAbs_Cone){auto c=s.Cone();if(std::min(c.RefRadius()+v1*std::sin(c.SemiAngle()),c.RefRadius()+v2*std::sin(c.SemiAngle())) < -linear())unresolved("cone trim crosses to an opposite branch");}
    // On the regular primitive branch, the standard OCCT normal is outward.
    return f.Orientation()==TopAbs_REVERSED ? "concave" : "convex";
}
std::vector<gp_Pnt> interiorPoints(const TopoDS_Face& f){
    double u1,u2,v1,v2;BRepTools::UVBounds(f,u1,u2,v1,v2);
    if(!std::isfinite(u1+u2+v1+v2))unresolved("unbounded face interior");
    std::vector<gp_Pnt> result;auto s=BRep_Tool::Surface(f);
    // Nested dyadic grids: retain coarse-to-fine order without repeating coarse UV points.
    for(int n:{2,4,8})for(int i=1;i<n;i++)for(int j=1;j<n;j++){
        if(n>2&&i%2==0&&j%2==0)continue;
        double u=u1+(u2-u1)*i/n,v=v1+(v2-v1)*j/n;BRepClass_FaceClassifier c(f,gp_Pnt2d(u,v),linear());
        if(c.State()==TopAbs_IN){
            auto p=s->Value(u,v);
            if(!std::isfinite(p.X())||!std::isfinite(p.Y())||!std::isfinite(p.Z()))unresolved("nonfinite face interior sample");
            // Periodic charts can also repeat the same physical point. No tolerance-based merge.
            if(std::none_of(result.begin(),result.end(),[&](const gp_Pnt& q){return p.X()==q.X()&&p.Y()==q.Y()&&p.Z()==q.Z();}))result.push_back(p);
        }
    }return result;
}
// Paper configuration B1 (reuse of computed points). interiorPoints is a deterministic
// function of the face: it builds a fresh BRepClass_FaceClassifier per sample and keeps no
// state. The slot is valid only while the object's shape equals the frozen face. Only
// successful samples are retained; a failure is recomputed and rethrown with its original text.
std::vector<gp_Pnt> interiorSamples(const BrepOperand& operand,const TopoDS_Face& f){
    const auto& x=object(operand);
    const auto& slot=x.interiorSampleCache;
    const bool reusable=operand.reuseIntermediates&&!slot.frozenShape.IsNull()
        &&slot.frozenShape.IsEqual(x.shape)&&f.IsEqual(x.shape);
    if(reusable){
        if(auto cached=std::atomic_load(&slot.value))return *cached;
    }
    auto computed=std::make_shared<const std::vector<gp_Pnt>>(interiorPoints(f));
    if(reusable)std::atomic_store(&slot.value,computed);
    return *computed;
}
bool hasFace(const TopoDS_Shape& s,const TopoDS_Face& f){for(TopExp_Explorer e(s,TopAbs_FACE);e.More();e.Next())if(e.Current().IsSame(f))return true;return false;}
bool materialSegment(const gp_Pnt& a,const gp_Pnt& b,const TopoDS_Solid& s,
                     std::optional<BRepClass3d_SolidClassifier>& classifier){
    if(a.Distance(b)<=linear())return false;
    gp_Pnt midpoint((a.X()+b.X())/2,(a.Y()+b.Y())/2,(a.Z()+b.Z())/2);
    if(!classifier)classifier.emplace(s);
    classifier->Perform(midpoint,linear());
    if(classifier->State()!=TopAbs_IN)return false;
    auto edge=BRepBuilderAPI_MakeEdge(a,b).Edge();BRepAlgoAPI_Section section(edge,s,false);section.SetNonDestructive(true);section.Build();
    if(!section.IsDone()||section.HasErrors())unresolved("segment/boundary intersection failed");
    for(TopExp_Explorer e(section.Shape(),TopAbs_EDGE);e.More();e.Next())return false;
    for(TopExp_Explorer e(section.Shape(),TopAbs_VERTEX);e.More();e.Next()){
        auto p=BRep_Tool::Pnt(TopoDS::Vertex(e.Current()));if(p.Distance(a)>linear()&&p.Distance(b)>linear())return false;
    }return true;
}
// orderInvariant (optional): set to false only when the sampling stage is reached with two
// different objects whose sample sequences compare equal under pointLess (e.g. differing only
// in signed zeros), where the canonical swap below cannot fix one physical order. Every other
// value is computed from the same unordered inputs in either argument order (paper GR1).
bool connected(const BrepOperand& a,const BrepOperand& b,bool* orderInvariant=nullptr){
    if(orderInvariant)*orderInvariant=true;
    auto fa=face(object(a)),fb=face(object(b));
    auto pa=plane(object(a)),pb=plane(object(b));
    if(pa&&pb&&pa->Axis().Direction().IsParallel(pb->Axis().Direction(),angular())&&
       pa->Distance(pb->Location())<=linear()&&pb->Distance(pa->Location())<=linear())return false;
    auto excludedByPlane=[](const TopoDS_Face& first,const gp_Pln& p,const TopoDS_Face& second){
        auto n=p.Axis().Direction();if(first.Orientation()==TopAbs_REVERSED)n.Reverse();
        Bnd_Box box;BRepBndLib::AddOptimal(second,box,false,false);if(box.IsVoid()||box.IsOpen())return false;
        double x1,y1,z1,x2,y2,z2;box.Get(x1,y1,z1,x2,y2,z2);double minimum=std::numeric_limits<double>::infinity();
        for(double x:{x1,x2})for(double y:{y1,y2})for(double z:{z1,z2})minimum=std::min(minimum,gp_Vec(p.Location(),gp_Pnt(x,y,z)).Dot(gp_Vec(n)));
        return minimum>linear(); // a conservative exterior bound proves no inward departure
    };
    // A recovered plane fit need not carry the source surface's normal sense.
    // This outward-halfspace exclusion therefore uses declared analytic planes only.
    // Its short-circuit evaluates carrier() of the first operand first, so GR1 is not
    // certified for operands without material ownership (never the case through JNI).
    if(orderInvariant&&!a.material&&!b.material)*orderInvariant=false;
    if(!a.material&&!b.material&&
       ((a.materialOrientationVerified&&pa&&carrier(object(a)).surfaceType==GeomAbs_Plane&&excludedByPlane(fa,*pa,fb))||
       (b.materialOrientationVerified&&pb&&carrier(object(b)).surfaceType==GeomAbs_Plane&&excludedByPlane(fb,*pb,fa))))return false;
    // Membership belongs to source topology. A private material solid may have
    // copied TShapes, so testing its faces against borrowed source handles loses
    // incidence even though the copied geometry is identical.
    require(a.root&&b.root,"connected requires a material model owner");
    std::vector<TopoDS_Solid> common;
    if(a.material||b.material) {
        require(a.material&&b.material,"connected operands must both carry source material ownership");
        auto owners=[](const BrepOperand& operand){
            QSet<QString> result;
            for(auto region=operand.material->regions.cbegin();region!=operand.material->regions.cend();++region)
                if(region->faces.contains(object(operand).id)) {
                    if(!region->failure.isEmpty()||region->solid.IsNull())unresolved("relevant source material owner is unresolved");
                    result.insert(region.key());
                }
            return result;
        };
        auto firstOwners=owners(a),secondOwners=owners(b);
        if(firstOwners.isEmpty()||secondOwners.isEmpty()) {
            // An orientation-free exclusion is possible with exactly one known
            // side: the other entire face must be strictly outside EVERY verified
            // owner. Add includes OCCT subshape tolerances; open/nonfinite bounds
            // and any overlap cannot certify this negative. Failed relevant
            // declarations have already thrown in owners(), before this shortcut.
            auto separatedFromOwners=[](const BrepOperand& known,const QSet<QString>& ids,const TopoDS_Face& other){
                Bnd_Box otherBox;BRepBndLib::Add(other,otherBox,false);
                auto finite=[](const Bnd_Box& box){
                    if(box.IsVoid()||box.IsOpen())return false;
                    double x1,y1,z1,x2,y2,z2;box.Get(x1,y1,z1,x2,y2,z2);
                    return std::isfinite(x1)&&std::isfinite(y1)&&std::isfinite(z1)
                        &&std::isfinite(x2)&&std::isfinite(y2)&&std::isfinite(z2);
                };
                if(!finite(otherBox))return false;
                for(const auto& id:ids){
                    Bnd_Box ownerBox;BRepBndLib::Add(known.material->regions.value(id).solid,ownerBox,false);
                    if(!finite(ownerBox)||!ownerBox.IsOut(otherBox))return false;
                }
                return !ids.isEmpty();
            };
            if(firstOwners.isEmpty()!=secondOwners.isEmpty()) {
                if(firstOwners.isEmpty()?separatedFromOwners(b,secondOwners,fa):separatedFromOwners(a,firstOwners,fb))return false;
            }
            unresolved("source face has no verified material owner");
        }
        if(a.root!=b.root||a.material!=b.material)return false;
        firstOwners.intersect(secondOwners);
        // Each region consumes a witness attempt. Hash iteration can change the
        // region reached at the budget boundary for the same source graph.
        auto sharedIds=firstOwners.values();
        std::sort(sharedIds.begin(),sharedIds.end());
        for(const auto& id:sharedIds)common.push_back(a.material->regions.constFind(id)->solid);
    } else {
        if(a.root!=b.root)return false;
        std::vector<std::pair<TopoDS_Shape,TopoDS_Solid>> regions;
        for(TopExp_Explorer e(*a.root,TopAbs_SOLID);e.More();e.Next())regions.emplace_back(e.Current(),solid(e.Current()));
        if(regions.empty())for(TopExp_Explorer e(*a.root,TopAbs_SHELL);e.More();e.Next())if(BRep_Tool::IsClosed(e.Current()))regions.emplace_back(e.Current(),solid(e.Current()));
        if(regions.empty())unresolved("no valid closed material region is available");
        bool ownsFirst=false,ownsSecond=false;
        for(const auto& region:regions){const bool first=hasFace(region.first,fa),second=hasFace(region.first,fb);
            ownsFirst=ownsFirst||first;ownsSecond=ownsSecond||second;
            if(first&&second)common.push_back(region.second);
        }
        if(!ownsFirst||!ownsSecond)unresolved("source face has no verified material owner");
    }
    if(common.empty())return false;
    auto first=interiorSamples(a,fa),second=interiorSamples(b,fb);
    // Canonicalize the complete sample sequences, not addresses or caller order.
    // Equal sequences give identical physical endpoint pairs in either argument order.
    auto pointLess=[](const gp_Pnt& p,const gp_Pnt& q){
        if(p.X()!=q.X())return p.X()<q.X();
        if(p.Y()!=q.Y())return p.Y()<q.Y();
        return p.Z()<q.Z();
    };
    if(std::lexicographical_compare(second.begin(),second.end(),first.begin(),first.end(),pointLess))first.swap(second);
    else if(orderInvariant&&object(a).id!=object(b).id
            &&!std::lexicographical_compare(first.begin(),first.end(),second.begin(),second.end(),pointLess))
        *orderInvariant=false;
    bool configured=false;int budget=qEnvironmentVariableIntValue("CADVAL_CONNECTED_MAX_CANDIDATES",&configured);
    if(!configured)budget=64;
    require(budget>0,"connected candidate budget must be positive");
    int attempted=0;
    // Each classifier owns mutable OCCT state for one solid in this call.
    std::vector<std::optional<BRepClass3d_SolidClassifier>> classifiers(common.size());
    // Expanding squares cover both endpoint domains before refining either alone.
    // Layer k visits (k,k), (0,k), (k,0), ... (k-1,k), (k,k-1).
    // The first64 pairs cover the first8 samples on BOTH faces when available.
    for(size_t k=0;k<std::max(first.size(),second.size());++k)for(size_t step=0;step<=2*k;++step){
        size_t i=k,j=k;
        if(step){if(step%2){i=step/2;}else{j=step/2-1;}}
        if(i>=first.size()||j>=second.size())continue;
        // Share work across material regions rather than exhausting one region first.
        for(size_t region=0;region<common.size();++region){
            if(attempted++>=budget)return false;
            if(materialSegment(first[i],second[j],common[region],classifiers[region]))return true;
        }
    }
    // A bounded search can miss a valid segment.
    // Invalid inputs, unavailable material regions and failed OCCT calculations still throw.
    return false;
}
struct Ball{gp_Pnt center;double radius=-1;};
bool includes(const Ball& b,const gp_Pnt& p){return b.radius>=0&&p.Distance(b.center)<=b.radius+linear();}
Ball supportBall(const std::vector<gp_Pnt>& p){
    Ball best;auto offer=[&](Ball b){if(best.radius>=0&&b.radius>=best.radius)return;for(auto q:p)if(!includes(b,q))return;best=b;};
    for(auto x:p)offer({x,0});
    for(size_t i=0;i<p.size();i++)for(size_t j=i+1;j<p.size();j++)offer({gp_Pnt((p[i].XYZ()+p[j].XYZ())/2),p[i].Distance(p[j])/2});
    for(size_t i=0;i<p.size();i++)for(size_t j=i+1;j<p.size();j++)for(size_t k=j+1;k<p.size();k++){
        gp_Vec u(p[i],p[j]),v(p[i],p[k]),w=u.Crossed(v);if(w.SquareMagnitude()<=std::numeric_limits<double>::epsilon()*u.SquareMagnitude()*v.SquareMagnitude())continue;
        auto offset=(v.Crossed(w)*u.SquareMagnitude()+w.Crossed(u)*v.SquareMagnitude())/(2*w.SquareMagnitude());auto c=p[i].Translated(offset);offer({c,c.Distance(p[i])});
    }
    if(p.size()==4){gp_Vec u(p[0],p[1]),v(p[0],p[2]),w(p[0],p[3]);gp_Mat m(u.X(),u.Y(),u.Z(),v.X(),v.Y(),v.Z(),w.X(),w.Y(),w.Z());
        if(std::abs(m.Determinant())>std::numeric_limits<double>::epsilon()*u.Magnitude()*v.Magnitude()*w.Magnitude()){
            auto offset=m.Inverted()*gp_XYZ(u.SquareMagnitude()/2,v.SquareMagnitude()/2,w.SquareMagnitude()/2);auto c=p[0].Translated(gp_Vec(offset));offer({c,c.Distance(p[0])});}
    }
    if(best.radius<0)unresolved("degenerate minimum enclosing sphere");return best;
}
void polygonVertices(const GeometryObject& x,std::vector<gp_Pnt>& p){
    if(isPoint(x)){p.push_back(point(x));return;}
    auto s=shape(x);
    require(nonemptyPointSet(s),"zone reference is an empty point set");
    const auto before=p.size();
    if(isFace(x)&&!plane(x))unresolved("minimum enclosing sphere of a curved face is not established");
    for(TopExp_Explorer f(s,TopAbs_FACE);f.More();f.Next()){
        GeometryObject boundedFace;boundedFace.shape=f.Current();
        if(!plane(boundedFace))unresolved("minimum enclosing sphere of a curved reference boundary is not established");
    }
    for(TopExp_Explorer e(s,TopAbs_EDGE);e.More();e.Next())if(BRepAdaptor_Curve(TopoDS::Edge(e.Current())).GetType()!=GeomAbs_Line)unresolved("minimum enclosing sphere of a curved boundary is not established");
    for(TopExp_Explorer v(s,TopAbs_VERTEX);v.More();v.Next())p.push_back(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
    if(p.size()==before)typeError("reference entity has no finite points");
}
bool withinZone(const std::vector<BrepOperand>& args,double factor){
    require(std::isfinite(factor)&&factor>0,"zone factor must be finite and positive");
    std::vector<gp_Pnt> p;for(size_t i=1;i<args.size();i++)polygonVertices(object(args[i]),p);
    // A finite set's minimum ball has a support of at most four points.
    // Enumerate those supports; never replace the minimum sphere by a box sphere.
    Ball b;
    auto offer=[&](const std::vector<gp_Pnt>& support){
        Ball candidate=supportBall(support);
        if(b.radius>=0&&candidate.radius>=b.radius)return;
        for(auto point:p)if(!includes(candidate,point))return;
        b=candidate;
    };
    for(size_t i=0;i<p.size();i++){
        offer({p[i]});
        for(size_t j=i+1;j<p.size();j++){
            offer({p[i],p[j]});
            for(size_t k=j+1;k<p.size();k++){
                offer({p[i],p[j],p[k]});
                for(size_t l=k+1;l<p.size();l++)offer({p[i],p[j],p[k],p[l]});
            }
        }
    }
    if(b.radius<0)unresolved("no enclosing sphere was established");
    return distance(shape(object(args[0])),BRepBuilderAPI_MakeVertex(b.center).Shape())<=factor*b.radius+linear();
}
bool projectedOverlap(const GeometryObject& a,const GeometryObject& b){
    auto fa=face(a),fb=face(b);auto pa=plane(a),pb=plane(b);if(!pa||!pb)return false;
    if(!pa->Axis().Direction().IsParallel(pb->Axis().Direction(),angular()))return false;
    // On the source plane's tangent vectors this invertible affine map is
    // exactly the orthogonal projection. Its third-axis extension is irrelevant.
    auto n=pb->Axis().Direction().XYZ(),s=pa->Axis().Direction().XYZ();gp_Mat m;
    for(int i=1;i<=3;i++)for(int j=1;j<=3;j++)m.SetValue(i,j,(i==j?1.0:0.0)-n.Coord(i)*n.Coord(j)+n.Coord(i)*s.Coord(j));
    auto p=pa->Location().XYZ();auto q=p+n*((pb->Location().XYZ()-p).Dot(n));
    gp_GTrsf tr(m,q-m*p);auto projected=BRepBuilderAPI_GTransform(fa,tr,true).Shape();
    TopTools_ListOfShape left,right;left.Append(projected);right.Append(fb);
    BRepAlgoAPI_Common common;common.SetArguments(left);common.SetTools(right);common.SetNonDestructive(true);common.Build();
    if(!common.IsDone()||common.HasErrors())unresolved("projected face intersection failed");return area(common.Shape())>linear()*linear();
}

}

QJsonObject BrepOperations::evaluate(const QString& op,const std::vector<BrepOperand>& args,double factor,bool collectFacts){
    require(!args.empty(),"operation has no operands");auto& a=object(args[0]);
    if(op=="taAxialEdgeModel"){
        require(args.size()>=3,"axial edge model requires two queried faces and all source faces");
        const auto& owner=args[0];
        require(owner.root&&owner.material&&owner.sourceBoundaries,"axial edge model requires source material ownership");
        std::vector<const GeometryObject*> faces;
        for(size_t i=0;i<args.size();++i){
            require(args[i].root==owner.root&&args[i].material==owner.material&&args[i].sourceBoundaries==owner.sourceBoundaries,
                "axial edge model requires one common model owner");
            if(i>=2)faces.push_back(&object(args[i]));
        }
        return toleranceAxialEdgeModel(a,object(args[1]),*owner.root,*owner.material,*owner.sourceBoundaries,faces);
    }
    if(op=="taPhysicalEdgeModel"){
        const auto& owner=args[0];
        require(owner.root&&owner.sourceBoundaries,"physical edge model requires source topology ownership");
        std::vector<const GeometryObject*> faces;
        for(const auto& operand:args){
            require(operand.root==owner.root&&operand.sourceBoundaries==owner.sourceBoundaries,
                "physical edge model requires one common model owner");
            faces.push_back(&object(operand));
        }
        return tolerancePhysicalEdgeModel(*owner.sourceBoundaries,faces);
    }
    if(op=="taAffineEdgeModel"){
        const auto& owner=args[0];
        require(owner.root&&owner.material&&owner.sourceBoundaries,"affine edge model requires source material ownership");
        std::vector<const GeometryObject*> faces;
        for(const auto& operand:args){
            require(operand.root==owner.root&&operand.material==owner.material&&operand.sourceBoundaries==owner.sourceBoundaries,
                "affine edge model requires one common model owner");
            faces.push_back(&object(operand));
        }
        return toleranceAffineEdgeModel(*owner.root,*owner.material,*owner.sourceBoundaries,faces);
    }
    if(op=="taFaceDescriptor"){require(args.size()==1,"face descriptor is unary");return toleranceFaceDescriptor(a);}
    if(op=="taCircularRims"){
        require(args.size()==1&&args[0].sourceBoundaries,"circular rim inspection requires a source-owned face");
        return toleranceCircularRims(a,*args[0].sourceBoundaries);
    }
    if(op=="area"||op=="planarLoopArea"){
        require(args.size()==1,"area requires one operand");
        const auto s=shape(a);
        if(op=="planarLoopArea")require(s.ShapeType()==TopAbs_WIRE,"planarLoopArea requires a wire");
        return number(topologyArea(s));
    }
    if(op=="volume"){require(args.size()==1,"volume is unary");return number(topologyVolume(shape(a)));}
    if((op=="convex"||op=="concave")&&args.size()==1){
        auto kind=curvatureClass(a);
        auto result=boolean(kind==op);
        if(collectFacts)result.insert("turnClass",kind);
        return result;
    }
    if(op=="withinZone"){require(args.size()>=2,"withinZone requires target and reference IDs");return boolean(withinZone(args,factor));}
    if(op=="taSignedPlanarGap"){
        require(args.size()==3,"signed gap requires a reference and two faces");
        const auto& from=object(args[1]);
        const auto& to=object(args[2]);
        const BRepAdaptor_Surface reference(face(a)), first(face(from)), second(face(to));
        if(reference.GetType()!=GeomAbs_Plane || first.GetType()!=GeomAbs_Plane || second.GetType()!=GeomAbs_Plane)
            unresolved("planar gap requires three analytic planes");
        if(!certifiedParallel(a,from) || !certifiedParallel(a,to) || !projectedOverlap(from,to))
            unresolved("parallel planes with overlapping trim interiors are required");
        const double signedSupport=gp_Vec(first.Plane().Location(),second.Plane().Location())
                                       .Dot(gp_Vec(reference.Plane().Axis().Direction()));
        const double actual=distance(face(from),face(to));
        if(!std::isfinite(signedSupport) || std::abs(signedSupport)<=linear() || actual<=linear()
                || std::abs(std::abs(signedSupport)-actual)>linear())
            unresolved("a positive regular trimmed gap was not established");
        return number(std::copysign(actual,signedSupport));
    }
    require(args.size()==2,"binary operation requires two IDs");auto& b=object(args[1]);
    if(op=="offset"){
        const auto carrier=face(a), cap=face(b);
        const BRepAdaptor_Surface first(carrier), second(cap);
        if(first.GetType()!=GeomAbs_Plane || second.GetType()!=GeomAbs_Plane)
            unresolved("planar relief needs two planar faces");
        auto n=first.Plane().Axis().Direction(), m=second.Plane().Axis().Direction();
        if(carrier.Orientation()==TopAbs_REVERSED)n.Reverse();
        if(cap.Orientation()==TopAbs_REVERSED)m.Reverse();
        Bnd_Box box;
        BRepBndLib::Add(cap,box,false);
        if(box.IsVoid() || box.IsOpen())unresolved("cap has no finite bounds");
        const auto center=box.CornerMin().XYZ()+(box.CornerMax().XYZ()-box.CornerMin().XYZ())*0.5;
        const double radius=box.CornerMin().Distance(box.CornerMax())*0.5;
        const double variation=radius*gp_Vec(n).Crossed(gp_Vec(m)).Magnitude();
        const double tol=std::max({linear(),BRep_Tool::Tolerance(carrier),BRep_Tool::Tolerance(cap)});
        if(n.Dot(m)<=0 || variation>tol)unresolved("cap does not maintain a common normal offset");
        const gp_Pnt onCap=center-gp_Vec(m).XYZ()*gp_Vec(second.Plane().Location(),gp_Pnt(center)).Dot(gp_Vec(m));
        const double offset=gp_Vec(first.Plane().Location(),onCap).Dot(gp_Vec(n));
        if(std::abs(offset)<=tol+variation)unresolved("material side of planar relief is unresolved");
        return number(offset);
    }
    if(op=="taApproxDistanceGeometry")return toleranceApproxDistanceGeometry(a,b,distance(face(a),face(b)));
    if(op=="taDistanceGeometry" || op=="taAngleGeometry"){
        const auto first=BRepAdaptor_Surface(face(a)).GetType();
        const auto second=BRepAdaptor_Surface(face(b)).GetType();
        if(first==GeomAbs_Cylinder && second==GeomAbs_Cylinder){
            auto result=toleranceRadialGeometry(a,b,op=="taAngleGeometry");
            result.insert("family","cylinders");
            return result;
        }
        if(op=="taDistanceGeometry" && first==GeomAbs_Plane && second==GeomAbs_Plane)
            return {{"family","planes"}};
        unresolved("unsupported tolerance-aware face types or angular branch");
    }
    if(op=="minDistance")return number(distance(shape(a),shape(b)));
    if(op=="intersects")return boolean(distance(shape(a),shape(b))<=linear());
    if(op=="minAngle"){
        std::optional<int> planeAngle;
        auto result=number(minAngle(a,b,&planeAngle));
        if(planeAngle)result.insert("exactPlaneQuarterTurns",*planeAngle);
        return result;
    }
    if(op=="parallelCandidate" && rejectParallelCandidate(a,b))
        return {{"type","parallelCandidateRejected"}};
    if(op=="parallel" || op=="parallelCandidate")return boolean(certifiedParallel(a,b));
    if(op=="equalGapCandidate"){
        const auto first=face(a),second=face(b);
        if(!BRepCheck_Analyzer(first).IsValid()||!BRepCheck_Analyzer(second).IsValid())
            unresolved("invalid trimmed wall face");
        const auto result=cadval::spline_offset::withinExtrudedWallGapCandidate(
            first,second,factor,[&]{return distance(first,second);});
        using Result=cadval::spline_offset::WallGapCandidateResult;
        if(result==Result::Rejected)return {{"type","equalGapCandidateRejected"}};
        if(result==Result::Unresolved)
            unresolved("no verified extruded spline wall correspondence at the given precision");
        return boolean(true);
    }
    if(op=="hasEqualGap"){
        const auto first=face(a),second=face(b);
        if(!BRepCheck_Analyzer(first).IsValid()||!BRepCheck_Analyzer(second).IsValid())
            unresolved("invalid trimmed wall face");
        if(!cadval::spline_offset::withinExtrudedWallGap(first,second,distance(first,second),factor))
            unresolved("no verified extruded spline wall correspondence at the given precision");
        return boolean(true);
    }
    if(op=="orthogonal"){
        auto x=carrier(a),y=carrier(b);
        if(!x.direction||!y.direction){
            if(x.surfaceType==GeomAbs_Sphere||y.surfaceType==GeomAbs_Sphere)return boolean(false);
            unresolved("singleton direction property of the trimmed free-form carriers is not established");
        }
        std::optional<int> planeAngle;
        double angle=minAngle(a,b,&planeAngle);
        auto result=boolean(angle>=pi/2-angular());
        if(std::isfinite(angle))result.insert("measuredMinAngle",angle);
        if(planeAngle)result.insert("exactPlaneQuarterTurns",*planeAngle);
        return result;
    }
    if(op=="concentric"||op=="rotationalSupport"){
        auto splineFace=[](const GeometryObject& obj)->Handle(Geom_BSplineSurface){
            if(!isFace(obj))return {};
            return Handle(Geom_BSplineSurface)::DownCast(BRep_Tool::Surface(face(obj)));
        };
        auto first=splineFace(a),second=splineFace(b);
        if(op=="rotationalSupport"&&first.IsNull())
            typeError("rotationalSupport requires a B-spline face as first operand");
        if(!first.IsNull()||!second.IsNull()){
            if(!first.IsNull()&&!second.IsNull()&&op=="concentric")
                unresolved("no independent axis supplied for the spline faces");
            auto reference=carrier(first.IsNull()?a:b);
            if(!reference.axis){
                if(op=="rotationalSupport")typeError("rotationalSupport requires an analytic axis carrier");
                return boolean(false);
            }
            std::string reason;
            if(!cadval::spline_offset::certifiedRotationalSupport(first.IsNull()?second:first,*reference.axis,&reason))
                unresolved(reason.c_str());
            // The supplied axis proves this pair only. A spline need not have a unique axis.
            return boolean(true);
        }
        auto x=carrier(a),y=carrier(b);auto answer=boolean(x.axis&&y.axis&&x.axis->Direction().IsParallel(y.axis->Direction(),angular())&&gp_Lin(*x.axis).Distance(y.axis->Location())<=linear());
        if(collectFacts)addAxes(answer,x.axis,y.axis);
        return answer;
    }
    if(op=="skew"){
        require(hasEdgeCarrier(a)&&hasEdgeCarrier(b),"skew requires edges");auto x=carrier(a),y=carrier(b);if(!x.line||!y.line)return boolean(false);
        if(x.line->Direction().IsParallel(y.line->Direction(),angular()))return boolean(false);
        return boolean(x.line->Distance(*y.line)>linear());
    }
    if(op=="coplanar"){
        std::optional<gp_Ax1> x,y;
        auto result=boolean(coplanar(a,b,collectFacts?&x:nullptr,collectFacts?&y:nullptr));
        if(collectFacts)addAxes(result,x,y);
        return result;
    }
    if(op=="in")return boolean(inside(a,b));
    if(op=="tangent"||op=="convex"||op=="concave"){
        bool signedTraversals=false;
        QString turn;
        const bool value=dihedral(args[0],args[1],op,signedTraversals,collectFacts?&turn:nullptr);
        auto result=boolean(value);
        if(!turn.isEmpty())result.insert("turnClass",turn);
        if(op=="tangent"&&value&&signedTraversals)result.insert("signedTraversalVerified",true);
        return result;
    }
    if(op=="connected"){
        if(!args[0].reuseIntermediates)return boolean(connected(args[0],args[1]));
        // B1-B3 only: certify for GR1 that the reversed call computes the same Boolean.
        bool orderInvariant=true;
        auto result=boolean(connected(args[0],args[1],&orderInvariant));
        if(orderInvariant)result.insert("orderInvariant",true);
        return result;
    }
    if(op=="projOverlap")return boolean(projectedOverlap(a,b));
    if(op=="asymptotic"){
        require(hasEdgeCarrier(a)&&isFace(b),"asymptotic requires an edge and a face");if(!inside(a,b))return boolean(false);
        if(plane(b)||carrier(a).line)return boolean(true);
        auto t=carrier(b).surfaceType;if(t==GeomAbs_Sphere)return boolean(false);
        if((t==GeomAbs_Cylinder||t==GeomAbs_Cone)&&BRepAdaptor_Curve(carrierEdge(a)).GetType()==GeomAbs_Circle)return boolean(false);
        unresolved("normal curvature over this entire trimmed edge is not established");
    }
    typeError("unknown B-Rep operation");
}
