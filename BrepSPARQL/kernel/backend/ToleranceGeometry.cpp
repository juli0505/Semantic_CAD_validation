#include "ToleranceGeometry.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <GProp_GProps.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepTools.hxx>
#include <ElSLib.hxx>
#include <Precision.hxx>
#include <TopoDS.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Circ.hxx>
#include <QJsonArray>
#include <Standard_Failure.hxx>
#include <boost/multiprecision/cpp_int.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace {
using Rational=boost::multiprecision::cpp_rational;
using Integer=boost::multiprecision::cpp_int;
using Vector=std::array<Rational,3>;
constexpr double twoPi=6.283185307179586476925286766559;
[[noreturn]] void unknown(const char* reason){throw std::runtime_error(std::string("IndeterminateGeometry: radial variation: ")+reason);}
Rational exact(double x){
    if(!std::isfinite(x))unknown("nonfinite cylinder parameter");
    if(x==0)return 0;
    int exponent=0;double fraction=std::frexp(x,&exponent);
    Rational value=static_cast<std::int64_t>(std::ldexp(fraction,53));exponent-=53;
    if(exponent>=0)value*=Integer(1)<<exponent;else value/=Integer(1)<<(-exponent);
    return value;
}
Vector vector(const gp_XYZ& p){return {exact(p.X()),exact(p.Y()),exact(p.Z())};}
Vector subtract(const Vector& a,const Vector& b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
Vector cross(const Vector& a,const Vector& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
Rational dot(const Vector& a,const Vector& b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
bool zero(const Vector& v){return v[0]==0&&v[1]==0&&v[2]==0;}
struct CylinderFace {
    TopoDS_Face face;
    gp_Cylinder cylinder;
    double u0,u1,v0,v1;
};
CylinderFace cylinderFace(const GeometryObject& object){
    if(object.shape.IsNull()||object.shape.ShapeType()!=TopAbs_FACE)
        throw std::invalid_argument("TypeError: radial variation requires two faces");
    auto face=TopoDS::Face(object.shape);
    if(!BRepCheck_Analyzer(face).IsValid())unknown("invalid cylindrical face");
    BRepAdaptor_Surface surface(face,true);
    if(surface.GetType()!=GeomAbs_Cylinder)unknown("requires analytic cylinders");
    auto cylinder=surface.Cylinder();
    if(!std::isfinite(cylinder.Radius())||cylinder.Radius()<=0)unknown("degenerate cylinder");
    CylinderFace result{face,cylinder,0,0,0,0};
    BRepTools::UVBounds(face,result.u0,result.u1,result.v0,result.v1);
    for(double x:{result.u0,result.u1,result.v0,result.v1})
        if(!std::isfinite(x)||Precision::IsInfinite(x))unknown("requires finite trim bounds");
    if(!(result.u0<result.u1&&result.v0<result.v1))unknown("empty cylindrical trim chart");
    return result;
}
bool inside(const CylinderFace& face,double u,double v){
    if(!(u>face.u0&&u<face.u1&&v>face.v0&&v<face.v1))return false;
    BRepClass_FaceClassifier classifier(face.face,gp_Pnt2d(u,v),Precision::Confusion());
    return classifier.State()==TopAbs_IN;
}
bool periodicInside(const CylinderFace& face,double u,double v){
    if(!(v>face.v0&&v<face.v1))return false;
    // Enumerate the actual stored U branches; no seam normalization of topology.
    double first=std::ceil((face.u0-u)/twoPi),last=std::floor((face.u1-u)/twoPi);
    if(!std::isfinite(first)||!std::isfinite(last)||last-first>8||std::abs(first)>1e12)
        unknown("periodic chart branch range cannot be resolved");
    for(double k=first;k<=last;k+=1)if(inside(face,u+k*twoPi,v))return true;
    return false;
}
bool mappedInterior(const CylinderFace& from,const CylinderFace& to,double u,double v){
    if(!inside(from,u,v))return false;
    // Equal axial station and radial ray give the global carrier minimum on
    // coaxial cylinders. Mapping accounts for independent placements and axis signs.
    gp_Pnt point=ElSLib::Value(u,v,from.cylinder);
    gp_Vec axis(to.cylinder.Axis().Direction()),offset(to.cylinder.Location(),point);
    gp_Vec radial=offset-axis*(offset.Dot(axis)/axis.SquareMagnitude());
    double magnitude=radial.Magnitude();
    if(!std::isfinite(magnitude)||magnitude==0)unknown("unresolved radial witness");
    gp_Pnt mapped=point.Translated(radial*(to.cylinder.Radius()/magnitude-1));
    double otherU=0,otherV=0;ElSLib::Parameters(to.cylinder,mapped,otherU,otherV);
    return periodicInside(to,otherU,otherV);
}
bool openOverlap(const CylinderFace& from,const CylinderFace& to){
    // Positive witnesses establish an open overlap by continuity of the regular
    // charts. Failure of this bounded search establishes nothing about absence.
    for(int count:{1,4,16})for(int iu=0;iu<count;++iu)for(int iv=0;iv<count;++iv){
        double u=from.u0+(from.u1-from.u0)*(iu+0.5)/count;
        double v=from.v0+(from.v1-from.v0)*(iv+0.5)/count;
        if(mappedInterior(from,to,u,v))return true;
    }
    return false;
}
}

QJsonObject toleranceRadialGeometry(const GeometryObject& left,const GeometryObject& right,bool forAngle){
    auto a=cylinderFace(left),b=cylinderFace(right);
    auto da=vector(a.cylinder.Axis().Direction().XYZ()),db=vector(b.cylinder.Axis().Direction().XYZ());
    auto product=cross(da,db);Rational dotProduct=dot(da,db),normProduct=dot(da,da)*dot(db,db);
    double nominal;
    if(forAngle){
        // The acute axis angle is smooth only off parallel and orthogonal branches.
        Rational guard=exact(Precision::Angular());
        if(dot(product,product)<=guard*guard*normProduct||dotProduct*dotProduct<=guard*guard*normProduct)
            unknown("angular branch is parallel, orthogonal or numerically unresolved");
        gp_Vec axisA(a.cylinder.Axis().Direction()),axisB(b.cylinder.Axis().Direction());
        nominal=std::atan2(axisA.Crossed(axisB).Magnitude(),std::abs(axisA.Dot(axisB)));
    }else{
        if(!zero(product)||!zero(cross(da,subtract(vector(b.cylinder.Location().XYZ()),vector(a.cylinder.Location().XYZ())))))
            unknown("stored cylinder axes are not exactly coaxial");
        double gap=std::abs(a.cylinder.Radius()-b.cylinder.Radius());
        if(!(gap>Precision::Confusion()))unknown("radial gap is zero or numerically unresolved");
        if(!openOverlap(a,b)&&!openOverlap(b,a))unknown("open overlap of actual cylindrical trims was not established");
        BRepExtrema_DistShapeShape extrema(a.face,b.face);
        if(!extrema.IsDone()||extrema.NbSolution()==0)unknown("trimmed distance solver did not complete");
        nominal=extrema.Value();
        // This is a solver consistency check, never the coaxiality/overlap proof.
        double scale=std::max({a.cylinder.Radius(),b.cylinder.Radius(),gap});
        double roundoff=64*std::numeric_limits<double>::epsilon()*scale;
        if(!(nominal>0)||std::abs(nominal-gap)>std::max(Precision::Confusion(),roundoff))
            unknown("trimmed distance disagrees with certified radial gap");
    }
    if(!std::isfinite(nominal))unknown("nonfinite nominal measurement");
    return {{"radiusLeft",a.cylinder.Radius()},{"radiusRight",b.cylinder.Radius()},{"nominal",nominal}};
}

namespace {
QJsonArray coordinates(const gp_XYZ& value){return {value.X(),value.Y(),value.Z()};}
TopoDS_Face descriptorFace(const GeometryObject& object){
    if(object.shape.IsNull()||object.shape.ShapeType()!=TopAbs_FACE)
        throw std::invalid_argument("TypeError: tolerance descriptor requires a face");
    return TopoDS::Face(object.shape);
}
void radiusDerivative(QJsonObject& witness,const char* key,const BRepAdaptor_Surface& surface,
                      const gp_Pnt& point,const gp_Vec& direction,double sign){
    if(surface.GetType()!=GeomAbs_Cylinder)return;
    const auto cylinder=surface.Cylinder();
    const gp_Vec axis(cylinder.Axis().Direction()),offset(cylinder.Location(),point);
    const gp_Vec radial=offset-axis*offset.Dot(axis);
    const double length=radial.Magnitude();
    if(!std::isfinite(length)||length<=Precision::Confusion())return;
    const double derivative=sign*direction.Dot(radial/length);
    if(std::isfinite(derivative))witness.insert(key,derivative);
}
struct CommonDirection {
    gp_Vec direction;
    double gap;
    bool cylinderLeft=false,cylinderRight=false;
};
bool planeInterior(const TopoDS_Face& face,const gp_Pln& plane,const gp_Pnt& point){
    double u=0,v=0;ElSLib::Parameters(plane,point,u,v);
    BRepClass_FaceClassifier classifier(face,gp_Pnt2d(u,v),Precision::Confusion());
    return classifier.State()==TopAbs_IN;
}
std::optional<CommonDirection> attainedCarrierBound(const GeometryObject& left,const GeometryObject& right){
    const auto a=descriptorFace(left),b=descriptorFace(right);
    if(!BRepCheck_Analyzer(a).IsValid()||!BRepCheck_Analyzer(b).IsValid())return {};
    const BRepAdaptor_Surface first(a),second(b);
    const bool leftCylinder=first.GetType()==GeomAbs_Cylinder&&second.GetType()==GeomAbs_Plane;
    const bool rightCylinder=second.GetType()==GeomAbs_Cylinder&&first.GetType()==GeomAbs_Plane;
    if(leftCylinder||rightCylinder){
        const auto cylinder=cylinderFace(leftCylinder?left:right);
        const auto plane=(leftCylinder?second:first).Plane();
        const auto planarFace=leftCylinder?b:a;
        const gp_Vec normal(plane.Axis().Direction()),axis(cylinder.cylinder.Axis().Direction());
        // Algebraic branch condition on the stored binary data, not an angular
        // tolerance. A crossed axis invalidates the global support lower bound.
        if(dot(vector(normal.XYZ()),vector(axis.XYZ()))!=0)return {};
        const double signedHeight=gp_Vec(plane.Location(),cylinder.cylinder.Location()).Dot(normal);
        const double gap=std::abs(signedHeight)-cylinder.cylinder.Radius();
        if(!std::isfinite(gap)||gap<=Precision::Confusion())return {};
        const gp_Vec towardPlane=normal*(signedHeight>0?-1:1);
        // For every cylinder point, distance to the entire plane is >= gap.
        // An interior point on the nearest generator whose normal projection is
        // inside the planar trim attains gap. Equality in the orthogonal
        // projection bound forces this same direction for ALL true minimizers,
        // even when OCCT reports numerically different points on that generator.
        for(int count:{1,4,16})for(int iv=0;iv<count;++iv){
            double v=cylinder.v0+(cylinder.v1-cylinder.v0)*(iv+.5)/count;
            const gp_Pnt p=cylinder.cylinder.Location().Translated(axis*v+towardPlane*cylinder.cylinder.Radius());
            double u=0,actualV=0;ElSLib::Parameters(cylinder.cylinder,p,u,actualV);
            if(!periodicInside(cylinder,u,actualV))continue;
            const gp_Pnt q=p.Translated(towardPlane*gap);
            if(planeInterior(planarFace,plane,q))return CommonDirection{
                leftCylinder?towardPlane:-towardPlane,gap,leftCylinder,rightCylinder};
        }
        return {};
    }
    if(first.GetType()==GeomAbs_Plane&&second.GetType()==GeomAbs_Plane){
        const auto pa=first.Plane(),pb=second.Plane();
        const gp_Vec normal(pa.Axis().Direction());
        if(!zero(cross(vector(normal.XYZ()),vector(pb.Axis().Direction().XYZ()))))return {};
        const double signedHeight=gp_Vec(pa.Location(),pb.Location()).Dot(normal);
        if(!std::isfinite(signedHeight)||std::abs(signedHeight)<=Precision::Confusion())return {};
        double u0,u1,v0,v1;BRepTools::UVBounds(a,u0,u1,v0,v1);
        for(double x:{u0,u1,v0,v1})if(!std::isfinite(x)||Precision::IsInfinite(x))return {};
        if(!(u0<u1&&v0<v1))return {};
        for(int count:{1,4,16})for(int iu=0;iu<count;++iu)for(int iv=0;iv<count;++iv){
            const auto p=ElSLib::Value(u0+(u1-u0)*(iu+.5)/count,v0+(v1-v0)*(iv+.5)/count,pa);
            if(!planeInterior(a,pa,p))continue;
            if(planeInterior(b,pb,p.Translated(normal*signedHeight)))
                return CommonDirection{normal*(signedHeight>0?1:-1),std::abs(signedHeight)};
        }
    }
    return {};
}
}

QJsonObject toleranceFaceDescriptor(const GeometryObject& object){
    const BRepAdaptor_Surface surface(descriptorFace(object));
    if(surface.GetType()==GeomAbs_Plane){
        const auto plane=surface.Plane();
        return {{"kind","plane"},{"origin",coordinates(plane.Location().XYZ())},
                {"normal",coordinates(plane.Axis().Direction().XYZ())}};
    }
    if(surface.GetType()==GeomAbs_Cylinder){
        const auto cylinder=surface.Cylinder();
        if(std::isfinite(cylinder.Radius())&&cylinder.Radius()>0)
            return {{"kind","cylinder"},{"origin",coordinates(cylinder.Location().XYZ())},
                    {"axis",coordinates(cylinder.Axis().Direction().XYZ())},{"radius",cylinder.Radius()}};
    }
    return {{"kind","other"}};
}

QJsonObject toleranceCircularRims(const GeometryObject& object,const SourceFaceBoundaries& boundaries){
    QJsonObject result{{"faceId",object.id},{"applicable",false},{"rims",QJsonArray{}},{"omittedEdges",QJsonArray{}}};
    const auto face=descriptorFace(object);
    const BRepAdaptor_Surface surface(face);
    if(surface.GetType()!=GeomAbs_Cylinder){result.insert("reason","not an analytic cylindrical face");return result;}
    if(!BRepCheck_Analyzer(face).IsValid()){result.insert("reason","invalid cylindrical face");return result;}
    const auto found=boundaries.constFind(object.id);
    if(found==boundaries.cend()||!found->complete){result.insert("reason","source edge boundary is incomplete");return result;}
    const auto cylinder=surface.Cylinder();
    const auto axis=vector(cylinder.Axis().Direction().XYZ()),origin=vector(cylinder.Location().XYZ());
    TopTools_IndexedMapOfShape members;TopExp::MapShapes(face,TopAbs_EDGE,members);
    QJsonArray rims,omitted;
    for(auto entry=found->occurrences.cbegin();entry!=found->occurrences.cend();++entry){
        auto omit=[&](const char* reason){omitted.append(QJsonObject{{"edgeId",entry.key()},{"reason",reason}});};
        if(entry->isEmpty()){omit("no physical source edge occurrence");continue;}
        const auto edge=entry->first();
        bool consistent=!edge.IsNull();
        for(const auto& occurrence:*entry)consistent=consistent&&!occurrence.IsNull()&&edge.IsSame(occurrence);
        if(!consistent||!members.Contains(edge)){omit("source edge occurrence is not verified in the queried face");continue;}
        if(BRep_Tool::Degenerated(edge)||!BRepCheck_Analyzer(edge).IsValid()){omit("invalid or degenerate source edge");continue;}
        const BRepAdaptor_Curve curve(edge);
        bool analytic=false;
        if(curve.GetType()==GeomAbs_Circle){
            const auto circle=curve.Circle();
            analytic=circle.Radius()==cylinder.Radius()
                &&zero(cross(axis,vector(circle.Axis().Direction().XYZ())))
                &&zero(cross(axis,subtract(vector(circle.Location().XYZ()),origin)));
        }
        double sweep=0;
        QString law;
        double first=0,last=0;
        auto pcurve=BRep_Tool::CurveOnSurface(edge,face,first,last);
        if(!pcurve.IsNull()&&std::isfinite(first)&&std::isfinite(last)&&first<last){
            const Geom2dAdaptor_Curve chart(pcurve,first,last);
            if(chart.GetType()==GeomAbs_Line&&chart.Line().Direction().Y()==0){
                sweep=std::abs(chart.Value(last).X()-chart.Value(first).X());
                law="conditional fixed-UV constant-V surface rim; original 3D curve length retained";
            }
        }
        if(analytic){
            sweep=curve.LastParameter()-curve.FirstParameter();
            law="analytic coaxial equal-radius circular rim at fixed UV";
        }
        if(!std::isfinite(sweep)||!(sweep>0)||sweep>twoPi+32*std::numeric_limits<double>::epsilon()){
            omit("nonfinite or ambiguous circular arc interval");continue;
        }
        if(!analytic&&BRep_Tool::Tolerance(edge)>Precision::Confusion()){
            omit("tolerance-padded source edge does not establish a local fixed-UV correspondence");continue;
        }
        GProp_GProps properties;BRepGProp::LinearProperties(edge,properties);
        const double length=properties.Mass(),expected=cylinder.Radius()*sweep;
        if(!std::isfinite(length)||length<=0||std::abs(length-expected)>std::max(Precision::Confusion(),64*std::numeric_limits<double>::epsilon()*std::max(1.0,expected))){
            omit("actual 3D edge length and fixed-UV surface rim are numerically inconsistent");continue;
        }
        rims.append(QJsonObject{{"edgeId",entry.key()},{"arcSweepRad",sweep},{"lengthMm",length},{"radiusMm",cylinder.Radius()},
            {"nominalChartLengthResidualMm",expected-length},{"sourceEdgeToleranceMm",BRep_Tool::Tolerance(edge)},
            {"correspondence",law},{"lengthLaw","moved surface rim L = (radiusMm+dr) * arcSweepRad; reference is original 3D lengthMm"}});
    }
    result.insert("rims",rims);result.insert("omittedEdges",omitted);result.insert("applicable",!rims.isEmpty());
    if(rims.isEmpty())result.insert("reason","no source-owned analytic circular rim with an established fixed-UV length law");
    return result;
}

namespace {
bool planarSourceTriangle(const TopoDS_Face& face,const SourceFaceBoundary& boundary){
    if(BRepAdaptor_Surface(face).GetType()!=GeomAbs_Plane)return false;
    TopTools_IndexedMapOfShape wires,nativeEdges;
    TopExp::MapShapes(face,TopAbs_WIRE,wires);
    TopExp::MapShapes(face,TopAbs_EDGE,nativeEdges);
    if(wires.Extent()!=1 || nativeEdges.Extent()!=3)return false;
    QMap<QString,int> degree;
    for(auto e=boundary.occurrences.cbegin();e!=boundary.occurrences.cend();++e){
        const auto ends=boundary.endpointVertices.value(e.key());
        if(e->size()!=1 || e->first().IsNull() || ends.size()!=2
            || ends[0].isEmpty() || ends[1].isEmpty() || ends[0]==ends[1]
            || BRepAdaptor_Curve(e->first()).GetType()!=GeomAbs_Line)return false;
        ++degree[ends[0]];++degree[ends[1]];
    }
    for(int i=1;i<=nativeEdges.Extent();++i)
        if(BRepAdaptor_Curve(TopoDS::Edge(nativeEdges(i))).GetType()!=GeomAbs_Line)return false;
    return degree.size()==3 && std::all_of(degree.cbegin(),degree.cend(),[](int n){return n==2;});
}
}

QJsonObject tolerancePhysicalEdgeModel(const SourceFaceBoundaries& boundaries,
    const std::vector<const GeometryObject*>& faces){
    struct EdgeRecord {
        TopoDS_Edge shape;
        QStringList vertices,faces;
        QString failure;
    };
    QMap<QString,EdgeRecord> edges;
    QMap<QString,bool> faceComplete;
    QSet<QString> triangularFaces;
    QMap<QString,QStringList> faceEdges;
    for(const auto* object:faces){
        if(!object)throw std::invalid_argument("TypeError: physical edge descriptor has a missing face operand");
        if(faceComplete.contains(object->id))continue;
        bool complete=!object->shape.IsNull()&&object->shape.ShapeType()==TopAbs_FACE
            &&BRepCheck_Analyzer(object->shape).IsValid();
        const auto boundary=boundaries.constFind(object->id);
        if(boundary==boundaries.cend()){faceComplete[object->id]=false;continue;}
        complete=complete&&boundary->complete;
        for(auto entry=boundary->occurrences.cbegin();entry!=boundary->occurrences.cend();++entry){
            faceEdges[object->id].append(entry.key());
            auto& record=edges[entry.key()];record.faces.append(object->id);
            const auto vertices=boundary->endpointVertices.value(entry.key());
            if(vertices.size()!=2||vertices[0].isEmpty()||vertices[1].isEmpty())
                record.failure="source edge endpoint identities are unavailable";
            else if(!record.vertices.isEmpty()&&record.vertices!=vertices)
                record.failure="inconsistent defining source endpoint identities";
            else record.vertices=vertices;
            if(entry->isEmpty())record.failure="source edge has no native occurrence";
            for(const auto& occurrence:*entry){
                if(occurrence.IsNull())record.failure="source edge has an unavailable native occurrence";
                else if(!record.shape.IsNull()&&!record.shape.IsSame(occurrence))
                    record.failure="source edge has inconsistent native occurrences";
                else record.shape=occurrence;
            }
        }
        if(complete && boundary->occurrences.size()==3){
            try {
                if(planarSourceTriangle(TopoDS::Face(object->shape),*boundary))triangularFaces.insert(object->id);
            } catch(const Standard_Failure&) {
                // Optional evidence for angle propagation. Other edge metrics still run.
            }
        }
        faceComplete[object->id]=complete;
    }
    QJsonArray rows,omitted;
    int usable=0;
    for(auto entry=edges.cbegin();entry!=edges.cend();++entry){
        const auto& record=entry.value();QString failure=record.failure;double length=0;
        QJsonArray lineDirection;
        double vertexTolerance=0;
        if(failure.isEmpty())try{
            if(record.shape.IsNull()||!BRepCheck_Analyzer(record.shape).IsValid())
                failure="invalid source edge";
            else if(BRep_Tool::Degenerated(record.shape))
                failure="degenerate source edge has no regular arclength parameterization";
            else {
                const BRepAdaptor_Curve curve(record.shape);
                const double first=curve.FirstParameter(),last=curve.LastParameter();
                if(!std::isfinite(first)||!std::isfinite(last)||Precision::IsInfinite(first)
                    ||Precision::IsInfinite(last)||!(first<last))failure="source edge has no finite trimmed curve interval";
                else {
                    // Integrate the actual 3-D trimmed source curve. Refinement
                    // agreement is numerical evidence, not an interval proof.
                    const double coarse=GCPnts_AbscissaPoint::Length(curve,1e-8);
                    length=GCPnts_AbscissaPoint::Length(curve,1e-10);
                    if(curve.GetType()==GeomAbs_Line){
                        TopoDS_Vertex v1,v2;
                        TopExp::Vertices(record.shape,v1,v2);
                        if(!v1.IsNull()&&!v2.IsNull()){
                            lineDirection=coordinates(curve.Line().Direction().XYZ());
                            vertexTolerance=BRep_Tool::Tolerance(v1)+BRep_Tool::Tolerance(v2);
                        }
                    }
                    if(!std::isfinite(coarse)||!std::isfinite(length)||!(length>0)
                        ||std::abs(length-coarse)>1e-8*std::max(1.0,length))
                        failure="source arclength integration did not converge";
                }
            }
        }catch(const Standard_Failure&){failure="source arclength solver failed";}
        QJsonObject row{{"id",entry.key()},{"faceIds",QJsonArray::fromStringList(record.faces)},
            {"valid",failure.isEmpty()}};
        if(record.vertices.size()==2){row.insert("startVertexId",record.vertices[0]);row.insert("endVertexId",record.vertices[1]);}
        if(failure.isEmpty()){
            row.insert("lengthMm",length);++usable;
            if(!lineDirection.isEmpty()){
                row.insert("lineDirection",lineDirection);
                row.insert("endpointResolutionMm",vertexTolerance);
            }
        }
        else {
            row.insert("reason",failure);omitted.append(row);
            for(const auto& face:record.faces)faceComplete[face]=false;
        }
        rows.append(row);
    }
    QJsonArray faceRows;bool complete=true;
    for(auto face=faceComplete.cbegin();face!=faceComplete.cend();++face){
        complete=complete&&face.value();
        faceRows.append(QJsonObject{{"id",face.key()},{"complete",face.value()},{"planarTriangle",face.value() && triangularFaces.contains(face.key())},
            {"edgeIds",QJsonArray::fromStringList(faceEdges.value(face.key()))}});
    }
    // For x -> s R x + t, s>0, every source curve length and every
    // trimmed-set distance scales by s; every unoriented angle is invariant.
    // Thus each selected edge contributes an intersected scalar s constraint,
    // never an additive independent endpoint displacement.
    return {{"applicable",usable>0},{"complete",complete},{"physicalEdgeCount",edges.size()},
        {"usablePhysicalEdgeCount",usable},{"physicalEdges",rows},{"faces",faceRows},{"omittedEdges",omitted},
        {"movementFamily","common-positive-similarity"},
        {"sourceTopology","shared defining source vertex IDs; repeated source edge IDs counted once"},
        {"lengthEvaluation","adaptive OCCT original trimmed 3D source-curve arclength; refinement agreement, not a certified interval"}};
}

QJsonObject toleranceAffineEdgeModel(const TopoDS_Shape& root,const MaterialModel& material,
    const SourceFaceBoundaries& boundaries,const std::vector<const GeometryObject*>& faces){
    auto reject=[](const char* reason)->QJsonObject{return {{"applicable",false},{"reason",reason}};};
    if(material.regions.size()!=1)return reject("requires exactly one source-owned solid");
    const auto& region=material.regions.cbegin().value();
    if(!region.failure.isEmpty()||region.solid.IsNull()||!BRepCheck_Analyzer(region.solid).IsValid())
        return reject("source-owned solid is unavailable or invalid");
    if(root.IsNull()||!BRepCheck_Analyzer(root).IsValid())return reject("visible model is invalid");
    QSet<QString> supplied;
    for(const auto* face:faces){
        if(!face||face->shape.IsNull()||face->shape.ShapeType()!=TopAbs_FACE)
            return reject("source face is not a single complete face");
        if(!BRepCheck_Analyzer(face->shape).IsValid())return reject("source face is invalid");
        if(BRepAdaptor_Surface(TopoDS::Face(face->shape)).GetType()!=GeomAbs_Plane)
            return reject("affine fallback supports only planar source faces");
        supplied.insert(face->id);
    }
    if(supplied!=region.faces)return reject("model contains faces outside its one source-owned solid");
    QMap<QString,TopoDS_Edge> edges;
    for(const auto& id:region.faces){
        const auto boundary=boundaries.constFind(id);
        if(boundary==boundaries.cend()||!boundary->complete||boundary->occurrences.isEmpty())
            return reject("source face boundary is incomplete");
        for(auto entry=boundary->occurrences.cbegin();entry!=boundary->occurrences.cend();++entry){
            if(entry->isEmpty())return reject("source physical edge has no occurrence");
            for(const auto& edge:*entry){
                if(edge.IsNull())return reject("source physical edge is unavailable");
                if(edges.contains(entry.key())&&!edges.value(entry.key()).IsSame(edge))
                    return reject("source physical edge has inconsistent occurrences");
                edges.insert(entry.key(),edge);
            }
        }
    }
    auto length=[](const TopoDS_Edge& edge)->double{
        if(!BRepCheck_Analyzer(edge).IsValid()||BRep_Tool::Degenerated(edge))return -1;
        const BRepAdaptor_Curve curve(edge);
        if(curve.GetType()!=GeomAbs_Line)return -1;
        // OCCT integrates the finite trimmed curve, not a vertex-to-vertex
        // surrogate. For this supported straight-edge domain it is analytic.
        GProp_GProps properties;BRepGProp::LinearProperties(edge,properties);
        const double value=properties.Mass();
        return std::isfinite(value)&&value>0?value:-1;
    };
    QJsonArray rows;double longest=0;
    for(auto edge=edges.cbegin();edge!=edges.cend();++edge){
        const double value=length(edge.value());
        if(value<=0)return reject("requires finite nondegenerate straight physical source edges");
        longest=std::max(longest,value);
        rows.append(QJsonObject{{"id",edge.key()},{"lengthMm",value}});
    }
    if(rows.isEmpty())return reject("no positive-length physical source edges");
    // The assembled material may contain repaired edge occurrences. Constrain
    // those too; never let a shorter source edge relax the global strain bound.
    TopTools_IndexedMapOfShape solidEdges,solidFaces;
    TopExp::MapShapes(region.solid,TopAbs_EDGE,solidEdges);
    TopExp::MapShapes(region.solid,TopAbs_FACE,solidFaces);
    for(int i=1;i<=solidFaces.Extent();++i)
        if(BRepAdaptor_Surface(TopoDS::Face(solidFaces(i))).GetType()!=GeomAbs_Plane)
            return reject("assembled solid has a nonplanar face");
    for(int i=1;i<=solidEdges.Extent();++i){
        const double value=length(TopoDS::Edge(solidEdges(i)));
        if(value<=0)return reject("assembled solid has a curved or degenerate edge");
        longest=std::max(longest,value);
    }
    return {{"applicable",true},{"solidId",material.regions.cbegin().key()},
        {"faceCount",int(faces.size())},{"physicalEdgeCount",edges.size()},
        {"assembledEdgeCount",solidEdges.Extent()},{"maximumEdgeLengthMm",longest},{"physicalEdges",rows},
        {"lengthEvaluation","OCCT trimmed straight-curve arc length; numerical geometry, not an interval certificate"}};
}

QJsonObject toleranceAxialEdgeModel(const GeometryObject& left,const GeometryObject& right,
    const TopoDS_Shape& root,const MaterialModel& material,const SourceFaceBoundaries& boundaries,
    const std::vector<const GeometryObject*>& faces){
    auto reject=[](const char* reason)->QJsonObject{return {{"applicable",false},{"reason",reason}};};
    const auto leftFace=descriptorFace(left),rightFace=descriptorFace(right);
    const BRepAdaptor_Surface a(leftFace),b(rightFace);
    if(a.GetType()!=GeomAbs_Plane||b.GetType()!=GeomAbs_Plane)
        return reject("axial station model requires two planar faces");
    const auto axis=vector(a.Plane().Axis().Direction().XYZ());
    if(!zero(cross(axis,vector(b.Plane().Axis().Direction().XYZ()))))
        return reject("queried planes are not exactly parallel");
    const auto eligible=toleranceAffineEdgeModel(root,material,boundaries,faces);
    if(!eligible.value("applicable").toBool())return eligible;
    const Rational normSquared=dot(axis,axis);
    const double axisNorm=std::sqrt(normSquared.convert_to<double>());
    if(!std::isfinite(axisNorm)||!(axisNorm>0))return reject("unresolved axial direction");
    const Rational leftHeight=dot(axis,vector(a.Plane().Location().XYZ()));
    const Rational rightHeight=dot(axis,vector(b.Plane().Location().XYZ()));
    QMap<QString,Rational> vertexHeights;
    QMap<QString,std::pair<QString,QString>> edgeVertices;
    std::map<Rational,int> stations;
    bool hasLeft=false,hasRight=false;
    for(const auto* face:faces){
        hasLeft=hasLeft||face->id==left.id;hasRight=hasRight||face->id==right.id;
        const BRepAdaptor_Surface surface(TopoDS::Face(face->shape));
        const auto normal=vector(surface.Plane().Axis().Direction().XYZ());
        const bool horizontal=zero(cross(axis,normal));
        if(!horizontal&&dot(axis,normal)!=0)
            return reject("source face is oblique to the axial station direction");
        const Rational faceHeight=dot(axis,vector(surface.Plane().Location().XYZ()));
        const auto& boundary=boundaries[face->id];
        for(auto entry=boundary.occurrences.cbegin();entry!=boundary.occurrences.cend();++entry){
            const auto endpoints=boundary.endpointVertices.value(entry.key());
            if(endpoints.size()!=2||endpoints[0].isEmpty()||endpoints[1].isEmpty())
                return reject("source endpoint identities unavailable for axial stations");
            for(const auto& vertexId:endpoints){
                const auto position=boundary.vertexPositions.constFind(vertexId);
                if(position==boundary.vertexPositions.cend())return reject("source vertex position unavailable for axial stations");
                const Rational height=dot(axis,vector(position->XYZ()));
                if(vertexHeights.contains(vertexId)&&vertexHeights.value(vertexId)!=height)
                    return reject("source vertex has inconsistent axial positions");
                if(horizontal&&height!=faceHeight)
                    return reject("source vertex is not exactly on its horizontal source plane");
                vertexHeights[vertexId]=height;stations.emplace(height,0);
            }
            const auto pair=std::make_pair(endpoints[0],endpoints[1]);
            if(edgeVertices.contains(entry.key())&&edgeVertices.value(entry.key())!=pair)
                return reject("source edge endpoint definitions disagree");
            edgeVertices[entry.key()]=pair;
            const auto p=vector(boundary.vertexPositions.value(endpoints[0]).XYZ());
            const auto q=vector(boundary.vertexPositions.value(endpoints[1]).XYZ());
            const auto chord=subtract(q,p);
            const BRepAdaptor_Curve curve(entry->first());
            const auto direction=vector(curve.Line().Direction().XYZ());
            // These are exact checks on stored binary parameters. No tolerance
            // turns an oblique edge into an invariant horizontal/axial edge.
            if(zero(chord)||!zero(cross(chord,direction)))
                return reject("source line and endpoint chord are not exactly consistent");
            if(!zero(cross(axis,direction))&&dot(axis,direction)!=0)
                return reject("source edge is oblique to the axial station direction");
            const Rational firstHeight=dot(axis,vector(curve.Value(curve.FirstParameter()).XYZ()));
            const Rational lastHeight=dot(axis,vector(curve.Value(curve.LastParameter()).XYZ()));
            const Rational sourceFirst=vertexHeights.value(endpoints[0]),sourceLast=vertexHeights.value(endpoints[1]);
            if(!((firstHeight==sourceFirst&&lastHeight==sourceLast)
                ||(firstHeight==sourceLast&&lastHeight==sourceFirst)))
                return reject("trimmed source curve endpoint heights disagree with source vertex stations");
        }
    }
    if(!hasLeft||!hasRight||!stations.count(leftHeight)||!stations.count(rightHeight))
        return reject("queried source planes do not have established axial stations");
    QJsonArray heights;int index=0;
    for(auto& station:stations){station.second=index++;
        const double height=station.first.convert_to<double>()/axisNorm;
        if(!std::isfinite(height))return reject("nonfinite axial station height");
        if(!heights.isEmpty()&&!(height>heights.last().toDouble()))
            return reject("distinct axial stations cannot be numerically resolved");
        heights.append(height);
    }
    QJsonArray edgeRows;
    for(auto edge=edgeVertices.cbegin();edge!=edgeVertices.cend();++edge){
        int from=stations.at(vertexHeights.value(edge->first)),to=stations.at(vertexHeights.value(edge->second));
        if(from>to)std::swap(from,to);
        edgeRows.append(QJsonObject{{"edgeId",edge.key()},{"fromStation",from},{"toStation",to}});
    }
    const double signedGap=(rightHeight-leftHeight).convert_to<double>()/axisNorm;
    gp_Trsf projection;projection.SetTranslation(gp_Vec(a.Plane().Axis().Direction())*(-signedGap/axisNorm));
    // Both projected trims now lie in the same plane. This directly measures
    // the invariant in-plane gap, avoiding cancellation in d*d - normalGap^2.
    BRepBuilderAPI_Transform projected(rightFace,projection,true);
    BRepExtrema_DistShapeShape separation(leftFace,projected.Shape());
    if(!separation.IsDone()||separation.NbSolution()==0||!std::isfinite(separation.Value()))
        return reject("in-plane trimmed distance could not be resolved");
    return {{"applicable",true},{"stationHeightsMm",heights},{"leftStation",stations.at(leftHeight)},
        {"rightStation",stations.at(rightHeight)},{"inPlaneGapMm",separation.Value()},{"axialEdges",edgeRows},
        {"movementFamily","common-monotone-piecewise-axial-map"},
        {"ordering","all consecutive moved station heights must remain strictly increasing"},
        {"endpointInterpretation","infimum/supremum if a monotonicity boundary is approached"},
        {"geometryCondition","exact stored-parameter planar horizontal/vertical faces and straight horizontal/axial edges"}};
}

QJsonObject toleranceApproxDistanceGeometry(const GeometryObject& left,const GeometryObject& right,double nominal){
    QJsonObject result{{"family","distance"},{"nominal",nominal},
        {"left",toleranceFaceDescriptor(left)},{"right",toleranceFaceDescriptor(right)},
        {"witnessCoverage","occt-returned-minimizers"},{"uniqueMinimumEstablished",false},
        {"witnessStatus","solver-unresolved"},{"witnesses",QJsonArray{}}};
    // At contact the Euclidean norm has no unique signed direction. Keep the
    // nominal result and omit sensitivities instead of inventing a normal.
    if(nominal<=Precision::Confusion()){
        result.insert("witnessStatus","zero-or-unresolved-separation");
        return result;
    }
    const auto a=descriptorFace(left),b=descriptorFace(right);
    try{
        BRepExtrema_DistShapeShape extrema(a,b);
        if(!extrema.IsDone()||extrema.NbSolution()==0)return result;
        const double roundoff=64*std::numeric_limits<double>::epsilon()*std::max(1.0,nominal);
        const double residual=std::max(Precision::Confusion(),roundoff);
        if(!std::isfinite(extrema.Value())||std::abs(extrema.Value()-nominal)>residual)return result;
        const BRepAdaptor_Surface first(a),second(b);
        std::optional<CommonDirection> common;
        try{common=attainedCarrierBound(left,right);}catch(const std::exception&){}
        // Solver consistency only: the geometric bound and actual trim witness
        // above establish the branch, never agreement of rounded distances.
        if(common&&std::abs(common->gap-nominal)>residual)common.reset();
        if(common)result.insert("directionCertificate","attained-analytic-carrier-bound");
        QJsonArray witnesses;
        for(int i=1;i<=extrema.NbSolution();++i){
            const auto p=extrema.PointOnShape1(i),q=extrema.PointOnShape2(i);
            const gp_Vec separation(p,q);
            const double length=separation.Magnitude();
            QJsonObject witness{{"pointLeft",coordinates(p.XYZ())},{"pointRight",coordinates(q.XYZ())}};
            if(std::isfinite(length)&&length>Precision::Confusion()&&std::abs(length-nominal)<=residual){
                const gp_Vec rawDirection=separation/length;
                const gp_Vec direction=common?common->direction:rawDirection;
                witness.insert("direction",coordinates(direction.XYZ()));
                if(common)witness.insert("rawDirection",coordinates(rawDirection.XYZ()));
                // Fixed-UV radial motion applies at trim edges and vertices too;
                // no coaxiality, overlap or interior-extremum shortcut is used.
                radiusDerivative(witness,"radiusDerivativeLeft",first,p,direction,-1);
                radiusDerivative(witness,"radiusDerivativeRight",second,q,direction,1);
                if(common&&common->cylinderLeft)witness.insert("radiusDerivativeLeft",-1.0);
                if(common&&common->cylinderRight)witness.insert("radiusDerivativeRight",-1.0);
            }
            witnesses.append(witness);
        }
        result.insert("witnesses",witnesses);
        result.insert("witnessStatus","resolved");
    }catch(const Standard_Failure&){
        // A missing derivative does not invalidate an already computed nominal.
    }
    return result;
}
