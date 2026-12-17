#include "backend/ToleranceGeometry.h"
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <Geom_BezierCurve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Trsf.hxx>
#include <cmath>
#include <iostream>

namespace {
int assertions=0,failures=0;
void check(bool value,const char* label){++assertions;if(!value){++failures;std::cerr<<"FAIL "<<label<<'\n';}}
void near(double value,double expected,const char* label){check(std::abs(value-expected)<1e-9,label);}
struct Model {
    TopoDS_Shape shape;
    SourceFaceBoundaries boundaries;
    MaterialModel material;
    std::vector<GeometryObject> faces;
    explicit Model(const TopoDS_Shape& value):shape(value){
        if(value.ShapeType()==TopAbs_SOLID)material.regions["solid"].solid=TopoDS::Solid(value);
        TopTools_IndexedMapOfShape fs,es,vs;
        TopExp::MapShapes(value,TopAbs_FACE,fs);TopExp::MapShapes(value,TopAbs_EDGE,es);TopExp::MapShapes(value,TopAbs_VERTEX,vs);
        for(int i=1;i<=fs.Extent();++i){
            GeometryObject face;face.id="f"+QString::number(i);face.kind="Face";face.shape=fs(i);faces.push_back(face);
            material.regions["solid"].faces.insert(face.id);
            for(TopExp_Explorer e(fs(i),TopAbs_EDGE);e.More();e.Next()){
                const auto edge=TopoDS::Edge(e.Current());const auto id="e"+QString::number(es.FindIndex(edge));
                boundaries[face.id].occurrences[id].append(edge);
                TopoDS_Vertex a,b;TopExp::Vertices(edge,a,b);
                boundaries[face.id].endpointVertices[id]=QStringList{"v"+QString::number(vs.FindIndex(a)),"v"+QString::number(vs.FindIndex(b))};
                boundaries[face.id].vertexPositions["v"+QString::number(vs.FindIndex(a))]=BRep_Tool::Pnt(a);
                boundaries[face.id].vertexPositions["v"+QString::number(vs.FindIndex(b))]=BRep_Tool::Pnt(b);
            }
        }
    }
    QJsonObject inspect(){std::vector<const GeometryObject*> args;for(const auto& f:faces)args.push_back(&f);
        return tolerancePhysicalEdgeModel(boundaries,args);}
    QJsonObject axial(const GeometryObject& a,const GeometryObject& b){std::vector<const GeometryObject*> args;for(const auto& f:faces)args.push_back(&f);
        return toleranceAxialEdgeModel(a,b,shape,material,boundaries,args);}
};
double edgeLength(const TopoDS_Shape& edge){GProp_GProps p;BRepGProp::LinearProperties(edge,p);return p.Mass();}
TopoDS_Shape stepped(double middle=2,double upper=5,double top=9){
    BRepBuilderAPI_MakePolygon wire;
    for(const auto& p:std::vector<gp_Pnt>{{0,0,0},{30,0,0},{30,0,middle},{20,0,middle},{20,0,upper},{10,0,upper},{10,0,top},{0,0,top}})wire.Add(p);
    wire.Close();return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(),gp_Vec(0,7,0)).Shape();
}
}
int main(){try{
    Model box(BRepPrimAPI_MakeBox(10,8,6).Shape());const auto result=box.inspect();
    check(result.value("applicable").toBool()&&result.value("complete").toBool(),"complete box source graph available");
    check(result.value("physicalEdges").toArray().size()==12,"shared source edges are unique");
    check(result.value("faces").toArray().size()==6,"all source face memberships retained");
    const GeometryObject *bottom=nullptr,*top=nullptr,*side=nullptr;
    for(const auto& face:box.faces){const auto plane=BRepAdaptor_Surface(TopoDS::Face(face.shape)).Plane();
        if(std::abs(plane.Axis().Direction().Z())==1){if(plane.Location().Z()==0)bottom=&face;else top=&face;}
        else side=&face;
    }
    check(bottom&&top&&side,"independent axial operand selection");
    if(bottom&&top&&side){
        const auto axial=box.axial(*bottom,*top);
        check(axial.value("applicable").toBool(),"orthogonal box admits propagated finite axial model");
        check(axial.value("stationHeightsMm").toArray().size()==2,"box has two axial stations");
        near(axial.value("inPlaneGapMm").toDouble(),0,"opposite box face projections overlap");
        int spanning=0;for(const auto& value:axial.value("axialEdges").toArray()){
            const auto row=value.toObject();if(row.value("fromStation")!=row.value("toStation"))++spanning;
        }check(spanning==4,"four axial box edges constrain shared station displacement");
        const auto reverse=box.axial(*top,*bottom);
        check(reverse.value("applicable").toBool(),"reversed axial query remains supported");
        check(!box.axial(*bottom,*side).value("applicable").toBool(),"nonparallel query is explicitly unsupported by axial model");
        const auto saved=box.boundaries;QString altered;
        TopoDS_Edge displaced;
        for(auto f=box.boundaries.cbegin();f!=box.boundaries.cend()&&altered.isEmpty();++f)
            for(auto e=f->endpointVertices.cbegin();e!=f->endpointVertices.cend();++e){
                auto p=f->vertexPositions.value(e.value()[0]),q=f->vertexPositions.value(e.value()[1]);
                if(p.Z()!=q.Z()){
                    p.SetZ(p.Z()+1e-8);q.SetZ(q.Z()+1e-8);
                    displaced=BRepBuilderAPI_MakeEdge(p,q).Edge();altered=e.key();break;
                }
            }
        for(auto f=box.boundaries.begin();f!=box.boundaries.end();++f)if(f->occurrences.contains(altered))
            for(auto& occurrence:f->occurrences[altered])occurrence=displaced;
        const auto mismatched=box.axial(*bottom,*top);
        check(!mismatched.value("applicable").toBool(),"curve versus source vertex height mismatch is not tolerance-inflated into an axial law");
        check(mismatched.value("reason").toString().contains("endpoint heights"),"axial rejection identifies actual trimmed source curve mismatch");
        box.boundaries=saved;
    }
    for(const auto& value:result.value("physicalEdges").toArray()){
        const auto row=value.toObject();const auto length=row.value("lengthMm").toDouble();
        check(length==6||length==8||length==10,"original straight source arclength");
        check(row.value("faceIds").toArray().size()==2,"source edge belongs to two faces once");
        check(!row.value("startVertexId").toString().isEmpty()&&!row.value("endVertexId").toString().isEmpty(),"source endpoints retained");
    }
    Model cylinder(BRepPrimAPI_MakeCylinder(5,12).Shape());const auto curved=cylinder.inspect();
    check(curved.value("applicable").toBool()&&curved.value("complete").toBool(),"curved solid supports common similarity");
    check(curved.value("physicalEdges").toArray().size()==3,"repeated cylinder seam counted once");
    int circular=0;
    for(const auto& value:curved.value("physicalEdges").toArray()){
        const auto row=value.toObject();
        if(row.value("startVertexId")==row.value("endVertexId")){
            ++circular;near(row.value("lengthMm").toDouble(),10*std::acos(-1.0),"closed circular arclength is not a zero endpoint chord");
        }else near(row.value("lengthMm").toDouble(),12,"straight seam source length");
    }
    check(circular==2,"both circular source edges keep their self-loop identities");
    TColgp_Array1OfPnt poles(1,3);poles(1)=gp_Pnt(0,0,0);poles(2)=gp_Pnt(.5,0,0);poles(3)=gp_Pnt(1,1,0);
    Handle(Geom_BezierCurve) parabola=new Geom_BezierCurve(poles);
    BRepBuilderAPI_MakeWire wire(BRepBuilderAPI_MakeEdge(parabola).Edge(),BRepBuilderAPI_MakeEdge(gp_Pnt(1,1,0),gp_Pnt(0,0,0)).Edge());
    Model spline(BRepBuilderAPI_MakeFace(wire.Wire()).Face());const auto splineResult=spline.inspect();
    check(splineResult.value("complete").toBool(),"non-solid freeform source face supports common similarity");
    bool parabolaFound=false;for(const auto& value:splineResult.value("physicalEdges").toArray()){
        const double length=value.toObject().value("lengthMm").toDouble();
        if(std::abs(length-std::sqrt(2.0))>1e-8){near(length,std::sqrt(5.0)/2+std::asinh(2.0)/4,"freeform parabola arc agrees with independent integral");parabolaFound=true;}
    }check(parabolaFound,"curved source edge retained without analytic carrier restriction");
    Model stairs(stepped());const GeometryObject *low=nullptr,*high=nullptr;
    for(const auto& face:stairs.faces){const auto p=BRepAdaptor_Surface(TopoDS::Face(face.shape)).Plane();
        if(std::abs(p.Axis().Direction().Z())==1){if(p.Location().Z()==0)low=&face;if(p.Location().Z()==9)high=&face;}}
    check(low&&high,"stepped polyhedron horizontal source operands found");
    if(low&&high){const auto axial=stairs.axial(*low,*high);
        check(axial.value("applicable").toBool(),"stepped polyhedron admits serial axial stations");
        check(axial.value("stationHeightsMm").toArray().size()==4,"all four serial source height stations retained");
        bool spanning=false;for(const auto& value:axial.value("axialEdges").toArray()){
            const auto row=value.toObject();if(row.value("fromStation").toInt()==0&&row.value("toStation").toInt()==3)spanning=true;
        }check(spanning,"spanning source edges constrain summed serial height changes");
    }
    // Independent finite whole-solid construction moves each shared height
    // station once. Serial and spanning edge changes obey the same +/-0.1 law.
    Model movedStairs(stepped(2.04,4.97,9.06));
    check(BRepCheck_Analyzer(movedStairs.shape).IsValid(),"finite nonuniform axial station motion preserves solid validity");
    TopTools_IndexedMapOfShape beforeEdges,afterEdges;
    TopExp::MapShapes(stairs.shape,TopAbs_EDGE,beforeEdges);TopExp::MapShapes(movedStairs.shape,TopAbs_EDGE,afterEdges);
    check(beforeEdges.Extent()==afterEdges.Extent(),"station motion preserves complete edge topology");
    for(int i=1;i<=beforeEdges.Extent();++i)
        check(std::abs(edgeLength(afterEdges(i))-edgeLength(beforeEdges(i)))<=.1+1e-9,"every finite moved staircase edge satisfies its arclength tolerance");
    const GeometryObject *middleFace=nullptr,*movedMiddle=nullptr,*movedTop=nullptr;
    for(const auto& face:stairs.faces){const auto p=BRepAdaptor_Surface(TopoDS::Face(face.shape)).Plane();
        if(std::abs(p.Axis().Direction().Z())==1&&p.Location().Z()==2)middleFace=&face;}
    for(const auto& face:movedStairs.faces){const auto p=BRepAdaptor_Surface(TopoDS::Face(face.shape)).Plane();
        if(std::abs(p.Axis().Direction().Z())==1){if(std::abs(p.Location().Z()-2.04)<1e-12)movedMiddle=&face;if(std::abs(p.Location().Z()-9.06)<1e-12)movedTop=&face;}}
    check(middleFace&&movedMiddle&&movedTop,"independent nonoverlapping horizontal trims selected");
    if(middleFace&&high&&movedMiddle&&movedTop){
        const auto axial=stairs.axial(*middleFace,*high);
        check(axial.value("applicable").toBool(),"separated horizontal trims retain axial model");
        near(axial.value("inPlaneGapMm").toDouble(),10,"direct projected trim gap agrees with analytic separation");
        BRepExtrema_DistShapeShape measured(movedMiddle->shape,movedTop->shape);
        check(measured.IsDone()&&measured.NbSolution()>0,"finite shifted trimmed distance solver completes");
        near(measured.Value(),std::sqrt(100+7.02*7.02),"nonuniform axial motion obeys finite Pythagorean distance law");
    }
    // Independent OCCT finite transformations check the declared general law.
    const double scale=1+.1/(10*std::acos(-1.0));gp_Trsf tr;tr.SetScale(gp_Pnt(3,4,5),scale);
    BRepBuilderAPI_Transform moved(cylinder.shape,tr,true);
    TopTools_IndexedMapOfShape edges;TopExp::MapShapes(cylinder.shape,TopAbs_EDGE,edges);
    for(int i=1;i<=edges.Extent();++i){
        const double original=edgeLength(edges(i)),actual=edgeLength(moved.ModifiedShape(edges(i)));
        near(actual,scale*original,"finite similarity scales every curved physical edge");
        check(std::abs(actual-original)<=.1+1e-9,"all transformed source edges satisfy default arclength bounds");
    }
    auto original=box.boundaries;
    const auto faceId=box.boundaries.firstKey(),edgeId=box.boundaries[faceId].occurrences.firstKey();
    box.boundaries[faceId].endpointVertices[edgeId]=QStringList{"distinct-v1","distinct-v2"};
    const auto conflict=box.inspect();check(!conflict.value("complete").toBool(),"contradictory source endpoints are rejected, never coordinate merged");
    check(!conflict.value("omittedEdges").toArray().isEmpty(),"endpoint omission explicitly reported");
    box.boundaries=original;box.boundaries[faceId].complete=false;
    const auto incomplete=box.inspect();check(!incomplete.value("complete").toBool(),"incomplete face boundary remains explicit");
    check(incomplete.value("physicalEdges").toArray().size()==12,"incomplete face does not erase usable graph records");
    box.boundaries=original;
    for(auto f=box.boundaries.begin();f!=box.boundaries.end();++f)f->endpointVertices.remove(edgeId);
    const auto absent=box.inspect();check(!absent.value("complete").toBool(),"missing source endpoint identities prevent complete graph claim");
    bool retained=false;for(const auto& value:absent.value("physicalEdges").toArray()){
        auto row=value.toObject();if(row.value("id").toString()==edgeId)retained=!row.value("valid").toBool()&&row.value("faceIds").toArray().size()==2;
    }check(retained,"invalid source edge retained for local coverage checks");
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
std::cout<<assertions<<" assertions, "<<failures<<" failures\n";return failures?1:0;}
