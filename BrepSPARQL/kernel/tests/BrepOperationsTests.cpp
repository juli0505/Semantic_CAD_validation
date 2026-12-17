#include "backend/BrepOperations.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <BRep_Builder.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TopoDS.hxx>
#include <TopExp_Explorer.hxx>
#include <sstream>
#include <iostream>
#include <cmath>
#include <gp_Circ.hxx>
#include <gp_Sphere.hxx>

namespace {
int count=0,failures=0;
void check(bool value,const char* text){count++;if(!value){failures++;std::cerr<<"FAIL "<<text<<'\n';}}
GeometryObject node(const TopoDS_Shape& s){GeometryObject x;x.shape=s;return x;}
GeometryObject pt(double x,double y,double z){GeometryObject p;p.point=gp_Pnt(x,y,z);return p;}
GeometryObject dir(double x,double y,double z){GeometryObject p;p.direction=gp_Dir(x,y,z);return p;}
QJsonObject call(const QString& op,std::initializer_list<const GeometryObject*> values,const TopoDS_Shape* root=nullptr,double factor=1){
    std::vector<BrepOperand> args;for(auto v:values)args.push_back({v,root});return BrepOperations::evaluate(op,args,factor);
}
double num(const QString& op,std::initializer_list<const GeometryObject*> values){return call(op,values).value("value").toDouble();}
bool flag(const QString& op,std::initializer_list<const GeometryObject*> values,const TopoDS_Shape* root=nullptr,double factor=1){return call(op,values,root,factor).value("value").toBool();}
void near(double a,double b,const char* text){check(std::abs(a-b)<1e-8,text);}
template<class F>void error(F f,const char* text,const char* category="TypeError"){
    try{f();check(false,text);}catch(const std::exception& e){check(std::string(e.what()).find(category)!=std::string::npos,text);}
}
TopoDS_Face rectangle(double z,double x0=0,double y0=0,double dx=10,double dy=8){
    BRepBuilderAPI_MakePolygon p;p.Add(gp_Pnt(x0,y0,z));p.Add(gp_Pnt(x0+dx,y0,z));p.Add(gp_Pnt(x0+dx,y0+dy,z));p.Add(gp_Pnt(x0,y0+dy,z));p.Close();return BRepBuilderAPI_MakeFace(p.Wire()).Face();
}
}
int main(){
 try{
    const double pi=std::acos(-1.0);
    auto p=pt(0,0,0),q=pt(3,4,0),origin=pt(5,4,0),inside=pt(2,2,0),above=pt(2,2,1);
    auto flat=node(rectangle(0)),raised=node(rectangle(3));
    auto circle=BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,0),gp_Dir(0,0,1)),1)).Edge();
    auto wire=BRepBuilderAPI_MakeWire(circle).Wire();wire.Reverse();BRepBuilderAPI_MakeFace hole(rectangle(0));hole.Add(wire);auto holed=node(hole.Face());
    auto circleNode=node(circle);
    near(num("minDistance",{&p,&q}),5,"point distance");
    near(num("minDistance",{&above,&flat}),1,"point to trimmed face");
    near(num("minDistance",{&origin,&holed}),1,"distance respects face hole");
    near(num("minDistance",{&flat,&raised}),3,"face distance");
    near(num("area",{&holed}),80-pi,"area includes inner loop");
    check(flag("in",{&inside,&holed}),"point in trimmed face");
    check(!flag("in",{&origin,&holed}),"point in hole is outside");
    check(!flag("in",{&above,&holed}),"off-support point is outside");
    check(flag("in",{&circleNode,&holed}),"boundary edge is contained in face");
    check(flag("intersects",{&flat,&holed}),"overlapping faces intersect");
    check(!flag("intersects",{&flat,&raised}),"separated faces do not intersect");
    auto box=BRepPrimAPI_MakeBox(2,3,4).Shape();auto body=node(box);
    std::ostringstream before;BRepTools::Write(box,before);
    near(num("volume",{&body}),24,"box volume");
    TopExp_Explorer shells(box,TopAbs_SHELL);auto shell=node(shells.Current());near(num("volume",{&shell}),24,"closed-shell volume");
    auto ip=pt(1,1,1),op=pt(5,1,1),bp=pt(0,1,1);
    check(flag("in",{&ip,&body}),"point in solid");check(flag("in",{&bp,&body}),"solid boundary included");check(!flag("in",{&op,&body}),"point outside solid");
    check(!flag("in",{&ip,&shell}),"shell point set is its boundary, distinct from solid interior");
    auto dx=dir(1,0,0),dz=dir(0,0,1),nz=dir(0,0,-1);
    near(num("minAngle",{&dx,&flat}),0,"line-plane angle");near(num("minAngle",{&dz,&flat}),pi/2,"normal-plane angle");
    near(num("minAngle",{&dz,&nz}),0,"axis angle ignores sign");near(num("minAngle",{&circleNode,&flat}),0,"circle normal is plane-like");
    check(flag("parallel",{&flat,&raised}),"plane parallelism");check(flag("orthogonal",{&dz,&flat}),"axis orthogonal to plane");
    auto secondCircle=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,9),gp_Dir(0,0,-1)),2)).Edge());
    check(flag("concentric",{&circleNode,&secondCircle}),"latest concentric means coaxial, not same center");
    check(!flag("concentric",{&flat,&raised}),"planes have no revolution axes");
    auto ex=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(2,0,0)).Edge());
    auto ey=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,1),gp_Pnt(0,2,1)).Edge());
    auto ey0=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(0,2,0)).Edge());
    check(flag("skew",{&ex,&ey}),"skew supporting lines");check(!flag("skew",{&ex,&ey0}),"intersecting lines not skew");check(!flag("skew",{&ex,&circleNode}),"nonlinear edge not skew");
    check(flag("coplanar",{&circleNode,&inside}),"circle and in-plane point");check(!flag("coplanar",{&circleNode,&above}),"circle and off-plane point");
    check(flag("projOverlap",{&holed,&raised}),"projected overlap preserves trimmed faces");
    auto far=node(rectangle(3,20,20));check(!flag("projOverlap",{&holed,&far}),"disjoint projections");
    check(flag("asymptotic",{&ex,&flat}),"line on plane asymptotic");
    check(flag("asymptotic",{&circleNode,&flat}),"curved planar edge asymptotic");
    auto sphere=BRepPrimAPI_MakeSphere(2).Face();auto sf=node(sphere),sr=node(sphere.Reversed());
    check(flag("convex",{&sf}),"outer sphere convex");check(!flag("concave",{&sf}),"outer sphere not concave");check(flag("concave",{&sr}),"reversed sphere concave");
    check(!flag("convex",{&flat})&&!flag("concave",{&flat}),"plane is neither strictly curved convex nor concave");
    auto cone=BRepPrimAPI_MakeCone(2,0,3).Shape();
    for(TopExp_Explorer e(cone,TopAbs_FACE);e.More();e.Next())if(BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType()==GeomAbs_Cone){
        auto conical=node(e.Current());check(flag("convex",{&conical}),"convex cone includes its apex closure");
    }
    for(TopExp_Explorer e(sphere,TopAbs_EDGE);e.More();e.Next())if(!BRep_Tool::Degenerated(TopoDS::Edge(e.Current()))){
        auto boundary=node(e.Current());check(!flag("asymptotic",{&boundary,&sf}),"sphere has no regular asymptotic boundary curve");break;
    }
    check(!flag("parallel",{&sf,&flat}),"varying sphere normal has no singleton direction");
    near(num("minAngle",{&sf,&flat}),0,"full sphere normal field includes plane normal");
    auto cap=node(BRepBuilderAPI_MakeFace(gp_Sphere(gp_Ax3(gp_Pnt(0,0,0),gp_Dir(0,0,1)),2),0,2*pi,pi/4,pi/2).Face());
    near(num("minAngle",{&cap,&dz}),pi/4,"trimmed sphere-axis angle uses whole actual cap");
    near(num("minAngle",{&cap,&dx}),0,"trimmed sphere normal field has perpendicular horizontal direction");
    auto smallCap=node(BRepBuilderAPI_MakeFace(gp_Sphere(gp_Ax3(gp_Pnt(0,0,0),gp_Dir(0,0,1)),2),0,2*pi,pi/3,pi/2).Face());
    gp_Trsf rotation;rotation.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(0,1,0)),pi/2);auto rotatedCap=node(BRepBuilderAPI_Transform(smallCap.shape,rotation,true).Shape());
    near(num("minAngle",{&smallCap,&rotatedCap}),pi/6,"two spherical Gauss maps reduce to trimmed face distances");
    TColgp_Array1OfPnt poles(1,3);poles.SetValue(1,gp_Pnt(0,0,0));poles.SetValue(2,gp_Pnt(1,1,0));poles.SetValue(3,gp_Pnt(2,0,0));
    TColStd_Array1OfReal knots(1,2);knots.SetValue(1,0);knots.SetValue(2,1);TColStd_Array1OfInteger mult(1,2);mult.SetValue(1,3);mult.SetValue(2,3);
    GeometryObject spline;spline.curve=new Geom_BSplineCurve(poles,knots,mult,2);
    error([&]{num("minAngle",{&spline,&dx});},"unresolved general tangent-field minimum is explicit","IndeterminateGeometry");
    error([&]{flag("parallel",{&spline,&dx});},"unestablished singleton property is not guessed false","IndeterminateGeometry");
    error([&]{num("area",{&ex});},"area on edge is type error");error([&]{num("volume",{&flat});},"volume on face is type error");error([&]{num("minAngle",{&p,&flat});},"point angle is type error");
    std::vector<GeometryObject> faces;
    for(TopExp_Explorer e(box,TopAbs_FACE);e.More();e.Next())faces.push_back(node(e.Current()));
    bool adjacent=false,opposite=false;
    for(size_t i=1;i<faces.size();i++){
        if(flag("parallel",{&faces[0],&faces[i]})){check(flag("connected",{&faces[0],&faces[i]},&box),"opposite box faces connected through material");opposite=true;}
        else{check(flag("convex",{&faces[0],&faces[i]}),"box adjacent dihedral convex");check(!flag("concave",{&faces[0],&faces[i]}),"box adjacent dihedral not concave");check(!flag("tangent",{&faces[0],&faces[i]}),"box adjacent faces not tangent");adjacent=true;}
    }
    check(adjacent&&opposite,"box relation fixtures exercised");
    auto touching=node(rectangle(0,10,0));check(!flag("connected",{&flat,&touching},&box),"coplanar touching faces are not material-connected");
    BRepBuilderAPI_Sewing sew;sew.Add(flat.shape);sew.Add(touching.shape);sew.Perform();std::vector<GeometryObject> flatPair;
    for(TopExp_Explorer e(sew.SewedShape(),TopAbs_FACE);e.More();e.Next())flatPair.push_back(node(e.Current()));
    check(flatPair.size()==2,"flat pair fixture");check(flag("tangent",{&flatPair[0],&flatPair[1]}),"coplanar adjacent faces tangent");
    check(!flag("convex",{&flatPair[0],&flatPair[1]})&&!flag("concave",{&flatPair[0],&flatPair[1]}),"flat dihedral neither convex nor concave");
    auto lpart=BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(2,1,1).Shape(),BRepPrimAPI_MakeBox(1,2,1).Shape()).Shape();std::vector<GeometryObject> notch;
    for(TopExp_Explorer e(lpart,TopAbs_FACE);e.More();e.Next()){
        GProp_GProps props;BRepGProp::SurfaceProperties(e.Current(),props);auto c=props.CentreOfMass();
        if(c.Distance(gp_Pnt(1,1.5,.5))<1e-8||c.Distance(gp_Pnt(1.5,1,.5))<1e-8)notch.push_back(node(e.Current()));
    }
    check(notch.size()==2,"L corner fixture");check(flag("concave",{&notch[0],&notch[1]}),"L corner has concave dihedral");check(!flag("convex",{&notch[0],&notch[1]}),"L corner not convex");
    auto a=pt(-1,0,0),b=pt(1,0,0),z=pt(0,0,.9);
    check(flag("withinZone",{&z,&a,&b}),"two-point minimum enclosing sphere");check(!flag("withinZone",{&z,&a,&b},nullptr,.5),"zone scale factor");
    auto ta=pt(1,1,1),tb=pt(1,-1,-1),tc=pt(-1,1,-1),td=pt(-1,-1,1),tz=pt(0,0,1.7);
    check(flag("withinZone",{&tz,&ta,&tb,&tc,&td}),"tetrahedron minimum enclosing sphere");
    error([&]{flag("withinZone",{&p,&sf});},"curved reference zone requires established global bound","IndeterminateGeometry");
    TColgp_Array2OfPnt surfacePoles(1,3,1,3);
    for(int i=1;i<=3;i++)for(int j=1;j<=3;j++)surfacePoles(i,j)=gp_Pnt(i-1,j-1,(i==2&&j==2)?20:0);
    auto bulge=BRepBuilderAPI_MakeFace(new Geom_BezierSurface(surfacePoles),1e-7).Face();
    TopoDS_Compound mixed;BRep_Builder builder;builder.MakeCompound(mixed);builder.Add(mixed,bulge);auto curvedReference=node(mixed);
    error([&]{flag("withinZone",{&above,&curvedReference});},"straight boundary edges do not bound a curved reference interior","IndeterminateGeometry");
    std::ostringstream after;BRepTools::Write(box,after);check(before.str()==after.str(),"operations preserve borrowed geometry");
 }catch(const std::exception& e){std::cerr<<"UNEXPECTED "<<e.what()<<'\n';failures++;}
 catch(const Standard_Failure& e){std::cerr<<"OCC "<<e.GetMessageString()<<'\n';failures++;}
 std::cout<<"Native assertions: "<<count<<", failures: "<<failures<<'\n';return failures?1:0;
}
