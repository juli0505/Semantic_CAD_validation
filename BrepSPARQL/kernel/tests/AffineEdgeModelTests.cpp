#include "backend/ToleranceGeometry.h"
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_GTrsf.hxx>
#include <gp_Mat.hxx>
#include <cmath>
#include <iostream>

namespace {
int assertions=0,failures=0;
void check(bool value,const char* label){++assertions;if(!value){++failures;std::cerr<<"FAIL "<<label<<'\n';}}
void near(double value,double expected,const char* label){check(std::abs(value-expected)<1e-10,label);}
struct Model {
    TopoDS_Shape root;
    MaterialModel material;
    SourceFaceBoundaries boundaries;
    std::vector<GeometryObject> objects;
    explicit Model(const TopoDS_Solid& shape):root(shape) {
        auto& region=material.regions["solid"];region.solid=shape;
        TopTools_IndexedMapOfShape faces,edges;TopExp::MapShapes(shape,TopAbs_FACE,faces);TopExp::MapShapes(shape,TopAbs_EDGE,edges);
        for(int i=1;i<=faces.Extent();++i){
            GeometryObject object;object.id="face"+QString::number(i);object.shape=faces(i);object.kind="Face";
            region.faces.insert(object.id);
            for(TopExp_Explorer edge(faces(i),TopAbs_EDGE);edge.More();edge.Next())
                boundaries[object.id].occurrences["edge"+QString::number(edges.FindIndex(edge.Current()))].append(TopoDS::Edge(edge.Current()));
            objects.push_back(object);
        }
    }
    QJsonObject inspect(){std::vector<const GeometryObject*> faces;for(const auto& object:objects)faces.push_back(&object);
        return toleranceAffineEdgeModel(root,material,boundaries,faces);}
};
double length(const TopoDS_Shape& shape){GProp_GProps p;BRepGProp::LinearProperties(shape,p);return p.Mass();}
gp_Vec normal(const TopoDS_Shape& shape){BRepAdaptor_Surface s(TopoDS::Face(shape));gp_Pnt p;gp_Vec u,v;
    s.D1((s.FirstUParameter()+s.LastUParameter())/2,(s.FirstVParameter()+s.LastVParameter())/2,p,u,v);return u.Crossed(v).Normalized();}
}
int main(){
    try {
        Model box(BRepPrimAPI_MakeBox(10,8,6).Solid());auto result=box.inspect();
        check(result.value("applicable").toBool(),"complete straight-edge box is eligible");
        check(result.value("physicalEdgeCount").toInt()==12,"physical edges counted once across face occurrences");
        near(result.value("maximumEdgeLengthMm").toDouble(),10,"full longest physical edge arc length");
        for(const auto& row:result.value("physicalEdges").toArray()) {
            double l=row.toObject().value("lengthMm").toDouble();check(l==6||l==8||l==10,"source lengths use actual box edges");
        }
        Model curved(BRepPrimAPI_MakeCylinder(5,10).Solid());check(!curved.inspect().value("applicable").toBool(),"curved support explicitly excluded");
        auto original=box.boundaries;box.boundaries.begin()->complete=false;
        check(!box.inspect().value("applicable").toBool(),"incomplete source boundary excluded");box.boundaries=original;
        box.material.regions["second"]=box.material.regions["solid"];
        check(!box.inspect().value("applicable").toBool(),"multiple solids excluded");box.material.regions.remove("second");
        box.objects[0].id="unowned";check(!box.inspect().value("applicable").toBool(),"unowned face excluded");box.objects[0].id="face1";

        // Independently transform a whole real OCCT solid. A symmetric shear
        // has spectral norm eta (its Frobenius norm is sqrt(2)*eta), exercises
        // orthogonal-angle cusp, and keeps every physical edge within +/-0.1.
        const double eta=.01;
        gp_GTrsf shear;shear.SetVectorialPart(gp_Mat(1,eta,0,eta,1,0,0,0,1));
        BRepBuilderAPI_GTransform transformed(box.root,shear,true);
        check(BRepCheck_Analyzer(transformed.Shape()).IsValid(),"shared affine shear preserves whole solid validity");
        TopTools_IndexedMapOfShape before,after;TopExp::MapShapes(box.root,TopAbs_EDGE,before);TopExp::MapShapes(transformed.Shape(),TopAbs_EDGE,after);
        check(before.Extent()==after.Extent(),"affine map preserves edge count");
        for(int i=1;i<=before.Extent();++i)
            check(std::abs(length(transformed.ModifiedShape(before(i)))-length(before(i)))<=.1+1e-12,"every transformed physical edge obeys length tolerance");
        const GeometryObject *x=nullptr,*y=nullptr,*z0=nullptr,*z1=nullptr;
        for(const auto& face:box.objects){const auto s=BRepAdaptor_Surface(TopoDS::Face(face.shape));auto n=s.Plane().Axis().Direction();
            if(std::abs(n.X())>.9)x=&face;if(std::abs(n.Y())>.9)y=&face;
            if(std::abs(n.Z())>.9){if(s.Plane().Location().Z()<1)z0=&face;else z1=&face;}}
        check(x&&y&&z0&&z1,"independent orthogonal/opposite face selection");
        if(x&&y){auto a=normal(transformed.ModifiedShape(x->shape)),b=normal(transformed.ModifiedShape(y->shape));
            near(std::acos(std::abs(a.Dot(b))),std::acos(2*eta/(1+eta*eta)),"pure shear attains finite orthogonal angle lower endpoint");}
        if(z0&&z1)for(double scale:{1-eta,1+eta}){
            gp_GTrsf scaling;scaling.SetVectorialPart(gp_Mat(scale,0,0,0,scale,0,0,0,scale));
            BRepBuilderAPI_GTransform moved(box.root,scaling,true);
            BRepExtrema_DistShapeShape distance(moved.ModifiedShape(z0->shape),moved.ModifiedShape(z1->shape));
            check(distance.IsDone()&&distance.NbSolution()>0,"finite uniform scale distance solved");
            near(distance.Value(),6*scale,"uniform scaling attains finite distance endpoint");
        }
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
    std::cout<<assertions<<" assertions, "<<failures<<" failures\n";return failures?1:0;
}
