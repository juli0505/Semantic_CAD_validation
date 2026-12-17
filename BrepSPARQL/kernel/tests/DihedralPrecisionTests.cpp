#include "backend/BrepOperations.h"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRep_Builder.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pln.hxx>
#include <array>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {
int assertions=0,failures=0;
void check(bool condition,const std::string& label){
    ++assertions;
    if(!condition){++failures;std::cerr<<"FAIL "<<label<<'\n';}
}
GeometryObject node(const TopoDS_Shape& shape){GeometryObject result;result.shape=shape;return result;}
struct Pair {GeometryObject a,b;};

// Two finite rectangular faces meet along the same x-directed topological edge.
// A occupies y >= 0 with normal +z. B occupies the rotated y <= 0 half-plane,
// with normal (0,-sin(beta),cos(beta)). Their material-side bend is beta:
// beta > 0 is convex, beta < 0 is concave. This construction is the oracle;
// expectations do not call another numerical angle implementation.
// Explicit planes and a reused edge avoid sewing/healing away tiny real bends.
Pair hinge(double beta){
    gp_Pnt p(0,0,0),q(4,0,0),a1(4,3,0),a2(0,3,0);
    gp_Pnt b1(0,-3*std::cos(beta),-3*std::sin(beta)),b2(4,b1.Y(),b1.Z());
    auto edge=BRepBuilderAPI_MakeEdge(p,q).Edge();
    BRepBuilderAPI_MakeWire wa,wb;
    wa.Add(edge);
    wa.Add(BRepBuilderAPI_MakeEdge(q,a1).Edge());
    wa.Add(BRepBuilderAPI_MakeEdge(a1,a2).Edge());
    wa.Add(BRepBuilderAPI_MakeEdge(a2,p).Edge());
    wb.Add(TopoDS::Edge(edge.Reversed()));
    wb.Add(BRepBuilderAPI_MakeEdge(p,b1).Edge());
    wb.Add(BRepBuilderAPI_MakeEdge(b1,b2).Edge());
    wb.Add(BRepBuilderAPI_MakeEdge(b2,q).Edge());
    auto a=BRepBuilderAPI_MakeFace(gp_Pln(p,gp_Dir(0,0,1)),wa.Wire(),true).Face();
    auto b=BRepBuilderAPI_MakeFace(gp_Pln(p,gp_Dir(0,-std::sin(beta),std::cos(beta))),wb.Wire(),true).Face();
    return {node(a),node(b)};
}

Pair moved(const Pair& pair,const gp_Trsf& transform){
    BRep_Builder builder;TopoDS_Compound root;builder.MakeCompound(root);
    builder.Add(root,pair.a.shape);builder.Add(root,pair.b.shape);
    // Transform together so shared topology survives the copy.
    BRepBuilderAPI_Transform move(root,transform,true);
    return {node(move.ModifiedShape(pair.a.shape)),node(move.ModifiedShape(pair.b.shape))};
}

void validPair(const Pair& pair,const std::string& label){
    check(BRepCheck_Analyzer(pair.a.shape).IsValid(),label+" first face valid");
    check(BRepCheck_Analyzer(pair.b.shape).IsValid(),label+" second face valid");
    int shared=0;
    for(TopExp_Explorer a(pair.a.shape,TopAbs_EDGE);a.More();a.Next())
        for(TopExp_Explorer b(pair.b.shape,TopAbs_EDGE);b.More();b.Next())
            if(a.Current().IsSame(b.Current())){
                ++shared;
                check(a.Current().Orientation()!=b.Current().Orientation(),label+" shared edge uses opposite orientations");
            }
    check(shared==1,label+" exactly one shared edge");
}

void expect(const char* operation,const GeometryObject& a,const GeometryObject& b,bool expected,const std::string& label){
    try{
        auto result=BrepOperations::evaluate(operation,{{&a,nullptr},{&b,nullptr}});
        check(result.value("type").toString()=="boolean"&&result.value("value").isBool(),label+" typed result");
        check(result.value("value").toBool()==expected,label+" "+operation);
    }catch(const std::exception& e){check(false,label+" "+operation+" exception: "+e.what());}
}

void classify(const Pair& pair,bool tangent,bool convex,bool concave,const std::string& label){
    for(bool swapped:{false,true}){
        const auto& a=swapped?pair.b:pair.a;
        const auto& b=swapped?pair.a:pair.b;
        const auto order=label+(swapped?" reversed operands":" forward operands");
        expect("tangent",a,b,tangent,order);
        expect("convex",a,b,convex,order);
        expect("concave",a,b,concave,order);
    }
}

void thresholdAndPose(){
    const double tolerance=Precision::Angular();
    // Broad margins remain meaningful after floating-point rigid transformations.
    const std::array<double,9> bends{0,.5*tolerance,-.5*tolerance,2*tolerance,-2*tolerance,
                                   1e-8,-1e-8,.7,-.7};
    std::array<gp_Trsf,5> poses;
    poses[1].SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,2,3)),.73);
    poses[2].SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(-3,5,2)),1.21);
    poses[3].SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(7,-2,4)),2.13);
    poses[4].SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(2,1,-5)),.39);
    poses[4].SetTranslationPart(gp_Vec(17,-9,4));
    for(double beta:bends){
        const auto original=hinge(beta);
        for(size_t i=0;i<poses.size();++i){
            auto pair=i==0?original:moved(original,poses[i]);
            std::ostringstream label;label<<"beta="<<beta<<" pose="<<i;
            validPair(pair,label.str());
            bool flat=std::abs(beta)<=tolerance;
            classify(pair,flat,!flat&&beta>0,!flat&&beta<0,label.str());
        }
    }
    // The strict threshold should not be quantized by pi +/- bend. Axis-aligned
    // fixtures keep these much smaller margins separate from rotation roundoff.
    for(double magnitude:{.9999*tolerance,tolerance,1.0001*tolerance})
        for(double sign:{-1.0,1.0}){
            auto pair=hinge(sign*magnitude);
            bool flat=magnitude<=tolerance;
            std::ostringstream label;label.precision(17);label<<"threshold beta="<<sign*magnitude;
            validPair(pair,label.str());
            classify(pair,flat,!flat&&sign>0,!flat&&sign<0,label.str());
        }
}

void orientationAndTopology(){
    for(double beta:{.7,-.7}){
        auto pair=hinge(beta);
        pair.a.shape.Reverse();pair.b.shape.Reverse();
        validPair(pair,"both face orientations reversed");
        // Both normals reverse and the oriented shared tangent reverses: the
        // cross-product sign changes while the unsigned bend is preserved.
        classify(pair,false,beta<0,beta>0,"reversed material side");
    }
    auto flat=hinge(0);
    auto separate=node(BRepBuilderAPI_Copy(flat.b.shape).Shape());
    classify({flat.a,separate},false,false,false,"geometrically adjoining but no shared topology");
    // Antiparallel normals must not collapse to the small-angle branch of asin.
    flat.b.shape.Reverse();
    expect("tangent",flat.a,flat.b,false,"opposite normals");
    expect("tangent",flat.b,flat.a,false,"opposite normals reversed operands");
}

void sourceBoundaryAngles(){
    auto pair=hinge(.7);
    pair.a.id="a";pair.b.id="b";
    SourceFaceBoundaries source;
    for(TopExp_Explorer a(pair.a.shape,TopAbs_EDGE);a.More();a.Next())
        for(TopExp_Explorer b(pair.b.shape,TopAbs_EDGE);b.More();b.Next())
            if(a.Current().IsSame(b.Current())){
                source["a"].occurrences["edge"].append(TopoDS::Edge(a.Current()));
                source["b"].occurrences["edge"].append(TopoDS::Edge(b.Current()));
            }
    pair.b.shape=BRepBuilderAPI_Copy(pair.b.shape).Shape();
    BrepOperand a{&pair.a,nullptr,nullptr,true,&source},b{&pair.b,nullptr,nullptr,true,&source};
    auto convex=[](BrepOperand x,BrepOperand y){return BrepOperations::evaluate("convex",{x,y}).value("value");};
    check(convex(a,b)==QJsonValue(true)&&convex(b,a)==QJsonValue(true),"source edge certifies convex copied faces in both orders");
    auto distinct=source;b.sourceBoundaries=&distinct;
    check(convex(a,b)==QJsonValue(false),"identical local edge IDs across models are distinct");
    b.sourceBoundaries=&source;
    source["b"].occurrences["another"]=source["b"].occurrences.take("edge");
    check(convex(a,b)==QJsonValue(false),"coincident geometry with different source IDs is not adjacent");
}

void tangentWithAmbiguousSourceTraversal(){
    auto pair=hinge(0);
    pair.a.id="a";pair.b.id="b";
    SourceFaceBoundaries source;
    for(TopExp_Explorer a(pair.a.shape,TopAbs_EDGE);a.More();a.Next())
        for(TopExp_Explorer b(pair.b.shape,TopAbs_EDGE);b.More();b.Next())
            if(a.Current().IsSame(b.Current())){
                source["a"].occurrences["edge"]={TopoDS::Edge(a.Current())};
                source["b"].occurrences["edge"]={TopoDS::Edge(b.Current())};
            }
    const auto left=source["a"].occurrences.value("edge");
    const auto right=source["b"].occurrences.value("edge");
    if(left.size()!=1||right.size()!=1)throw std::logic_error("hinge has no shared edge");
    const BrepOperand a{&pair.a,nullptr,nullptr,true,&source},b{&pair.b,nullptr,nullptr,true,&source};
    for(const auto& uses:{right,left,QList<TopoDS_Edge>{right.front(),right.front()}}){
        source["b"].occurrences["edge"]=uses;
        const bool signedDefined=uses.size()==1 && uses.front().Orientation()!=left.front().Orientation();
        for(auto operands:{std::vector<BrepOperand>{a,b},std::vector<BrepOperand>{b,a}}){
            auto tangent=BrepOperations::evaluate("tangent",operands);
            auto facts=BrepOperations::evaluate("tangent",operands,1,true);
            check(facts.value("value")==tangent.value("value"),"optional metadata preserves tangent result");
            check(signedDefined ? facts.value("turnClass").toString()=="tangent" : !facts.contains("turnClass"),
                "ambiguous traversal supplies no signed classification");
            check(tangent.value("value")==QJsonValue(true),"flat source faces tangent");
            check(tangent.value("signedTraversalVerified").toBool()==signedDefined,"signed traversal evidence follows source occurrences");
            for(auto operation:{"convex","concave"}){
                try{
                    auto answer=BrepOperations::evaluate(operation,operands).value("value");
                    check(signedDefined && answer==QJsonValue(false),"flat signed answer needs opposite traversals");
                }catch(const std::runtime_error& e){
                    check(!signedDefined && std::string(e.what())=="IndeterminateGeometry: shared source edge has no unique opposite face traversals","ambiguous signed traversal has its own error");
                }
            }
        }
    }
}
}

int main(){
    try{thresholdAndPose();orientationAndTopology();sourceBoundaryAngles();tangentWithAmbiguousSourceTraversal();}
    catch(const std::exception& e){check(false,std::string("fixture exception: ")+e.what());}
    std::cout<<"DihedralPrecisionTests: "<<assertions<<" assertions, "<<failures<<" failures\n";
    return failures?1:0;
}
