#include "MaterialModel.h"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepLib.hxx>
#include <BRep_Tool.hxx>
#include <Precision.hxx>
#include <ShapeFix_Solid.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <stdexcept>

namespace {
void demand(bool condition,const char* reason) {
    if(!condition)throw std::runtime_error(std::string("IndeterminateGeometry: ")+reason);
}
TopoDS_Solid bounded(const TopoDS_Shell& shell) {
    demand(!shell.IsNull()&&BRep_Tool::IsClosed(shell),"material boundary is not a closed shell");
    const bool repair=!BRepCheck_Analyzer(shell).IsValid();
    BRepBuilderAPI_Copy copy(shell,repair,false);
    demand(copy.IsDone(),"material shell copy failed");
    BRepBuilderAPI_MakeSolid make(TopoDS::Shell(copy.Shape()));
    demand(make.IsDone(),"material solid construction failed");
    auto result=make.Solid();
    if(repair){
        ShapeFix_Solid fixer(result);
        fixer.SetPrecision(solidRepairPrecisionMm);
        fixer.Perform();
        const auto fixed=fixer.Shape();
        demand(!fixed.IsNull()&&fixed.ShapeType()==TopAbs_SOLID,"material repair did not yield one solid");
        result=TopoDS::Solid(fixed);
        TopExp_Explorer shells(result,TopAbs_SHELL);
        demand(shells.More()&&BRep_Tool::IsClosed(shells.Current()),"material repair left an open boundary");
        shells.Next();
        demand(!shells.More(),"one source shell produced multiple boundaries");
    }
    demand(BRepLib::OrientClosedSolid(result)&&BRepCheck_Analyzer(result).IsValid(),
           "material shell does not bound one valid region");
    return result;
}
TopoDS_Shell boundary(const TopoDS_Solid& solid) {
    TopExp_Explorer ex(solid,TopAbs_SHELL);
    demand(ex.More(),"material region has no shell");auto shell=TopoDS::Shell(ex.Current());
    ex.Next();demand(!ex.More(),"one source shell produced multiple boundaries");return shell;
}
void separated(const TopoDS_Shell& a,const TopoDS_Shell& b) {
    BRepExtrema_DistShapeShape distance(a,b);
    demand(distance.IsDone()&&distance.NbSolution()>0&&distance.Value()>Precision::Confusion(),
           "material boundaries intersect, touch or cannot be separated");
}
template<class Boolean> bool noSolid(Boolean& operation) {
    operation.SetNonDestructive(true);operation.Build();
    demand(operation.IsDone()&&!operation.HasErrors()&&BRepCheck_Analyzer(operation.Shape()).IsValid(),
           "material containment computation failed");
    return !TopExp_Explorer(operation.Shape(),TopAbs_SOLID).More();
}
}
TopoDS_Solid assembleMaterial(const TopoDS_Shell& outer,const std::vector<TopoDS_Shell>& cavities) {
    const auto exterior=bounded(outer);const auto outerBoundary=boundary(exterior);
    std::vector<TopoDS_Solid> holes;std::vector<TopoDS_Shell> holeBoundaries;
    for(const auto& shell:cavities) {
        auto hole=bounded(shell);auto holeBoundary=boundary(hole);
        separated(outerBoundary,holeBoundary);
        BRepAlgoAPI_Cut outside;
        TopTools_ListOfShape arguments,tools;arguments.Append(hole);tools.Append(exterior);
        outside.SetArguments(arguments);outside.SetTools(tools);
        demand(noSolid(outside),"cavity is not strictly contained by the exterior");
        for(size_t i=0;i<holes.size();++i) {
            separated(holeBoundaries[i],holeBoundary);
            BRepAlgoAPI_Common overlap;TopTools_ListOfShape previous;previous.Append(holes[i]);
            overlap.SetArguments(arguments);overlap.SetTools(previous);
            demand(noSolid(overlap),"cavities overlap or are nested");
        }
        holes.push_back(hole);holeBoundaries.push_back(holeBoundary);
    }
    BRepBuilderAPI_MakeSolid make(outerBoundary);
    for(auto shell:holeBoundaries){shell.Reverse();make.Add(shell);}
    demand(make.IsDone(),"material assembly failed");auto result=make.Solid();
    demand(BRepLib::OrientClosedSolid(result)&&BRepCheck_Analyzer(result).IsValid(),
           "assembled material is invalid");
    return result;
}
