#include "backend/BrepOperations.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <QJsonDocument>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

// Expectations below come from analytic geometry, never another numerical
// integrator. In particular, the biquadratic rational torus is the tensor product
// of exact four-quarter rational circles; its knots are not angle parameters.
// This test does not require triangulations, RDF construction, JNI or model data.
namespace {
int assertions = 0, failures = 0;
QJsonArray measurements;
const double pi = std::acos(-1.0);
std::string snapshot(const TopoDS_Shape& shape) {
    std::ostringstream stream; BRepTools::Write(shape,stream); return stream.str();
}

void check(bool condition, const std::string& label) {
    ++assertions;
    if (!condition) { ++failures; std::cerr << "FAIL " << label << '\n'; }
}

void near(double actual, double expected, const std::string& label,
          double relativeAllowance = 1e-8, double absoluteAllowance = 0) {
    const double allowance = std::max(absoluteAllowance, relativeAllowance * std::abs(expected));
    measurements.append(QJsonObject{{"label", QString::fromStdString(label)},
        {"actual", actual}, {"expected", expected},
        {"absoluteResidual", std::abs(actual - expected)}, {"allowance", allowance}});
    check(std::isfinite(actual) && std::abs(actual - expected) <= allowance, label);
}

double metric(const char* operation, const TopoDS_Shape& shape) {
    // Snapshot each call after fixture construction. BRep_Builder::Add itself
    // changes child Free flags when the test constructs compound operands.
    const auto before=snapshot(shape);
    GeometryObject object; object.shape = shape;
    const auto result = BrepOperations::evaluate(operation, {{&object, nullptr}});
    check(before==snapshot(shape),std::string(operation)+" preserves borrowed operand bytes");
    if (result.value("type").toString() != "double" || !result.value("value").isDouble())
        throw std::runtime_error(std::string("invalid typed result for ") + operation);
    return result.value("value").toDouble();
}

template<class F> void expectedError(F invoke, const char* category, const std::string& label) {
    try { invoke(); check(false, label); }
    catch (const std::exception& e) {
        check(std::string(e.what()).find(category) != std::string::npos,
              label + " actual=" + e.what());
    }
}

TopoDS_Compound compound(std::initializer_list<TopoDS_Shape> shapes) {
    BRep_Builder builder; TopoDS_Compound result; builder.MakeCompound(result);
    for (const auto& shape : shapes) builder.Add(result, shape);
    return result;
}

TopoDS_Shape transform(const TopoDS_Shape& shape, const gp_Trsf& pose) {
    BRepBuilderAPI_Transform builder(shape, pose, true);
    if (!builder.IsDone()) throw std::runtime_error("fixture transformation failed");
    return builder.Shape();
}

Handle(Geom_BSplineSurface) rationalTorus(double major, double minor) {
    const double xy[9][2] = {{1,0},{1,1},{0,1},{-1,1},{-1,0},
                            {-1,-1},{0,-1},{1,-1},{1,0}};
    const double q = std::sqrt(0.5);
    const double weights1d[9] = {1,q,1,q,1,q,1,q,1};
    TColgp_Array2OfPnt poles(1,9,1,9);
    TColStd_Array2OfReal weights(1,9,1,9);
    for (int i=0; i<9; ++i) for (int j=0; j<9; ++j) {
        poles.SetValue(i+1,j+1,gp_Pnt((major+minor*xy[j][0])*xy[i][0],
            (major+minor*xy[j][0])*xy[i][1],minor*xy[j][1]));
        weights.SetValue(i+1,j+1,weights1d[i]*weights1d[j]);
    }
    TColStd_Array1OfReal knots(1,5);
    TColStd_Array1OfInteger multiplicities(1,5);
    for (int i=1; i<=5; ++i) {
        knots.SetValue(i,i-1);
        multiplicities.SetValue(i,(i==1 || i==5) ? 3 : 2);
    }
    return new Geom_BSplineSurface(poles,weights,knots,knots,
        multiplicities,multiplicities,2,2,false,false);
}

void assertTorusEquation(const Handle(Geom_Surface)& surface, double major,
                         double minor, const std::string& label) {
    double u0,u1,v0,v1; surface->Bounds(u0,u1,v0,v1);
    double maximumResidual = 0;
    // Nonuniform interior samples also challenge a mistaken angular chart.
    const double parameters[] = {0,0.037,0.173,0.381,0.619,0.863,1};
    for (double u : parameters) for (double v : parameters) {
        const gp_Pnt p = surface->Value(u0+(u1-u0)*u,v0+(v1-v0)*v);
        maximumResidual = std::max(maximumResidual,
            std::abs(std::hypot(std::hypot(p.X(),p.Y())-major,p.Z())-minor));
    }
    near(maximumResidual,0,label+" implicit torus equation",0,1e-12);
}

void rationalCases() {
    // A non-2 minor radius keeps the numerical area and volume expectations
    // distinct, catching accidental cross-wiring of the two dispatch paths.
    const double major=3, minor=1.25;
    const double expectedArea=4*pi*pi*major*minor;
    const double expectedVolume=2*pi*pi*major*minor*minor;
    const auto surface = rationalTorus(major,minor);
    check(surface->IsUClosed() && surface->IsVClosed(), "rational torus closes in both charts");
    check(surface->IsURational() && surface->IsVRational(), "torus fixture is rational in both charts");
    assertTorusEquation(surface,major,minor,"explicit rational surface");
    BRepBuilderAPI_MakeFace faceBuilder(surface,1e-7);
    if (!faceBuilder.IsDone()) throw std::runtime_error("rational torus face construction failed");
    const auto face = faceBuilder.Face();
    check(BRepCheck_Analyzer(face).IsValid(),"explicit rational torus face is valid");

    // Conversion retains the existing, valid seam topology of an analytic solid.
    // The independent oracle remains the torus formula, not the source's mass.
    BRepBuilderAPI_NurbsConvert convert(BRepPrimAPI_MakeTorus(major,minor).Shape(),true);
    const auto body = convert.Shape();
    check(body.ShapeType()==TopAbs_SOLID && BRepCheck_Analyzer(body).IsValid(),
          "NURBS torus is a valid solid");
    int faces=0;
    for (TopExp_Explorer e(body,TopAbs_FACE); e.More(); e.Next()) {
        ++faces;
        const auto f=TopoDS::Face(e.Current());
        check(BRepAdaptor_Surface(f).GetType()==GeomAbs_BSplineSurface,
              "converted torus uses BSpline support");
        assertTorusEquation(BRep_Tool::Surface(f),major,minor,"converted solid support");
    }
    check(faces==1,"NURBS torus has one full surface face");
    for (double scale : {0.01,1.0,100.0}) {
        gp_Trsf scaling; scaling.SetScale(gp_Pnt(0,0,0),scale);
        const auto scaledFace=transform(face,scaling), scaledBody=transform(body,scaling);
        const std::string label=" rational torus scale="+std::to_string(scale);
        near(metric("area",scaledFace),expectedArea*scale*scale,"face area"+label);
        near(metric("area",scaledBody),expectedArea*scale*scale,"solid boundary area"+label);
        near(metric("volume",scaledBody),expectedVolume*scale*scale*scale,"solid volume"+label);
    }
    gp_Trsf rotation; rotation.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,2,3)),0.731);
    rotation.SetTranslationPart(gp_Vec(103,-71,29));
    const auto posedFace=transform(face,rotation), posedBody=transform(body,rotation);
    near(metric("area",posedFace),expectedArea,"rational face rigid pose");
    near(metric("area",posedBody),expectedArea,"rational solid area rigid pose");
    near(metric("volume",posedBody),expectedVolume,"rational solid volume rigid pose");
    near(metric("area",face.Reversed()),expectedArea,"rational face reversed orientation");
    near(metric("volume",body.Reversed()),expectedVolume,"rational solid reversed orientation");
    // These reach aggregate metric paths while avoiding unsupported overlapping
    // free-form surface unions. Duplicate topology has set-union semantics.
    near(metric("area",compound({face,face})),expectedArea,"duplicate rational face union");
    near(metric("area",compound({body,body})),expectedArea,"duplicate rational solid boundary union");
    near(metric("volume",compound({body,body})),expectedVolume,"duplicate rational solid volume union");
    for (TopExp_Explorer e(body,TopAbs_SHELL); e.More(); e.Next()) {
        check(BRep_Tool::IsClosed(e.Current()),"rational torus shell is closed");
        near(metric("area",e.Current()),expectedArea,"rational closed shell area");
        near(metric("volume",e.Current()),expectedVolume,"rational closed shell volume");
        near(metric("volume",e.Current().Reversed()),expectedVolume,"rational reversed shell volume");
    }
}

void heldOutRationalCases() {
    // A distinctly thinner ring challenges accidental agreement at the first
    // radius ratio. Both spline constructions have independent analytic oracles.
    const double major=7.5,minor=0.35;
    const double expectedArea=4*pi*pi*major*minor;
    const double expectedVolume=2*pi*pi*major*minor*minor;
    const auto surface=rationalTorus(major,minor);
    assertTorusEquation(surface,major,minor,"held-out rational surface");
    BRepBuilderAPI_MakeFace maker(surface,1e-7);
    if(!maker.IsDone())throw std::runtime_error("held-out rational face construction failed");
    near(metric("area",maker.Face()),expectedArea,"held-out rational face area");
    BRepBuilderAPI_NurbsConvert convert(BRepPrimAPI_MakeTorus(major,minor).Shape(),true);
    const auto body=convert.Shape();
    check(body.ShapeType()==TopAbs_SOLID&&BRepCheck_Analyzer(body).IsValid(),
          "held-out NURBS torus is a valid solid");
    near(metric("area",body),expectedArea,"held-out NURBS solid boundary area");
    near(metric("volume",body),expectedVolume,"held-out NURBS solid volume");
}

void thinSphericalCavityCases() {
    const double radius=10,thickness=1e-3,innerRadius=radius-thickness;
    const double expectedArea=4*pi*(radius*radius+innerRadius*innerRadius);
    // Factored difference R^3-(R-t)^3 avoids oracle-side cancellation.
    const double expectedVolume=4*pi/3*thickness*
        (3*radius*radius-3*radius*thickness+thickness*thickness);
    BRepAlgoAPI_Cut cut(BRepPrimAPI_MakeSphere(radius).Shape(),
                       BRepPrimAPI_MakeSphere(innerRadius).Shape());
    if(!cut.IsDone())throw std::runtime_error("thin spherical cavity construction failed");
    const auto cavity=cut.Shape();
    check(BRepCheck_Analyzer(cavity).IsValid(),"thin spherical cavity is valid");
    near(metric("area",cavity),expectedArea,"thin spherical cavity inner and outer area");
    near(metric("volume",cavity),expectedVolume,"thin spherical cavity signed shell subtraction");
    gp_Trsf translation;translation.SetTranslation(gp_Vec(103,-71,29));
    const auto moved=transform(cavity,translation);
    near(metric("area",moved),expectedArea,"translated thin spherical cavity area");
    near(metric("volume",moved),expectedVolume,"translated thin spherical cavity volume");
}

void standaloneShellOwnershipCase() {
    // A shell created independently remains Free until a parent embeds it.
    // This differs from extracting a shell that already belongs to a solid.
    BRepBuilderAPI_Copy copy(BRepPrimAPI_MakeBox(2,3,4).Shape(),false,false);
    if(!copy.IsDone())throw std::runtime_error("standalone box topology copy failed");
    BRep_Builder builder;TopoDS_Shell shell;builder.MakeShell(shell);
    for(TopExp_Explorer e(copy.Shape(),TopAbs_FACE);e.More();e.Next())builder.Add(shell,e.Current());
    check(BRep_Tool::IsClosed(shell)&&BRepCheck_Analyzer(shell).IsValid(),
          "standalone box shell is valid and closed");
    check(shell.Free(),"standalone shell initially has Free flag");
    near(metric("volume",shell),24,"standalone box shell analytic volume");
    check(shell.Free(),"volume preserves standalone shell Free flag");
}

void analyticAndUnionCases() {
    const auto box=BRepPrimAPI_MakeBox(2,3,4).Shape();
    const auto cylinder=BRepPrimAPI_MakeCylinder(2,3).Shape();
    const auto sphere=BRepPrimAPI_MakeSphere(2).Shape();
    const auto torus=BRepPrimAPI_MakeTorus(3,2).Shape();
    near(metric("area",box),52,"analytic box boundary area");
    near(metric("volume",box),24,"analytic box volume");
    near(metric("area",cylinder),20*pi,"analytic cylinder full boundary area");
    near(metric("volume",cylinder),12*pi,"analytic cylinder volume");
    near(metric("area",sphere),16*pi,"analytic sphere area");
    near(metric("volume",sphere),32*pi/3,"analytic sphere volume");
    near(metric("area",torus),24*pi*pi,"analytic torus area");
    near(metric("volume",torus),24*pi*pi,"analytic torus volume");

    const auto a=BRepPrimAPI_MakeBox(2,2,2).Shape();
    const auto overlap=BRepPrimAPI_MakeBox(gp_Pnt(1,0,0),2,2,2).Shape();
    const auto separate=BRepPrimAPI_MakeBox(gp_Pnt(5,0,0),2,2,2).Shape();
    const auto overlapping=compound({a,overlap}), disjoint=compound({a,separate});
    near(metric("area",overlapping),32,"overlapping solid union external boundary area");
    near(metric("volume",overlapping),12,"overlapping solid union volume");
    near(metric("area",disjoint),48,"disconnected solid union boundary area");
    near(metric("volume",disjoint),16,"disconnected solid union volume");

    const auto outer=BRepPrimAPI_MakeBox(4,4,4).Shape();
    const auto inner=BRepPrimAPI_MakeBox(gp_Pnt(1,1,1),2,2,2).Shape();
    BRepAlgoAPI_Cut cut(outer,inner);
    if (!cut.IsDone()) throw std::runtime_error("cavity fixture construction failed");
    const auto cavity=cut.Shape();
    check(BRepCheck_Analyzer(cavity).IsValid(),"box cavity fixture is valid");
    near(metric("area",cavity),120,"cavity includes inner boundary area");
    near(metric("volume",cavity),56,"cavity subtracts inner shell signed volume");

    const auto empty=compound({});
    expectedError([&]{metric("area",empty);},"TypeError","empty area remains undefined");
    expectedError([&]{metric("volume",empty);},"TypeError","empty volume remains undefined");
    TopExp_Explorer face(box,TopAbs_FACE);
    expectedError([&]{metric("volume",face.Current());},"TypeError","face volume remains unsupported");
}
}

int main() {
    try { rationalCases(); heldOutRationalCases(); analyticAndUnionCases(); thinSphericalCavityCases(); standaloneShellOwnershipCase(); }
    catch (const Standard_Failure& e) { ++failures; std::cerr << e.GetMessageString() << '\n'; }
    catch (const std::exception& e) { ++failures; std::cerr << e.what() << '\n'; }
    std::cout << QJsonDocument(QJsonObject{{"test","MetricAccuracyTests"},
        {"assertions",assertions},{"failures",failures},{"measurements",measurements}})
        .toJson(QJsonDocument::Compact).constData() << '\n';
    return failures ? 1 : 0;
}
