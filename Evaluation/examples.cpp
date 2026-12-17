// Generate small STEP examples in a new directory. All dimensions are in mm.
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;

static void save(const fs::path& path, const TopoDS_Shape& part, double expectedVolume) {
    if (part.IsNull() || !BRepCheck_Analyzer(part).IsValid())
        throw std::runtime_error("Invalid shape for " + path.string());
    GProp_GProps properties;
    BRepGProp::VolumeProperties(part, properties);
    if (std::abs(properties.Mass() - expectedVolume) > expectedVolume * 1e-9)
        throw std::runtime_error("Unexpected volume for " + path.string());
    STEPControl_Writer writer;
    if (writer.Transfer(part, STEPControl_AsIs) != IFSelect_RetDone ||
        writer.Write(path.string().c_str()) != IFSelect_RetDone)
        throw std::runtime_error("STEP export failed for " + path.string());
}

static void tube(const fs::path& path, double height) {
    const auto base = BRepPrimAPI_MakeBox(gp_Pnt(-15,-15,-3), 30,30,3).Shape();
    const auto boss = BRepPrimAPI_MakeCylinder(4, height).Shape();
    const auto drill = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(0,0,-4), gp::DZ()), 2, height + 5).Shape();
    const auto blank = BRepAlgoAPI_Fuse(base, boss).Shape();
    const double pi = std::acos(-1.0);
    save(path, BRepAlgoAPI_Cut(blank, drill).Shape(),
         2700 + pi * (16 * height - 4 * (height + 3)));
}

static void plate(const fs::path& path, int count) {
    // Separate rectangular recesses represent strokes, without using a font.
    auto part = BRepPrimAPI_MakeBox(50,30,5).Shape();
    for (int i = 0; i < count; ++i) {
        const auto tool = BRepPrimAPI_MakeBox(gp_Pnt(3 + 5*i,10,4), 2,6,2).Shape();
        part = BRepAlgoAPI_Cut(part, tool).Shape();
    }
    save(path, part, 7500 - 12 * count);
}

static void ramp(const fs::path& path, double start, double end) {
    BRepBuilderAPI_MakePolygon profile;
    for (gp_Pnt p : {gp_Pnt(0,0,0), gp_Pnt(60,0,0), gp_Pnt(60,0,end),
                     gp_Pnt(35,0,end), gp_Pnt(25,0,start), gp_Pnt(0,0,start)})
        profile.Add(p);
    profile.Close();
    const auto section = BRepBuilderAPI_MakeFace(profile.Wire()).Face();
    save(path, BRepPrimAPI_MakePrism(section, gp_Vec(0,20,0)).Shape(),
         600 * (start + end));
}

int main(int argc, char** argv) try {
    if (argc != 2 || !fs::create_directory(argv[1]))
        throw std::runtime_error("Usage: examples NEW_DIRECTORY");
    const fs::path out(argv[1]);
    tube(out/"short.step", 20);
    tube(out/"limit.step", 24);
    tube(out/"tall.step", 26);
    plate(out/"plain.step", 0);
    plate(out/"marked.step", 8);
    ramp(out/"change.step", 1, 1.1);
    ramp(out/"thin.step", 0.6, 1.0);
    ramp(out/"regular.step", 1, 1.4);
    return 0;
} catch (const Standard_Failure& e) {
    std::cerr << e.GetMessageString() << '\n';
    return 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
