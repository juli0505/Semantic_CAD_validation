#include "backend/BrepLoader.h"
#include "backend/GeometryHierarchy.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepGProp.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineSurface.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <iomanip>

namespace {
const QString prefix="http://example.org/closed-chart#";
QString id(const QString& name) { return prefix+name; }
struct Source : BrepQuerySource {
    bool transpose=false, open=false, polynomial=false;
    double radius=1., offset=0.;
    SparqlResult points;
    QStringList poles,weights;
    Source(bool transposed, bool opened, bool poly, double scale, double shift)
        : transpose(transposed),open(opened),polynomial(poly),radius(scale),offset(shift) {
        const double ring[9][2]={{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1},{1,0}};
        const double cubic[4][2]={{0,0},{2,1},{-1,2},{0,0}};
        const int count=polynomial?4:9;
        for(int row=0;row<(transpose?count:2);++row)for(int col=0;col<(transpose?2:count);++col) {
            const int k=transpose?row:col, height=transpose?col:row;
            const QString name=QString("p%1_%2").arg(row).arg(col);
            double x=polynomial?cubic[k][0]:ring[k][0],y=polynomial?cubic[k][1]:ring[k][1];
            if(open && k==count-1) y+=.1;
            points.append({{"u",id(name)},{"x",QString::number(offset+radius*x,'g',17)},
                {"y",QString::number(radius*y,'g',17)},{"z",QString::number(2*radius*height,'g',17)}});
            poles.append(name);
            weights.append(QString::number(polynomial || k%2==0 ? 1.:std::sqrt(.5),'g',17));
        }
    }
    SparqlResult query(const QString& q) override {
        if(q.contains("?u a brepp:Point;"))return points;
        if(q.contains("?u a brepp:BSplineSurface; brepp:uDegree")) {
            const QString degree=polynomial?"3":"2",count=polynomial?"4":"9";
            const QString mults=polynomial?"[4,4]":"[3,2,2,2,3]",knots=polynomial?"[0,4]":"[0,1,2,3,4]";
            return {{{"u",id("surface")},{"ud",transpose?degree:"1"},{"vd",transpose?"1":degree},
                {"nr",transpose?count:"2"},{"nc",transpose?"2":count},{"cpts","["+poles.join(",")+"]"},
                {"um",transpose?mults:"[2,2]"},{"uk",transpose?knots:"[0,1]"},
                {"vm",transpose?"[2,2]":mults},{"vk",transpose?"[0,1]":knots}}};
        }
        if(!polynomial && q.contains("?u a brepp:BSplineSurface; brepp:weights"))
            return {{{"u",id("surface")},{"w","["+weights.join(",")+"]"}}};
        return {};
    }
};
gp_Pnt expected(const Source& source,double h,double t) {
    double x, y;
    if (source.polynomial) {
        // Apply the cubic Bernstein basis to the four control points above.
        const double s = t / 4.0;
        const double a = 1.0 - s;
        x = 6*a*a*s - 3*a*s*s;
        y = 3*a*a*s + 6*a*s*s;
    } else {
        // Evaluate one rational quadratic quarter-circle, then rotate it.
        const int quadrant = std::min(3, static_cast<int>(t));
        const double s = t - quadrant;
        const double a = 1.0 - s;
        const double middle = 2.0 * std::sqrt(0.5) * a * s;
        const double denominator = a*a + middle + s*s;
        const double cx = (a*a + middle) / denominator;
        const double cy = (middle + s*s) / denominator;
        const std::array<double,4> xs = {cx, -cy, -cx, cy};
        const std::array<double,4> ys = {cy, cx, -cy, -cx};
        x = xs[quadrant];
        y = ys[quadrant];
    }
    return gp_Pnt(source.offset+source.radius*x,source.radius*y,2*source.radius*h);
}
}
int main() {
    int checks=0,failures=0;
    auto check=[&](bool ok,const char* message){++checks;if(!ok){++failures;std::cerr<<message<<"\n";}};
    for(bool transpose:{false,true})for(bool poly:{false,true})for(bool open:{false,true}) {
        Source source(transpose,open,poly,2.5,17.);
        BrepLoader loader;GeometryHierarchy hierarchy;loader.load(source,id("model"));
        hierarchy.index(loader,source,loader.compound());
        auto found=hierarchy.objects.find(id("surface"));
        check(found!=hierarchy.objects.end(),"surface must remain available");if(found==hierarchy.objects.end())continue;
        auto surface=found->second->surface;
        check(!surface.IsNull(),"surface handle must exist");if(surface.IsNull())continue;
        check((transpose?surface->IsUPeriodic():surface->IsVPeriodic())==!open,"only closed direction is periodic");
        double a,b,c,d;surface->Bounds(a,b,c,d);
        check(a==0 && c==0 && b==(transpose?4:1) && d==(transpose?1:4),"natural bounds must remain exact");
        if(open)continue;
        for(double t:{0.,.125,.5,.9,1.,1.37,2.,2.73,3.,3.9,4.})for(double h:{0.,.37,1.}) {
            auto value=[&](double p){return transpose?surface->Value(p,h):surface->Value(h,p);};
            check(value(t).Distance(expected(source,h,t))<1e-12,"bounded surface must match independent Bernstein/rational equation");
            check(value(t-4).Distance(value(t))<1e-12 && value(t+4).Distance(value(t))<1e-12,
                "closure crossing must continue the same surface");
        }
        if(!poly) {
            BRepBuilderAPI_MakeFace maker(surface,1e-7);
            check(maker.IsDone(),"closed rational support must make a real face");
            if(maker.IsDone()) {
                check(BRepCheck_Analyzer(maker.Face()).IsValid(),"natural cylinder face must be valid");
                GProp_GProps props;BRepGProp::SurfaceProperties(maker.Face(),props,1e-12);
                const double area=4*std::acos(-1.)*source.radius*source.radius;
                std::cout<<std::setprecision(17)<<"cylinder transpose="<<transpose<<" area="<<props.Mass()<<" expected="<<area<<" residual="<<props.Mass()-area<<"\n";
                check(std::abs(props.Mass()-area)<1e-8,"real face area must equal analytic cylinder area");
            }
        }
    }
    for(bool transpose:{false,true})for(bool changedWeight:{false,true}) {
        Source source(transpose,false,false,1.,0.);
        for(int height=0;height<2;++height) {
            const int index=transpose?16+height:9*height+8;
            if(changedWeight)source.weights[index]="2";
            else source.points[index]["y"]="0.00000001";
        }
        BrepLoader loader;GeometryHierarchy hierarchy;loader.load(source,id("model"));
        hierarchy.index(loader,source,loader.compound());
        auto found=hierarchy.objects.find(id("surface"));
        check(found!=hierarchy.objects.end(),"inexact homogeneous closure must stay available");
        if(found==hierarchy.objects.end())continue;
        auto surface=found->second->surface;
        check(!surface.IsNull(),"inexact closure must retain the original surface");
        if(surface.IsNull())continue;
        check(!(transpose?surface->IsUPeriodic():surface->IsVPeriodic()),
            "near endpoint or unequal endpoint weights must not become periodic");
        check(transpose?surface->IsUClosed():surface->IsVClosed(),
            "negative control must pass OCCT's approximate geometric closure test");
        auto value=[&](double t){return transpose?surface->Value(t,.37):surface->Value(.37,t);};
        if(changedWeight) {
            const double w=std::sqrt(.5),denom=.75+.5*w;
            const gp_Pnt expected((.5*w+.5)/denom,-(.25+.5*w)/denom,.74);
            check(value(3.5).Distance(expected)<1e-12,"unequal endpoint weight must retain its rational equation");
        } else {
            check(value(4).Distance(gp_Pnt(1,1e-8,.74))<1e-14,
                "near closed endpoint must not be snapped to the opposite endpoint");
        }
    }
    std::cout<<checks<<" checks, "<<failures<<" failures\n";
    return failures?1:0;
}
