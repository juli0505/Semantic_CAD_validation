#include "backend/BrepLoader.h"
#include "backend/GeometryHierarchy.h"
#include <Geom_OffsetSurface.hxx>
#include <iostream>
#include <cmath>
namespace {
QString id(const char* n){return QString("http://example.org/offset#")+n;}
struct Source:BrepQuerySource {
 QString distance="2",basis="plane",logical="unknown",dz="1";bool duplicate=false,nested=false,flat=false;
 SparqlResult query(const QString&q)override {
 if(q.contains("?u a brepp:OffsetSurface .")){
 SparqlRow row{{"u",id("offset")},{"basis",id(basis.toUtf8().constData())},{"distance",distance},{"selfIntersect",logical}};
 if(duplicate)return {row,row};
 if(nested)return {row,{{"u",id("nested")},{"basis",id("offset")},{"distance","-0.5"},{"selfIntersect","false"}}};
 return {row};}
 if(q.contains("?u a brepp:Point;"))return {
 {{{"u",id("origin")},{"x","0"},{"y","0"},{"z","0"}}},
 {{{"u",id("p01")},{"x","0"},{"y","1"},{"z","0"}}},
 {{{"u",id("p10")},{"x","1"},{"y","0"},{"z","0"}}},
 {{{"u",id("p11")},{"x","1"},{"y","1"},{"z","0"}}},
 {{{"u",id("p20")},{"x","2"},{"y","0"},{"z",flat?"0":"1"}}},
 {{{"u",id("p21")},{"x","2"},{"y","1"},{"z",flat?"0":"1"}}}};
 if(q.contains("?u a brepp:BSplineSurface; brepp:uDegree"))return {{{"u",id("c0")},{"ud","1"},{"vd","1"},{"nr","3"},{"nc","2"},{"cpts","[origin,p01,p10,p11,p20,p21]"},{"um","[2,1,2]"},{"uk","[0,0.5,1]"},{"vm","[2,2]"},{"vk","[0,1]"}}};
 if(q.contains("?u a brepp:Direction;"))return {{{"u",id("axis")},{"dx","0"},{"dy","0"},{"dz",dz}}};
 if(q.contains("?u a brepp:Placement;"))return {{{"u",id("placement")},{"o",id("origin")},{"a",id("axis")}}};
 if(q.contains("?u a brepp:Plane;"))return {{{"u",id("plane")},{"ax",id("placement")}}};
 if(q.contains("?u a brepp:CylindricalSurface;"))return {{{"u",id("cylinder")},{"ax",id("placement")},{"r","3"}}};
 return {};
 }
};
Handle(Geom_Surface) load(Source&s,BrepLoader&l,GeometryHierarchy&h,const char* n="offset") {l.load(s,id("model"));h.index(l,s,l.compound());auto i=h.objects.find(id(n));return i==h.objects.end()?Handle(Geom_Surface)():i->second->surface;}
}
int main(){int count=0,fail=0;auto check=[&](bool v,const char*m){count++;if(!v){fail++;std::cerr<<m<<'\n';}};Source s;BrepLoader l;GeometryHierarchy h;
 auto surf=load(s,l,h);check(!surf.IsNull()&&surf->Value(1,4).Distance(gp_Pnt(1,4,2))<1e-12,"positive plane offset");
 s.distance="-2";surf=load(s,l,h);check(!surf.IsNull()&&surf->Value(1,4).Z()==-2,"negative offset");
 s.dz="-1";surf=load(s,l,h);check(!surf.IsNull()&&surf->Value(1,4).Z()==2,"reversed basis reverses signed normal");
 s=Source();s.nested=true;surf=load(s,l,h,"nested");check(!surf.IsNull()&&surf->Value(1,4).Z()==1.5,"nested signed offsets");
 s=Source();s.basis="cylinder";surf=load(s,l,h);check(!surf.IsNull()&&surf->IsUPeriodic()&&surf->Value(.5,4).Distance(gp_Pnt(5*std::cos(.5),5*std::sin(.5),4))<1e-12,"periodic cylinder normal offset");
 s.distance="-3";surf=load(s,l,h);if(!surf.IsNull()){gp_Pnt p;gp_Vec du,dv;surf->D1(.5,4,p,du,dv);check(du.Crossed(dv).Magnitude()<1e-12,"singular collapsed offset has no invented regular normal");}else check(true,"singular offset withheld by OCCT");
 for(auto bad:{"nan","inf","bad",""}){s=Source();s.distance=bad;check(load(s,l,h).IsNull(),"invalid distance unavailable");}
 s=Source();s.basis="c0";s.distance="0.00001";check(load(s,l,h).IsNull(),"non-C1 creased spline offset unavailable");
 s=Source();s.basis="c0";s.flat=true;surf=load(s,l,h);check(!surf.IsNull()&&std::abs(surf->Value(.25,.5).Z()-2)<1e-12,"C0 redundant planar knot converts to regular offset");
 auto before=h.objects.find(id("c0"));check(before!=h.objects.end()&&before->second->surface->Continuity()==GeomAbs_C0,"offset conversion preserves indexed source basis");
 s.nested=true;surf=load(s,l,h,"nested");check(!surf.IsNull()&&std::abs(surf->Value(.25,.5).Z()-1.5)<1e-12,"nested offset applies regularity gate at each layer");
 s=Source();s.basis="missing";check(load(s,l,h).IsNull(),"missing basis unavailable");
 s=Source();s.basis="offset";check(load(s,l,h).IsNull(),"cycle unavailable");
 s=Source();s.nested=true;s.basis="nested";check(load(s,l,h).IsNull(),"two-node cycle unavailable");
 s=Source();s.duplicate=true;check(load(s,l,h).IsNull(),"ambiguous definition unavailable");
 s=Source();s.logical="bad";check(load(s,l,h).IsNull(),"bad logical unavailable");
 s=Source();s.distance="0";surf=load(s,l,h);check(!surf.IsNull()&&surf->Value(1,4).Z()==0,"zero distance preserves source equation");
 std::cout<<count<<" checks, "<<fail<<" failures\n";return fail?1:0;}
