#include "ShapeMeasures.h"
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <cstdlib>
#include <iostream>
#include <iomanip>

namespace {
[[noreturn]] void failed(const char* reason) {
    throw std::runtime_error(std::string("IndeterminateGeometry: measure integration ")+reason);
}
template<class Integrate> double refined(Integrate integrate, bool nonnegative) {
    bool havePrevious=false;
    double previous=0;
    for(double request : {1e-6,1e-8,1e-10,1e-12,1e-14}) {
        GProp_GProps properties;
        double estimate;
        try { estimate=integrate(properties,request); }
        catch(const Standard_Failure&) { failed("failed in OCCT"); }
        const double mass=properties.Mass();
        if(std::getenv("CADVAL_INTEGRATION_TRACE"))
            std::cerr<<std::setprecision(17)<<"measure-refinement request="<<request<<" mass="<<mass<<" estimate="<<estimate<<'\n';
        if(!std::isfinite(mass)||!std::isfinite(estimate)||estimate<0 ||(nonnegative&&mass<0))
            failed("returned nonfinite or invalid properties");
        const double scale=std::max(std::abs(previous),std::abs(mass));
        if(havePrevious && !nonnegative && previous!=0 && mass!=0 && std::signbit(previous)!=std::signbit(mass))
            failed("has unstable signed volume under refinement");
        if(havePrevious && estimate<=ShapeMeasures::RelativeAgreement &&
            (nonnegative || mass!=0) &&
            (mass==previous || (scale>0 && std::abs(mass-previous)/scale<=ShapeMeasures::RelativeAgreement)))
            return mass;
        previous=mass;havePrevious=true;
    }
    failed("did not converge under the bounded refinement policy");
}
}
double ShapeMeasures::area(const TopoDS_Shape& shape,bool skipShared) {
    return refined([&](GProp_GProps& p,double eps){return BRepGProp::SurfaceProperties(shape,p,eps,skipShared);},true);
}
double ShapeMeasures::signedVolume(const TopoDS_Shape& shape,bool onlyClosed,bool skipShared) {
    return refined([&](GProp_GProps& p,double eps){return BRepGProp::VolumeProperties(shape,p,eps,onlyClosed,skipShared);},false);
}
