#include "backend/ProjectionBounds.h"
#include <Geom2d_Circle.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom2dConvert.hxx>
#include <iostream>
#include <stdexcept>

int main() {
    try {
        TColgp_Array1OfPnt2d poles(1,3);
        poles(1)={0,0};poles(2)={1,3};poles(3)={2,0};
        TColStd_Array1OfReal weights(1,3);
        weights(1)=1;weights(2)=2;weights(3)=1;
        Handle(Geom2d_BezierCurve) bezier=new Geom2d_BezierCurve(poles,weights);
        Handle(Geom2d_BSplineCurve) spline=Geom2dConvert::CurveToBSplineCurve(bezier);
        for (Handle(Geom2d_Curve) curve : {Handle(Geom2d_Curve)(bezier),Handle(Geom2d_Curve)(spline)}) {
            Bnd_Box2d b;
            if (!ProjectionBounds::enclose(curve,0,1,b) || !b.IsOut(gp_Pnt2d(1,4)) ||
                b.IsOut(gp_Pnt2d(1,2))) throw std::runtime_error("Rational interior must be enclosed");
            if (ProjectionBounds::enclose(curve,-.1,1,b))
                throw std::runtime_error("Cannot certify a polynomial continuation with the natural pole hull");
            Handle(Geom2d_TrimmedCurve) trim=new Geom2d_TrimmedCurve(curve,.25,.75);
            if (!ProjectionBounds::enclose(trim,.25,.75,b) || b.IsOut(curve->Value(.5)))
                throw std::runtime_error("Lost interior point of a trimmed curve");
        }
        Handle(Geom2d_Circle) circle=new Geom2d_Circle(gp_Ax2d({0,0},{1,0}),2);
        Bnd_Box2d b;
        if (!ProjectionBounds::enclose(circle,0,M_PI,b) || b.IsOut(gp_Pnt2d(0,2))
                || !b.IsOut(gp_Pnt2d(0,-1))) throw std::runtime_error("Wrong analytic half circle");
        Handle(Geom2d_OffsetCurve) offset=new Geom2d_OffsetCurve(bezier,1);
        if (ProjectionBounds::enclose(offset,0,1,b))
            throw std::runtime_error("Offset curve has no supported pole hull");
        return 0;
    } catch (const Standard_Failure& e) { std::cerr<<e.GetMessageString()<<'\n'; }
      catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; }
    return 1;
}
