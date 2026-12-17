#pragma once
#include <BndLib_Add2dCurve.hxx>
#include <Bnd_Box2d.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Precision.hxx>
#include <cmath>

namespace ProjectionBounds {
// The chart check needs an enclosure. A positive-weight spline lies in its
// pole hull over its natural domain, including every copy of a periodic span.
// Keep the full hull when the edge trims the curve. A loose bound merely
// withholds the optional replacement.
template<class Curve>
bool poleBounds(const Curve& curve, double first, double last, Bnd_Box2d& box) {
    if (!curve->IsPeriodic() && (first < curve->FirstParameter() || last > curve->LastParameter()))
        return false;
    for (int i=1; i<=curve->NbPoles(); ++i) {
        const auto& p=curve->Pole(i);
        const double w=curve->Weight(i);
        if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(w) || w<=0.)
            return false;
        box.Add(p);
    }
    return !box.IsVoid();
}

inline bool enclose(const Handle(Geom2d_Curve)& curve, double first, double last, Bnd_Box2d& out) {
    if (curve.IsNull() || !std::isfinite(first) || !std::isfinite(last) ||
        Precision::IsInfinite(first) || Precision::IsInfinite(last) || first>=last) return false;
    Bnd_Box2d box;
    Geom2dAdaptor_Curve adaptor(curve);
    switch (adaptor.GetType()) {
        case GeomAbs_BSplineCurve:
            if (!poleBounds(adaptor.BSpline(),first,last,box)) return false;
            break;
        case GeomAbs_BezierCurve:
            if (!poleBounds(adaptor.Bezier(),first,last,box)) return false;
            break;
        case GeomAbs_Line: case GeomAbs_Circle: case GeomAbs_Ellipse:
        case GeomAbs_Hyperbola: case GeomAbs_Parabola:
            BndLib_Add2dCurve::Add(curve,first,last,0.,box);
            break;
        default: return false;
    }
    if (box.IsVoid() || box.IsWhole()) return false;
    out=box;
    return true;
}
}
