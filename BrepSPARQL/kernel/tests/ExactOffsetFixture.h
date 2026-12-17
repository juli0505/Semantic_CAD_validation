#pragma once

#include <Geom_BSplineSurface.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <utility>

// Exact stored-double varying-curvature offset fixture. Original surfaces are
// S(u,v)=(3u-u^3,v,3u^2), T=S+(1/8)*(-2u,0,1-u^2)/(1+u^2),
// u=t/4, 0<=t,v<=1. All spatial coordinates are then multiplied by
// L=11849239360/2^34. Clearing the rational Bernstein pole denominators before
// this dyadic scaling avoids any approximate control points or weights.
namespace cadval::test_fixture {
inline constexpr double exactOffsetScale = 11849239360.0 / 17179869184.0;
inline constexpr double exactOffsetGap = 1481154920.0 / 17179869184.0;

inline std::pair<Handle(Geom_BSplineSurface),Handle(Geom_BSplineSurface)>
varyingCurvatureOffset() {
    constexpr double denominator=17179869184.0;
    constexpr double sx[]={0,2962309840.0,5924619680.0,8701785155.0};
    constexpr double sz[]={0,0,740577460.0,2221732380.0};
    constexpr double tx[]={0,1629270412.0,3238301440.0,4834198880.0,6424286400.0,8004771075.0};
    constexpr double tz[]={1481154920.0,1481154920.0,1683548760.0,2080886360.0,2685708620.0,3528633780.0};
    constexpr double tw[]={160,160,161,163,166,170};
    TColgp_Array2OfPnt sp(1,4,1,2),tp(1,6,1,2);
    TColStd_Array2OfReal sw(1,4,1,2),weights(1,6,1,2);
    for(int j=1;j<=2;++j) {
        const double y=(j-1)*exactOffsetScale;
        for(int i=1;i<=4;++i) {sp.SetValue(i,j,gp_Pnt(sx[i-1]/denominator,y,sz[i-1]/denominator));sw.SetValue(i,j,1);}
        for(int i=1;i<=6;++i) {tp.SetValue(i,j,gp_Pnt(tx[i-1]/denominator,y,tz[i-1]/denominator));weights.SetValue(i,j,tw[i-1]);}
    }
    TColStd_Array1OfReal knots(1,2);knots.SetValue(1,0);knots.SetValue(2,1);
    TColStd_Array1OfInteger sm(1,2),tm(1,2),vm(1,2);
    sm.Init(4);tm.Init(6);vm.Init(2);
    return {new Geom_BSplineSurface(sp,sw,knots,knots,sm,vm,3,1),
            new Geom_BSplineSurface(tp,weights,knots,knots,tm,vm,5,1)};
}
} // namespace cadval::test_fixture
