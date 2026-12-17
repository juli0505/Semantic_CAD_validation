#include "SplineOffsetCertificate.h"

#include <boost/multiprecision/cpp_int.hpp>
#include <Standard_Failure.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cadval::spline_offset {
namespace {
using Rational = boost::multiprecision::cpp_rational;
using Integer = boost::multiprecision::cpp_int;
constexpr int maxDegree = 8;
constexpr int maxPoles = 256;
constexpr int maxSpans = 64;
constexpr unsigned maxBits = 16384;

struct Budget {
    std::size_t operations = 0;
    void spend(std::size_t n = 1) {
        operations += n;
        if (operations > 3000000) throw std::runtime_error("exact arithmetic operation cap");
    }
};

void bounded(const Rational& r) {
    Integer n = numerator(r);
    if (n < 0) n = -n;
    const Integer d = denominator(r);
    if ((n != 0 && boost::multiprecision::msb(n) >= maxBits) ||
        boost::multiprecision::msb(d) >= maxBits)
        throw std::runtime_error("exact arithmetic bit cap");
}

Rational exact(double x) {
    if (!std::isfinite(x)) throw std::runtime_error("non-finite spline data");
    static_assert(sizeof(double) == sizeof(std::uint64_t));
    static_assert(std::numeric_limits<double>::is_iec559);
    std::uint64_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    const auto exponent = static_cast<int>((bits >> 52) & 0x7ff);
    const std::uint64_t fraction = bits & ((std::uint64_t(1) << 52) - 1);
    Integer significand = exponent ? (fraction | (std::uint64_t(1) << 52)) : fraction;
    if (bits >> 63) significand = -significand;
    const int shift = exponent ? exponent - 1023 - 52 : -1074;
    if (shift >= 0) return Rational(significand << shift);
    return Rational(significand, Integer(1) << (-shift));
}

// Exact power coefficients on one local [0,1]^2 knot cell. Trimming only exact
// zero coefficients keeps rational representations of low-degree fields small.
struct Poly {
    int nx = 1, ny = 1;
    std::vector<Rational> c{Rational(0)};
    Poly() = default;
    Poly(int x, int y) : nx(x), ny(y), c(x*y) {}
    Rational& at(int x, int y) { return c[x*ny+y]; }
    const Rational& at(int x, int y) const { return c[x*ny+y]; }
    void trim() {
        int x = nx, y = ny;
        while (x > 1) {
            bool nonzero = false;
            for (int j=0; j<y; ++j) nonzero |= at(x-1,j) != 0;
            if (nonzero) break;
            --x;
        }
        while (y > 1) {
            bool nonzero = false;
            for (int i=0; i<x; ++i) nonzero |= at(i,y-1) != 0;
            if (nonzero) break;
            --y;
        }
        if (x != nx || y != ny) {
            Poly p(x,y);
            for (int i=0;i<x;++i) for (int j=0;j<y;++j) p.at(i,j)=at(i,j);
            *this=std::move(p);
        }
        for (const auto& value:c) bounded(value);
    }
    bool zero() const { return std::all_of(c.begin(),c.end(),[](const Rational& x){return x==0;}); }
};

Poly add(const Poly& a, const Poly& b, int sign=1) {
    Poly r(std::max(a.nx,b.nx),std::max(a.ny,b.ny));
    for(int i=0;i<a.nx;++i) for(int j=0;j<a.ny;++j) r.at(i,j)=a.at(i,j);
    for(int i=0;i<b.nx;++i) for(int j=0;j<b.ny;++j) r.at(i,j)+=sign*b.at(i,j);
    r.trim(); return r;
}
Poly mul(const Poly& a,const Poly& b,Budget& budget) {
    Poly r(a.nx+b.nx-1,a.ny+b.ny-1);
    for(int i=0;i<a.nx;++i) for(int j=0;j<a.ny;++j) if(a.at(i,j)!=0)
        for(int k=0;k<b.nx;++k) for(int l=0;l<b.ny;++l) if(b.at(k,l)!=0) {
            budget.spend(); r.at(i+k,j+l)+=a.at(i,j)*b.at(k,l);
        }
    r.trim(); return r;
}
Poly derivative(const Poly& a,bool u) {
    Poly r(u?std::max(1,a.nx-1):a.nx,u?a.ny:std::max(1,a.ny-1));
    for(int i=0;i<a.nx;++i) for(int j=0;j<a.ny;++j)
        if(u ? i>0 : j>0) r.at(u?i-1:i,u?j:j-1)=(u?i:j)*a.at(i,j);
    r.trim(); return r;
}
using Vector = std::array<Poly,3>;
using Homogeneous = std::array<Poly,4>;
Poly dot(const Vector& a,const Vector& b,Budget& budget) {
    Poly r;
    for(int k=0;k<3;++k) r=add(r,mul(a[k],b[k],budget));
    return r;
}
Vector cross(const Vector& a,const Vector& b,Budget& budget) {
    Vector r;
    for(int k=0;k<3;++k) r[k]=add(mul(a[(k+1)%3],b[(k+2)%3],budget),
                                 mul(a[(k+2)%3],b[(k+1)%3],budget),-1);
    return r;
}
Vector tangent(const Homogeneous& h,bool u,Budget& budget) {
    const Poly dw=derivative(h[3],u);
    Vector r;
    for(int k=0;k<3;++k)
        r[k]=add(mul(derivative(h[k],u),h[3],budget),mul(h[k],dw,budget),-1);
    return r;
}

struct Axis {
    int degree;
    std::vector<Rational> knots, breaks;
};
struct Surface {
    Axis u,v;
    int nu,nv;
    std::vector<std::array<Rational,4>> poles;
};
Axis readAxis(const Handle(Geom_BSplineSurface)& s,bool u) {
    Axis a;
    a.degree=u?s->UDegree():s->VDegree();
    const int count=u?s->NbUKnots():s->NbVKnots();
    if (a.degree<1 || a.degree>maxDegree || count<2 || count>maxSpans+1)
        throw std::runtime_error("spline degree/knot resource cap");
    const auto knot=[&](int i){return exact(u?s->UKnot(i):s->VKnot(i));};
    const auto mult=[&](int i){return u?s->UMultiplicity(i):s->VMultiplicity(i);};
    if(mult(1)!=a.degree+1 || mult(count)!=a.degree+1)
        throw std::runtime_error("non-clamped spline support");
    const Rational lo=knot(1), length=knot(count)-lo;
    if(length<=0) throw std::runtime_error("empty spline support");
    for(int i=1;i<=count;++i) {
        const Rational t=(knot(i)-lo)/length;
        bounded(t);
        if(i>1 && t<=a.breaks.back()) throw std::runtime_error("unordered knots");
        const int m=mult(i);
        if(m<1 || (i>1 && i<count && m>a.degree-1))
            throw std::runtime_error("spline not certified C1 across knots");
        a.breaks.push_back(t);
        for(int j=0;j<m;++j) a.knots.push_back(t);
    }
    return a;
}
Surface readSurface(const Handle(Geom_BSplineSurface)& s) {
    if(s.IsNull()) throw std::runtime_error("null spline");
    if(s->IsUPeriodic() || s->IsVPeriodic()) throw std::runtime_error("periodic chart unsupported");
    Surface r;
    r.nu=s->NbUPoles(); r.nv=s->NbVPoles();
    if(r.nu<2 || r.nv<2 || r.nu>maxPoles || r.nv>maxPoles || r.nu*r.nv>maxPoles)
        throw std::runtime_error("spline pole resource cap");
    r.u=readAxis(s,true); r.v=readAxis(s,false);
    if(static_cast<int>(r.u.knots.size())!=r.nu+r.u.degree+1 ||
       static_cast<int>(r.v.knots.size())!=r.nv+r.v.degree+1)
        throw std::runtime_error("inconsistent spline knot/pole counts");
    for(int i=1;i<=r.nu;++i) for(int j=1;j<=r.nv;++j) {
        const gp_Pnt p=s->Pole(i,j);
        const Rational w=exact(s->Weight(i,j));
        if(w<=0) throw std::runtime_error("non-positive rational weight");
        std::array<Rational,4> h{exact(p.X())*w,exact(p.Y())*w,exact(p.Z())*w,w};
        for(const auto& x:h) bounded(x);
        r.poles.push_back(std::move(h));
    }
    return r;
}

using Uni = std::vector<Rational>;
// Cox-de Boor recurrence evaluated symbolically; the midpoint only selects the
// knot interval. It never tests geometric properties or estimates a residual.
std::vector<Uni> basis(const Axis& a,const Rational& lo,const Rational& hi,Budget& budget) {
    const Rational midpoint=(lo+hi)/2, delta=hi-lo;
    std::vector<Uni> prev(a.knots.size()-1,Uni(1));
    for(std::size_t i=0;i<prev.size();++i)
        if(a.knots[i]<=midpoint && midpoint<a.knots[i+1]) prev[i][0]=1;
    for(int d=1;d<=a.degree;++d) {
        std::vector<Uni> next(prev.size()-1,Uni(d+1));
        for(std::size_t i=0;i<next.size();++i) {
            const Rational left=a.knots[i+d]-a.knots[i];
            const Rational right=a.knots[i+d+1]-a.knots[i+1];
            for(int k=0;k<d;++k) {
                budget.spend(4);
                if(left!=0) {
                    next[i][k]+=prev[i][k]*(lo-a.knots[i])/left;
                    next[i][k+1]+=prev[i][k]*delta/left;
                }
                if(right!=0) {
                    next[i][k]+=prev[i+1][k]*(a.knots[i+d+1]-lo)/right;
                    next[i][k+1]-=prev[i+1][k]*delta/right;
                }
            }
        }
        prev=std::move(next);
    }
    for(const auto& p:prev) for(const auto& x:p) bounded(x);
    return prev;
}
Homogeneous patch(const Surface& s,const Rational& ulo,const Rational& uhi,
                  const Rational& vlo,const Rational& vhi,ChartMap map,Budget& budget) {
    Rational ul=map.swapUV?vlo:ulo, uh=map.swapUV?vhi:uhi;
    Rational vl=map.swapUV?ulo:vlo, vh=map.swapUV?uhi:vhi;
    if(map.reverseU) {ul=1-ul; uh=1-uh;}
    if(map.reverseV) {vl=1-vl; vh=1-vh;}
    const auto bu=basis(s.u,ul,uh,budget),bv=basis(s.v,vl,vh,budget);
    const int du=map.swapUV?s.v.degree:s.u.degree, dv=map.swapUV?s.u.degree:s.v.degree;
    Homogeneous h{Poly(du+1,dv+1),Poly(du+1,dv+1),Poly(du+1,dv+1),Poly(du+1,dv+1)};
    for(int i=0;i<s.nu;++i) for(int j=0;j<s.nv;++j)
        for(int k=0;k<=s.u.degree;++k) if(bu[i][k]!=0)
            for(int l=0;l<=s.v.degree;++l) if(bv[j][l]!=0) {
                const Rational coefficient=bu[i][k]*bv[j][l];
                for(int c=0;c<4;++c) {
                    budget.spend();
                    h[c].at(map.swapUV?l:k,map.swapUV?k:l)+=coefficient*s.poles[i*s.nv+j][c];
                }
            }
    for(auto& p:h) p.trim();
    return h;
}

std::vector<Rational> mergedBreaks(const Axis& a,const Axis& b,bool reverse) {
    std::vector<Rational> r=a.breaks;
    for(const auto& x:b.breaks) r.push_back(reverse?Rational(1-x):x);
    std::sort(r.begin(),r.end()); r.erase(std::unique(r.begin(),r.end()),r.end());
    return r;
}

Rational binomial(int n,int k) {
    Integer r=1;
    for(int j=1;j<=k;++j) {r*=n-j+1; r/=j;}
    return Rational(r);
}
// Same storage shape as Poly, now Bernstein coefficients on the closed cell.
Poly bernstein(const Poly& p,Budget& budget) {
    Poly u(p.nx,p.ny),r(p.nx,p.ny);
    for(int i=0;i<p.nx;++i) for(int k=0;k<=i;++k) {
        const Rational factor=binomial(i,k)/binomial(p.nx-1,k);
        for(int j=0;j<p.ny;++j) {budget.spend();u.at(i,j)+=p.at(k,j)*factor;}
    }
    for(int j=0;j<p.ny;++j) for(int k=0;k<=j;++k) {
        const Rational factor=binomial(j,k)/binomial(p.ny-1,k);
        for(int i=0;i<p.nx;++i) {budget.spend();r.at(i,j)+=u.at(i,k)*factor;}
    }
    for(const auto& x:r.c) bounded(x);
    return r;
}
std::pair<Poly,Poly> split(const Poly& p,bool u,Budget& budget) {
    Poly left(p.nx,p.ny),right(p.nx,p.ny);
    const int count=u?p.nx:p.ny, lines=u?p.ny:p.nx;
    for(int j=0;j<lines;++j) {
        Uni work(count);
        for(int i=0;i<count;++i) work[i]=u?p.at(i,j):p.at(j,i);
        for(int level=0;level<count;++level) {
            if(u) {left.at(level,j)=work[0];right.at(count-1-level,j)=work[count-1-level];}
            else {left.at(j,level)=work[0];right.at(j,count-1-level)=work[count-1-level];}
            for(int i=0;i<count-1-level;++i) {budget.spend();work[i]=(work[i]+work[i+1])/2;}
        }
    }
    for(const auto& x:left.c) bounded(x);
    for(const auto& x:right.c) bounded(x);
    return {std::move(left),std::move(right)};
}
bool regularBox(const Vector& normal,int depth,int& nodes,Budget& budget) {
    if(++nodes>2048) return false;
    for(const Poly& p:normal) {
        bool positive=true,negative=true;
        for(const auto& x:p.c) {positive &= x>0;negative &= x<0;}
        if(positive || negative) return true;
    }
    if(depth>=10) return false;
    Vector left,right;
    for(int k=0;k<3;++k) {
        auto halves=split(normal[k],depth%2==0,budget);
        left[k]=std::move(halves.first);right[k]=std::move(halves.second);
    }
    return regularBox(left,depth+1,nodes,budget) && regularBox(right,depth+1,nodes,budget);
}
bool regular(const Vector& u,const Vector& v,Budget& budget) {
    Vector n=cross(u,v,budget);
    for(auto& p:n) p=bernstein(p,budget);
    int nodes=0;
    return regularBox(n,0,nodes,budget);
}
bool positiveBox(const Poly& p,int depth,int& nodes,Budget& budget) {
    if(++nodes>2048) return false;
    bool positive=true,nonpositive=true;
    for(const auto& x:p.c) {positive &= x>0;nonpositive &= x<=0;}
    if(positive) return true;
    if(nonpositive || depth>=10) return false;
    const bool u=p.ny==1 || (p.nx>1 && depth%2==0);
    auto halves=split(p,u,budget);
    return positiveBox(halves.first,depth+1,nodes,budget) &&
           positiveBox(halves.second,depth+1,nodes,budget);
}
bool positive(const Poly& p,Budget& budget) {
    int nodes=0;
    return positiveBox(bernstein(p,budget),0,nodes,budget);
}
bool regularOffsetBranch(const Vector& pu,const Vector& pv,
                         const Vector& qu,const Vector& qv,Budget& budget) {
    const Poly m00=dot(pu,qu,budget),m01=dot(pu,qv,budget);
    const Poly m10=dot(pv,qu,budget),m11=dot(pv,qv,budget);
    if(!add(m01,m10,-1).zero() || !positive(m00,budget)) return false;
    const Poly determinant=add(mul(m00,m11,budget),mul(m01,m10,budget),-1);
    return positive(determinant,budget);
}
} // namespace

Result certify(const Handle(Geom_BSplineSurface)& a,const Handle(Geom_BSplineSurface)& b,ChartMap map) {
    Result result; result.map=map;
    try {
        Budget budget;
        const Surface s=readSurface(a),t=readSurface(b);
        const auto us=mergedBreaks(s.u,map.swapUV?t.v:t.u,map.swapUV?map.reverseV:map.reverseU);
        const auto vs=mergedBreaks(s.v,map.swapUV?t.u:t.v,map.swapUV?map.reverseU:map.reverseV);
        if((us.size()-1)*(vs.size()-1)>maxSpans)
            throw std::runtime_error("common knot-cell resource cap");
        Rational constant=0;
        bool first=true;
        for(std::size_t i=1;i<us.size();++i) for(std::size_t j=1;j<vs.size();++j) {
            const Homogeneous p=patch(s,us[i-1],us[i],vs[j-1],vs[j],{},budget);
            const Homogeneous q=patch(t,us[i-1],us[i],vs[j-1],vs[j],map,budget);
            Vector separation;
            for(int k=0;k<3;++k)
                separation[k]=add(mul(q[k],p[3],budget),mul(p[k],q[3],budget),-1);
            const Vector pu=tangent(p,true,budget),pv=tangent(p,false,budget);
            if(!dot(separation,pu,budget).zero() || !dot(separation,pv,budget).zero())
                throw std::runtime_error("exact normal-offset identity not established for this chart");
            const Poly w=mul(p[3],q[3],budget),w2=mul(w,w,budget);
            const Poly distance=dot(separation,separation,budget);
            if(w2.at(0,0)<=0) throw std::runtime_error("positive denominator not established");
            const Rational c=distance.at(0,0)/w2.at(0,0);
            if(c<0 || (!first && c!=constant))
                throw std::runtime_error("one constant squared gap not established across knot cells");
            if(first) {constant=c;first=false;}
            Poly scaled=w2;
            for(auto& x:scaled.c) x*=constant;
            if(!add(distance,scaled,-1).zero())
                throw std::runtime_error("exact constant-gap identity not established for this chart");
            const Vector qu=tangent(q,true,budget),qv=tangent(q,false,budget);
            if(!regular(pu,pv,budget) || !regular(qu,qv,budget))
                throw std::runtime_error("whole-support regularity not established within subdivision cap");
            if(!regularOffsetBranch(pu,pv,qu,qv,budget))
                throw std::runtime_error("positive tangent correspondence/no focal crossing not certified");
        }
        // Positive weights + C1 + regularity make the signed normal branch
        // continuous on a connected rectangle. For c>0 it cannot change sign;
        // for c=0 the exact identity establishes coincidence.
        result.squaredGap=constant.convert_to<double>();
        if(!std::isfinite(result.squaredGap) || (constant>0 && result.squaredGap==0))
            throw std::runtime_error("squared gap exceeds reporting range");
        result.squaredGapExact=constant.str();
        result.certified=true;
        result.reason="exact rational normal offset, regular supports and no focal crossing certified";
    } catch(const Standard_Failure& e) {
        result.reason=std::string("OCCT spline access failed: ")+(e.GetMessageString()?e.GetMessageString():"unknown");
    } catch(const std::exception& e) {
        result.reason=e.what();
    }
    return result;
}

bool certifiedRotationalSupport(const Handle(Geom_BSplineSurface)& surface,
                               const gp_Ax1& axis,std::string* reason) {
    try {
        Budget budget;
        const Surface s=readSurface(surface);
        if((s.u.breaks.size()-1)*(s.v.breaks.size()-1)>maxSpans)
            throw std::runtime_error("rotational-support knot-cell resource cap");
        Vector direction;
        for(int k=0;k<3;++k) direction[k].at(0,0)=exact(axis.Direction().Coord(k+1));
        for(std::size_t i=1;i<s.u.breaks.size();++i)
            for(std::size_t j=1;j<s.v.breaks.size();++j) {
                const Homogeneous h=patch(s,s.u.breaks[i-1],s.u.breaks[i],
                                          s.v.breaks[j-1],s.v.breaks[j],{},budget);
                Vector relative;
                for(int k=0;k<3;++k) {
                    Poly originWeight=h[3];
                    const Rational origin=exact(axis.Location().Coord(k+1));
                    for(auto& coefficient:originWeight.c) coefficient*=origin;
                    originWeight.trim();
                    relative[k]=add(h[k],originWeight,-1);
                }
                // No normalized frame or approximate conic recognition is used.
                // For S=H/W, U/W^2 and V/W^2 are the parameter derivatives;
                // R/W = a x (S-o). Positive weights ensure W>0. The exact zero
                // identity proves the nonzero rotational field tangent at every
                // regular point, hence its local flow stays on the support.
                const Vector u=tangent(h,true,budget),v=tangent(h,false,budget);
                const Vector rotation=cross(direction,relative,budget);
                if(!dot(cross(u,v,budget),rotation,budget).zero())
                    throw std::runtime_error("exact rotational tangency identity not established");
                if(!regular(u,v,budget))
                    throw std::runtime_error("whole-support regularity not certified");
                if(!positive(dot(rotation,rotation,budget),budget))
                    throw std::runtime_error("whole-support separation from axis not certified");
            }
        if(reason) *reason="exact rotational tangency, regular support and separation from axis certified";
        return true;
    } catch(const Standard_Failure& e) {
        if(reason) *reason=std::string("OCCT spline access failed: ")+(e.GetMessageString()?e.GetMessageString():"unknown");
    } catch(const std::exception& e) {
        if(reason) *reason=e.what();
    }
    return false;
}

bool certifiedPlane(const Handle(Geom_BSplineSurface)& surface,gp_Pln& plane,std::string* reason,std::array<std::string,3>* exactNormal) {
    try {
        const Surface s=readSurface(surface);
        using Point = std::array<Rational,3>;
        std::vector<Point> points;
        for(const auto& p:s.poles) points.push_back({p[0]/p[3],p[1]/p[3],p[2]/p[3]});
        const Point origin=points.front();
        Point edge{},normal{};
        bool haveEdge=false,haveNormal=false;
        for(const auto& p:points) {
            Point delta{p[0]-origin[0],p[1]-origin[1],p[2]-origin[2]};
            if(!haveEdge) {
                if(delta[0]!=0 || delta[1]!=0 || delta[2]!=0) {edge=delta;haveEdge=true;}
            } else {
                for(int k=0;k<3;++k)
                    normal[k]=edge[(k+1)%3]*delta[(k+2)%3]-edge[(k+2)%3]*delta[(k+1)%3];
                if(normal[0]!=0 || normal[1]!=0 || normal[2]!=0) {haveNormal=true;break;}
            }
        }
        if(!haveNormal) throw std::runtime_error("no noncollinear plane-defining poles");
        for(const auto& p:points) {
            Rational product=0;
            for(int k=0;k<3;++k) product+=(p[k]-origin[k])*normal[k];
            bounded(product);
            if(product!=0) throw std::runtime_error("Euclidean poles not exactly coplanar");
        }
        const Result regularity=certify(surface,surface);
        if(!regularity.certified) throw std::runtime_error(regularity.reason);
        Rational magnitude=0;
        for(const auto& x:normal) {const Rational ax=x<0?Rational(-x):x;if(ax>magnitude)magnitude=ax;}
        const gp_Dir direction((normal[0]/magnitude).convert_to<double>(),
                               (normal[1]/magnitude).convert_to<double>(),
                               (normal[2]/magnitude).convert_to<double>());
        plane=gp_Pln(surface->Pole(1,1),direction);
        if(exactNormal)for(int k=0;k<3;++k)(*exactNormal)[k]=normal[k].str();
        if(reason) *reason="exactly coplanar poles and regular support certified";
        return true;
    } catch(const Standard_Failure& e) {
        if(reason) *reason=std::string("OCCT plane construction failed: ")+(e.GetMessageString()?e.GetMessageString():"unknown");
    } catch(const std::exception& e) {
        if(reason) *reason=e.what();
    }
    return false;
}
} // namespace cadval::spline_offset
