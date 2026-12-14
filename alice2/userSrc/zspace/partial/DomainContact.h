#pragma once
#include "DomainRayTree.h"
namespace domain {
// Test surface contact where two independently triangulated, sloped beads
// meet. Clip the previous top in 3D before subtracting its projected area.
// The allowable penetration is the measured depth spread across that bead,
// never an arbitrary fraction of its width or layer height.
std::vector<Point> slabClip(const std::vector<Point>& poly,const Point& normal,const Point& origin,double limit,double sign){
    std::vector<Point> out;if(poly.empty())return out;
    Point last=poly.back();double a=sign*((last-origin).dot(normal)-limit);
    for(const auto& p:poly){double b=sign*((p-origin).dot(normal)-limit);
        if((a>=0)!=(b>=0))out.push_back(blend(last,p,a/(a-b)));if(b>=0)out.push_back(p);last=p;a=b;
    }return out;
}
bool seated(const Move& m,const std::vector<BeadFacet>& support,const std::vector<double>& spread,size_t begin=0,size_t end=std::numeric_limits<size_t>::max()){
    auto faces=beadSurface(m,false);if(faces.empty()||support.empty()||spread.size()!=m.targets.size())return false;
    for(size_t i=2*begin;i<faces.size() && i/2<end;++i){
        size_t k=i/2;auto& f=faces[i];Point n=(f[1]-f[0]).cross(f[2]-f[0]);if(n.norm()<1e-10)continue;
        n.normalize();if(n.dot(m.targets[k].axis)<0)n=-n;
        Point u=n.unitOrthogonal(),v=n.cross(u);auto xy=[&](const Point& p){return FootPoint((p-f[0]).dot(u),(p-f[0]).dot(v));};
        const double allowance=std::min(std::min(m.targets[k].height,m.targets[k+1].height)-.001,
            std::max(spread[k],spread[k+1])+std::abs(m.targets[k].height-m.targets[k+1].height))+.001;
        Point mn=f[0].cwiseMin(f[1]).cwiseMin(f[2]),mx=f[0].cwiseMax(f[1]).cwiseMax(f[2]);
        Point low=mn.cwiseMin(mn+n*allowance)-Point::Constant(.002),high=mx.cwiseMax(mx+n*allowance)+Point::Constant(.002);
        FootPolygon start{xy(f[0]),xy(f[1]),xy(f[2])};double tol=std::max(1e-8,footArea(start)*1e-5);
        std::vector<FootPolygon> remaining{start};
        for(const auto& t:support){
            if((t[0].cwiseMin(t[1]).cwiseMin(t[2]).array()>high.array()).any()||
               (t[0].cwiseMax(t[1]).cwiseMax(t[2]).array()<low.array()).any())continue;
            auto poly=slabClip({t[0],t[1],t[2]},n,f[0],-.001,1);
            poly=slabClip(poly,n,f[0],allowance,-1);if(poly.size()<3)continue;
            FootPolygon clip;for(auto& p:poly)clip.push_back(xy(p));if(footArea(clip)<1e-10)continue;
            double signedArea=0;for(size_t j=1;j+1<clip.size();++j)signedArea+=footCross(clip[j]-clip[0],clip[j+1]-clip[0]);
            if(signedArea<0)std::reverse(clip.begin(),clip.end());
            std::vector<FootPolygon> next;for(auto piece:remaining)for(size_t j=0;j<clip.size();++j){
                auto a=clip[j],b=clip[(j+1)%clip.size()];if((a-b).squaredNorm()<1e-20)continue;
                auto outside=clipFootEdge(piece,a,b,-1);if(footArea(outside)>1e-12)next.push_back(std::move(outside));
                piece=clipFootEdge(piece,a,b,1);if(piece.size()<3)break;
            }remaining.swap(next);if(remaining.empty())break;
        }
        double missing=0;for(auto& piece:remaining)missing+=footArea(piece);if(missing>tol)return false;
    }
    return true;
}
bool fitSample(Move& m,size_t i,const std::vector<BeadFacet>& below,double limit,double& spread,const RayTree* index=nullptr){
    auto& t=m.targets[i];Point chord=m.targets[std::min(i+1,m.targets.size()-1)].p-m.targets[i?i-1:0].p;
    Point side=t.axis.cross(chord);if(side.norm()<1e-8)return false;side.normalize();double lo=1e100,hi=0;
    for(double w:{-.5,0.,.5}){double h=index?index->distance(t.p+w*t.width*side,t.axis,limit):firstBeadContact(t.p+w*t.width*side,t.axis,below,limit);
        if(!std::isfinite(h))return false;lo=std::min(lo,h);hi=std::max(hi,h);}
    spread=hi-lo;t.height=hi;return true;
}
// Isolate only the parts of a *baseline full* bead that were already over a
// designed slot. They may remain at exactly the same underside position. A
// newly inserted course never receives this exemption. Ignoring depth during
// subtraction conservatively counts material anywhere on the previous course.
std::vector<BeadFacet> oldOpenings(const Move& full,const Move& prev){
    std::vector<BeadFacet> holes;auto faces=beadSurface(full,false),under=beadSurface(prev,true);
    for(size_t i=0;i<faces.size();++i){
        const auto& f=faces[i];Point n=(f[1]-f[0]).cross(f[2]-f[0]);
        if(n.norm()<1e-8)continue;n.normalize();Point axis=(full.targets[i/2].axis+full.targets[i/2+1].axis).normalized();
        double den=n.dot(axis);if(std::abs(den)<1e-6)continue;
        Point u=axis.unitOrthogonal(),v=axis.cross(u);
        auto xy=[&](const Point& p){return FootPoint((p-f[0]).dot(u),(p-f[0]).dot(v));};
        auto xyz=[&](const FootPoint& q)->Point{Point off=u*q.x()+v*q.y();return f[0]+off-axis*off.dot(n)/den;};
        FootPolygon face{xy(f[0]),xy(f[1]),xy(f[2])};std::vector<FootPolygon> left{face};
        const auto low=face[0].cwiseMin(face[1]).cwiseMin(face[2]).eval(),high=face[0].cwiseMax(face[1]).cwiseMax(face[2]).eval();
        for(auto& t:under){
            FootPoint a=xy(t[0]),b=xy(t[1]),c=xy(t[2]);
            if((a.cwiseMin(b).cwiseMin(c).array()>high.array()).any()||(a.cwiseMax(b).cwiseMax(c).array()<low.array()).any())continue;
            if(footCross(b-a,c-a)<0)std::swap(b,c);if(std::abs(footCross(b-a,c-a))<1e-12)continue;
            std::vector<FootPolygon> next;
            for(auto piece:left)for(auto edge:{std::pair{a,b},std::pair{b,c},std::pair{c,a}}){
                auto outside=clipFootEdge(piece,edge.first,edge.second,-1.);if(footArea(outside)>1e-10)next.push_back(std::move(outside));
                piece=clipFootEdge(piece,edge.first,edge.second,1.);if(piece.size()<3)break;
            }left.swap(next);if(left.empty())break;
        }
        for(auto& part:left)for(size_t j=1;j+1<part.size();++j)
            holes.push_back({xyz(part[0]),xyz(part[j]),xyz(part[j+1])});
    }
    return holes;
}

}
