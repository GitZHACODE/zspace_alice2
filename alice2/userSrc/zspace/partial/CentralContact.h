#pragma once
// Convex clipping of each segment against deposited top triangles in the
// fixed printing direction gives uncovered length, including sub-TCP slits.
struct ContactFootprint {
    using UV=Eigen::Vector2d;
    struct Facet {std::array<UV,3> p;UV lo,hi;};
    Point origin,x,y;
    std::vector<Facet> facets;
    static double cross(const UV& a,const UV& b){return a.x()*b.y()-a.y()*b.x();}
    UV project(const Point& p)const{return {(p-origin).dot(x),(p-origin).dot(y)};}
    ContactFootprint(const std::vector<BeadFacet>& roof,const Point& p,const Point& normal,const Point& axis,double minDepth,double maxDepth):
        origin(p),x(axis.unitOrthogonal()),y(axis.cross(x)){
        const double alignment=axis.dot(normal);
        if(alignment<1.e-5)return;
        for(const auto& face:roof){
            std::vector<Point> poly(face.begin(),face.end());
            // Clip actual material by contact depth before projecting.
            for(bool nearSide:{true,false}){
                auto signedDistance=[&](const Point& q){double h=(origin-q).dot(normal)/alignment;return nearSide?h-minDepth:maxDepth-h;};
                std::vector<Point> keep;
                for(size_t j=0;j<poly.size();++j){
                    const Point& a=poly[j];const Point& b=poly[(j+1)%poly.size()];
                    double da=signedDistance(a),db=signedDistance(b);
                    if(da>=0)keep.push_back(a);
                    if((da>=0)!=(db>=0))keep.push_back(blend(a,b,da/(da-db)));
                }
                poly.swap(keep);
            }
            for(size_t j=1;j+1<poly.size();++j){
                Facet f;f.p={project(poly[0]),project(poly[j]),project(poly[j+1])};
                double area=cross(f.p[1]-f.p[0],f.p[2]-f.p[0]);
                if(std::abs(area)<1.e-10)continue;
                if(area<0)std::swap(f.p[1],f.p[2]);
                f.lo=f.p[0].cwiseMin(f.p[1]).cwiseMin(f.p[2]);f.hi=f.p[0].cwiseMax(f.p[1]).cwiseMax(f.p[2]);
                facets.push_back(std::move(f));
            }
        }
    }
    double covered(const Point& p,const Point& q)const{
        UV a=project(p),b=project(q),v=b-a,lo=a.cwiseMin(b),hi=a.cwiseMax(b);
        std::vector<std::pair<double,double>> spans;
        for(const auto& f:facets){
            if((f.lo.array()>hi.array()+1.e-6).any()||(f.hi.array()<lo.array()-1.e-6).any())continue;
            double left=0.,right=1.;
            for(size_t i=0;i<3;++i){
                UV edge=f.p[(i+1)%3]-f.p[i];double s=cross(edge,a-f.p[i])+1.e-7,t=cross(edge,v);
                if(std::abs(t)<1.e-10){if(s<0.){right=-1.;break;}}
                else if(t>0.)left=std::max(left,-s/t);
                else right=std::min(right,-s/t);
            }
            if(right>left)spans.emplace_back(left,right);
        }
        std::sort(spans.begin(),spans.end());
        double end=0.,covered=0.;
        for(auto [left,right]:spans){covered+=std::max(0.,right-std::max(left,end));end=std::max(end,right);}
        return std::clamp(covered,0.,1.)*(q-p).norm();
    }
};
