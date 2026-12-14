// Project top and bottom bead facets into the local TCP plane. Subtract each
// supporting triangle from the candidate; any remaining area is an overhang.
using FootPoint=Eigen::Vector2d;
using FootPolygon=std::vector<FootPoint>;
double footCross(const FootPoint& a,const FootPoint& b){return a.x()*b.y()-a.y()*b.x();}
double footArea(const FootPolygon& p){
    double sum=0;for(size_t i=1;i+1<p.size();++i)sum+=footCross(p[i]-p[0],p[i+1]-p[0]);
    return .5*std::abs(sum);
}
FootPolygon clipFootEdge(const FootPolygon& p,const FootPoint& a,const FootPoint& b,double side){
    FootPolygon out;if(p.empty())return out;
    FootPoint last=p.back();double ld=side*footCross(b-a,last-a);
    for(const auto& cur:p){
        double cd=side*footCross(b-a,cur-a);
        if((cd>=0)!=(ld>=0))out.push_back(last+(cur-last)*(ld/(ld-cd)));
        if(cd>=0)out.push_back(cur);
        last=cur;ld=cd;
    }
    return out;
}
using BeadFacet=std::array<Point,3>;
std::vector<BeadFacet> beadSurface(const Move& m,bool top){
    if(m.targets.size()<2)return {};
    Move local=m;local.layer=0;zObjMesh mesh;
    try{makeBeads({local},mesh);}catch(const std::runtime_error&){return {};}
    zPointArray vertices;zFnMesh(mesh).getVertexPositions(vertices);
    const bool closed=(m.targets.front().p-m.targets.back().p).norm()<1e-5;
    const size_t rings=m.targets.size()-(closed?1:0);
    if(!rings || vertices.size()!=4*rings)return {};
    auto corner=[&](size_t i,int j){const auto& v=vertices[4*(i%rings)+j];return Point(v.x,v.y,v.z);};
    std::vector<BeadFacet> result;
    for(size_t i=1;i<m.targets.size();++i){
        Point a=corner(i-1,top?0:1),b=corner(i-1,top?3:2),c=corner(i,top?3:2),d=corner(i,top?0:1);
        result.push_back({a,b,c});result.push_back({a,c,d});
    }
    return result;
}
// First contact with actual deposited material along the existing tool axis.
double firstBeadContact(const Point& p,const Point& axis,const std::vector<BeadFacet>& facets,double limit){
    double result=std::numeric_limits<double>::infinity();
    for(const auto& f:facets){
        Point u=f[1]-f[0],v=f[2]-f[0],n=u.cross(v);
        double den=axis.dot(n);if(std::abs(den)<1e-12)continue;
        double h=(p-f[0]).dot(n)/den;if(h<=1e-6 || h>limit+.001 || h>=result)continue;
        Point d=p-axis*h-f[0];double ns=n.squaredNorm();
        double a=d.cross(v).dot(n)/ns,b=u.cross(d).dot(n)/ns;
        if(a>=-1e-8 && b>=-1e-8 && a+b<=1.+1e-8)result=h;
    }
    return result;
}
bool footprintCovered(const Move& m,const std::vector<BeadFacet>& support){
    auto faces=beadSurface(m,false);if(faces.empty() || support.empty())return false;
    for(size_t i=0;i<faces.size();++i){
        Point n=(m.targets[i/2].axis+m.targets[i/2+1].axis).normalized();
        Point x=n.unitOrthogonal(),y=n.cross(x),origin=faces[i][0];
        auto project=[&](const Point& p){return FootPoint((p-origin).dot(x),(p-origin).dot(y));};
        FootPolygon initial;for(const auto& v:faces[i])initial.push_back(project(v));
        double area=footArea(initial);if(area<1e-10)continue;
        const double tolerance=std::max(1e-8,area*1e-5);
        std::vector<FootPolygon> remaining{initial};
        Point center=(faces[i][0]+faces[i][1]+faces[i][2])/3.;
        double radius=0;for(const auto& v:faces[i])radius=std::max(radius,(v-center).norm());
        for(const auto& tri:support){
            Point nearest=tri[0].cwiseMin(tri[1]).cwiseMin(tri[2]).cwiseMax(center)
                            .cwiseMin(tri[0].cwiseMax(tri[1]).cwiseMax(tri[2]));
            if((nearest-center).norm()>radius+.001)continue;
            // Reject material whose top lies in a different local contact plane.
            Point plane=(faces[i][1]-origin).cross(faces[i][2]-origin).normalized();
            bool nearFace=true;for(const auto& v:tri)nearFace &= std::abs((v-origin).dot(plane))<=.001;
            if(!nearFace)continue;
            FootPoint a=project(tri[0]),b=project(tri[1]),c=project(tri[2]);
            if(footCross(b-a,c-a)<0)std::swap(b,c);
            if(std::abs(footCross(b-a,c-a))<1e-12)continue;
            std::vector<FootPolygon> next;
            for(auto piece:remaining){
                for(auto edge:{std::pair{a,b},std::pair{b,c},std::pair{c,a}}){
                    auto outside=clipFootEdge(piece,edge.first,edge.second,-1.);
                    if(footArea(outside)>1e-12)next.push_back(std::move(outside));
                    piece=clipFootEdge(piece,edge.first,edge.second,1.);
                    if(piece.size()<3)break;
                }
            }
            remaining.swap(next);if(remaining.empty())break;
        }
        double missing=0;for(const auto& piece:remaining)missing+=footArea(piece);
        if(missing>tolerance)return false;
    }
    return true;
}
