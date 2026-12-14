#pragma once
namespace domain {
struct RayFacet {Point a,u,v,n,lo,hi;};
struct RayTree {
    // Count top-level queries for the current slicer thread only.
    inline static thread_local size_t queries=0;
    struct Node {Point lo,hi;int begin,end,left=-1,right=-1;};
    std::vector<RayFacet> fs;std::vector<Node> nodes;
    RayTree()=default;
    explicit RayTree(const std::vector<BeadFacet>& facets){
        for(auto& t:facets){Point u=t[1]-t[0],v=t[2]-t[0];fs.push_back({t[0],u,v,u.cross(v),t[0].cwiseMin(t[1]).cwiseMin(t[2]),t[0].cwiseMax(t[1]).cwiseMax(t[2])});}
        if(!fs.empty())build(0,int(fs.size()));
    }
    int build(int b,int e){
        int id=int(nodes.size());Point lo=fs[b].lo,hi=fs[b].hi;for(int i=b+1;i<e;++i){lo=lo.cwiseMin(fs[i].lo);hi=hi.cwiseMax(fs[i].hi);}
        nodes.push_back({lo,hi,b,e});if(e-b<=8)return id;Eigen::Index ax;(hi-lo).maxCoeff(&ax);int mid=(b+e)/2;
        std::nth_element(fs.begin()+b,fs.begin()+mid,fs.begin()+e,[ax](auto& f,auto& g){return f.lo[ax]+f.hi[ax]<g.lo[ax]+g.hi[ax];});
        int l=build(b,mid),r=build(mid,e);nodes[id].left=l;nodes[id].right=r;return id;
    }
    void first(int i,const Point& p,const Point& axis,const Point& lo,const Point& hi,double limit,double& best)const{
        if(i<0||nodes.empty())return;const auto& nd=nodes[i];
        if((lo.array()>nd.hi.array()).any()||(hi.array()<nd.lo.array()).any())return;
        if(nd.left>=0){first(nd.left,p,axis,lo,hi,limit,best);first(nd.right,p,axis,lo,hi,limit,best);return;}
        for(int j=nd.begin;j<nd.end;++j){const auto& f=fs[j];double den=axis.dot(f.n);if(std::abs(den)<1e-12)continue;
            Point z=p-f.a;double h=z.dot(f.n)/den;if(h<=1e-6||h>limit+.001||h>=best)continue;z-=h*axis;
            double sq=f.n.squaredNorm(),x=z.cross(f.v).dot(f.n),y=f.u.cross(z).dot(f.n);
            if(x>=-1e-8*sq&&y>=-1e-8*sq&&x+y<=(1+1e-8)*sq)best=h;
        }
    }
    double distance(const Point& p,const Point& axis,double limit)const{
        ++queries;
        Point q=p-axis*(limit+.001);double best=std::numeric_limits<double>::infinity();
        first(0,p,axis,p.cwiseMin(q)-Point::Constant(.001),p.cwiseMax(q)+Point::Constant(.001),limit,best);return best;
    }
    bool hit(int i,const Point& p,const Point& axis,const Point& lo,const Point& hi,double limit)const{
        if(i==0)++queries;
        if(i<0||nodes.empty())return false;const auto& nd=nodes[i];
        if((lo.array()>nd.hi.array()).any()||(hi.array()<nd.lo.array()).any())return false;
        if(nd.left>=0)return hit(nd.left,p,axis,lo,hi,limit)||hit(nd.right,p,axis,lo,hi,limit);
        for(int j=nd.begin;j<nd.end;++j){const auto& f=fs[j];double den=axis.dot(f.n);if(std::abs(den)<1e-10)continue;
            Point z=p-f.a;double h=z.dot(f.n)/den;if(h<=0||h>limit+.001)continue;z-=h*axis;
            double sq=f.n.squaredNorm(),x=z.cross(f.v).dot(f.n),y=f.u.cross(z).dot(f.n);
            if(x>=-1e-6*sq && y>=-1e-6*sq && x+y<=(1+1e-6)*sq)return true;
        }return false;
    }
};
}
