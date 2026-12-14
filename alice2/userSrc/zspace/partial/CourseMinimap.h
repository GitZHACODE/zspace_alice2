#pragma once

// Display only. The path and width fields use the same signed distance and
// first-stroke tie break as a linear scan, including when stroke widths differ.
class CourseMinimap {
    struct Segment {
        Eigen::Vector2d a, v;
        double length2, width;
    };
    struct Node {
        Eigen::Vector2d lo, hi;
        double radius = 0;
        size_t begin, end, left = 0, right = 0;
        double lowerBound(const Eigen::Vector2d& p) const {
            const auto d = (lo-p).cwiseMax(p-hi).cwiseMax(0.);
            return d.norm()-radius;
        }
    };
    std::vector<Segment> segments;
    std::vector<Node> nodes;
    size_t build(size_t begin, size_t end) {
        const size_t id=nodes.size();
        nodes.emplace_back();
        Node n;
        n.begin=begin; n.end=end;
        n.lo=n.hi=segments[begin].a;
        for(size_t i=begin;i<end;++i) {
            const auto& s=segments[i];
            n.lo=n.lo.cwiseMin(s.a).cwiseMin(s.a+s.v);
            n.hi=n.hi.cwiseMax(s.a).cwiseMax(s.a+s.v);
            n.radius=std::max(n.radius,.5*s.width);
        }
        // Consecutive segments follow the same stroke. Keep their original order.
        if(end-begin>6) {
            const size_t mid=begin+(end-begin)/2;
            n.left=build(begin,mid);
            n.right=build(mid,end);
        }
        nodes[id]=n;
        return id;
    }
    struct Hit { double distance = 1e30, width = 0; size_t index = size_t(-1); };
    void query(size_t id, const Eigen::Vector2d& p, Hit& hit) const {
        const auto& n=nodes[id];
        if(n.left) {
            size_t a=n.left,b=n.right;
            double da=nodes[a].lowerBound(p),db=nodes[b].lowerBound(p);
            if(da>db) { std::swap(a,b); std::swap(da,db); }
            if(da<=hit.distance+1e-10)query(a,p,hit);
            if(db<=hit.distance+1e-10)query(b,p,hit);
            return;
        }
        for(size_t j=n.begin;j<n.end;++j) {
            const auto& s=segments[j];
            const double u=std::clamp((p-s.a).dot(s.v)/s.length2,0.,1.);
            const double d=(p-s.a-u*s.v).norm()-.5*s.width;
            if(d<hit.distance || (d==hit.distance && j<hit.index))hit={d,s.width,j};
        }
    }
public:
    explicit CourseMinimap(const Course& course) {
        for(const auto& stroke:course)for(size_t i=1;i<stroke.points.size();++i) {
            Eigen::Vector2d a=stroke.points[i-1].head<2>(),v=stroke.points[i].head<2>()-a;
            segments.push_back({a,v,std::max(1e-14,v.squaredNorm()),stroke.width});
        }
        if(!segments.empty())build(0,segments.size());
    }
    std::pair<double,double> sample(double x,double y) const {
        Hit hit;
        if(!nodes.empty())query(0,{x,y},hit);
        return {hit.distance,hit.width};
    }
};
