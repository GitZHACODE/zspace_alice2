#pragma once
// The section is a disc with a closed wall and noncrossing through-braces.
// A cell key records which side of each authored brace a perimeter sample is on.
namespace domain {
using Key=std::string;
using Region=std::set<Key>;
struct Chart {
    const Course& g;
    size_t wall;
    std::vector<std::pair<double,double>> cuts;
    bool valid=true;
    double at(const Point& p)const{
        const auto& l=g[wall].points;
        double best=1e100,index=0;
        for(size_t j=1;j<l.size();++j){
            Point d=l[j]-l[j-1];double t=std::clamp((p-l[j-1]).dot(d)/std::max(1e-20,d.squaredNorm()),0.,1.);
            double e=(p-l[j-1]-t*d).squaredNorm();if(e<best){best=e;index=j-1+t;}
        }
        return index;
    }
    Chart(const Course& guide,size_t w):g(guide),wall(w){
        for(size_t i=1;i+1<g.size();++i){
            if(g[i].role!="brace" || g[i].points.size()<2){valid=false;return;}
            auto a=at(g[i].points.front()),b=at(g[i].points.back());
            if(a>b)std::swap(a,b);if(b-a<1e-7){valid=false;return;}
            for(auto [x,y]:cuts)if((x<a&&a<y&&y<b)||(a<x&&x<b&&b<y)){valid=false;return;}
            cuts.emplace_back(a,b);
        }
    }
    Key key(double t)const{Key r;for(auto [a,b]:cuts)r.push_back(a<t&&t<b?'1':'0');return r;}
};
bool neighbors(const Key& a,const Key& b){int d=0;for(size_t j=0;j<a.size();++j)d+=a[j]!=b[j];return d==1;}
struct Score {double mass=0,old=0,now=0,peak0=0,peak1=0;};
using Scores=std::map<Key,Score>;
struct Plan {size_t start;int count,change;Region cells,all;double gain;};
Point sectionPoint(const Job& g,size_t start,int w,double t,size_t wall,size_t vertex){
    int i=std::min(w-1,int(t));return blend(g[start+i][wall].points[vertex],g[start+i+1][wall].points[vertex],t-i);
}
std::vector<Plan> search(const Job& g,size_t start,int w,double target,double step){
    const auto& center=g[start+w/2];Scores scores[2][2];Region all;
    for(size_t track=0;track<2;++track){
        const size_t wall=track?center.size()-1:0;Chart ch(center,wall);
        if(!ch.valid || ch.cuts.empty())return {};
        const auto& l=center[wall].points;
        std::vector<double> cuts;for(size_t j=0;j<l.size();++j)cuts.push_back(double(j));
        for(auto [a,b]:ch.cuts){cuts.push_back(a);cuts.push_back(b);}std::sort(cuts.begin(),cuts.end());
        for(size_t j=1;j<cuts.size();++j){
            double a=cuts[j-1],b=cuts[j];if(b-a<1e-8)continue;
            size_t e=size_t(a);double length=(b-a)*(l[e+1]-l[e]).norm();if(length<1e-7)continue;
            int samples=std::max(1,int(std::ceil(length/step)));Key key=ch.key((a+b)*.5);
            double weight=length/samples;
            // Cache section endpoints once for every guide edge and schedule.
            std::vector<std::pair<Point,Point>> seq[3];int counts[3]={w,w-1,w+1};
            for(int m=0;m<3;++m)for(int i=0;i<=counts[m];++i){
                double t=double(i*w)/counts[m];
                seq[m].emplace_back(sectionPoint(g,start,w,t,wall,e),sectionPoint(g,start,w,t,wall,e+1));
            }
            for(int v=0;v<samples;++v){
                double f=a-e+(v+.5)/samples*(b-a);double avg[3]{},peak[3]{};
                for(int m=0;m<3;++m)for(int i=1;i<=counts[m];++i){
                    auto& low=seq[m][i-1];auto& high=seq[m][i];Point p=blend(high.first,high.second,f);
                    double err=std::abs((p-nearestOnLine(p,low.first,low.second)).norm()-target);
                    avg[m]+=err/counts[m];peak[m]=std::max(peak[m],err);
                }
                for(int m=0;m<2;++m){auto& s=scores[track][m][key];s.mass+=weight;s.old+=weight*avg[0];s.now+=weight*avg[m+1];s.peak0=std::max(s.peak0,peak[0]);s.peak1=std::max(s.peak1,peak[m+1]);}
            }
        }
        Region keys;for(auto& [k,s]:scores[track][0])keys.insert(k);
        if(keys.size()!=ch.cuts.size()+1 || (track && keys!=all))return {};all=std::move(keys);
    }
    // Grow connected sets across adjacent cells. For large brace networks,
    // examine individual cells and adjacent pairs to bound interactive cost.
    std::set<Region> regions;
    for(auto& a:all)regions.insert({a});
    std::vector<Region> todo(regions.begin(),regions.end());std::vector<Plan> result;
    for(size_t i=0;i<todo.size();++i){
        auto r=todo[i];
        for(int m=0;m<2;++m){double gain=1e100;
            for(int t=0;t<2;++t){double sum=0,mass=0,p0=0,p1=0;
                for(auto& k:r){auto& s=scores[t][m].at(k);sum+=s.old-s.now;mass+=s.mass;p0=std::max(p0,s.peak0);p1=std::max(p1,s.peak1);}
                if(p1>p0+1e-6 || mass<=0){gain=0;break;}gain=std::min(gain,sum/mass);
            }
            if(gain>1e-6)result.push_back({start,w,m?1:-1,r,all,gain});
        }
        if(r.size()+1>=all.size() || (all.size()>10 && r.size()>=2))continue;
        for(const auto& a:all)if(!r.count(a)&&std::any_of(r.begin(),r.end(),[&](const Key& b){return neighbors(a,b);})){
            Region next=r;next.insert(a);if(regions.insert(next).second)todo.push_back(std::move(next));
        }
    }
    return result;
}
Region partialRegion(const Plan& p){
    if(p.change>0)return p.cells;
    Region complement;for(auto& v:p.all)if(!p.cells.count(v))complement.insert(v);return complement;
}
std::vector<size_t> boundaries(const Region& region,const Region& all){
    std::set<size_t> cuts;
    for(const auto& a:region)for(const auto& b:all)if(!region.count(b)&&neighbors(a,b))
        for(size_t j=0;j<a.size();++j)if(a[j]!=b[j])cuts.insert(j+1);
    return {cuts.begin(),cuts.end()};
}
}
