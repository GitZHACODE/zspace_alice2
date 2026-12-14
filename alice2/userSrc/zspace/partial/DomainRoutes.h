#pragma once
namespace domain {
struct Rail {size_t guide;Line path;double width;Point joint;};
size_t braceOwner(const Course& g,const Point& p){
    size_t owner=0;double best=1e100;
    for(size_t i=1;i+1<g.size();++i)for(size_t j=1;j<g[i].points.size();++j){
        double d=(p-nearestOnLine(p,g[i].points[j-1],g[i].points[j])).squaredNorm();
        if(d<best){best=d;owner=i;}
    }return owner;
}
bool closeRails(Course& base,const Course& guides,const std::vector<size_t>& cuts,double position,bool alternate,
                std::vector<Rail>& rails){
    for(auto id:cuts){
        std::vector<size_t> which;
        for(size_t i=0;i<base.size();++i)if(base[i].role=="brace"){
            const auto& l=base[i].points;size_t n=l.size()/2;
            if(l.size()<4||l.size()%2)return false;
            if(braceOwner(guides,blend(l[n-1],l[n],.5))==id)which.push_back(i);
        }
        if(which.size()!=2)return false;
        auto& a=base[which[0]].points;auto& b=base[which[1]].points;
        size_t x=a.size()/2,y=b.size()/2,ti=alternate?y-1:y;
        bool first=(a[x-1]-b[ti]).squaredNorm()<(a[x]-b[ti]).squaredNorm();size_t ai=first?x-1:x;
        Point joint=blend(a[ai],b[ti],position);a[ai]=b[ti]=joint;
        Line l;if(first)l.assign(a.begin(),a.begin()+x);else l.assign(a.rbegin(),a.rbegin()+x);
        if(alternate)l.insert(l.end(),std::make_reverse_iterator(b.begin()+y-1),b.rend());
        else l.insert(l.end(),b.begin()+y+1,b.end());
        rails.push_back({id,std::move(l),base[which[0]].width,joint});
    }return !rails.empty();
}
Course reversed(Course c){std::reverse(c.begin(),c.end());for(auto& s:c)std::reverse(s.points.begin(),s.points.end());return c;}
// Clip the actual deposited route. Retain internal U-turns and the existing
// seam connector only when both walls belong to the chosen region.
std::vector<Course> pieces(const Course& base,const Course& guides,const Region& region,
                           const Region& all,const std::vector<Rail>& rails){
    Chart in(guides,0),out(guides,guides.size()-1);std::vector<Course> parts;Course run;
    auto flush=[&](){if(!run.empty()){parts.push_back(std::move(run));run.clear();}};
    for(const auto& s:base){
        bool wall=s.role=="outer"||s.role=="inner";const auto& ch=s.role=="outer"?out:in;
        bool retain=false;
        if(s.role=="brace"){
            size_t h=s.points.size()/2;size_t id=braceOwner(guides,blend(s.points[h-1],s.points[h],.5));
            for(const auto& k:region){auto other=k;other[id-1]=k[id-1]=='1'?'0':'1';if(all.count(other)&&region.count(other)){retain=true;break;}}
        }
        if(s.role=="wall_return")retain=region.count(in.key(in.at(s.points.front())))&&region.count(out.key(out.at(s.points.back())));
        if(!wall && !retain){flush();continue;}
        for(size_t j=1;j<s.points.size();++j){
            Point a=s.points[j-1],b=s.points[j],d=b-a;if(d.squaredNorm()<1e-14)continue;
            std::vector<double> cuts{0,1};
            if(s.role=="outer")for(const auto& rail:rails)for(const auto& end:{rail.path.front(),rail.path.back()}){
                // Cut on the closest outer segment, including curved corners.
                RouteMeasure exterior(base.back().points);Point q=exterior.sample(exterior.nearest(end));
                double t=(q-a).dot(d)/d.squaredNorm();
                if(t>1e-7&&t<1-1e-7&&(a+t*d-q).norm()<.001)cuts.push_back(t);
            }
            std::sort(cuts.begin(),cuts.end());
            for(size_t z=1;z<cuts.size();++z){
                Point lo=a+cuts[z-1]*d,hi=a+cuts[z]*d;if((lo-hi).norm()<1e-6)continue;
                if(wall&&!region.count(ch.key(ch.at((lo+hi)*.5)))){flush();continue;}
                if(!run.empty()&&(run.back().points.back()-lo).norm()>.001)flush();
                if(!run.empty()&&run.back().role==s.role&&run.back().width==s.width)run.back().points.push_back(hi);
                else run.push_back({{lo,hi},s.width,s.role});
            }
        }
    }
    flush();for(const auto& r:rails)parts.push_back({{r.path,r.width,"brace"}});
    return parts;
}
bool crossesTrace(const Course& p){
    std::vector<Point> l;for(auto& s:p)for(auto& q:s.points)if(l.empty()||(l.back()-q).squaredNorm()>1e-14)l.push_back(q);
    for(size_t i=1;i<l.size();++i){Point a=l[i-1],u=l[i]-a;
        for(size_t j=i+2;j<l.size();++j){Point b=l[j-1],v=l[j]-b,d=a-b;double uu=u.squaredNorm(),vv=v.squaredNorm(),uv=u.dot(v);
            if((a.cwiseMin(l[i]).array()>b.cwiseMax(l[j]).array()+.0001).any()||
               (b.cwiseMin(l[j]).array()>a.cwiseMax(l[i]).array()+.0001).any())continue;
            double den=uu*vv-uv*uv;double t=den>1e-12*uu*vv?std::clamp((uv*v.dot(d)-vv*u.dot(d))/den,0.,1.):0.;
            double h=std::clamp((v.dot(d)+uv*t)/vv,0.,1.);t=std::clamp((uv*h-u.dot(d))/uu,0.,1.);
            if((d+t*u-h*v).squaredNorm()<1e-8)return true;
        }
    }return false;
}
bool orderParts(const std::vector<Course>& parts,const std::vector<Rail>& rails,Course& path,std::vector<bool>& used,size_t depth,bool outer){
    if(depth==parts.size())return outer&&!crossesTrace(path);
    for(size_t i=0;i<parts.size();++i)if(!used[i])for(int flip=0;flip<2;++flip){
        Course p=flip?reversed(parts[i]):parts[i];if(!depth&&p.front().role!="inner")continue;
        bool out=outer,valid=true;
        for(const auto& s:p){if(s.role=="inner"&&out)valid=false;if(s.role=="outer")out=true;}
        if(!valid)continue;
        size_t restore=path.size();
        if(depth){
            Point a=path.back().points.back(),b=p.front().points.front();double dist=(a-b).norm();
            if(dist>.001){
                // A local wall transition is permitted only at a real brace
                // attachment; its complete bead footprint is checked later.
                bool attached=false;
                for(const auto& r:rails)for(const auto& e:{r.path.front(),r.path.back()}){
                    double reach=std::max(p.front().width,path.back().width)+r.width;
                    if((e-a).norm()<reach&&(e-b).norm()<reach && dist<=reach)attached=true;
                }
                if(!attached)continue;
                path.push_back({{a,b},std::min(p.front().width,path.back().width),"wall_return"});
            }
        }
        used[i]=true;path.insert(path.end(),p.begin(),p.end());
        if(orderParts(parts,rails,path,used,depth+1,out))return true;
        used[i]=false;path.resize(restore);
    }
    return false;
}
Course section(const Job& g,double t){
    auto i=size_t(std::floor(t));Course c=g[i];if(t-i<1e-10)return c;
    for(size_t b=0;b<c.size();++b){c[b].width=(1-t+i)*c[b].width+(t-i)*g[i+1][b].width;
        for(size_t j=0;j<c[b].points.size();++j)c[b].points[j]=blend(c[b].points[j],g[i+1][b].points[j],t-i);}
    return c;
}
Point transport(const Point& p,const std::string& role,const Course& from,const Course& to){
    double best=1e100;Point delta=Point::Zero();
    for(size_t h=0;h<from.size();++h){if(from[h].role!=(role=="wall_return"?"outer":role))continue;
        auto& l=from[h].points;for(size_t j=1;j<l.size();++j){
            Point d=l[j]-l[j-1];double t=std::clamp((p-l[j-1]).dot(d)/std::max(1e-18,d.squaredNorm()),0.,1.);
            Point foot=l[j-1]+t*d;double ds=(foot-p).squaredNorm();if(ds<best){best=ds;delta=blend(to[h].points[j-1],to[h].points[j],t)-foot;}
        }
    }return p+delta;
}
Course transportPath(Course c,const Course& from,const Course& to){
    for(size_t i=0;i<c.size();++i){auto& s=c[i];
        size_t g=s.role=="brace"?braceOwner(from,s.points[s.points.size()/2]):(s.role=="inner"?0:to.size()-1);
        for(auto& p:s.points)p=transport(p,s.role,from,to);
        if(i)s.points.front()=c[i-1].points.back();
        s.width=to[g].width;
    }return c;
}
}
