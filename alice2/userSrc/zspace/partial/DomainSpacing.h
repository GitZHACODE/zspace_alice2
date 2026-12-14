#pragma once
// Optimize complete section positions on their existing rails when no new
// internal edge can be supported. End interfaces and layer count stay fixed.
namespace domain {
struct WallLoss {
    double mean[2]{},mass[2]{},peak=0,range=0;
    double cost()const{return mean[0]/mass[0]+mean[1]/mass[1];}
};
WallLoss guideLoss(const Course& low,const Course& high,double target,double step){
    WallLoss r;double lo=1e100,hi=0;
    for(int t=0;t<2;++t){size_t w=t?high.size()-1:0;const auto& h=high[w].points;const auto& l=low[w].points;
        for(size_t j=1;j<h.size();++j){double len=(h[j]-h[j-1]).norm();int n=std::max(1,int(std::ceil(len/step)));
            for(int i=0;i<n;++i){Point p=blend(h[j-1],h[j],(i+.5)/n);double d=(p-nearestOnLine(p,l[j-1],l[j])).norm();
                double err=std::abs(d-target);r.mean[t]+=err*len/n;r.mass[t]+=len/n;r.peak=std::max(r.peak,err);lo=std::min(lo,d);hi=std::max(hi,d);}
        }
    }r.range=hi-lo;return r;
}
WallLoss observed(const std::vector<Move>& m,size_t boundary,double target){
    WallLoss r;
    for(size_t k=0;k+1<boundary;++k){double lo=1e100,hi=0;
        for(size_t j=1;j<m[k].targets.size();++j){const auto& s=m[k].targets[j];
            int t=s.role=="inner"?0:s.role=="outer"?1:-1;if(t<0)continue;
            double w=(s.p-m[k].targets[j-1].p).norm(),err=std::abs(s.height-target);
            r.mean[t]+=w*err;r.mass[t]+=w;r.peak=std::max(r.peak,err);lo=std::min(lo,s.height);hi=std::max(hi,s.height);
        }r.range=std::max(r.range,hi-lo);
    }return r;
}
bool better(const WallLoss& a,const WallLoss& b){
    return a.mean[0]/a.mass[0]<b.mean[0]/b.mass[0]-1e-6&&a.mean[1]/a.mass[1]<b.mean[1]/b.mass[1]-1e-6&&
           a.peak<=b.peak+1e-6&&a.range<=b.range+1e-6;
}
Course staggerSection(const Job& ref,size_t k,const std::vector<double>& time,double insetWidth){
    const size_t wall=ref[k].size()-1,ring=time.size();
    Course g=ref[k];Line rim;
    for(size_t j=0;j<ring;++j)rim.push_back(sectionPoint(ref,size_t(std::floor(time[j])),1,time[j]-std::floor(time[j]),wall,j));
    const Line oldRim(g.back().points.begin(),g.back().points.end()-1);
    auto at=[&](const Point& p){
        double v=rimParameter(oldRim,p);size_t i=size_t(v)%ring,j=(i+1)%ring;double u=v-std::floor(v);
        return std::pair{(1-u)*time[i]+u*time[j],blend(rim[i],rim[j],u)};
    };
    for(size_t h=1;h<wall;++h){auto& l=g[h].points;auto a=at(l.front()),b=at(l.back());auto knots=arc(l);
        for(size_t j=0;j<l.size();++j){
            double t=a.first*(1-knots[j])+b.first*knots[j];size_t i=size_t(t);
            l[j]=blend(ref[i][h].points[j],ref[i+1][h].points[j],t-i);
        }
        Point da=a.second-l.front(),db=b.second-l.back();
        for(size_t j=0;j<l.size();++j)l[j]+=blend(da,db,knots[j]);
    }
    g.front().points=closedFrom(inset(rim,insetWidth),0);g.back().points=closedFrom(rim,0);return g;
}
bool ordered(const Course& low,const Course& high,const Course& refLow,const Course& refHigh){
    auto& a=low.back().points;auto& b=high.back().points;auto& x=refLow.back().points;auto& y=refHigh.back().points;
    // Both triangles of every swept side quad retain their original orientation.
    for(size_t i=1;i<a.size();++i)
        if((a[i]-a[i-1]).cross(b[i-1]-a[i-1]).dot((x[i]-x[i-1]).cross(y[i-1]-x[i-1]))<=0 ||
           (a[i]-b[i]).cross(b[i-1]-b[i]).dot((x[i]-y[i]).cross(y[i-1]-y[i]))<=0)return false;
    return true;
}
Job redistribute(const Job& ref,size_t boundary,double target,double step,double insetWidth,bool local){
    Job g=ref;const size_t ring=g.front().back().points.size()-1;
    std::vector<std::vector<double>> t(boundary,std::vector<double>(ring));for(size_t k=0;k<boundary;++k)std::fill(t[k].begin(),t[k].end(),double(k));
    std::vector<WallLoss> losses(boundary);for(size_t k=1;k<boundary;++k)losses[k]=guideLoss(g[k-1],g[k],target,step);
    // Backtracking in course parameter, with neighbours of each moving vertex
    // locked during its update. The step is a fraction of the current interval.
    for(double d:{.25,.125,.0625})for(int parity=0;parity<2;++parity)for(size_t k=2+parity;k+2<boundary;k+=2){
        for(size_t j=0;j<(local?ring:1);++j){
            auto best=t[k];auto old=best;Course saved=g[k];auto u=losses[k],v=losses[k+1];
            const double boundPeak=std::max(u.peak,v.peak),boundRange=std::max(u.range,v.range);
            double cost=u.cost()+v.cost();
            for(double sign:{-1.,1.}){
                auto next=old;bool legal=true;
                for(size_t z=0;z<ring;++z)if(!local || z==j){
                    next[z]+=sign*d;
                    if(next[z]<=t[k-1][z]+1e-5||next[z]>=t[k+1][z]-1e-5)legal=false;
                }
                if(!legal)continue;
                Course probe=local?staggerSection(ref,k,next,insetWidth):section(ref,next.front());
                if(!ordered(g[k-1],probe,ref[k-1],ref[k])||!ordered(probe,g[k+1],ref[k],ref[k+1]))continue;
                auto a=guideLoss(g[k-1],probe,target,step),b=guideLoss(probe,g[k+1],target,step);
                if(std::max(a.peak,b.peak)>boundPeak+1e-6||std::max(a.range,b.range)>boundRange+1e-6)continue;
                double score=a.cost()+b.cost();if(score>=cost-1e-7)continue;
                best=next;cost=score;saved=std::move(probe);u=a;v=b;
            }g[k]=std::move(saved);t[k]=best;losses[k]=u;losses[k+1]=v;
        }
    }
    return g;
}
// Use cumulative advance normal to each incident wall segment, measured on
// the source rails. Equal fractions of this distance give a second, global
// initialization. Keep both end contacts and the immediately adjacent sections.
Job equalize(const Job& ref,size_t n,double insetWidth,double blendFactor){
    Job g=ref;size_t count=g.front().back().points.size()-1;size_t begin=1,end=n-2;
    if(end<=begin+1)return g;
    std::vector<std::vector<double>> phase(n,std::vector<double>(count));
    for(size_t j=0;j<count;++j){
        std::vector<double> cum{0};for(size_t k=begin+1;k<=end;++k){
            const auto& a=g[k-1].back().points;const auto& b=g[k].back().points;
            double pitch=0;for(auto h:{(j+count-1)%count,j}){
                Point hi=b[j],lo=nearestOnLine(hi,a[h],a[h+1]);pitch+=(hi-lo).norm()*.5;
            }
            cum.push_back(cum.back()+std::max(1e-7,pitch));
        }
        for(size_t k=begin+1;k<end;++k){double value=cum.back()*(k-begin)/(end-begin);
            size_t b=std::upper_bound(cum.begin(),cum.end(),value)-cum.begin();
            phase[k][j]=begin+b-1+(value-cum[b-1])/(cum[b]-cum[b-1]);
        }
    }
    for(size_t k=begin+1;k<end;++k){auto tt=phase[k];
        for(size_t j=0;j<count;++j)tt[j]=k+blendFactor*(tt[j]-k);
        g[k]=staggerSection(ref,k,tt,insetWidth);
    }
    for(size_t k=1;k<n;++k)if(!ordered(g[k-1],g[k],ref[k-1],ref[k]))return ref;
    return g;
}

}
