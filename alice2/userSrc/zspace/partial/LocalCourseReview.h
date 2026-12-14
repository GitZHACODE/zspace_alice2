// Squared separation of two finite segments, including interior crossings.
double braceSegmentDistance2(Point a,Point b,Point c,Point d){
    Point u=b-a,v=d-c;
    auto endDistance=[](Point off,const Point& edge){
        double t=std::clamp(off.dot(edge)/std::max(1e-24,edge.squaredNorm()),0.,1.);
        return (off-t*edge).squaredNorm();
    };
    double best=std::min({endDistance(a-c,v),endDistance(b-c,v),endDistance(c-a,u),endDistance(d-a,u)});
    Point cross=u.cross(v);double n=cross.squaredNorm();
    if(n>1e-24*u.squaredNorm()*v.squaredNorm()){
        double s=(c-a).cross(v).dot(cross)/n,t=(c-a).cross(u).dot(cross)/n;
        if(s>=0 && s<=1 && t>=0 && t<=1)best=std::min(best,(a+s*u-c-t*v).squaredNorm());
    }
    return best;
}
bool depositedBraceTurnsMeet(const Course& prior,double tolerance){
    for(size_t i=0;i<prior.size();++i)if(prior[i].role=="brace"){
        const Line& a=prior[i].points;
        for(size_t j=0;j<i;++j)if(prior[j].role=="brace"){
            const Line& b=prior[j].points;
            for(size_t s=1;s<a.size();++s)for(size_t t=1;t<b.size();++t)
                if(braceSegmentDistance2(a[s-1],a[s],b[t-1],b[t])<=tolerance*tolerance)return true;
        }
    }
    return false;
}
// First find local improvements on both tracks. A single joinLower brace turn
// has both ends at one attachment. A return to a different attachment needs
// connected deposited turns. Contact is a necessary condition only.
std::string reviewLocalStretches(const Course& prev,const Course& current,const Course& next,
                                  const Course& priorPath,double target,double step){
    struct Sample{bool trim=true,insert=true;};
    std::vector<Sample> samples;
    double perimeter=0;
    for(size_t edge=1;edge<current.back().points.size();++edge){
        double span=(current.back().points[edge]-current.back().points[edge-1]).norm();
        perimeter+=span;
        int n=std::max(1,int(std::ceil(span/step)));
        for(int j=0;j<n;++j){
            double u=double(j)/n;Sample score;
            for(size_t track:{size_t(0),current.size()-1}){
                const Line& a=prev[track].points;const Line& b=current[track].points;const Line& c=next[track].points;
                Point mid0=(a[edge-1]+b[edge-1])*.5,mid1=(a[edge]+b[edge])*.5;
                Point bp=blend(b[edge-1],b[edge],u),cp=blend(c[edge-1],c[edge],u);
                auto error=[&](const Point& p,const Point& x,const Point& y){
                    Point v=y-x;double f=std::clamp((p-x).dot(v)/std::max(1e-24,v.squaredNorm()),0.,1.);
                    return std::abs((p-x-f*v).norm()-target);
                };
                double old=error(bp,a[edge-1],a[edge]);
                score.trim &= error(cp,a[edge-1],a[edge])+1e-6<std::max(old,error(cp,b[edge-1],b[edge]));
                score.insert &= std::max(error(blend(mid0,mid1,u),a[edge-1],a[edge]),error(bp,mid0,mid1))+1e-6<old;
            }
            samples.push_back(score);
        }
    }
    auto countRuns=[&](bool Sample::*member){
        if(samples.empty())return 0;
        int result=0;bool all=true;
        for(size_t i=0;i<samples.size();++i){
            if(!(samples[i].*member)){all=false;continue;}
            if(!(samples[(i+samples.size()-1)%samples.size()].*member) && samples[(i+1)%samples.size()].*member)++result;
        }
        return all?1:result;
    };
    int trims=countRuns(&Sample::trim),inserts=countRuns(&Sample::insert);
    std::string result="Local spans: "+std::to_string(trims)+" trim, "+std::to_string(inserts)+" insert";
    if(trims || inserts)result+=depositedBraceTurnsMeet(priorPath,std::max(1e-6,perimeter*1e-9))
        ?" | check connected return and footprint":" | no connected brace return";
    return result;
}
