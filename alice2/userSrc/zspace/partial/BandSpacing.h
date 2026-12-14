#pragma once
namespace bandSpacing {
constexpr double targetHeight=1.35;
struct Moments {
    double length=0.,height=0.,height2=0.,minimum=std::numeric_limits<double>::infinity();
    void add(double lengthMm,double start,double end){
        length+=lengthMm;
        height+=lengthMm*(start+end)*.5;
        height2+=lengthMm*(start*start+start*end+end*end)/3.;
        minimum=std::min({minimum,start,end});
    }
    double squaredError(double scale)const{
        return std::max(0.,scale*scale*height2-2.*targetHeight*scale*height+targetHeight*targetHeight*length);
    }
};
struct Mouths {double lower[2],upper[2];bool terminal=true;int drawnLevel=0;};
inline std::vector<Mouths> attachments(const Rings& columns,const nlohmann::json* geometry,bool supportReturn){
    std::vector<Mouths> result;
    if(!geometry)return result;
    Line bottom,top;
    for(const auto& rail:columns){bottom.push_back(rail.front());top.push_back(rail.back());}
    const auto& lo=geometry->at("lower");const auto& hi=geometry->at("upper");
    const size_t fixed=geometry->contains("insertionCurves")?geometry->at("centralTop").at("centralBraceId").get<size_t>():0;
    for(size_t i=0;i<lo.size();++i){
        if(fixed && i+1!=fixed)continue;
        const auto a=readLine(lo.at(i)),b=readLine(hi.at(i));
        if(a.size()<2||b.size()<2)throw std::runtime_error("Incomplete brace guide");
        result.push_back({{rimParameter(bottom,a.front()),rimParameter(bottom,a.back())},
                          {rimParameter(top,b.front()),rimParameter(top,b.back())},!fixed||supportReturn,supportReturn?1:0});
    }
    return result;
}
struct Profile {
    Moments full;
    std::vector<Moments> covered;
    // Disjoint portions of the drawn bays; all remaining length is full-only.
    Moments farOnly,shared;
    bool curveDriven=false;
    double score(double scale,double floor)const{
        if(full.length<1.e-8)throw std::runtime_error("Empty native section length");
        const double total=full.squaredError(scale);
        double best=total/full.length;
        if(curveDriven){
            // The drawn bands prescribe one, two and three deposits. Score
            // those intended counts while placing full layers. Native route
            // construction checks each actual deposit's floor and support.
            const double farLength=farOnly.length+shared.length;
            const double unchanged=total-farOnly.squaredError(scale)-shared.squaredError(scale);
            const double loss=unchanged+2.*farOnly.squaredError(.5*scale)+3.*shared.squaredError(scale/3.);
            const double rmse=std::sqrt(std::max(0.,loss)/(full.length+farLength+shared.length));
            // Prefer a spacing where both drawn bands can actually be printed.
            // RMSE alone can reward an interval too thin for a third deposit.
            const double gapDeficit=std::max({0.,floor-scale*farOnly.minimum/2.,
                                               floor-scale*shared.minimum/3.});
            const double relative=rmse/(floor+rmse);
            return gapDeficit>1.e-7? -1.-gapDeficit/floor-.01*relative:-relative;
        }
        for(const auto& bay:covered)if(bay.length>0. && scale*bay.minimum>=2.*floor-1.e-7){
            // The full and partial each deposit one half of the covered gap.
            // Their two lengths and both errors enter the course objective.
            double error=total-bay.squaredError(scale)+2.*bay.squaredError(.5*scale);
            best=std::min(best,std::max(0.,error)/(full.length+bay.length));
        }
        return -std::sqrt(best);
    }
};
inline Profile sectionProfile(const Move& m,const Section& sec,const std::vector<Mouths>& guides){
    const auto& ts=m.targets;
    struct Guide {
        std::array<size_t,2> inner,outer;
        double span;
        bool terminal;
        int drawnLevel;
    };
    std::vector<Guide> bounds;
    for(const auto& authored:guides){
        Guide g{};g.terminal=authored.terminal;g.drawnLevel=authored.drawnLevel;
        for(size_t j=0;j<2;++j){
            const double n=double(sec.rim.size());
            double u=std::fmod(authored.lower[j]+sec.nativeFraction*std::remainder(authored.upper[j]-authored.lower[j],n)+n,n);
            size_t i=size_t(u);
            Point mouth=blend(sec.lift(sec.rim[i]),sec.lift(sec.rim[(i+1)%sec.rim.size()]),u-i);
            double in=std::numeric_limits<double>::infinity(),out=in;
            for(size_t k=0;k<ts.size();++k){
                const double d=(ts[k].p-mouth).squaredNorm();
                if(ts[k].role=="inner"&&d<in){in=d;g.inner[j]=k;}
                if(ts[k].role=="outer"&&d<out){out=d;g.outer[j]=k;}
            }
        }
        g.span=(ts[g.inner[0]].p-ts[g.inner[1]].p).norm();
        bounds.push_back(g);
    }
    auto inBay=[](size_t k,const std::array<size_t,2>& ends){
        return k<=std::min(ends[0],ends[1])||k>=std::max(ends[0],ends[1]);
    };
    Profile result;
    result.covered.resize(bounds.size());
    result.curveDriven=std::any_of(bounds.begin(),bounds.end(),[](const Guide& g){return g.drawnLevel==1;});
    auto accumulate=[&](size_t k,bool outer,bool connector,double length,double h0,double h1){
        bool far=false,near=false;
        for(size_t j=0;j<bounds.size();++j){
            const auto& g=bounds[j];
            if(!g.terminal || !(connector || inBay(k,outer?g.outer:g.inner)))continue;
            if(result.curveDriven){
                far|=g.drawnLevel==1;near|=g.drawnLevel==2;
            }else result.covered[j].add(length,h0,h1);
        }
        if(far)(near?result.shared:result.farOnly).add(length,h0,h1);
    };
    for(size_t k=1;k<ts.size();++k){
        const auto& a=ts[k-1];const auto& b=ts[k];
        const double length=(a.p-b.p).norm();
        result.full.add(length,a.height,b.height);
        accumulate(k,b.role=="outer",b.role=="wall_return",length,a.height,b.height);
    }
    // Before detailed route construction, estimate the two trimmed full
    // detours from the mouth-to-mouth chord and the measured end heights.
    // Each mouth's return is approximately one span of extruded material.
    for(const auto& rib:bounds){
        const double mid=.5*(ts[rib.inner[0]].height+ts[rib.inner[1]].height);
        for(size_t k:rib.inner){
            result.full.add(rib.span,ts[k].height,mid);
            accumulate(k,false,false,rib.span,ts[k].height,mid);
        }
    }
    return result;
}
template<class Append,class Pop,class Minimum,class ProfileOf>
void choose(size_t from,size_t last,size_t previous,size_t& idx,const std::vector<Move>& moves,double floor,
            const Append& append,const Pop& pop,const Minimum& minimum,const ProfileOf& profileOf){
    if(idx==last)return;
    const size_t base=idx-from,remaining=last-from;
    const Profile baseProfile=profileOf(moves.back());
    const double low=minimum();
    const size_t first=std::clamp<size_t>(size_t(std::ceil(base*floor/low-1.e-7)),1,base);
    const size_t end=std::min(remaining,2*base);
    // Cache predictions once. Trial pairs use these same heights, avoiding a
    // second set of contour solves, path builds or support queries.
    std::vector<double> predicted(end+1),future(end+1);
    for(size_t ticks=first;ticks<=end;++ticks)
        predicted[ticks]=baseProfile.score(double(ticks)/base,floor);
    auto change=[](size_t a,size_t b){
        return b?.005*std::abs(double(a)-b)/std::max(a,b):0.;
    };
    for(size_t ticks=first;ticks<=end;++ticks){
        const size_t rest=remaining-ticks;
        if(!rest)continue;
        double bestNext=-std::numeric_limits<double>::infinity();
        for(size_t next=first;next<=std::min(rest,end);++next){
            const size_t tail=rest-next;
            if(tail && tail<first)continue;
            bestNext=std::max(bestNext,predicted[next]-change(next,ticks));
        }
        future[ticks]=bestNext;
    }
    auto merit=[&](size_t ticks,double actual){
        // Score actual full-space candidates against their next admissible
        // forecast. A final sliver requiring backtracking is a last resort.
        const double now=actual-change(ticks,previous);
        return ticks==remaining?now:(now+.4*future[ticks])/1.4;
    };
    size_t preferred=base;
    double best=merit(base,baseProfile.score(1.,floor));
    for(size_t ticks=first;ticks<=end;++ticks){
        const double estimate=merit(ticks,predicted[ticks]);
        if(estimate>best+1.e-8){preferred=ticks;best=estimate;}
    }
    // Evaluate the proposed grid surface and immediate neighbours using the
    // native homologous-edge gap, retaining the original admissible candidate.
    size_t winner=idx,current=idx;
    double measured=merit(base,baseProfile.score(1.,floor));
    for(int offset:{0,-1,1}){
        const auto trial=static_cast<long long>(preferred)+offset;
        if(trial<static_cast<long long>(first)||trial>static_cast<long long>(end))continue;
        const size_t id=from+size_t(trial);
        if(id==idx||id==current)continue;
        pop();append(id);current=id;
        if(minimum()<floor-1.e-7)continue;
        const double exact=merit(size_t(trial),profileOf(moves.back()).score(1.,floor));
        if(exact>measured+1.e-8){winner=id;measured=exact;}
    }
    if(current!=winner){pop();append(winner);}
    idx=winner;
}
inline double outerMedianGap(const Move& move){
    std::vector<double> outer;
    for(const auto& t:move.targets)if(t.role=="outer")outer.push_back(t.height);
    if(outer.empty())throw std::runtime_error("Missing cap wall samples");
    auto mid=outer.begin()+outer.size()/2;
    std::nth_element(outer.begin(),mid,outer.end());
    return *mid;
}
struct CapMeasure {double pitch,peak,merit;};
template<class ProfileOf>
inline CapMeasure capMeasure(const Move& move,double floor,const ProfileOf& profileOf){
    double peak=0.;
    for(const auto& t:move.targets)peak=std::max(peak,t.height);
    return {outerMedianGap(move),peak,profileOf(move).score(1.,floor)};
}
template<class Append,class Pop,class Minimum,class ProfileOf>
void balanceCap(const std::vector<size_t>& stations,const std::vector<Move>& moves,double floor,
                const Append& append,const Pop& pop,const Minimum& minimum,const ProfileOf& profileOf){
    if(moves.size()<3)return;
    const size_t a=stations[stations.size()-3],b=stations[stations.size()-2],cap=stations.back();
    const auto x=capMeasure(moves[moves.size()-2],floor,profileOf),y=capMeasure(moves.back(),floor,profileOf);
    const double oldJump=std::abs(x.pitch-y.pitch);
    if(oldJump<.12*std::max(x.pitch,y.pitch))return;
    // Near a curved top the next interval can depart from the linear model.
    // Fit only the penultimate native surface. The upper cap and course index
    // stay fixed; remeasure both intervals before accepting the replacement.
    const double delta=(y.pitch-x.pitch)/(x.pitch/(b-a)+y.pitch/(cap-b));
    const int dir=delta>0.?1:-1;
    const int reach=std::max(1,int(std::min(b-a,cap-b)/3));
    const int ideal=std::clamp(int(std::round(delta)), -reach,reach);
    const double oldPeak=std::max(x.peak,y.peak),oldMerit=x.merit+y.merit;
    double bestJump=oldJump;
    size_t winner=b,current=b;
    for(int offset:{dir,ideal,ideal-dir,ideal+dir}){
        const auto id=static_cast<long long>(b)+offset;
        if(std::abs(offset)>reach||offset*dir<=0||id<=static_cast<long long>(a)||
           id>=static_cast<long long>(cap)||size_t(id)==current)continue;
        pop();pop();append(size_t(id));
        const bool valid=minimum()>=floor-1.e-7;
        append(cap);current=size_t(id);
        if(!valid||minimum()<floor-1.e-7)continue;
        const auto first=capMeasure(moves[moves.size()-2],floor,profileOf),last=capMeasure(moves.back(),floor,profileOf);
        if(std::max(first.peak,last.peak)>oldPeak+1.e-6||first.merit+last.merit<oldMerit-.004)continue;
        const double jump=std::abs(first.pitch-last.pitch);
        if(jump<bestJump-1.e-6){winner=current;bestJump=jump;}
    }
    if(current!=winner){pop();pop();append(winner);append(cap);}
}

// When the fixed cap leaves an oversized last gap, sharing it between only
// the last two intervals still shows up as two heavy bands. Distribute the
// remaining native ticks over a short run and remeasure actual full paths.
template<class Append,class Pop,class Minimum>
void regularizeSupportCap(const std::vector<size_t>& stations,const std::vector<Move>& moves,
                         double floor,bool capParityRequired,const Append& append,const Pop& pop,const Minimum& minimum){
    if(moves.size()<7)return;
    const size_t window=std::min(size_t(12),moves.size()-4),start=moves.size()-window;
    std::array<double,3> reference{outerMedianGap(moves[start-1]),outerMedianGap(moves[start-2]),outerMedianGap(moves[start-3])};
    std::sort(reference.begin(),reference.end());
    const double pitch=reference[1];
    if(std::max(outerMedianGap(moves.back()),outerMedianGap(moves[moves.size()-2]))<1.10*pitch)return;
    const std::vector<size_t> original(stations.begin()+start,stations.end());
    const size_t ticks=original.back()-original.front();
    // Count offsets only when the original cap seam and brace-slot parity survive.
    auto loss=[&](){
        double peak=0.,jump=0.,squared=0.,previous=outerMedianGap(moves[start-1]);
        for(size_t i=start;i<moves.size();++i){
            const double h=outerMedianGap(moves[i]);
            peak=std::max(peak,std::abs(h-pitch));jump=std::max(jump,std::abs(h-previous));
            squared+=(h-pitch)*(h-pitch);previous=h;
        }
        return peak+jump+std::sqrt(squared/(moves.size()-start));
    };
    auto install=[&](const std::vector<size_t>& ids){
        while(stations.size()>start+1)pop();
        for(size_t i=1;i<ids.size();++i){
            append(ids[i]);
            if(minimum()<floor-1.e-7)return false;
        }
        return true;
    };
    auto best=original;
    double bestLoss=loss();
    for(size_t extra=0;extra<=2;++extra){
        if(extra==1 && capParityRequired)continue;
        const size_t count=window+extra;
        if(count>ticks)continue;
        // Shorter steps first. The residual goes into consecutive intervals;
        // alternating floor/ceil rounding would create isolated thicker rows.
        std::vector<size_t> trial{original.front()};
        const size_t step=ticks/count,shorter=count-ticks%count;
        for(size_t i=0;i<count;++i)trial.push_back(trial.back()+step+size_t(i>=shorter));
        if(trial==original || !install(trial))continue;
        const double value=loss();
        if(value<bestLoss-1.e-6){best=std::move(trial);bestLoss=value;}
    }
    if(!std::equal(stations.begin()+start,stations.end(),best.begin(),best.end()) && !install(best))
        throw std::runtime_error("Could not restore measured cap spacing");
    auto logTicks=[](const std::vector<size_t>& ids){
        for(size_t i=1;i<ids.size();++i)std::cout<<(i==1?"":",")<<ids[i]-ids[i-1];
    };
    std::cout<<"Support cap native ticks ";logTicks(original);std::cout<<" -> ";logTicks(best);std::cout<<std::endl;
}
}
