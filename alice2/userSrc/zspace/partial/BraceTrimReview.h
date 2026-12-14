// Compare keeping a main course with omitting the portion between neighboring
// authored braces. This is an advisory check; the original moves stay intact.
#include "LocalCourseReview.h"
void reviewBraceTrims(std::vector<Move>& moves,const Job& guides,const Job& routed,size_t boundary,double target){
    for(size_t k=1;k+1<boundary;++k){
        const Course& course=guides[k];
        const Line& rim=course.back().points;
        const int edges=int(rim.size())-1;
        Line open(rim.begin(),rim.end()-1);
        struct Attachment{double u;size_t brace;};
        std::vector<Attachment> ends;
        for(size_t i=1;i+1<course.size();++i)
            for(const auto& p:{course[i].points.front(),course[i].points.back()})
                ends.push_back({rimParameter(open,p),i});
        std::sort(ends.begin(),ends.end(),[](auto a,auto b){return a.u<b.u;});
        struct Score{double kept=0,skipped=0;};
        std::map<std::pair<size_t,size_t>,Score> scores;
        for(size_t j=0;j<ends.size();++j){
            auto a=ends[j],b=ends[(j+1)%ends.size()];
            if(a.brace==b.brace)continue;
            if(j+1==ends.size())b.u+=edges;
            auto& score=scores[std::minmax(a.brace,b.brace)];
            // Include endpoints, corners and interior wall samples on both tracks.
            for(int e=int(a.u);e<=int(b.u);++e){
                double first=std::max(a.u,double(e)),last=std::min(b.u,double(e+1));
                if(last<=first)continue;
                for(size_t track:{size_t(0),course.size()-1}){
                    int i=e%edges;
                    const Line& now=course[track].points;
                    const Line& next=guides[k+1][track].points;
                    int steps=std::max(1,int(std::ceil((last-first)*(now[i+1]-now[i]).norm()/target)));
                    for(int t=0;t<=steps;++t){
                        double f=first-e+(last-first)*double(t)/steps;
                        Point p=blend(now[i],now[i+1],f),q=blend(next[i],next[i+1],f);
                        auto& role=course[track].role;
                        double h1=layerAdvance(p,course,guides[k-1],role,true).norm();
                        double h2=layerAdvance(q,guides[k+1],course,role,true).norm();
                        double joined=layerAdvance(q,guides[k+1],guides[k-1],role,true).norm();
                        score.kept=std::max({score.kept,std::abs(h1-target),std::abs(h2-target)});
                        score.skipped=std::max(score.skipped,std::abs(joined-target));
                    }
                }
            }
        }
        // Measure longitudinal coverage on each previously routed brace.
        // A gap rules out an exact full-brace return even before footprint checks.
        auto hasGap=[&](size_t index){
            const auto& prior=guides[k-1];
            const auto& axis=prior[index].points;
            if(axis.size()!=2)return true;
            Point direction=(axis.back()-axis.front()).normalized();
            std::vector<std::pair<double,double>> extents;
            for(const auto& stroke:routed[k-1]){
                if(stroke.role!="brace")continue;
                double best=std::numeric_limits<double>::infinity();size_t owner=0;
                for(size_t b=1;b+1<prior.size();++b){
                    RouteMeasure m(prior[b].points);Point tip=stroke.points[stroke.points.size()/2];
                    double dist=(m.sample(m.nearest(tip))-tip).squaredNorm();
                    if(dist<best){best=dist;owner=b;}
                }
                if(owner!=index)continue;
                double lo=1e30,hi=-1e30;
                for(const auto& p:stroke.points){double v=(p-axis.front()).dot(direction);lo=std::min(lo,v);hi=std::max(hi,v);}
                extents.emplace_back(lo,hi);
            }
            std::sort(extents.begin(),extents.end());
            return extents.size()!=2 || extents[1].first>extents[0].second+1e-5;
        };
        std::string review;
        for(const auto& [pair,score]:scores){
            bool improves=score.skipped+1e-6<score.kept;
            const char* verdict=!improves?"keep":hasGap(pair.first)||hasGap(pair.second)?"brace gap":"inspect support";
            if(!review.empty())review+=" | ";
            review+=std::to_string(pair.first)+"-"+std::to_string(pair.second)+" "+verdict;
            auto mm=[](double x){std::ostringstream out;out<<std::fixed<<std::setprecision(1)<<x;return out.str();};
            review+=" ("+mm(score.kept)+"/"+mm(score.skipped)+")";
        }
        moves[k-1].trimReview=review;
    }
}
