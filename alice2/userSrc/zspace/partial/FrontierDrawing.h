#pragma once
// Each side is measured from the registration seam to the opposite cut.
// Normalized reaches follow the changing perimeter of each course.
struct BraceCurveSet {
    struct Knot { double t,fraction; };
    using Curve=std::vector<Knot>;
    std::array<std::array<Curve,2>,2> levels;
    bool supportReturn=false;
    nlohmann::json extension=nullptr;

    bool hasThird()const{return !levels[1][0].empty() || !levels[1][1].empty();}
    size_t levelCount()const{return hasThird()?2:1;}

    double fraction(size_t level,size_t side,double t)const{
        const auto& c=levels.at(level).at(side);
        if(c.empty())throw std::runtime_error("Missing brace curve");
        auto b=std::lower_bound(c.begin(),c.end(),t,[](const Knot& k,double x){return k.t<x;});
        if(b==c.begin())return b->fraction;
        if(b==c.end())return c.back().fraction;
        const auto& a=*(b-1);
        return a.fraction+(b->fraction-a.fraction)*(t-a.t)/(b->t-a.t);
    }
    void validate()const{
        if(supportReturn && (!levels[0][0].empty() || !levels[0][1].empty()))
            throw std::runtime_error("The support return already defines division 2. Omit its far curves.");
        for(size_t level=supportReturn?1:0;level<levelCount();++level)for(const auto& c:levels[level]){
            if(c.size()<2)throw std::runtime_error("Each brace curve needs at least two points per side.");
            double last=-1.;
            for(const auto& k:c){
                if(!std::isfinite(k.t)||!std::isfinite(k.fraction)||k.t<0.||k.t>1.||k.t<=last||
                   k.fraction<=0.||k.fraction>=1.)
                    throw std::runtime_error("Keep brace points inside the wall, ordered from bottom to top.");
                last=k.t;
            }
        }
        // The difference between the two linear curves is linear on every
        // shared subinterval, so checking their combined knots covers the span.
        if(supportReturn || !hasThird())return;
        for(size_t side=0;side<2;++side)for(const auto& sides:levels)for(const auto& k:sides[side])
            if(fraction(0,side,k.t)<=fraction(1,side,k.t))
                throw std::runtime_error("The nearer brace must stay between the seam and the farther brace.");
    }
    static BraceCurveSet read(const nlohmann::json& j){
        BraceCurveSet set;
        if(j.contains("farSource") && j.at("farSource")!="extensionSupport")
            throw std::runtime_error("Unrecognized division 2 source.");
        set.supportReturn=!j.contains("far") || j.contains("farSource");
        if(set.supportReturn && j.contains("far"))
            throw std::runtime_error("Specify either far curves or the extension support for division 2.");
        for(size_t level=set.supportReturn?1:0;level<2;++level){
            if(level==1 && !j.contains("near"))continue;
            const auto& pair=j.at(level?"near":"far");
            if(!pair.is_array()||pair.size()!=2)throw std::runtime_error("Expected left and right brace curves.");
            for(size_t side=0;side<2;++side)for(const auto& v:pair.at(side)){
                if(!v.is_array()||v.size()!=2)throw std::runtime_error("Expected a [layer, reach] brace point.");
                set.levels[level][side].push_back({v.at(0).get<double>(),v.at(1).get<double>()});
            }
        }
        if(j.contains("extension"))set.extension=j.at("extension");
        set.validate();return set;
    }
    nlohmann::json json()const{
        nlohmann::json j=nlohmann::json::object();
        if(!extension.is_null())j["extension"]=extension;
        if(supportReturn)j["farSource"]="extensionSupport";
        for(size_t level=supportReturn?1:0;level<levelCount();++level){
            auto& pair=j[level?"near":"far"]=nlohmann::json::array();
            for(const auto& c:levels[level]){
                auto line=nlohmann::json::array();
                for(const auto& k:c)line.push_back({k.t,k.fraction});
                pair.push_back(std::move(line));
            }
        }
        return j;
    }
};
// Locate the two annotated FaceTag transitions on rails shared with the extension.
inline std::vector<size_t> junctionBraceRails(const nlohmann::json& geometry){
    if(!geometry.value("junctionBraceEnabled",true) || !geometry.contains("centralTop") || !geometry.contains("insertionCurves") ||
       BraceCurveSet::read(geometry.at("insertionCurves")).hasThird())return {};
    const auto tags=geometry.value("sideFaceTags",std::vector<int>{});
    const auto shared=geometry.at("centralTop").at("contactRailIndices").get<std::vector<size_t>>();
    std::vector<size_t> rails;
    for(const auto [a,b]:{std::pair{12,3},std::pair{5,6}}){
        std::vector<size_t> hits;
        for(size_t i:shared)if(i<tags.size()){
            const int u=tags[(i+tags.size()-1)%tags.size()],v=tags[i];
            if((u==a&&v==b)||(u==b&&v==a))hits.push_back(i);
        }
        if(hits.size()!=1)return {};
        rails.push_back(hits.front());
    }
    return rails;
}
// Horizontal coordinates are positive distances on each open outer rim.
// Vertical coordinates run from the first full interval to the last.
struct FrontierDrawing {
    struct Knot { double t,mm; };
    std::array<std::vector<Knot>,2> curves;
    std::optional<BraceCurveSet> braceCurves;
    bool complete()const{return curves[0].size()>=2 && curves[1].size()>=2;}
    static double row(size_t k,size_t count){return count>1?double(k-1)/(count-1):.5;}
    double reach(int side,double t)const{
        const auto& c=curves[side];
        if(c.empty())return 0.;
        if(t<=c.front().t)return c.front().mm;
        if(t>=c.back().t)return c.back().mm;
        size_t i=1;while(c[i].t<t)++i;
        auto slope=[&](size_t j){return (c[j+1].mm-c[j].mm)/(c[j+1].t-c[j].t);};
        auto tangent=[&](size_t j){
            if(j==0)return slope(0);
            if(j+1==c.size())return slope(j-1);
            double a=slope(j-1),b=slope(j);
            return a*b<=0?0.:2*a*b/(a+b);
        };
        // Shape-preserving Hermite interpolation avoids spline overshoot.
        const double dt=c[i].t-c[i-1].t,u=(t-c[i-1].t)/dt,v=1.-u;
        return v*v*(1+2*u)*c[i-1].mm+u*u*(1+2*v)*c[i].mm+
               dt*u*v*(v*tangent(i-1)-u*tangent(i));
    }
};
