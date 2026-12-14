#pragma once
// Register an unserved bay to its homologous bearing on the preceding full.
// Opposite terminal lanes retain their own native strokes and mouth order.
inline Course mappedBearing(const Course& tracks,const Course& full,const Section& section,
                            const Bay& upper,double overlap){
    const auto lanes=terminalLanes(tracks,upper.guide,overlap);
    auto lower=bay(tracks,full,lanes);
    if(lower.size()!=upper.path.size())throw std::runtime_error("Bearing stroke count differs");
    for(size_t i=0;i<lower.size();++i){
        if(lower[i].role!=upper.path[i].role)throw std::runtime_error("Bearing stroke order differs");
        lower[i].points=section.mapped(lower[i].points);
    }
    return lower;
}
struct BearingStroke {
    RouteMeasure support;
    Point previous;
    double total=0.,along=0.;
    double entryFade,exitFade;
    BearingStroke(const Line& lower,const std::vector<Target>& stroke,const std::vector<Target>& upper,
                  double entryWidths,double exitWidths):support(lower),entryFade(entryWidths),exitFade(exitWidths){
        if(stroke.empty())throw std::runtime_error("Missing upper bearing stroke");
        previous=upper.empty()?stroke.front().p:upper.back().p;
        Point last=previous;
        for(const auto& t:stroke){total+=(t.p-last).norm();last=t.p;}
        if(total<1.e-7||support.total()<1.e-7)throw std::runtime_error("Collapsed bearing stroke");
    }
    Point lateral(const Target& target){
        along+=(target.p-previous).norm();previous=target.p;
        const Point delta=support.sample(along/total*support.total())-target.p;
        // Leave the design seam and its bridge fixed. Taper the tangential
        // offset on each wall. Keep the outer start and exit tangent over two
        // widths. At the internal bridge only its endpoint is constrained;
        // allowing alignment across the half-bead radius avoids a long drift.
        double fade=1.;
        if(entryFade)fade=std::min(fade,along/(entryFade*target.width));
        if(exitFade)fade=std::min(fade,(total-along)/(exitFade*target.width));
        return std::max(0.,fade)*(delta-target.axis*target.axis.dot(delta));
    }
};
