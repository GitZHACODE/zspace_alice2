#pragma once

// The extension is planar at each deposition. Intersect its authored rails
// with that plane to reconstruct the same rim that owns the offset paths.
class UpperFeatureField {
    Point origin=Point::Zero(), x=Point::UnitX(), y=Point::UnitY();
    std::optional<SectionFaceQuery> field;
    zIntArray sideTags;
    Line chartRim;
    std::shared_ptr<SectionInnerQuery> inner;

    Point flat(const Point& p)const{
        const Point d=p-origin;
        return Point(d.dot(x),d.dot(y),0.);
    }

public:
    UpperFeatureField(const nlohmann::json& geometry,const Move& move,const zTsIO::SlicerUSDInput& input){
        if(!geometry.contains("centralTop")||move.targets.size()<3)return;
        const auto& top=geometry.at("centralTop");
        const auto root=readLine(top.at("contact")),free=readLine(top.at("free"));
        const size_t n=root.size();
        if(n<3||free.size()!=n)throw std::runtime_error("Invalid extension face field rims");

        // Legacy partials can have a tool axis different from their plane
        // normal. Derive the plane from three well-separated deposited TCPs.
        origin=move.targets.front().p;
        Point longest=Point::Zero(),normal=Point::Zero();
        for(const auto& t:move.targets){
            const Point v=t.p-origin;
            if(v.squaredNorm()>longest.squaredNorm())longest=v;
        }
        for(const auto& t:move.targets){
            const Point cross=longest.cross(t.p-origin);
            if(cross.squaredNorm()>normal.squaredNorm())normal=cross;
        }
        if(normal.squaredNorm()<1.e-16)throw std::runtime_error("Degenerate extension face field plane");
        normal.normalize();
        const Point axis=move.targets.front().axis;
        if(normal.dot(axis)<0.)normal=-normal;
        x=longest.normalized();
        y=normal.cross(x).normalized();

        Line rim;
        for(size_t i=0;i<n;++i){
            if(!move.upperFieldRim.empty()){rim.push_back(flat(move.upperFieldRim.at(i)));continue;}
            const Point rail=free[i]-root[i];
            const double advance=normal.dot(rail);
            if(std::abs(advance)<1.e-8)throw std::runtime_error("Extension rail parallel to face field");
            rim.push_back(flat(root[i]+rail*(normal.dot(origin-root[i])/advance)));
        }
        const auto& settings=input.Settings;
        const size_t closing=top.at("centralEdge").at(0).get<size_t>();
        auto tags=top.value("sideFaceTags",zIntArray{});
        if(tags.empty()){
            const auto assigned=geometry.value("sideFaceTags",zIntArray{});
            const auto rails=top.at("contactRailIndices").get<std::vector<size_t>>();
            const size_t columns=geometry.at("columns").size();
            tags.assign(n,0);
            for(size_t e=0;e<n;++e){
                const size_t a=rails.at(e),b=rails.at((e+1)%n);
                if(e==closing||a>=columns||b>=columns)continue;
                if((a+1)%columns==b)tags[e]=assigned.empty()?3:assigned.at(a);
                else if((b+1)%columns==a)tags[e]=assigned.empty()?3:assigned.at(b);
            }
        }
        sideTags=tags;
        zIntArray widthIds(n,0);
        const float wall=settings.BoundaryWidth.at(0);
        if(settings.BracingWidth!=wall)widthIds.at(closing)=1;
        auto source=sectionFaceSource(rim,tags,widthIds,input);
        source.widths={wall,settings.BracingWidth};

        // The native boundary slot cuts across the loop at its seam. Use the
        // midpoint of the finalized outer lips, which include registration.
        auto returned=std::find_if(move.targets.rbegin(),move.targets.rend(),[](const Target& t){return t.role=="wall_return";});
        if(returned!=move.targets.rend()&&settings.DoubleBoundary){
            const Point mid=flat(.5*(returned->p+move.targets.back().p));
            zPointArray loop;
            for(const auto& p:rim)loop.emplace_back(p.x(),p.y(),0.);
            zTsField::LoopAnchor anchor;
            if(zTsField::locateLoopAnchor(loop,zPoint(mid.x(),mid.y(),0.),anchor)){
                source.slotWidth=source.widths.at(widthIds.at(anchor.edge));
                zTsField::createAnchoredSlot(loop,anchor,0.,source.slotWidth,source.slot);
            }
        }
        std::vector<InnerGuide> axes;
        for(const auto& brace:move.upperFieldBraces){
            const auto role="top_guide_"+std::to_string(brace.id);
            const bool terminal=brace.id==move.terminalBrace;
            if(!terminal&&std::none_of(move.targets.begin(),move.targets.end(),[&](const Target& t){return t.role==role;}))continue;
            Line line;
            for(const auto& p:brace.axis){
                // Continue the authored guide onto the finalized partial's plane.
                const Point onPlane=p+axis*(normal.dot(origin-p)/normal.dot(axis));
                line.push_back(flat(move.upperFieldRim.empty()?onPlane:p));
            }
            axes.push_back({brace.id,line});
            source.bracing.emplace_back(sectionFieldGraph(line,false),1,settings.BracingWidth,0.,
                                        terminal?-1.:brace.trim);
        }
        auto traces=innerTraces(move,tags.at(closing)?tags.at(closing):innerBraceOwner(top.at("centralBraceId").get<int>(),0));
        for(auto& trace:traces)for(auto& p:trace.points)p=flat(p);
        // Recover the registered, width-dependent inner wall offsets directly
        // from the emitted parallel wall spans, including the closing web.
        // Missing edges in a partial use the same nominal offsets as its full.
        Point polygonNormal=Point::Zero();
        for(size_t i=0;i<n;++i)polygonNormal+=(rim[i]-rim[0]).cross(rim[(i+1)%n]-rim[0]);
        polygonNormal.normalize();
        Line inward;
        std::vector<double> distances(n),weighted(n,0.),lengths(n,0.);
        for(size_t e=0;e<n;++e){
            inward.push_back(polygonNormal.cross(rim[(e+1)%n]-rim[e]).normalized());
            const auto width=zTsField::printedWidth(e==closing?settings.BracingWidth:wall,e!=closing,settings.DoubleBoundary,settings.OverlapWidth);
            distances[e]=1.5*width-settings.OverlapWidth;
        }
        for(const auto& t:traces)if(!t.guide&&!t.outer)for(size_t i=1;i<t.points.size();++i){
            const Point d=t.points[i]-t.points[i-1],mid=.5*(t.points[i]+t.points[i-1]);
            const double l=d.norm();
            if(l<1.e-6)continue;
            size_t edge=n;double best=std::numeric_limits<double>::infinity(),offset=0.;
            for(size_t e=0;e<n;++e){
                if(std::abs(inward[e].dot(d))>1.e-5*l)continue;
                const double o=inward[e].dot(mid-rim[e]),error=std::abs(o-distances[e]);
                if(error<best){edge=e;best=error;offset=o;}
            }
            if(edge<n){weighted[edge]+=l*offset;lengths[edge]+=l;}
        }
        for(size_t e=0;e<n;++e)if(lengths[e]>0.)distances[e]=weighted[e]/lengths[e];
        Line innerRim;
        for(size_t e=0;e<n;++e){
            const size_t prev=(e+n-1)%n;const double dot=inward[prev].dot(inward[e]);
            Point v=inward[prev]*distances[prev];
            if(1.-dot*dot>1.e-10)v+=(distances[e]-dot*distances[prev])*(inward[e]-dot*inward[prev])/(1.-dot*dot);
            innerRim.push_back(rim[e]+v);
        }
        inner=std::make_shared<SectionInnerQuery>(innerRim,tags,axes,traces);
        field.emplace(std::move(source));
        chartRim=std::move(rim);
    }
    int sideTag(int side)const{return sideTags.at(side);}
    int label(const Point& p)const{return field?field->label(flat(p)):0;}
    int innerLabel(const Point& p)const{return inner?inner->label(flat(p)):0;}
    FaceFieldChart chart()const{
        if(!field)return {};
        return {chartRim,[query=*field](const Point& uv){return query.label(uv);},
            [o=origin,u=x,v=y](const Point& world)->Point{
                const Point d=world-o;return {d.dot(u),d.dot(v),0.};
            },[inside=inner](const Point& uv){return inside->label(uv);},[inside=inner,query=*field](const Point& uv){return inside->sectionOwner(uv,query);}};
    }
};
