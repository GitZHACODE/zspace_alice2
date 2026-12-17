#pragma once

// The geometric solver receives narrowed FaceTags for compatibility with
// its importer. Read the actual assignment on the side face shared by a V
// segment and the next authored rail, as Topology::_layerEdgeFaceTags does.
struct BodyRailCategories {
    std::vector<double> starts;
    zIntArray tags,widths;
};
inline std::vector<BodyRailCategories> bodyRailCategories(const Rings& columns,const zTsIO::SlicerUSDInput& input){
    zPointArray vertices;
    zIntArray connectivity,counts;
    zFnMesh mesh(const_cast<zObjMesh&>(input.Block));
    mesh.getVertexPositions(vertices);
    mesh.getPolygonData(connectivity,counts);
    std::vector<zIntArray> railVertices(columns.size());
    std::vector<int> railOf(vertices.size(),-1);
    for(size_t i=0;i<columns.size();++i)for(const Point& p:columns[i]){
        double best=.02*.02;
        int id=-1;
        for(size_t j=0;j<vertices.size();++j){
            const auto v=vertices[j];
            double d=(p-Point(v.x,v.y,v.z)).squaredNorm();
            if(d<best){best=d;id=int(j);}
        }
        if(id<0)throw std::runtime_error("FaceTag source rail vertex missing from side mesh");
        railVertices[i].push_back(id);
        railOf[id]=int(i);
    }
    std::map<std::pair<int,int>,std::vector<int>> incident;
    std::vector<zIntArray> verts(counts.size());
    size_t start=0;
    for(size_t f=0;f<counts.size();++f){
        verts[f].assign(connectivity.begin()+start,connectivity.begin()+start+counts[f]);
        start+=counts[f];
        if(input.FaceTags.at(f)<3)continue;
        for(size_t i=0;i<verts[f].size();++i)
            incident[std::minmax(verts[f][i],verts[f][(i+1)%verts[f].size()])].push_back(int(f));
    }
    std::vector<BodyRailCategories> sides(columns.size());
    for(size_t i=0;i<columns.size();++i){
        RouteMeasure rail(columns[i]);
        auto& side=sides[i];
        for(size_t j=1;j<railVertices[i].size();++j){
            const auto& adjacent=incident.at(std::minmax(railVertices[i][j-1],railVertices[i][j]));
            const int next=int((i+1)%columns.size());
            auto f=std::find_if(adjacent.begin(),adjacent.end(),[&](int face){
                return std::any_of(verts[face].begin(),verts[face].end(),[&](int v){return railOf[v]==next;});
            });
            if(f==adjacent.end())throw std::runtime_error("Cannot find tagged wall strip toward the next rail");
            side.starts.push_back(rail.at[j-1]/rail.total());
            side.tags.push_back(input.FaceTags.at(*f));
            side.widths.push_back(input.FaceWidthIds.empty()?0:input.FaceWidthIds.at(*f));
        }
    }
    return sides;
}

// The native full sections have matching triangle IDs. Use that mapping for
// world-to-chart projection on the physical sublayer occupied by each probe.
inline Section bodyFieldSection(const Section& a,const Section& b,double f){
    if(f>=1.)return b;
    if(a.xyz.size()!=b.xyz.size()||a.faces!=b.faces||a.rim.size()!=b.rim.size())
        throw std::runtime_error("Incompatible adjacent Topology charts for FaceTags");
    Section s=b;
    s.wallUV.reset();
    s.index.reset(); // Interpolation changes both sets of bounding boxes.
    s.nativeFraction=(1.-f)*a.nativeFraction+f*b.nativeFraction;
    for(size_t i=0;i<s.xyz.size();++i){
        s.xyz[i]=blend(a.xyz[i],b.xyz[i],f);
        s.uv[i]=blend(a.uv[i],b.uv[i],f);
    }
    for(size_t i=0;i<s.rim.size();++i)s.rim[i]=blend(a.rim[i],b.rim[i],f);
    for(size_t i=0;i<s.faces.size();++i){
        const auto ids=s.faces[i];
        auto& face=s.facets[i];
        face={s.xyz[ids[0]],s.xyz[ids[1]],s.xyz[ids[2]]};
        s.facetBounds[i]={face[0].cwiseMin(face[1]).cwiseMin(face[2]),face[0].cwiseMax(face[1]).cwiseMax(face[2])};
    }
    return s;
}

#include "NativeBodySources.h"

struct BodyFaceFields {
    std::vector<Section> sections;
    std::vector<BodyRailCategories> sides;
    std::vector<Section> harmonicContours;
    std::vector<size_t> selectedContours;
    std::vector<NativeTagRow> native;
    std::vector<Rings> drawnRibs,authoredRibs;
    std::vector<std::vector<InnerTrace>> routed;
    std::vector<size_t> rows;
    std::vector<std::vector<double>> fractions;
    std::vector<int> terminalIds,reachLevels;
    float drawnWidth=0.f,drawnTrim=.5f;
    double innerInset=0.;
    int firstDrawnLevel=1;
    struct Field {
        Section section;SectionFaceQuery query;zIntArray wallTags;
        std::shared_ptr<SectionInnerQuery> inner;
        Section::UVTable projected;
        Point project(const Point& p)const{
            const auto key=Section::key(p);
            if(section.wallUV){
                auto it=section.wallUV->find(key);
                if(it!=section.wallUV->end())return it->second;
            }
            auto it=projected.find(key);
            return it!=projected.end()?it->second:braceChartPoint(section,p);
        }
    };
    size_t currentMove=std::numeric_limits<size_t>::max();
    std::map<double,std::shared_ptr<Field>> fields;
    Field makeField(size_t move,double f)const{
        const size_t row=rows.at(move);
        Section section=harmonicContours.empty()?bodyFieldSection(sections[row],sections[row+1],f):
            harmonicContours.at(size_t(std::llround(std::lerp(double(selectedContours[row]),double(selectedContours[row+1]),f))));
        auto source=intermediateNativeSource(native[row],native[row+1],sides,section.nativeFraction,f);
        if(!harmonicContours.empty())source.boundary=sectionFieldGraph(section.rim,true);
        const int terminal=terminalIds.at(move),reach=reachLevels.at(move);
        if(terminal>0 && size_t(terminal)<=source.bracing.size())
            source.bracing[terminal-1].trim=-1.f; // This deposited terminal has no trim.
        if(!drawnRibs.empty())for(size_t j=0;j<drawnRibs[row].size();++j){
            const int level=firstDrawnLevel+int(j);
            if(reach==2 && level==1)continue; // Near route never reaches the far guide.
            const auto& a=drawnRibs[row][j];const auto& b=drawnRibs[row+1][j];
            if(a.size()!=b.size())throw std::runtime_error("Mismatched drawn brace field knots");
            Line axis;for(size_t i=0;i<a.size();++i)axis.push_back(blend(a[i],b[i],f));
            source.bracing.emplace_back(sectionFieldGraph(axis,false),1,drawnWidth,0.,reach==level?-1.f:drawnTrim);
        }
        zIntArray tags(section.rim.size());
        for(size_t e=0;e<source.edgeTags.size();++e)tags.at(native[row].sideByEdge[e])=source.edgeTags[e];
        return {std::move(section),SectionFaceQuery(std::move(source)),std::move(tags),{}};
    }
    std::shared_ptr<SectionInnerQuery> innerField(size_t move,double f,Field& field)const{
        if(field.inner)return field.inner;
        const size_t row=rows.at(move);
        std::vector<InnerGuide> axes;
        auto add=[&](const std::vector<Rings>& rims){
            if(rims.empty())return;
            for(size_t j=0;j<rims.at(row).size();++j){
                const auto& a=rims[row][j];const auto& b=rims[row+1][j];
                if(a.size()!=b.size())throw std::runtime_error("Incompatible adjacent inner guide axes");
                Line axis;for(size_t k=0;k<a.size();++k)axis.push_back(blend(a[k],b[k],f));
                axes.push_back({int(axes.size()+1),std::move(axis)});
            }
        };
        add(authoredRibs);add(drawnRibs);
        auto traces=routed.at(move);
        // The trace and its feature probes share the same 2D endpoints.
        // Moved mouths, new braces and transitions are projected once.
        for(auto& t:traces)for(auto& p:t.points){
            const auto key=Section::key(p);
            p=field.project(p);
            if(!field.section.wallUV || !field.section.wallUV->contains(key))field.projected.emplace(key,p);
        }
        field.inner=std::make_shared<SectionInnerQuery>(inset(field.section.rim,innerInset),field.wallTags,axes,traces);
        return field.inner;
    }
    std::shared_ptr<Field> field(size_t move,double f){
        if(currentMove!=move){fields.clear();currentMove=move;}
        if(!std::isfinite(f) || f< -1.e-9 || f>1.+1.e-9)throw std::runtime_error("Invalid body field section fraction");
        f=std::clamp(f,0.,1.);
        for(double t:{1./3.,.5,2./3.,1.})if(std::abs(f-t)<1.e-12){f=t;break;}
        auto it=fields.find(f);
        if(it!=fields.end())return it->second;
        auto fresh=std::make_shared<Field>(makeField(move,f));
        // Continuous transition spans can contain many distinct probe heights.
        // The display keeps its own shared reference to the viewed field.
        if(fields.size()>=32){
            for(auto j=fields.begin();j!=fields.end();){
                if(j->first!=1./3. && j->first!=.5 && j->first!=2./3. && j->first!=1.)j=fields.erase(j);
                else ++j;
            }
        }
        fields.emplace(f,fresh);return fresh;
    }
    std::shared_ptr<Field> probeField(size_t move,size_t edge,double along){
        const auto& fs=fractions.at(move);
        const double f=fs.empty()?1.:fs.at(edge)+(fs.at(edge+1)-fs[edge])*along;
        return field(move,f);
    }
    int label(size_t move,size_t edge,double along,const Point& p){
        const auto current=probeField(move,edge,along);
        return current->query.label(braceChartPoint(current->section,p));
    }
    frontierUSD::FaceFieldChart chart(size_t move,double f){
        auto current=field(move,f);
        auto inner=innerField(move,f,*current);
        return {current->section.rim,[current](const Point& uv){return current->query.label(uv);},
                [current](const Point& p){return current->project(p);},
                [inner](const Point& uv){return inner->label(uv);},[inner,current](const Point& uv){return inner->sectionOwner(uv,current->query);}};
    }
};
using BodyFaceLabel=std::function<int(size_t,size_t,double,const Point&)>;
using BodyInnerFace=std::function<int(size_t,double,const Point&)>;
using BodyFaceMap=std::function<Point(size_t,size_t,double,const Point&)>;
using BodyFieldChart=std::function<frontierUSD::FaceFieldChart(size_t,double)>;
template<class Solver>
inline BodyFaceLabel bodyFaceLabel(Solver& op,const std::vector<size_t>& selected,
        const std::vector<Section>& sections,std::vector<Move>& moves,const Rings& columns,
        const zTsIO::SlicerUSDInput& input,const nlohmann::json& geometry,double seam,BodyFieldChart* chart,BodyFaceMap* map,BodyInnerFace* innerFace){
    auto fields=std::make_shared<BodyFaceFields>();
    fields->sections=sections;
    const auto& settings=input.Settings;
    const double bead=zTsField::printedWidth(settings.BoundaryWidth.front(),true,settings.DoubleBoundary,settings.OverlapWidth);
    fields->innerInset=1.5*bead-settings.OverlapWidth;
    fields->sides=bodyRailCategories(columns,input);
    if constexpr(std::is_same_v<Solver,TopologySlicer>){
        fields->native=nativeBodySources(op,selected,sections,fields->sides,input);
    }else{
        // Harmonic contour triangulations change at each level. Query a real
        // contour at the nearest candidate level rather than blending vertex IDs.
        auto& meshes=op.getIsoMeshes();auto& charts=op.getIsoMeshes2D();
        fields->selectedContours=selected;
        fields->harmonicContours.reserve(meshes.size());
        // Only intermediate charts need a new index. Each mesh belongs to
        // one worker, and publication still follows the solver's iso order.
        std::vector<std::optional<Section>> extra(meshes.size());
        std::vector<size_t> missing;
        for(size_t i=0;i<meshes.size();++i)
            if(!std::binary_search(selected.begin(),selected.end(),i))missing.push_back(i);
        independentRows(missing.size(),[&](size_t j){
            size_t i=missing[j];
            auto& section=extra[i].emplace(meshes[i],charts[i],columns);
            section.nativeFraction=double(i)/(meshes.size()-1);
        });
        size_t full=0;
        for(size_t i=0;i<meshes.size();++i){
            if(extra[i])fields->harmonicContours.push_back(std::move(*extra[i]));
            else fields->harmonicContours.push_back(sections.at(full++));
        }
        for(const auto& sec:sections){
            zIntArray tags,widths;
            auto& row=fields->native.emplace_back();
            for(size_t e=0;e<fields->sides.size();++e){
                const auto& side=fields->sides[e];
                auto strip=tagStripAt(side,sec.nativeFraction);
                tags.push_back(side.tags.at(strip));widths.push_back(side.widths.at(strip));
                row.sideByEdge.push_back(e);
            }
            row.source=sectionFaceSource(sec.rim,tags,widths,input);
            zPointArray loop;
            for(const auto& p:sec.rim)loop.emplace_back(p.x(),p.y(),0.);
            auto edge=size_t(seam)%sec.rim.size();
            Point q=blend(sec.rim[edge],sec.rim[(edge+1)%sec.rim.size()],seam-std::floor(seam));
            zTsField::LoopAnchor lip;
            if(settings.DoubleBoundary && zTsField::locateLoopAnchor(loop,zPoint(q.x(),q.y(),0),lip)){
                row.source.slotWidth=row.source.widths.at(widths.at(lip.edge));
                zTsField::createAnchoredSlot(loop,lip,0.,row.source.slotWidth,row.source.slot);
            }
        }
    }
    if(geometry.contains("insertionCurves")){
        const auto curves=seamCourses::BraceCurveSet::read(geometry.at("insertionCurves"));
        fields->firstDrawnLevel=curves.supportReturn?2:1;
        fields->drawnWidth=input.Settings.BracingWidth;fields->drawnTrim=input.Settings.BracingSlot;
        const auto& s=input.Settings;
        const double w=zTsField::printedWidth(s.BoundaryWidth.front(),true,s.DoubleBoundary,s.OverlapWidth);
        const auto junction=seamCourses::junctionBraceRails(geometry);
        for(size_t k=0;k<sections.size();++k){
            fields->drawnRibs.push_back(curveBraceAxes(sections[k],curves,seamCourses::FrontierDrawing::row(
                std::max<size_t>(1,k),sections.size()-1),seam,input.PrintSettings.SeamOffset,w));
            if(!junction.empty())fields->drawnRibs.back().push_back({sections[k].rim.at(junction[0]),sections[k].rim.at(junction[1])});
        }
    }
    Line bottom,top;
    for(const auto& col:columns){bottom.push_back(col.front());top.push_back(col.back());}
    const auto& lo=geometry.at("lower");const auto& hi=geometry.at("upper");
    const int useOnly=geometry.contains("insertionCurves")?geometry.at("centralTop").at("centralBraceId").get<int>():0;
    for(const auto& section:sections){
        auto& axes=fields->authoredRibs.emplace_back();
        for(size_t j=0;j<lo.size();++j){
            if(useOnly && int(j+1)!=useOnly)continue;
            axes.push_back(authoredBraceAxis(readLine(lo.at(j)),readLine(hi.at(j)),bottom,top,section));
        }
    }
    if constexpr(std::is_same_v<Solver,HarmonicSlicer>){
        for(size_t i=0;i<sections.size();++i)
            for(const auto& axis:fields->authoredRibs[i])
                fields->native[i].source.bracing.emplace_back(sectionFieldGraph(axis,false),1,settings.BracingWidth,0.,settings.BracingSlot);
    }
    size_t row=0;
    for(auto& m:moves){
        for(auto& t:m.targets)if(t.wallSide>=0){
            const auto& side=fields->sides.at(t.wallSide);
            const double station=std::lerp(sections[row].nativeFraction,sections[row+1].nativeFraction,t.sectionFraction);
            t.wallTag=side.tags.at(tagStripAt(side,station));
        }
        fields->routed.push_back(innerTraces(m));
        fields->rows.push_back(row);
        fields->terminalIds.push_back(m.terminalBrace);fields->reachLevels.push_back(m.braceReachLevel);
        auto& f=fields->fractions.emplace_back();
        if(m.role=="lower"){++row;continue;}
        for(const auto& t:m.targets)f.push_back(t.sectionFraction);
    }
    if(row+1!=sections.size())throw std::runtime_error("Categorical chart schedule mismatch");
    if(innerFace)*innerFace=[fields](size_t m,double f,const Point& p){
        const auto current=fields->field(m,f);
        return fields->innerField(m,f,*current)->label(braceChartPoint(current->section,p));
    };
    if(map)*map=[fields](size_t m,size_t e,double u,const Point& p){
        return braceChartPoint(fields->probeField(m,e,u)->section,p);
    };
    if(chart)*chart=[fields](size_t m,double f){return fields->chart(m,f);};
    return [fields](size_t m,size_t e,double u,const Point& p){return fields->label(m,e,u,p);};
}
