#pragma once
// Preserve the input layer and author the same three root prims as Toolsets.
// Use the actual ordered targets and display mesh, including separate partials.
namespace frontierUSD {
struct SideTags {
    struct Tri {Point a,b,c;int tag;};
    std::vector<Tri> faces;
    std::set<int> labels;
    SideTags()=default;
    SideTags(zObjMesh& mesh,const zIntArray& tags){
        zFnMesh fn(mesh);zPointArray pts;zIntArray ids,counts;
        fn.getVertexPositions(pts);fn.getPolygonData(ids,counts);
        if(tags.size()!=counts.size())throw std::runtime_error("Input face tag count mismatch");
        auto at=[&](size_t j){auto v=pts.at(ids.at(j));return Point(v.x,v.y,v.z);};
        size_t k=0;
        for(size_t i=0;i<counts.size();++i){
            if(tags[i]>=3){
                labels.insert(tags[i]);
                for(int j=2;j<counts[i];++j)faces.push_back({at(k),at(k+j-1),at(k+j),tags[i]});
            }
            k+=counts[i];
        }
    }
    int label(const Point& p)const{
        if(labels.size()==1)return *labels.begin();
        double best=1e100;int tag=0;
        for(const auto& f:faces){
            Point n=(f.b-f.a).cross(f.c-f.a);
            if(n.squaredNorm()<1e-20)continue;
            n.normalize();double d=n.dot(p-f.a);
            if(d*d>best+1e-8)continue;
            double distance=d*d;
            auto edge=[&](const Point& a,const Point& b){
                Point e=b-a;
                return (p-a-e*std::clamp(e.dot(p-a)/e.squaredNorm(),0.,1.)).squaredNorm();
            };
            auto inside=[&](const Point& a,const Point& b){return (b-a).cross(p-a).dot(n)>=0.;};
            if(!inside(f.a,f.b)||!inside(f.b,f.c)||!inside(f.c,f.a))
                distance=std::min({edge(f.a,f.b),edge(f.b,f.c),edge(f.c,f.a)});
            if(distance<best-1e-8 || (std::abs(distance-best)<=1e-8 && f.tag<tag)){best=distance;tag=f.tag;}
        }
        return tag;
    }
};
// The source face owns a deposited outer edge. The standard slicer marks the
// shared TCP only when both incident outer edges have different wall tags.
// Run after routing so reversals, insets and exported indices are final.
void markOuterFaceChanges(std::vector<Move>& moves,zObjMesh& mesh,const zIntArray& tags,
                          const nlohmann::json& geometry){
    const SideTags main(mesh,tags);
    SideTags top;
    bool closingWallTagged=false;
    if(geometry.contains("centralTop")){
        const auto& data=geometry.at("centralTop");
        const Line contact=readLine(data.at("contact")),free=readLine(data.at("free"));
        const auto rails=data.at("contactRailIndices").get<std::vector<size_t>>();
        const auto assigned=geometry.value("sideFaceTags",std::vector<int>{});
        const auto upperTags=data.value("sideFaceTags",std::vector<int>{});
        const auto central=data.at("centralEdge").get<std::array<size_t,2>>();
        closingWallTagged=upperTags.size()==contact.size()&&upperTags.at(central[0])>=3;
        for(size_t j=0;j<contact.size();++j){
            size_t k=(j+1)%contact.size();
            int tag=0;
            if(upperTags.size()==contact.size())tag=upperTags[j];
            else if(rails.size()==contact.size()&&!assigned.empty()){
                const auto a=rails[j],b=rails[k],n=assigned.size();
                if(a<n&&b<n){
                    if((a+1)%n==b)tag=assigned[a];
                    if((b+1)%n==a)tag=assigned[b];
                }
            }
            if(tag>=3){
                top.faces.push_back({contact[j],contact[k],free[k],tag});
                top.faces.push_back({contact[j],free[k],free[j],tag});
                top.labels.insert(tag);
            }
        }
    }
    for(auto& m:moves){
        const bool upper=m.role=="extension"||m.role=="extension_partial";
        int last=0;
        for(size_t j=0;j<m.targets.size();++j){
            auto& t=m.targets[j];
            int next=0;
            if(j+1<m.targets.size()){
                const auto& end=m.targets[j+1];
                const bool outer=upper ? end.role=="extension_wall_width_outer"||
                    (closingWallTagged&&end.role=="extension_brace_width_outer") :
                    end.role=="outer"||end.role=="seam_outer";
                if(outer)next=(upper?top:main).label(.5*(t.p+end.p));
            }
            t.outgoingFaceTag=next;
            t.faceTagFeature=last>=3&&next>=3&&last!=next;
            last=next;
        }
    }
}
#include "UpperFeatureField.h"
#include "FeatureSegments.h"
void save(const std::filesystem::path& file,const std::filesystem::path& input,
          const std::vector<Move>& moves,zObjMesh& mesh,
          const Eigen::Affine3d* source,bool preview,bool checked,bool manual,int skipped,
          const nlohmann::json& insertionCurves=nullptr){
    if(moves.empty())throw std::runtime_error("Slice before exporting.");
    if(_wcsicmp(file.extension().c_str(),L".usda"))throw std::runtime_error("Choose a .usda filename.");
    if(std::filesystem::exists(file)&&std::filesystem::equivalent(file,input))
        throw std::runtime_error("Choose a filename different from the input.");
    USDdoc doc;doc.open(input.string());auto meta=doc.readMetadata();
    const double scale=.001/meta.metersPerUnit;
    if(!std::isfinite(scale)||scale<=0)throw std::runtime_error("Invalid stage units");
    auto mapped=[&](Point v,bool normal)->Point{
        if(source){if(normal)v=source->linear()*v;else v=(*source)*v;}
        else if(meta.upAxis=="Y")v=Point(v.x(),v.z(),-v.y());
        if(!normal)v*=scale;
        return v;
    };
    auto append=[](std::vector<float>& data,const Point& p){
        for(int i=0;i<3;++i)data.push_back(float(p[i]));
    };
    std::vector<float> xyz,normals,widths,heights,verts;
    std::vector<int> counts,layers,labels,unsupported,faceFeatures,outgoingTags;
    std::vector<int> innerWallTags,braceIds,braceFaces,innerFeatures;
    std::vector<float> innerPoints;
    std::vector<int> terminalBraces,terminalRanges,reachLevels;
    std::vector<int> runEdges,runTags,runCounts;
    std::vector<float> runFractions,junctionPoints;
    std::vector<std::string> roles,targetRoles;
    double length=0,volume=0;
    Point previous=Point::Zero();
    for(auto& m:moves){
        if(m.targets.size()<2)throw std::runtime_error("Empty toolpath stroke");
        runCounts.push_back(int(m.faceRuns.size()));
        for(size_t j=0;j<m.faceRuns.size();++j){
            const auto& r=m.faceRuns[j];
            runEdges.push_back(int(widths.size()+r.edge));runTags.push_back(r.tag);
            runFractions.push_back(float(r.fraction));
            if(isWallJunction(m,j))append(junctionPoints,mapped(runStart(m,r),false));
        }
        counts.push_back(int(m.targets.size()));layers.push_back(m.layer);roles.push_back(m.role);
        terminalBraces.push_back(m.terminalBrace);
        reachLevels.push_back(m.terminalBrace?std::max(1,m.braceReachLevel):0);
        if(m.terminalBrace){
            const auto& lane=m.terminalRanges;
            if(lane.size()!=4 || lane[0]<0 || lane[0]>=lane[1] || lane[1]>=lane[2] ||
               lane[2]>=lane[3] || size_t(lane[3])>=m.targets.size())
                throw std::runtime_error("Invalid terminal brace range on layer "+std::to_string(m.layer));
            terminalRanges.insert(terminalRanges.end(),lane.begin(),lane.end());
        }else terminalRanges.insert(terminalRanges.end(),4,-1);
        for(auto j:m.unsupported)unsupported.push_back(int(widths.size()+j));
        for(size_t j=0;j<m.targets.size();++j){
            auto& t=m.targets[j];
            if(!t.p.allFinite()||!t.axis.allFinite()||std::abs(t.axis.norm()-1.)>1e-5||
               !std::isfinite(t.height)||!std::isfinite(t.width)||t.height<=0||t.width<=0)
                throw std::runtime_error("Invalid TCP on layer "+std::to_string(m.layer));
            Point p=mapped(t.p,false);
            // The project statistics follow the ordered TCP stream, including
            // transitions. The visible curves and bead mesh stay disconnected.
            if(!widths.empty()){
                double d=(p-previous).norm();length+=d;volume+=d*double(widths.back())*heights.back();
            }
            previous=p;
            append(xyz,p);append(normals,mapped(t.axis,true));
            widths.push_back(float(t.width*scale));heights.push_back(float(t.height*scale));
            targetRoles.push_back(t.role);
            if(t.faceTagFeature)faceFeatures.push_back(int(outgoingTags.size()));
            if(t.innerFeature){
                innerFeatures.push_back(int(outgoingTags.size()));
                append(innerPoints,p);
            }
            const int owner=t.outgoingInnerOwner;
            innerWallTags.push_back(std::max(0,owner));
            braceIds.push_back(owner<0?1+(-1-owner)/4:0);
            braceFaces.push_back(owner<0?(-1-owner)%4:-1);
            outgoingTags.push_back(t.outgoingFaceTag);
            const int incoming=j?m.targets[j-1].outgoingFaceTag:0;
            labels.push_back(incoming&&t.outgoingFaceTag?std::min(incoming,t.outgoingFaceTag):
                                                          std::max(incoming,t.outgoingFaceTag));
        }
    }
    zIntArray ids,faces;zPointArray pts;zFnMesh fn(mesh);
    fn.getVertexPositions(pts);fn.getPolygonData(ids,faces);
    if(pts.empty()||faces.empty())throw std::runtime_error("Missing print mesh");
    for(auto p:pts)append(verts,mapped({p.x,p.y,p.z},false));
    zUSDEdits e;
    e.remove={"/TDP_gcode","/TDP_printmesh","/TDP_printpath","/Gcode","/printpath","/printMesh"};
    e.removeCustomLayerData={"printstatisticsvalid"};
    auto& md=e.customLayerData;
    if(!doc.readCustomLayerData().count("blockid"))md["blockid"]={"int",0};
    md["layercount"]={"int",int(moves.size())};
    auto rounded=[](double d){return std::round(d*100.)/100.;};
    auto domain=[&](const auto& data){auto [lo,hi]=std::minmax_element(data.begin(),data.end());
        return std::vector<double>{rounded(*lo),rounded(*hi)};};
    md["printheightdomain"]={"double[]",domain(heights)};
    md["printwidthdomain"]={"double[]",domain(widths)};
    md["printlength"]={"double",rounded(length)};
    md["printvolume"]={"double",rounded(volume)};
    zUSDPrimEdit code{"/TDP_gcode","Scope"};
    USDdoc::writePoints(code,"points",xyz);USDdoc::writeNormals(code,"printNormals",normals);
    USDdoc::writeFloatArray(code,"printWidths",widths);USDdoc::writeFloatArray(code,"printHeight",heights);
    USDdoc::writeIntArray(code,"printFaceTags",labels);
    e.prims.push_back(std::move(code));
    zUSDPrimEdit path{"/TDP_printpath","BasisCurves"};
    auto attr=[](zUSDPrimEdit& p,std::string name,std::string type,zUSDData value,bool custom){
        auto& a=p.attributes[name];a.type=type;a.value=std::move(value);a.custom=custom;
    };
    attr(path,"type","token",std::string("linear"),false);
    attr(path,"wrap","token",std::string("nonperiodic"),false);
    USDdoc::writePoints(path,"points",xyz,"",false);
    USDdoc::writeFloatArray(path,"widths",widths,"vertex",false);
    USDdoc::writeIntArray(path,"curveVertexCounts",counts,"",false);
    USDdoc::writeIntArray(path,"layerIndex",layers);
    USDdoc::writeIntArray(path,"sideWallFeatureIndices",faceFeatures);
    USDdoc::writeIntArray(path,"outgoingFaceTags",outgoingTags);
    if(!runEdges.empty()){
        USDdoc::writeIntArray(path,"outgoingInnerFaceTags",innerWallTags);
        USDdoc::writeIntArray(path,"outgoingBraceIds",braceIds);
        USDdoc::writeIntArray(path,"outgoingBraceFaces",braceFaces);
        USDdoc::writeIntArray(path,"innerFeatureIndices",innerFeatures);
        USDdoc::writePoints(path,"innerFeaturePoints",innerPoints,"",true);
    }
    if(!runEdges.empty()){
        USDdoc::writeIntArray(path,"faceSegmentCounts",runCounts);
        USDdoc::writeIntArray(path,"faceSegmentStartEdges",runEdges);
        USDdoc::writeFloatArray(path,"faceSegmentStartFractions",runFractions,"",true);
        USDdoc::writeIntArray(path,"faceSegmentTags",runTags);
        USDdoc::writePoints(path,"sideWallFeaturePoints",junctionPoints,"",true);
    }
    if(std::any_of(terminalBraces.begin(),terminalBraces.end(),[](int id){return id>0;})){
        USDdoc::writeIntArray(path,"terminalBrace",terminalBraces);
        USDdoc::writeIntArray(path,"braceReachLevel",reachLevels);
        USDdoc::writeIntArray(path,"terminalRanges",terminalRanges);
    }
    attr(path,"pathRole","string[]",roles,true);attr(path,"targetRole","string[]",targetRoles,true);
    if(!insertionCurves.is_null()){
        auto rails=nlohmann::json::parse(doc.readString("/StackedJob","railData"));
        rails["insertionCurves"]=insertionCurves;
        zUSDPrimEdit job{"/StackedJob","Scope"};
        attr(job,"railData","string",rails.dump(),true);
        e.prims.push_back(std::move(job));
    }
    USDdoc::writeBool(path,"frontier:previewOnly",preview);
    USDdoc::writeBool(path,"frontier:manual",manual);
    USDdoc::writeBool(path,"frontier:supportChecked",checked);
    USDdoc::writeInt(path,"frontier:skippedIntervals",skipped);
    if(checked)USDdoc::writeIntArray(path,"frontier:unsupportedIndices",unsupported);
    e.prims.push_back(std::move(path));
    zUSDPrimEdit bead{"/TDP_printmesh","Mesh"};
    attr(bead,"subdivisionScheme","token",std::string("none"),false);
    USDdoc::writePoints(bead,"points",verts,"",false);
    USDdoc::writeIntArray(bead,"faceVertexIndices",ids,"",false);
    USDdoc::writeIntArray(bead,"faceVertexCounts",faces,"",false);
    e.prims.push_back(std::move(bead));
    if(source){
        // Stacked input geometry is baked in job coordinates. Keep all
        // reference geometry aligned with the source-position snapshot.
        for(auto& prim:meta.prims){
            if(prim.path.starts_with("/TDP_")||prim.path=="/printMesh"||prim.path=="/Gcode"||prim.path=="/printpath")continue;
            if(prim.type!="Mesh"&&prim.type!="Points"&&prim.type!="BasisCurves")continue;
            // readWorldPoints already includes any inherited transforms.
            // Reset the transform stack on this baked reference only.
            zUSDPrimEdit ref{prim.path,prim.type};std::vector<float> data;
            attr(ref,"xformOpOrder","token[]",std::vector<std::string>{"!resetXformStack!"},false);
            for(auto p:doc.readWorldPoints(prim.path)){
                Point q(p[0],p[1],p[2]);q/=scale;
                if(meta.upAxis=="Y")q=Point(q.x(),-q.z(),q.y());
                append(data,mapped(q,false));
            }
            USDdoc::writePoints(ref,"points",data,"",false);e.prims.push_back(std::move(ref));
        }
    }
    doc.applyEdits(e);
    auto text=doc.text();
    if(source && meta.upAxis!="Y"){
        auto at=text.find("upAxis = \"Z\"");
        if(at==std::string::npos)throw std::runtime_error("Expected a Z-up job stage.");
        text.replace(at,12,"upAxis = \"Y\"");
    }
    auto tmp=file;tmp+=L"."+std::to_wstring(GetCurrentProcessId())+L"."+std::to_wstring(GetTickCount64())+L".usda";
    try{
        std::ofstream out(tmp,std::ios::binary);out.exceptions(std::ios::badbit|std::ios::failbit);
        out<<text;out.close();
        USDdoc check;check.open(tmp.string());
        if(check.readMetadata().upAxis!=(source?"Y":meta.upAxis)||
           check.readPrim("/TDP_gcode").type!="Scope"||
           check.readPrim("/TDP_printmesh").type!="Mesh"||
           check.readPrim("/TDP_printpath").type!="BasisCurves"||
           std::get<std::vector<float>>(check.readAttribute("/TDP_printpath","points").value)!=xyz||
           check.readFloatArray("/TDP_printpath","widths")!=widths||
           check.readIntArray("/TDP_printpath","curveVertexCounts")!=counts||
           check.readFloatArray("/TDP_gcode","printHeight")!=heights||
           check.readFloatArray("/TDP_gcode","printWidths")!=widths||
           check.readIntArray("/TDP_gcode","printFaceTags")!=labels||
           std::get<std::vector<float>>(check.readAttribute("/TDP_gcode","points").value)!=xyz||
           std::get<std::vector<float>>(check.readAttribute("/TDP_gcode","printNormals").value)!=normals)
            throw std::runtime_error("Toolpath USDA verification failed");
        check.close();
        if(!MoveFileExW(tmp.c_str(),file.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))
            throw std::runtime_error("Could not replace output USDA");
    }catch(...){std::error_code ec;std::filesystem::remove(tmp,ec);throw;}
}
}
