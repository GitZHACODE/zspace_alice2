#pragma once

inline zIntArray nativeBodyFaceInputTags(zIntArray tags){
    // Keep distinguished SDK labels intact when possible. Ensure the native
    // field's categorical-source branch also runs for uniform authored IDs.
    for(int& tag:tags)if(tag>6)tag=3+(tag-3)%4;
    if(std::none_of(tags.begin(),tags.end(),[](int t){return t>3;}))
        for(int& tag:tags)if(tag==3)tag=4;
    return tags;
}

struct NativeTagRow {
    zTsField::FaceTagSource source;
    std::vector<size_t> sideByEdge;
};

inline size_t tagStripAt(const BodyRailCategories& side,double position){
    return size_t(std::upper_bound(side.starts.begin(),side.starts.end(),position)-side.starts.begin()-1);
}

inline std::vector<NativeTagRow> nativeBodySources(TopologySlicer& op,const std::vector<size_t>& selected,
        const std::vector<Section>& sections,const std::vector<BodyRailCategories>& sides,const zTsIO::SlicerUSDInput& input){
    auto& settings=op.getSettings();
    auto& cell=settings.FieldCellSize;
    struct Restore {float& value;float prior;~Restore(){value=prior;}} restore{cell,cell};
    Point low=Point::Constant(std::numeric_limits<double>::infinity()),high=-low;
    for(const auto& mesh:op.getIsoMeshes2D()){
        zPoint a,b;
        zFnMesh(const_cast<zObjMesh&>(mesh)).getBounds(a,b);
        low=low.cwiseMin(Point(a.x,a.y,0.));high=high.cwiseMax(Point(b.x,b.y,0.));
    }
    // Only the continuous categorical sources are consumed here. The SDK
    // also computes unused raster channels; bound those arrays across the
    // native candidate stack. Their sampling pitch does not enter FaceTagQuery.
    cell=std::max(cell,float((high-low).maxCoeff()*settings.FieldScaleUp/64.));
    if(!op.computeField())throw std::runtime_error("Topology FaceTag source: "+op.getStatus());
    const auto& sources=op.getFaceTagSources();
    if(sources.size()!=op.getIsoMeshes().size() || selected.size()!=sections.size())
        throw std::runtime_error("Native FaceTag sources do not match the section stack");
    const auto encoded=nativeBodyFaceInputTags(input.FaceTags);
    std::map<int,int> sdkId;
    for(size_t i=0;i<encoded.size();++i)sdkId[input.FaceTags[i]]=encoded[i];
    std::vector<NativeTagRow> rows;
    for(size_t r=0;r<selected.size();++r){
        auto& row=rows.emplace_back();
        row.source=sources.at(selected[r]);
        auto& src=row.source;
        zPointArray pts;zIntArray edges;
        zFnGraph graph(src.boundary);graph.getVertexPositions(pts);graph.getEdgeData(edges);
        if(src.edgeTags.size()!=sections[r].rim.size() || edges.size()!=2*src.edgeTags.size() ||
           src.edgeWidthIds.size()!=src.edgeTags.size())throw std::runtime_error("Incomplete native categorical boundary");
        std::vector<size_t> vertexToRail;
        const Line& rim=sections[r].rim;
        for(const auto& v:pts){
            Point uv(v.x,v.y,0.);size_t j=closestVertex(rim,uv);
            if((rim[j]-uv).norm()>.001)throw std::runtime_error("Native FaceTag boundary unlinked to section chart");
            vertexToRail.push_back(j);
        }
        std::set<size_t> used;
        for(size_t e=0;e<src.edgeTags.size();++e){
            const size_t a=vertexToRail.at(edges[2*e]),b=vertexToRail.at(edges[2*e+1]);
            const size_t side=(a+1)%rim.size()==b?a:b;
            if((side+1)%rim.size()!=(side==a?b:a) || !used.insert(side).second)
                throw std::runtime_error("Native FaceTag edge does not bound one authored wall");
            row.sideByEdge.push_back(side);
            const auto& spans=sides.at(side);
            const size_t strip=tagStripAt(spans,sections[r].nativeFraction);
            const int physical=spans.tags[strip];
            if(src.edgeTags[e]!=sdkId.at(physical) || src.edgeWidthIds[e]!=spans.widths[strip])
                throw std::runtime_error("Native side ownership disagrees with the prepared mesh on section "+
                    std::to_string(selected[r])+", edge "+std::to_string(e));
            src.edgeTags[e]=physical;
        }
        if(input.BracingCurveCount && src.bracing.size()!=input.BracingCurveCount)
            throw std::runtime_error("The native body field lost an input brace");
        if(settings.DoubleBoundary && zFnGraph(src.slot).numEdges()==0)
            throw std::runtime_error("The native body field lost its seam slot");
    }
    std::cout<<"Native FaceTag field: "<<rows.size()<<" selected / "<<sources.size()<<" source sections, "
             <<rows.front().source.bracing.size()<<" input braces, "<<zFnGraph(rows.front().source.slot).numEdges()
             <<" slot edges, auxiliary raster pitch "<<cell<<" mm"<<std::endl;
    return rows;
}

inline zObjGraph interpolatedFieldGraph(const zObjGraph& a,const zObjGraph& b,double f){
    zPointArray p,q;zIntArray edges,other;
    zFnGraph A(const_cast<zObjGraph&>(a)),B(const_cast<zObjGraph&>(b));
    A.getVertexPositions(p);B.getVertexPositions(q);A.getEdgeData(edges);B.getEdgeData(other);
    if(p.size()!=q.size() || edges!=other)throw std::runtime_error("Adjacent native FaceTag graphs have incompatible connectivity");
    zObjGraph output;
    if(!p.empty()){
        for(size_t i=0;i<p.size();++i)p[i]=p[i]+(q[i]-p[i])*f;
        zFnGraph(output).create(p,edges);
    }
    return output;
}

inline zTsField::FaceTagSource intermediateNativeSource(const NativeTagRow& a,const NativeTagRow& b,
        const std::vector<BodyRailCategories>& sides,double station,double f){
    if(f>=1.)return b.source;
    if(f<=0.)return a.source;
    if(a.sideByEdge!=b.sideByEdge || a.source.bracing.size()!=b.source.bracing.size())
        throw std::runtime_error("Native face field correspondence changes within body interval");
    auto out=b.source;
    out.boundary=interpolatedFieldGraph(a.source.boundary,b.source.boundary,f);
    out.slot=interpolatedFieldGraph(a.source.slot,b.source.slot,f);
    out.slotWidth=float((1.-f)*a.source.slotWidth+f*b.source.slotWidth);
    for(size_t e=0;e<out.edgeTags.size();++e){
        const auto& side=sides[a.sideByEdge[e]];
        const size_t strip=tagStripAt(side,station);
        out.edgeTags[e]=side.tags[strip];out.edgeWidthIds[e]=side.widths[strip];
    }
    for(size_t j=0;j<out.bracing.size();++j){
        const auto& lo=a.source.bracing[j];const auto& hi=b.source.bracing[j];
        auto& rib=out.bracing[j];
        rib.graph=interpolatedFieldGraph(lo.graph,hi.graph,f);
        rib.trim=float((1.-f)*lo.trim+f*hi.trim);
        rib.width=float((1.-f)*lo.width+f*hi.width);
        rib.offset=float((1.-f)*lo.offset+f*hi.offset);
    }
    return out;
}
