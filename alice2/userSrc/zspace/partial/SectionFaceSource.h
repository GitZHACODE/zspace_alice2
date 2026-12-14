#pragma once

namespace frontierUSD {
struct FaceFieldChart {
    Line rim;
    std::function<int(const Point&)> label;
    std::function<Point(const Point&)> project;
    std::function<int(const Point&)> innerLabel;
    std::function<int(const Point&)> owner;
};
}

inline zObjGraph sectionFieldGraph(const Line& points,bool close){
    zObjGraph graph;
    zPointArray vertices;
    zIntArray edges;
    for(size_t i=0;i<points.size();++i){
        vertices.emplace_back(points[i].x(),points[i].y(),0.);
        if(i){edges.push_back(int(i-1));edges.push_back(int(i));}
    }
    if(close){edges.push_back(int(points.size()-1));edges.push_back(0);}
    zFnGraph(graph).create(vertices,edges);
    return graph;
}

inline zTsField::FaceTagSource sectionFaceSource(const Line& rim,const zIntArray& tags,
        const zIntArray& widthIds,const zTsIO::SlicerUSDInput& input){
    if(rim.size()<3 || tags.size()!=rim.size() || widthIds.size()!=rim.size())
        throw std::runtime_error("Incomplete categorical field boundary");
    zTsField::FaceTagSource source;
    source.boundary=sectionFieldGraph(rim,true);
    source.edgeTags=tags;
    source.edgeWidthIds=widthIds;
    source.widths=input.Settings.BoundaryWidth;
    source.doubleBoundary=input.Settings.DoubleBoundary;
    source.overlap=input.Settings.OverlapWidth;
    return source;
}

// The linked SDK accepts categories 3..6. Order-preserving encodings keep
// the winning field and the smaller-tag tie rule for any authored side ID.
class SectionFaceQuery {
    zIntArray ids;
    std::vector<zTsField::FaceTagQuery> queries;
public:
    explicit SectionFaceQuery(zTsField::FaceTagSource source){
        const auto original=source.edgeTags;
        for(int t:original)if(t>=3)ids.push_back(t);
        std::sort(ids.begin(),ids.end());
        ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
        for(size_t first=0;first<ids.size();first+=3){
            for(size_t j=0;j<original.size();++j){
                const int t=original[j];
                if(t<3){source.edgeTags[j]=0;continue;}
                size_t k=std::lower_bound(ids.begin(),ids.end(),t)-ids.begin();
                source.edgeTags[j]=3+int(std::min<size_t>(3,k>=first?k-first:0));
            }
            queries.emplace_back(source);
            if(!queries.back().valid())throw std::runtime_error("Invalid native face tag query");
            if(first+4>=ids.size())break;
        }
    }
    int label(const Point& uv)const{
        const zPoint p(uv.x(),uv.y(),0.);
        for(size_t i=0;i<queries.size();++i){
            const int code=queries[i].label(p);
            if(code<3)return 0;
            if(code<6 || i+1==queries.size())return ids.at(i*3+size_t(code-3));
        }
        return 0;
    }
};

#include "SectionInnerQuery.h"
