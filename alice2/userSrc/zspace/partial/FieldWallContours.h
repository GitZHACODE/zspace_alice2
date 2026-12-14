#pragma once
// Ordered native isocontour spans. Design rails register stations across
// layers even when the contour crosses a different number of grid cells.
struct FieldWallLane {
    Rings sides;
    Line loop;
    std::vector<double> stops{0.};
    double station(double rail)const {
        size_t e=size_t(std::floor(rail))%sides.size();
        return std::lerp(stops[e],stops[e+1],rail-std::floor(rail));
    }
};
using FieldWallPair=std::array<FieldWallLane,2>;

inline double wallArea(const Line& ring){
    double area=0.;
    for(size_t e=0;e<ring.size();++e){
        const auto& a=ring[e];const auto& b=ring[(e+1)%ring.size()];
        area+=a.x()*b.y()-b.x()*a.y();
    }
    return area;
}

inline FieldWallLane registerFieldWall(Line contour,const Line& rim){
    if(wallArea(contour)*wallArea(rim)<0.)std::reverse(contour.begin(),contour.end());
    contour.push_back(contour.front());RouteMeasure ring(contour);
    std::vector<double> stops;
    const auto inside=inset(rim,1.);
    auto cross=[](const Point& a,const Point& b){return a.x()*b.y()-a.y()*b.x();};
    for(size_t i=0;i<rim.size();++i){
        const Point dir=inside[i]-rim[i];
        double best=std::numeric_limits<double>::infinity(),station=0.;
        for(size_t j=1;j<contour.size();++j){
            Point d=contour[j]-contour[j-1],v=contour[j-1]-rim[i];double den=cross(dir,d);
            if(std::abs(den)<1.e-12)continue;
            double t=cross(v,d)/den,u=cross(v,dir)/den;
            if(t>=0. && t<best && u>=-1.e-8 && u<=1.+1.e-8){
                best=t;station=std::lerp(ring.at[j-1],ring.at[j],std::clamp(u,0.,1.));
            }
        }
        if(!std::isfinite(best))throw std::runtime_error("Wall field misses design rail");
        stops.push_back(station);
    }
    FieldWallLane result;
    for(size_t e=0;e<rim.size();++e){
        double a=stops[e],b=stops[(e+1)%rim.size()];
        Line span;
        if(a<b)span=ring.sub(a,b);
        else {
            if(a<ring.total())span=ring.sub(a,ring.total());
            else span.push_back(contour.front());
            if(b>0.){auto head=ring.sub(0.,b);span.insert(span.end(),head.begin()+1,head.end());}
        }
        // Remove redundant grid crossings along straight runs. Bound the
        // displacement of every removed crossing to one micron in the chart.
        std::vector<bool> keep(span.size());keep.front()=keep.back()=true;
        auto simplify=[&](auto&& self,size_t first,size_t last)->void {
            Point delta=span[last]-span[first];double worst=1.e-6;size_t pivot=first;
            for(size_t i=first+1;i<last;++i){
                Point v=span[i]-span[first];
                double t=std::clamp(v.dot(delta)/std::max(1.e-20,delta.squaredNorm()),0.,1.);
                double err=(v-t*delta).squaredNorm();if(err>worst){worst=err;pivot=i;}
            }
            if(pivot!=first){keep[pivot]=true;self(self,first,pivot);self(self,pivot,last);}
        };
        simplify(simplify,0,span.size()-1);
        auto& side=result.sides.emplace_back();
        for(size_t i=0;i<span.size();++i)if(keep[i])side.push_back(span[i]);
        if(side.size()<2)throw std::runtime_error("Coincident wall rail stations");
        result.stops.push_back(result.stops.back()+RouteMeasure(side).total());
        result.loop.insert(result.loop.end(),side.begin()+(e?1:0),side.end());
    }
    if(std::abs(result.stops.back()-ring.total())>.01*ring.total())
        throw std::runtime_error("Wall rails do not follow the field contour in order");
    return result;
}

// Evaluate native fields at the configured pitch in tiles along the rim.
// Share lattice vertex IDs between tiles before native contour extraction.
inline FieldWallPair fieldWalls(const Line& rim,const zIntArray& widthIds,const zFloatArray& widths,
                                double overlap,double pitch,bool parallelTiles=false){
    if(!(pitch>0.)||widthIds.size()!=rim.size()||widths.empty())throw std::runtime_error("Invalid wall field settings");
    auto boundary=sectionFieldGraph(rim,true);
    std::vector<zTsField::FieldSegment> segments;
    zTsField::loopWidthSegments(boundary,widthIds,widths,segments);
    constexpr int cells=32,side=cells+1;
    const double tileSize=cells*pitch;
    const double reach=*std::max_element(widths.begin(),widths.end())+.71*tileSize;
    std::set<std::pair<int,int>> tiles;
    for(size_t e=0;e<rim.size();++e){
        const auto& a=rim[e];const auto& b=rim[(e+1)%rim.size()];const Point d=b-a;
        for(int i=int(std::floor((std::min(a.x(),b.x())-reach)/tileSize));i<=std::floor((std::max(a.x(),b.x())+reach)/tileSize);++i)
            for(int j=int(std::floor((std::min(a.y(),b.y())-reach)/tileSize));j<=std::floor((std::max(a.y(),b.y())+reach)/tileSize);++j){
                Point v=Point((i+.5)*tileSize,(j+.5)*tileSize,0.)-a;
                if((v-std::clamp(v.dot(d)/std::max(d.squaredNorm(),1.e-20),0.,1.)*d).norm()<=reach)tiles.emplace(i,j);
            }
    }
    struct Band {
        std::map<std::pair<int,int>,int> ids;
        zPointArray points;zIntArray faces,indices;
        zScalarArray path,width,track;
    };
    std::array<Band,2> bands;
    // Raster tiles are independent. Merge crossing cells in their original order
    // so graph vertices, seam ordering and all downstream TCPs remain stable.
    struct Cell {int i,j,lane;std::array<zPoint,4> points;std::array<float,4> path,width,track;};
    std::vector<std::pair<int,int>> order(tiles.begin(),tiles.end());
    std::vector<std::vector<Cell>> crossings(order.size());
    auto batch=[&](size_t begin,size_t end){
        zObjMeshScalarField tile;
        zFnMeshScalarField(tile).create(pitch,pitch,side,side,zPoint(),1,true,false);
        zFnMesh mesh(tile);zPointArray positions(side*side);
        if(mesh.numVertices()!=side*side)throw std::runtime_error("Unexpected SDK field dimensions");
        for(size_t t=begin;t<end;++t){
            auto [tx,ty]=order[t];
            for(int i=0;i<side;++i)for(int j=0;j<side;++j)
                positions[i*side+j]=zPoint((tx*cells+i)*pitch,(ty*cells+j)*pitch,0.);
            mesh.setVertexPositions(positions);
            std::vector<zScalarArray> distances;zScalarArray signs,path,width,track;
            zTsField::computeSegmentDistances(tile,segments,distances,&signs);
            zTsField::computePathField(tile,boundary,segments,distances,true,overlap,nullptr,&path,&track,nullptr,0.,&signs);
            zTsField::computeWidthField(tile,distances,segments,true,overlap,&width,nullptr,&track);
            for(int i=0;i<cells;++i)for(int j=0;j<cells;++j){
                int a=i*side+j;int q[4]={a,a+side,a+side+1,a+1};
                bool pos=false,neg=false;
                for(int v:q){pos|=path[v]>0.;neg|=path[v]<=0.;}
                if(!pos||!neg)continue;
                int votes=0;for(int v:q)votes+=track[v]>=.5;
                if(votes!=0 && votes!=4)throw std::runtime_error("Field cells too coarse to separate both wall tracks");
                Cell c{i,j,votes?1:0};
                for(int k=0;k<4;++k){int v=q[k];c.points[k]=positions[v];c.path[k]=path[v];c.width[k]=width[v];c.track[k]=track[v];}
                crossings[t].push_back(c);
            }
        }
    };
    // The Topology fixed schedule already runs many sections in parallel.
    if(parallelTiles && order.size()>=8){
        std::array<std::exception_ptr,4> errors{};
        #pragma omp parallel for num_threads(4)
        for(int g=0;g<4;++g)try{batch(order.size()*g/4,order.size()*(g+1)/4);}catch(...){errors[g]=std::current_exception();}
        for(auto& e:errors)if(e)std::rethrow_exception(e);
    }else batch(0,order.size());
    for(size_t t=0;t<order.size();++t){
        auto [tx,ty]=order[t];
        for(const auto& c:crossings[t]){
            auto& band=bands[c.lane];band.faces.push_back(4);
            for(int k=0;k<4;++k){
                auto key=std::make_pair(tx*cells+c.i+(k==1||k==2),ty*cells+c.j+(k>=2));
                auto [it,added]=band.ids.emplace(key,int(band.points.size()));
                if(added){band.points.push_back(c.points[k]);band.path.push_back(c.path[k]);band.width.push_back(c.width[k]);band.track.push_back(c.track[k]);}
                band.indices.push_back(it->second);
            }
        }
    }
    FieldWallPair result;
    for(size_t lane=0;lane<2;++lane){
        auto& b=bands[lane];zObjMeshScalarField grid;
        if(b.faces.empty())throw std::runtime_error("Missing field wall band");
        zFnMesh(grid).create(b.points,b.faces,b.indices);
        std::vector<PrintPath> paths;std::vector<std::string> debug;
        if(!zTsField::extractPrintPaths(grid,b.path,b.width,b.track,paths,0,&debug)||paths.size()!=1)
            throw std::runtime_error("Native wall extraction failed: "+(debug.empty()?std::string{}:debug.back()));
        std::vector<zTsUtils::GraphPolyline> curves;zPointArray pts;
        zFnGraph(paths[0].graph).getVertexPositions(pts);
        if(!zTsUtils::graphPolylines(paths[0].graph,curves)||curves.size()!=1||!curves[0].Closed)
            throw std::runtime_error("Native wall field produced an open lane");
        auto ids=curves[0].Vertices;if(ids.front()==ids.back())ids.pop_back();
        Line line;for(int id:ids)line.emplace_back(pts[id].x,pts[id].y,0.);
        result[lane]=registerFieldWall(std::move(line),rim);
    }
    return result;
}
