using Line = std::vector<Point>;
using Rings = std::vector<Line>;
#include "PathBounds.h"
Line readLine(const nlohmann::json& array) {
    Line result;
    for(const auto& xyz:array) result.push_back(point(xyz));
    return result;
}
Point blend(const Point& a,const Point& b,double t) {return (1-t)*a+t*b;}
std::vector<double> arc(const Line& line) {
    std::vector<double> values{0};
    for(size_t i=1;i<line.size();++i)values.push_back(values.back()+(line[i]-line[i-1]).norm());
    for(auto& value:values)value/=values.back();
    return values;
}
Point interpolate(const Line& line,const std::vector<double>& knots,double t) {
    if(t<=0)return line.front();
    if(t>=1)return line.back();
    size_t j=std::upper_bound(knots.begin(),knots.end(),t)-knots.begin();
    return blend(line[j-1],line[j],(t-knots[j-1])/(knots[j]-knots[j-1]));
}
size_t closestVertex(const Line& line,const Point& p) {
    return std::min_element(line.begin(),line.end(),[&](const Point& a,const Point& b){return (p-a).squaredNorm()<(p-b).squaredNorm();})-line.begin();
}
Line graphPoints(zObjGraph& graph) {
    zPointArray pts;zFnGraph(graph).getVertexPositions(pts);
    Line result;for(auto p:pts)result.emplace_back(p.x,p.y,p.z);return result;
}
Rings solveRings(zTsIO::SlicerUSDInput& input,const Rings& columns,bool harmonic,SlicerState& view) {
    Rings rings;
    if(harmonic) {
        view.slicer=std::make_unique<HarmonicSlicer>(); auto& op=*view.slicer;op.setSettings(input.Settings);op.setInputMesh(input.Block,solverFaceTags(input.FaceTags),input.FaceWidthIds);op.setSlotAnchor(input.StartPoint);
        if(!op.computeBasicStructure()||!op.computeHarmonicField())throw std::runtime_error(op.getStatus());
        const auto& tet=op.getTetVolume();auto field=op.getHarmonicField();
        Line nodes;for(const auto& v:tet.Vertices)nodes.emplace_back(v.Position.x,v.Position.y,v.Position.z);
        std::vector<std::vector<double>> knots;
        double speed=0;
        for(const auto& column:columns) {
            std::vector<double> values;
            for(const auto& p:column){
                auto v=closestVertex(nodes,p);
                if((nodes[v]-p).norm()>0.01)throw std::runtime_error("Harmonic rail outside source mesh");
                values.push_back(field.at(v));
            }
            values.front()=0;values.back()=1;
            for(size_t j=1;j<values.size();++j) {
                double step=values[j]-values[j-1];
                if(step<=0)throw std::runtime_error("Nonmonotone harmonic wall rail");
                speed=std::max(speed,(column[j]-column[j-1]).norm()/step);
            }
            knots.push_back(std::move(values));
        }
        int count=int(std::ceil(speed/input.Settings.LayerSpacing));
        for(int k=0;k<=count;++k){
            Line row;for(size_t i=0;i<columns.size();++i)row.push_back(interpolate(columns[i],knots[i],double(k)/count));
            rings.push_back(std::move(row));
        }
    } else {
        view.topoSlicer=std::make_unique<TopologySlicer>(); auto& op=*view.topoSlicer;op.setSettings(input.Settings);op.setInputMesh(input.Block,solverFaceTags(input.FaceTags),input.FaceWidthIds);op.setSlotAnchor(input.StartPoint);
        if(!op.computeBasicStructure()||!op.computeSlice())throw std::runtime_error(op.getStatus());
        auto& boundaries=op.getIsoMeshBoundary();
        if(boundaries.size()<2)throw std::runtime_error("Missing topology sections");
        const Line first=graphPoints(boundaries.front());std::vector<size_t> order;
        for(const auto& column:columns){auto i=closestVertex(first,column.front());if((first[i]-column.front()).norm()>.01)throw std::runtime_error("Topology rail mismatch");order.push_back(i);}
        for(auto& graph:boundaries){Line points=graphPoints(graph),row;for(auto i:order)row.push_back(points.at(i));rings.push_back(std::move(row));}
    }
    return rings;
}
struct Stroke {
    Line points;
    double width;
    std::string role;
    bool receiving=false;
    std::function<Point(const Point&,const std::string&)> advanceToNext;
    std::function<double(const Point&,const std::string&)> previousGap;
    std::function<Point(size_t,double)> station;
    int drawnLevel=0; // Chart guide: 1 farther insertion curve, 2 nearer.
    int wallSide=-1; // Authored rim edge for a single-side stroke.
    std::vector<double> sectionFractions; // Partial-course raw vertices in printing order.
    bool closeJunctionSlot=false;
};
using Course=std::vector<Stroke>;
using Job=std::vector<Course>;
Line inset(const Line& ring,double offset) {
    Point normal=Point::Zero();
    for(size_t i=0;i<ring.size();++i)normal+=(ring[i]-ring[0]).cross(ring[(i+1)%ring.size()]-ring[0]);
    normal.normalize();Line result;
    for(size_t i=0;i<ring.size();++i){
        Point a=normal.cross(ring[i]-ring[(i+ring.size()-1)%ring.size()]).normalized();
        Point b=normal.cross(ring[(i+1)%ring.size()]-ring[i]).normalized();
        result.push_back(ring[i]+offset*(a+b)/(1+a.dot(b)));
    }
    return result;
}
Line closedFrom(Line ring,size_t seam){
    std::rotate(ring.begin(),ring.begin()+seam,ring.end());ring.push_back(ring.front());return ring;
}
double rimParameter(const Line& ring,const Point& point){
    double best=std::numeric_limits<double>::infinity(),parameter=0;
    for(size_t i=0;i<ring.size();++i){
        Point edge=ring[(i+1)%ring.size()]-ring[i];
        if(edge.squaredNorm()==0)continue;
        double fraction=std::clamp((point-ring[i]).dot(edge)/edge.squaredNorm(),0.,1.);
        double error=(point-ring[i]-fraction*edge).squaredNorm();
        if(error<best){best=error;parameter=i+fraction;}
    }
    return parameter;
}
#include "ReceivingBrace.h"
Job buildCourses(const Rings& rings,const nlohmann::json& geometry,double wall,double rib,double overlap,const Point& anchor) {
    Job job;size_t seam=closestVertex(rings.front(),anchor);
    for(size_t k=0;k<rings.size();++k){
        double t=double(k)/(rings.size()-1);const auto& rim=rings[k];Course course;
        course.push_back({closedFrom(inset(rim,1.5*wall-overlap),seam),wall,"inner"});
        for(size_t i=0;i<geometry["lower"].size();++i){
            Line a=readLine(geometry["lower"][i]),b=readLine(geometry["upper"][i]);auto u=arc(a),v=arc(b);
            std::vector<double> knots=u;knots.insert(knots.end(),v.begin(),v.end());std::sort(knots.begin(),knots.end());
            knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
            Line brace;for(auto s:knots)brace.push_back(blend(interpolate(a,u,s),interpolate(b,v,s),t));
            // Transport the endpoints on the wall, preserving both authored cap graphs.
            for(int end=0;end<2;++end){
                double first=rimParameter(rings.front(),end?a.back():a.front());
                double last=rimParameter(rings.back(),end?b.back():b.front());
                double n=double(rim.size()),delta=std::remainder(last-first,n);
                double idx=std::fmod(first+t*delta+n,n);int j=int(idx);
                Point target=blend(rim[j],rim[(j+1)%rim.size()],idx-j);
                Point shift=target-(end?brace.back():brace.front());
                for(size_t h=0;h<knots.size();++h)brace[h]+=shift*(end?knots[h]:1-knots[h]);
            }
            const auto ids=geometry.value("receivingBraceIndices",std::vector<size_t>{});
            course.push_back({brace,rib,"brace",std::find(ids.begin(),ids.end(),i)!=ids.end()});
        }
        course.push_back({closedFrom(rim,seam),wall,"outer"});job.push_back(std::move(course));
    }
    return job;
}
// Balance the largest local overshoot and undershoot. Heights on one course
// share a section parameter, even when the rails advance at different rates.
double balancedAdvance(const Course& before,const Course& after) {
    double smallest=std::numeric_limits<double>::infinity(),largest=0;
    for(size_t i=0;i<after.size();++i){
        const Line& low=before.at(i).points;
        const Line& high=after[i].points;
        for(size_t j=1;j<high.size();++j){
            Point prior=low[j]-low[j-1],segment=high[j]-high[j-1];
            if(segment.squaredNorm()<1e-16 || prior.squaredNorm()<1e-16)continue;
            for(double u:{0.,.5,1.}){
                Point delta=high[j-1]+u*segment-low[j-1];
                double v=std::clamp(delta.dot(prior)/prior.squaredNorm(),0.,1.);
                double step=(delta-v*prior).norm();
                smallest=std::min(smallest,step);largest=std::max(largest,step);
            }
        }
    }
    if(!std::isfinite(smallest))throw std::runtime_error("Empty section while measuring layer spacing");
    return .5*(smallest+largest);
}
// Measure wall pitch in proportion to the length visible on the print mesh.
double wallPitch(const Course& low,const Course& high) {
    std::vector<std::pair<double,double>> spans;
    double total=0;
    for(size_t i=0;i<high.size();++i){
        for(size_t j=1;j<high[i].points.size();++j){
            Point edge=low[i].points[j]-low[i].points[j-1];
            double length=edge.norm();
            if(length<1e-8)continue;
            Point delta=(high[i].points[j]+high[i].points[j-1])*.5-low[i].points[j-1];
            double f=std::clamp(delta.dot(edge)/edge.squaredNorm(),0.,1.);
            spans.push_back({(delta-f*edge).norm(),length});total+=length;
        }
    }
    if(spans.empty())throw std::runtime_error("Cannot measure wall pitch");
    std::sort(spans.begin(),spans.end());
    double length=0;
    for(auto [pitch,weight]:spans){length+=weight;if(length>=.5*total)return pitch;}
    return spans.back().first;
}
Course appendExtension(Job& job,const nlohmann::json& upper,double wall,double rib,double spacing,int uniformCount=0,double firstScale=1.) {
    Line p=readLine(upper["points"]);struct Span{int a,b,A,B;bool supported;};std::vector<Span> spans;
    for(const auto& face:upper["faces"]){
        auto ids=face.get<std::vector<int>>();int i=0;
        auto base=[&](int j){return upper["distance"][ids[j%4]].get<double>()<.01;};
        while(i<4&&!(base(i)&&base(i+1)&&!base(i+2)&&!base(i+3)))++i;
        if(i==4)throw std::runtime_error("Invalid extension contact");
        Span s{ids[i%4],ids[(i+1)%4],ids[(i+3)%4],ids[(i+2)%4],false};
        for(const auto& raw:upper["braces"]){Line curve=readLine(raw);for(size_t j=1;j<curve.size();++j){
            Point a=curve[j-1],d=curve[j]-a;
            auto dist=[&](int v){return (p[v]-a-d*std::clamp((p[v]-a).dot(d)/d.squaredNorm(),0.,1.)).norm();};
            if(dist(s.a)<.01&&dist(s.b)<.01)s.supported=true;
        }}
        spans.push_back(s);
    }
    for(size_t i=1;i<spans.size();++i){
        auto it=std::find_if(spans.begin()+i,spans.end(),[&](const Span& s){return s.a==spans[i-1].b;});
        if(it==spans.end())throw std::runtime_error("Open extension loop");std::iter_swap(spans.begin()+i,it);
    }
    Course contactCourse,freeCourse;
    for(const auto& s:spans){
        Stroke base{{p[s.a],p[s.b]},s.supported?rib:wall,s.supported?"extension_brace_width":"extension_wall_width"};
        contactCourse.push_back(base);
        base.points={p[s.A],p[s.B]};freeCourse.push_back(std::move(base));
    }
    double depth=wallPitch(contactCourse,freeCourse);
    double entry=wallPitch({job.at(job.size()-2).back()},{job.back().back()});
    if(!(depth>0 && entry>0))throw std::runtime_error("Zero wall pitch at extension contact");
    // The first course matches the cap. The next blends toward the regular
    // pitch. Distribute the remainder evenly so the free rim is exact.
    int levels=std::max(1,int(std::round((depth-1.5*entry)/spacing+1.5)));
    if(uniformCount)levels=uniformCount;
    double regular=levels>=3?(depth-1.5*entry)/(levels-1.5):depth/levels;
    if(upper.contains("extensionBraceTop")){
        contactCourse.push_back({readLine(upper.at("extensionBraceBottom")),rib,"extension_internal"});
        freeCourse.push_back({readLine(upper.at("extensionBraceTop")),rib,"extension_internal"});
    }
    double distance=0;
    for(int k=1;k<=levels;++k){
        Course course=freeCourse;
        distance+=levels<3?regular:k==1?entry:k==2?.5*(entry+regular):regular;
        double t=k==levels?1.:uniformCount?(firstScale+(k-1.)*(levels-firstScale)/(levels-1.))/levels:distance/depth;
        for(size_t i=0;i<course.size();++i)for(size_t j=0;j<2;++j)
            course[i].points[j]=blend(contactCourse[i].points[j],freeCourse[i].points[j],t);
        job.push_back(std::move(course));
    }
    return contactCourse;
}
// The solver sections describe the shape. Select print sections by physical
// advance along that shape, keeping the exact floor and cap.
void spaceMainCourses(Job& job,double spacing) {
    if(!(spacing>0) || !std::isfinite(spacing))throw std::runtime_error("Invalid layer spacing");
    std::vector<double> distance{0};
    for(size_t k=1;k<job.size();++k)
        distance.push_back(distance.back()+balancedAdvance(job[k-1],job[k]));
    if(!(distance.back()>0))throw std::runtime_error("Main block has no layer advance");
    int levels=std::max(1,int(std::round(distance.back()/spacing)));
    Job result{job.front()};
    for(int k=1;k<levels;++k){
        double target=distance.back()*k/levels;
        size_t hi=std::upper_bound(distance.begin(),distance.end(),target)-distance.begin();
        double f=(target-distance[hi-1])/(distance[hi]-distance[hi-1]);
        Course course=job[hi];
        for(size_t i=0;i<course.size();++i)
            for(size_t j=0;j<course[i].points.size();++j)
                course[i].points[j]=blend(job[hi-1][i].points[j],course[i].points[j],f);
        result.push_back(std::move(course));
    }
    result.push_back(job.back());
    job.swap(result);
}
#include "ContinuousCourse.h"
struct Target {Point p,axis;double height,width;std::string role;bool supportsTop=false;int outgoingFaceTag=0;bool faceTagFeature=false;double sectionFraction=1.;int outgoingInnerOwner=0;bool innerFeature=false;int wallSide=-1,wallTag=-1;bool pairedHeight=false;};
// The tag applies from this position through to the next run start. A run
// may start between print targets on the original, unsplit machine edge.
struct FaceTagRun {size_t edge;double fraction;int tag;};
struct UpperFieldBrace {int id; Line axis; double trim;};
struct Move {std::vector<Target> targets;std::string role;int layer;std::string trimReview,localReview;std::vector<size_t> unsupported;bool axialProfile=false;int seamArm=-1;bool matchedHeight=false;int terminalBrace=0;std::array<int,4> terminalRanges{-1,-1,-1,-1};double supportAlignment=0.;int braceReachLevel=0;std::vector<FaceTagRun> faceRuns;std::vector<UpperFieldBrace> upperFieldBraces;Line upperFieldRim;Line lowerReference,upperReference;};
// Fraction of the previous prescribed course at this station of the full
// receiver. The two traces share receiver coordinates prior to interpolation.
inline double priorCourseFraction(const Move& trace,const Point& point,const PathBounds* index=nullptr){
    double best=std::numeric_limits<double>::infinity(),fraction=0.;
    auto check=[&](size_t i){
        const size_t j=i+1;
        const auto& a=trace.targets[j-1];const auto& b=trace.targets[j];
        Point d=b.p-a.p,v=point-a.p;
        const double u=std::clamp(v.dot(d)/std::max(1.e-18,d.squaredNorm()),0.,1.);
        const double error=(v-u*d).squaredNorm();
        if(error<best && error<=.25*b.width*b.width){
            fraction=std::lerp(a.sectionFraction,b.sectionFraction,u);best=error;
        }
    };
    if(index && !trace.targets.empty())index->scan(trace.targets.size()-1,point,best,check);
    else for(size_t j=1;j<trace.targets.size();++j)check(j-1);
    return fraction;
}
// Carry the sample's offset from its untrimmed guide to the homologous
// segment of the preceding section. Seam walking and trim staggering change
// the deposited interval, but do not change the layer-to-layer separation.
Point layerAdvance(const Point& p,const Course& now,const Course& prior,const std::string& role,bool lower){
    if (!now.empty() && now.front().advanceToNext)
        return -now.front().advanceToNext(p,role);
    double best=std::numeric_limits<double>::infinity();
    Point advance=Point::Zero();
    for(size_t i=0;i<now.size();++i){
        const Stroke& guide=now[i];
        if(lower){
            const auto& owner=role=="wall_return"?std::string("outer"):role;
            if(guide.role!=owner)continue;
        }else if(role!="wall_return" && !role.starts_with(guide.role))continue;
        const Line& current=guide.points;
        const Line& previous=prior.at(i).points;
        for(size_t j=1;j<current.size();++j){
            Point segment=current[j]-current[j-1];
            if(segment.squaredNorm()<1e-12)continue;
            double u=std::clamp((p-current[j-1]).dot(segment)/segment.squaredNorm(),0.,1.);
            Point onGuide=blend(current[j-1],current[j],u);
            double distance=(onGuide-p).squaredNorm();
            if(distance>=best)continue;
            Point below=previous[j]-previous[j-1];
            double v=below.squaredNorm()<1e-12?u:std::clamp((onGuide-previous[j-1]).dot(below)/below.squaredNorm(),0.,1.);
            advance=onGuide-blend(previous[j-1],previous[j],v);
            best=distance;
        }
    }
    if(!std::isfinite(best))throw std::runtime_error("Missing layer guide for "+role);
    return advance;
}
#include "BraceTrimReview.h"
std::vector<Move> sampleJob(const Job& job,const Job& guides,const Course& contact,size_t firstUpper,double outerStep,double innerStep) {
    std::vector<Move> moves;
    for(size_t k=1;k<job.size();++k){
        Move move{{},k<firstUpper?"lower":"extension",int(k-1)};
        for(size_t s=0;s<job[k].size();++s){
            const Stroke& line=job[k][s];if(s && (line.points.front()-move.targets.back().p).norm()>.001)throw std::runtime_error("Disconnected course");
            const Course& previous=k==firstUpper?contact:guides[k-1];
            for(size_t j=1;j<line.points.size();++j){
                auto a=line.points[j-1],b=line.points[j];double length=(b-a).norm();
                if(length<1e-5)continue;
                int n=int(std::ceil(length/(line.role=="inner"||line.role=="brace"||line.role=="brace_inner"?innerStep:outerStep)));
                for(int i=move.targets.empty()?0:1;i<=n;++i){
                    Point p=blend(a,b,double(i)/n);
                    Point delta=layerAdvance(p,guides[k],previous,line.role,k<firstUpper);double h=delta.norm();
                    if(!p.allFinite()||!std::isfinite(h)||h<1e-6||!(line.width>0))throw std::runtime_error("Invalid TCP at layer "+std::to_string(k));
                    move.targets.push_back({p,delta/h,h,line.width,line.role});
                }
            }
            if(move.targets.size()<2)throw std::runtime_error("Empty deposition path");
        }
        moves.push_back(std::move(move));
    }
    return moves;
}
template<typename Range,typename Write>
void writeArray(std::ostream& out,const Range& values,Write write){
    out<<"[";bool first=true;for(const auto& v:values){if(!first)out<<", ";write(v);first=false;}out<<"]";
}
void makeBeads(const std::vector<Move>& moves,zObjMesh& mesh) {
    PrintPathArray paths(moves.back().layer+1);
    for(const auto& move:moves) {
        PrintPath path;zPointArray vertices;zIntArray edges;
        bool closed=(move.targets.front().p-move.targets.back().p).norm()<1e-5;
        for(size_t i=0;i<move.targets.size()-(closed?1:0);++i) {
            const auto& t=move.targets[i];vertices.emplace_back(t.p.x(),t.p.y(),t.p.z());
            path.normals.emplace_back(t.axis.x(),t.axis.y(),t.axis.z());
            path.widths.push_back(t.width);path.heights.push_back(t.height);
            if(i){edges.push_back(int(i)-1);edges.push_back(int(i));}
        }
        if(closed){edges.push_back(int(vertices.size()-1));edges.push_back(0);}
        zFnGraph(path.graph).create(vertices,edges);paths.at(move.layer).push_back(std::move(path));
    }
    std::string error;
    if(!zTsUtils::buildPrintMesh(paths,mesh,&error))throw std::runtime_error("Bead mesh: "+error);
    // The general loft projects the normal perpendicular to the path chord.
    // A height fitted along a TCP ray must reach its foot on that same ray.
    // Retain both top corners, footprint width and all commanded tool frames.
    if(std::any_of(moves.begin(),moves.end(),[](const Move& m){return m.axialProfile;})){
        zFnMesh fn(mesh);zPointArray v;fn.getVertexPositions(v);size_t j=0;
        for(const auto& m:moves){size_t n=m.targets.size()-((m.targets.front().p-m.targets.back().p).norm()<1e-5);
            for(size_t k=0;k<n;++k,j+=4){if(!m.axialProfile)continue;
                const auto& t=m.targets[k];if(j+3>=v.size())throw std::runtime_error("Unexpected bead profile layout");
                Point a(v[j].x,v[j].y,v[j].z),b(v[j+3].x,v[j+3].y,v[j+3].z);
                if(((a+b)*.5-t.p).norm()>.005)throw std::runtime_error("Unexpected bead target order");
                Point depth=t.axis*t.height;a-=depth;b-=depth;
                v[j+1]=zPoint(a.x(),a.y(),a.z());v[j+2]=zPoint(b.x(),b.y(),b.z());
            }
        }
        if(j!=v.size())throw std::runtime_error("Unexpected bead vertex count");
        fn.setVertexPositions(v);fn.computeMeshNormals();
    }
}
#include "PairedBraceCourses.h"
#include "DomainSchedule.h"
#include "DomainSpacing.h"
#include "DomainRegistration.h"
void saveJob(const std::filesystem::path& file,const std::vector<Move>& moves,zObjMesh& mesh,const Eigen::Affine3d* source=nullptr) {
    std::filesystem::path temp=file;temp+=".tmp";std::ofstream out(temp);out.exceptions(std::ios::badbit|std::ios::failbit);out<<std::setprecision(10);
    out<<"#usda 1.0\n(\n metersPerUnit = 0.001\n upAxis = \""<<(source?"Y":"Z")<<"\"\n)\ndef BasisCurves \"TDP_printpath\"\n{\n uniform token type = \"linear\"\n uniform token wrap = \"nonperiodic\"\n int[] curveVertexCounts = ";
    writeArray(out,moves,[&](auto& m){out<<m.targets.size();});
    out<<"\n custom int[] layerIndex = ";writeArray(out,moves,[&](auto& m){out<<m.layer;});
    out<<"\n custom string[] pathRole = ";writeArray(out,moves,[&](auto& m){out<<'"'<<m.role<<'"';});
    if(!moves.empty()&&!moves.front().trimReview.empty()){
        out<<"\n custom string[] braceTrimReview = ";writeArray(out,moves,[&](const Move& m){out<<std::quoted(m.trimReview);});
    }
    if(std::any_of(moves.begin(),moves.end(),[](const Move& m){return !m.localReview.empty();})){
        out<<"\n custom string[] localCourseReview = ";writeArray(out,moves,[&](const Move& m){out<<std::quoted(m.localReview);});
    }
    std::vector<Target> all;for(const auto& m:moves)all.insert(all.end(),m.targets.begin(),m.targets.end());
    out<<"\n custom string[] targetRole = ";writeArray(out,all,[&](auto& t){out<<'"'<<t.role<<'"';});
    auto xyz=[&](const Point& p){out<<'('<<p.x()<<", "<<p.y()<<", "<<p.z()<<')';};
    out<<"\n point3f[] points = ";writeArray(out,all,[&](auto& t){xyz(source?(*source)*t.p:t.p);});
    out<<"\n normal3f[] printNormals = ";writeArray(out,all,[&](auto& t){xyz(source?source->linear()*t.axis:t.axis);});
    out<<"\n float[] printHeight = ";writeArray(out,all,[&](auto& t){out<<t.height;});
    out<<"\n custom float[] printWidths = ";writeArray(out,all,[&](auto& t){out<<t.width;});
    out<<"\n float[] widths = ";writeArray(out,all,[&](auto& t){out<<t.width;});out<<" (\n interpolation = \"vertex\"\n )\n}\n";zPointArray vertices;zIntArray ids,counts;zFnMesh fn(mesh);fn.getVertexPositions(vertices);fn.getPolygonData(ids,counts);
    out<<"def Mesh \"TDP_printmesh\"\n{\n uniform token subdivisionScheme = \"none\"\n int[] faceVertexCounts = ";writeArray(out,counts,[&](int n){out<<n;});
    out<<"\n int[] faceVertexIndices = ";writeArray(out,ids,[&](int n){out<<n;});
    out<<"\n point3f[] points = ";writeArray(out,vertices,[&](const zPoint& p){Point v(p.x,p.y,p.z);xyz(source?(*source)*v:v);});out<<"\n}\n";
    out.close();

    if(!MoveFileExW(temp.c_str(),file.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))throw std::runtime_error("Could not publish job USD");
}
