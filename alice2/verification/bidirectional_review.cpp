#include <zspace/slicing.h>
#include <zspace/zBidirectionalExperiment.h>
#include <zspace/zSlicingSettings.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <omp.h>
#include "bidirectional_ray_review.h"
using namespace zSpace;using J=nlohmann::json;using Clock=std::chrono::steady_clock;
J points(const zPointArray& values){J a=J::array();for(const auto&p:values)a.push_back({p.x,p.y,p.z});return a;}
J meshes(const zObjMeshArray& values){J a=J::array();for(const auto&m:values){zPointArray p;zIntArray v,c;zFnMesh fn(const_cast<zObjMesh&>(m));fn.getVertexPositions(p);fn.getPolygonData(v,c);a.push_back({{"positions",points(p)},{"connects",v},{"counts",c}});}return a;}
J paths(const PrintPathArray& values){J out=J::array();for(const auto& layer:values){J a=J::array();for(const auto&p:layer){zPointArray v;zIntArray e;zFnGraph fn(const_cast<zObjGraph&>(p.graph));fn.getVertexPositions(v);fn.getEdgeData(e);
  J pieces=J::array();for(const auto& piece:p.faceTagSegments)pieces.push_back({{"tag",piece.tag},{"vertices",piece.vertices}});
  a.push_back({{"positions",points(v)},{"edges",e},{"normals",points(p.normals)},{"widths",p.widths},{"heights",p.heights},{"trackIds",p.trackIds},{"tags",p.faceTags},{"edgeTags",p.edgeFaceTags},{"features",p.featureFlags},{"pieces",pieces}});}out.push_back(a);}return out;}
double quantile(std::vector<double> v,double q){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[size_t(q*(v.size()-1))];}
J invariants(const PrintPathArray& layers){J budgets=J::array(),pairs=J::array();std::vector<double> heights,turns;size_t targets=0,components=0,junctions=0;
  for(const auto& layer:layers){std::map<int,int> counts;J pp=J::array();components+=layer.size();for(const auto&p:layer){zPointArray v;zIntArray e;zFnGraph fn(const_cast<zObjGraph&>(p.graph));fn.getVertexPositions(v);fn.getEdgeData(e);targets+=v.size();heights.insert(heights.end(),p.heights.begin(),p.heights.end());
    std::vector<std::vector<std::pair<int,int>>> adjacent(v.size());for(size_t i=0;i<e.size();i+=2){const int tag=p.edgeFaceTags.empty()?0:p.edgeFaceTags[i/2];adjacent[e[i]].push_back({e[i+1],tag});adjacent[e[i+1]].push_back({e[i],tag});}
    for(const auto& piece:p.faceTagSegments)counts[piece.tag]+=int(piece.vertices.size());
    for(int i=0;i<int(v.size());++i){if(i<int(p.featureFlags.size())&&p.featureFlags[i]){std::set<int> tag;for(const auto&q:adjacent[i])if(q.second)tag.insert(q.second);pp.push_back(tag);++junctions;}
      if(adjacent[i].size()!=2||adjacent[i][0].second==0||adjacent[i][0].second!=adjacent[i][1].second)continue;
      bool feature=i<int(p.featureFlags.size())&&p.featureFlags[i];for(const auto&q:adjacent[i])feature|=q.first<int(p.featureFlags.size())&&p.featureFlags[q.first];if(feature)continue;
      const Eigen::Vector3d a=zTsUtils::toEigenVec(v[i])-zTsUtils::toEigenVec(v[adjacent[i][0].first]),b=zTsUtils::toEigenVec(v[adjacent[i][1].first])-zTsUtils::toEigenVec(v[i]);
      if(a.norm()>0&&b.norm()>0)turns.push_back(std::acos(std::clamp(a.normalized().dot(b.normalized()),-1.0,1.0))*180/3.141592653589793);}}
    budgets.push_back(counts);pairs.push_back(pp);}
  bool fixed=true;for(size_t i=1;i<budgets.size();++i)fixed&=budgets[i]==budgets[0];
  return {{"tcpLayers",layers.size()},{"components",components},{"targets",targets},{"junctions",junctions},{"outerBudgets",budgets},{"outerBudgetsEqual",fixed},{"junctionPairs",pairs},
    {"heightMinimum",quantile(heights,0)},{"heightMaximum",quantile(heights,1)},{"outerTurnP99",quantile(turns,.99)},{"outerTurnMaximum",quantile(turns,1)}};
}
struct Input{zTsIO::SlicerUSDInput usd;SlicerSettings settings;PrintSynSetting print;J json;};
J heightBounds(const J& rays,const SlicerSettings& settings){
  J layers=J::array();int outside=0,outsideTolerance=0;double worst=0;
  for(size_t l=0;l<rays.at("values").size();++l){int exact=0,tolerated=0,component=-1,target=-1;double layerWorst=0;
    const auto& groups=rays.at("values")[l];for(size_t c=0;c<groups.size();++c)for(size_t i=0;i<groups[c].size();++i){if(groups[c][i].is_null())continue;
      const double h=groups[c][i],v=std::max({0.0,settings.HPrintHeight.Minimum-h,h-settings.HPrintHeight.Maximum});
      exact+=v>0;tolerated+=v>settings.HPrintHeight.Tolerance;
      if(v>layerWorst){layerWorst=v;component=int(c);target=int(i);}}
    outside+=exact;outsideTolerance+=tolerated;worst=std::max(worst,layerWorst);
    layers.push_back({{"layer",l},{"outsideExact",exact},{"outsideTolerance",tolerated},{"worstViolation",layerWorst},{"worstComponent",component},{"worstTarget",target}});
  }
  return {{"minimum",settings.HPrintHeight.Minimum},{"maximum",settings.HPrintHeight.Maximum},{"tolerance",settings.HPrintHeight.Tolerance},
    {"outsideExact",outside},{"outsideTolerance",outsideTolerance},{"worstViolation",worst},{"layers",layers}};
}
double distanceToPaths(const zPoint& q,const std::vector<PrintPath>& paths){
  const Eigen::Vector3d x=zTsUtils::toEigenVec(q);double best=INFINITY;
  for(const auto& path:paths){zPointArray p;zIntArray e;zFnGraph fn(const_cast<zObjGraph&>(path.graph));fn.getVertexPositions(p);fn.getEdgeData(e);
    for(size_t i=0;i<e.size();i+=2){const Eigen::Vector3d a=zTsUtils::toEigenVec(p[e[i]]),d=zTsUtils::toEigenVec(p[e[i+1]])-a;
      const double t=d.squaredNorm()>0?std::clamp((x-a).dot(d)/d.squaredNorm(),0.0,1.0):0;best=std::min(best,(x-a-t*d).norm());}}
  return best;
}
J braceCoverage(HarmonicSlicer& volume,const PrintPathArray& paths,const SlicerSettings& settings){
  const auto& sources=volume.getFaceTagSources();J missing=J::array();int braces=0,samples=0,missingSamples=0;double maxDistance=0,maxNormalized=0;
  for(size_t l=0;l<paths.size();++l)for(size_t b=0;b<sources[l+1].bracing.size();++b){const auto& rib=sources[l+1].bracing[b];++braces;
    zPointArray p;zFnGraph(const_cast<zObjGraph&>(rib.graph)).getVertexPositions(p);std::vector<zTsUtils::GraphPolyline> curves;
    if(!zTsUtils::graphPolylines(rib.graph,curves)||curves.size()!=1){missing.push_back({{"layer",l},{"brace",b},{"error","invalid mapped source"}});continue;}
    zPointArray chain;for(int i:curves[0].Vertices)chain.push_back(p[i]);if(curves[0].Closed)chain.push_back(chain.front());
    std::vector<double> lengths(chain.size(),0);for(size_t i=1;i<chain.size();++i)lengths[i]=lengths[i-1]+std::sqrt(zTsUtils::vecDistSq(chain[i],chain[i-1]));
    const double total=lengths.back(),threshold=1.25*rib.width+2*settings.FieldCellSize;
    const double halfGap=.75*rib.width+2*settings.FieldCellSize,center=rib.trim*total;
    const int steps=std::max(16,int(std::ceil(total/std::max(double(settings.FieldCellSize),.25*double(rib.width)))));int misses=0,sideSamples[2]{0,0};double worst=0;
    for(int j=1;j<steps;++j){const double arc=total*j/steps;if(rib.trim>=0&&std::abs(arc-center)<=halfGap)continue;
      const size_t k=std::min(size_t(std::upper_bound(lengths.begin(),lengths.end(),arc)-lengths.begin()),chain.size()-1);
      const double t=(arc-lengths[k-1])/(lengths[k]-lengths[k-1]);const auto q=chain[k-1]+(chain[k]-chain[k-1])*t;
      const double distance=distanceToPaths(q,paths[l]);++samples;++sideSamples[arc<center?0:1];worst=std::max(worst,distance);
      maxDistance=std::max(maxDistance,distance);maxNormalized=std::max(maxNormalized,distance/threshold);if(distance>threshold){++misses;++missingSamples;}}
    if(misses)missing.push_back({{"layer",l},{"brace",b},{"missingSamples",misses},{"worstDistance",worst},{"allowedDistance",threshold},{"sideSamples",{sideSamples[0],sideSamples[1]}}});
  }
  return {{"prescribedBraces",braces},{"samples",samples},{"missingSamples",missingSamples},{"maximumDistance",maxDistance},
    {"maximumDistanceOverTolerance",maxNormalized},{"missing",missing},{"method","Mapped 2D brace centerline samples on retained sides; excludes authored 1.5-width trim slot plus two grid cells; distance to final fabricated 2D paths"}};
}
Input loadInput(const char* filename){Input in;std::string error;if(!zTsIO::readSlicerInputUSD(filename,in.usd,&error))throw std::runtime_error(error);
  in.settings=alice2::slicing::defaultSlicerSettings();in.print=alice2::slicing::defaultPrintSynSettings();in.json=J::parse(in.usd.SettingsJSON);std::vector<std::string> unknown;
  alice2::slicing::applySlicerJson(in.json.at("slicer"),in.settings,unknown);alice2::slicing::applyPrintSynJson(in.json.at("printSyn"),in.print,unknown);if(!unknown.empty())throw std::runtime_error("Unknown USD settings");
  if(!in.usd.PrintHeightDomain.empty()){in.settings.HPrintHeight.Enabled=true;in.settings.HPrintHeight.Minimum=in.usd.PrintHeightDomain[0];in.settings.HPrintHeight.Maximum=in.usd.PrintHeightDomain[1];}
  in.settings.BracingCurveWidths=in.usd.BracingPrintWidths;if(!in.usd.BracingPrintWidths.empty())in.settings.BracingWidth=in.usd.BracingPrintWidths.front();return in;
}

J jointReport(const zTsBidirectional::Report& r){return {{"valid",r.Valid},{"converged",r.Converged},{"uniform",r.Uniform},{"timeLimitReached",r.TimeLimitReached},{"outerIterations",r.OuterIterations},{"acceptedIterations",r.AcceptedIterations},{"lineSearchTrials",r.LineSearchTrials},{"degreesOfFreedom",r.DegreesOfFreedom},{"factorizations",r.Factorizations},{"contacts",r.Contacts},{"crossLayerBlocks",r.CrossLayerBlocks},{"initialMinimum",r.InitialMinimum},{"initialMaximum",r.InitialMaximum},{"minimum",r.Minimum},{"maximum",r.Maximum},{"initialRms",r.InitialRms},{"rms",r.Rms},{"initialMaxDeviation",r.InitialMaximumDeviation},{"maxDeviation",r.MaximumDeviation},{"violations",r.Violations},{"unsupportedContacts",r.UnsupportedContacts},{"maxDisplacement",r.MaxDisplacement},{"maxBoundaryError",r.MaxBoundaryError},{"milliseconds",r.Milliseconds},{"linearizationMs",r.LinearizationMilliseconds},{"solveMs",r.SolveMilliseconds},{"validationMs",r.ValidationMilliseconds},{"status",r.Status}};}
J run(Input& in,bool optimize,int repeat,const std::string& filename,double budget,bool jointSolve=true){
  J result;alice2::slicing::BidirectionalExperiment session;session.SeedOnly=!optimize;session.ExperimentSettings.TimeLimitMs=budget;session.ExperimentSettings.JointSolve=jointSolve;
  session.setInputMesh(in.usd.Block,in.usd.FaceTags,in.usd.FaceWidthIds);session.setSlotAnchor(in.usd.StartPoint);
  zObjGraph ribs;zTsUtils::combineGraphObjects(in.usd.BracingCurves,ribs);if(zFnGraph(ribs).numEdges())session.setBracingGraph(ribs);
  zObjGraph topRibs;zTsUtils::combineGraphObjects(in.usd.TopBracingCurves,topRibs);
  if(zFnGraph(topRibs).numEdges())session.setTopBracingGraph(topRibs);
  auto settings=in.settings;settings.HPrintHeight.OptimizeSurfaces=false;session.getSettings()=settings;
  result["metersPerUnit"]=in.usd.MetersPerUnit;result["inputSourceMesh"]=meshes(zObjMeshArray{in.usd.Block})[0];result["method"]=optimize?(jointSolve?"joint_stack_prototype":"matched_temporal_block_ablation"):"harmonic_schedule_complete_components";result["repeat"]=repeat;result["threads"]=omp_get_max_threads();result["inputSettings"]=in.json;
  result["heightContract"]="Exact current-geometry TCP normal ray to previous full section";
  zTsUtils::clearSlicingTimings();zTsUtils::setSlicingTimingsEnabled(true);const auto start=Clock::now();
  try{const auto stage=[&](const char* name,auto action){const auto t=Clock::now();std::cout<<"[joint review] "<<name<<" begin"<<std::endl;const bool ok=action();
      result["stages"][name]={{"ok",ok},{"ms",std::chrono::duration<double,std::milli>(Clock::now()-t).count()},{"status",session.getStatus()}};
      std::cout<<"[joint review] "<<name<<" ok="<<ok<<std::endl;if(!ok)throw std::runtime_error(std::string(name)+": "+session.getStatus());};
    stage("structure",[&]{return session.computeBasicStructure(true);});stage("layeringField",[&]{return session.computeLayeringField();});
    stage("designCoordinates",[&]{return session.computeVolumetricParameterization(true);});stage("sectionsAndCharts",[&]{return session.computeContours(true);});
    stage("sdfFields",[&]{return session.computeField(true);});stage("postprocessAndExperiment",[&]{return session.computePostProcess(in.print,true);});result["success"]=true;
  }catch(const std::exception&e){result["success"]=false;result["error"]=e.what();}
  result["pipelineMs"]=std::chrono::duration<double,std::milli>(Clock::now()-start).count();result["status"]=session.getStatus();
  result["jointReport"]=jointReport(session.ExperimentReport);result["optimizationAndRebuildMs"]=session.OptimizationAndRebuildMilliseconds;result["finalPathMs"]=session.FinalPathMilliseconds;
  const auto& e=session.ExperimentSettings;result["effective"]={{"fieldCellSize",settings.FieldCellSize},{"jointSolve",e.JointSolve},{"targetHeight",e.TargetHeight},{"minimum",e.Minimum},{"maximum",e.Maximum},{"tolerance",e.Tolerance},{"timeLimitMs",e.TimeLimitMs},{"iterations",e.Iterations},{"spatialResolution",e.SpatialResolution},{"layerControls",e.LayerControls},{"maxDisplacement",e.MaxDisplacement},{"maxStep",e.MaxStep},{"smoothness",e.Smoothness},{"damping",e.Damping}};
  for(const auto& r:zTsUtils::getSlicingTimings())result["methods"][r.name]={{"calls",r.calls},{"ms",r.totalMilliseconds},{"maxMs",r.maxMilliseconds}};
  zTsUtils::setSlicingTimingsEnabled(false);const auto diagnosticStart=Clock::now();
  result["sections"]=meshes(session.getIsoMeshes());result["charts"]=meshes(session.getIsoMeshes2D());result["paths2D"]=paths(session.getPrintPaths2D());result["paths3D"]=paths(session.getPrintPaths3D());result["invariants"]=invariants(session.getPrintPaths3D());
  result["previousRays"]=reviewPreviousRays(session.getPrintPaths3D(),session.getIsoMeshes());
  J sourceBraces=J::array();for(const auto& source:session.getFaceTagSources()){J layer=J::array();for(const auto& rib:source.bracing){zPointArray p;zIntArray edges;zFnGraph fn(const_cast<zObjGraph&>(rib.graph));fn.getVertexPositions(p);fn.getEdgeData(edges);layer.push_back({{"positions",points(p)},{"edges",edges},{"width",rib.width},{"trim",rib.trim}});}sourceBraces.push_back(layer);}result["bracing2D"]=sourceBraces;
  result["diagnosticMs"]=std::chrono::duration<double,std::milli>(Clock::now()-diagnosticStart).count();std::ofstream(filename+".json")<<result.dump();J compact=result;
  for(const char* key:{"sections","charts","paths2D","paths3D","inputSettings","inputSourceMesh","bracing2D"})compact.erase(key);compact["previousRays"].erase("values");
  std::ofstream(filename+"-summary.json")<<compact.dump(2);std::cout<<compact.dump(2)<<std::endl;return compact;
}
int main(int argc,char**argv){try{if(argc<4)throw std::runtime_error("input.usda output-prefix baseline|joint|lagged [runs] [correction-ms] [threads]");
  omp_set_dynamic(0);omp_set_nested(0);omp_set_num_threads(argc>6?std::stoi(argv[6]):20);
  const auto loadStart=Clock::now();auto input=loadInput(argv[1]);const double loadMs=std::chrono::duration<double,std::milli>(Clock::now()-loadStart).count();
  const std::string method=argv[3];if(method!="baseline"&&method!="joint"&&method!="lagged")throw std::runtime_error("Invalid method");
  const int runs=argc>4?std::stoi(argv[4]):1;const double budget=argc>5?std::stod(argv[5]):10000;J summary=J::array();
  for(int i=0;i<runs;++i)summary.push_back(run(input,method!="baseline",i,std::string(argv[2])+"-run"+std::to_string(i),budget,method!="lagged"));
  std::ofstream(std::string(argv[2])+"-runs.json")<<J({{"loadMs",loadMs},{"runs",summary}}).dump(2);return summary.back().at("success").get<bool>()?0:1;
}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}}



