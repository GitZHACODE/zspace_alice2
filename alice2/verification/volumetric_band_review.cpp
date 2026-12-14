// Reuse the established saved-geometry schema and independent ray oracle.
// The legacy entry point is retained only as an unused verification helper.
#define main bidirectional_review_legacy_main
#include "bidirectional_review.cpp"
#undef main
#include <zspace/zToolsets/fabrication/slicing/zSlicer/VolumetricBandSlicer.h>
#include <zspace/zToolsets/fabrication/slicing/zSlicer/FullMappingSlicer.h>
#include "cap_distance_seed.h"
#include "cap_graph_seed.h"

class ReviewBand : public VolumetricBandSlicer {
public:
  std::string SeedMode="harmonic";
  J SeedReport;
  bool computeLayeringField() override {
    return VolumetricBandSlicer::computeLayeringField();
  }
  bool initializeReviewSeed() {
    if(SeedMode=="harmonic")return true;
    std::string error;
    const bool seeded=SeedMode=="cap_graph"?alice2::slicing::applyCapGraphSeed(_Tet,SeedReport,error)
      :reviewSeed::applyCapDistanceSeed(_Tet,SeedReport,error);
    if(!seeded){_Status=error;return false;}
    updateFieldGradients();double minimumGradient=INFINITY;
    for(size_t t=0;t<_Tet.Volumes.size();++t)if(_Tet.Volumes[t].Valid)
      minimumGradient=(std::min)(minimumGradient,_Tet.VolumeFieldGradients[t].norm());
    SeedReport["minimumGradient"]=minimumGradient;
    if(!std::isfinite(minimumGradient)||minimumGradient<=1e-12){_Status="Cap seed has a zero/invalid field gradient";return false;}
    _Status="Verified cap-based nodal seed; actual TCP height compliance not yet measured";return true;
  }
  void requestSections(int count) { _RequestedSectionCount=count; }
  J fieldConsistency() const {
    double residual=0,edgeDistance=0;size_t samples=0;
    if(_IsoVertexFieldEdges.size()!=o_IsoMeshes.size()||_IsoValues.size()!=o_IsoMeshes.size())
      return {{"ok",false},{"error","Missing field/section provenance"}};
    for(size_t k=1;k+1<o_IsoMeshes.size();++k) {
      zPointArray p;zFnMesh(const_cast<zObjMesh&>(o_IsoMeshes[k])).getVertexPositions(p);
      if(p.size()!=_IsoVertexFieldEdges[k].size())return {{"ok",false},{"error","Field-edge count differs from section vertex count"}};
      for(size_t i=0;i<p.size();++i) {
        const auto [a,b]=_IsoVertexFieldEdges[k][i];
        const auto x=zTsUtils::toEigenVec(p[i]),start=zTsUtils::toEigenVec(_Tet.Vertices[a].Position);
        const Eigen::Vector3d edge=zTsUtils::toEigenVec(_Tet.Vertices[b].Position)-start;
        const double t=a==b?0:(x-start).dot(edge)/edge.squaredNorm();
        const double phi=(1-t)*_Tet.UVW[a].z+t*_Tet.UVW[b].z;
        residual=(std::max)(residual,std::abs(phi-_IsoValues[k]));
        edgeDistance=(std::max)(edgeDistance,(x-start-t*edge).norm());++samples;
      }
    }
    return {{"ok",samples>0&&residual<1e-5},{"samples",samples},{"maximumIsoFieldResidual",residual},{"maximumDistanceFromSourceEdge",edgeDistance}};
  }
};

J bandReport(const VolumetricBandReport& r) {
  return {{"converged",r.Converged},{"initialMinimum",r.InitialMinimum},{"initialMaximum",r.InitialMaximum},
    {"minimum",r.Minimum},{"maximum",r.Maximum},{"violations",r.ViolatingVertices},{"worstViolation",r.WorstViolation},
    {"acceptedIterations",r.AcceptedIterations},{"outerIterations",r.OuterIterations},{"lineSearchTrials",r.LineSearchTrials},
    {"factorizations",r.Factorizations},{"degreesOfFreedom",r.DegreesOfFreedom},{"activeRows",r.ActiveRows},
    {"schurSolves",r.SchurSolves},{"rejectedBatches",r.RejectedBatches},{"materialQueries",r.MaterialQueries},
    {"activeInequalities",r.ActiveInequalities},{"modelEvaluations",r.ModelEvaluations},
    {"maxDisplacement",r.MaxDisplacement},{"milliseconds",r.Milliseconds},{"linearizationMs",r.LinearizationMilliseconds},
    {"solveMs",r.SolveMilliseconds},{"trialMs",r.TrialMilliseconds},{"postprocessMs",r.PostProcessMilliseconds},
    {"status",r.Status},{"lastRejectedReason",r.LastRejectedReason},
    {"maxLayerDihedralDegrees",r.MaxLayerDihedral},{"maxLayerRmsCurvature",r.MaxLayerRmsCurvature},
    {"maxRelativeMapStretch",r.MaxRelativeMapStretch},{"invalidMappingElements",r.InvalidMappingElements},
    {"qualityRejectedTrials",r.QualityRejectedTrials},{"smoothingIterations",r.SmoothingIterations},{"qualitySatisfied",r.QualitySatisfied},{"qualityConflict",r.QualityConflict}};
}

J runBand(Input& in,const std::string& mode,int repeat,const std::string& prefix,double budget,int iterations,int feedback,int forcedSections,const std::string& seedMode,double smoothness,bool coverage) {
  std::unique_ptr<HarmonicSlicer> owned;
  VolumetricBandSlicer* band=nullptr;
  ReviewBand* reviewBand=nullptr;
  FullMappingSlicer* full=nullptr;
  if(mode=="full"){
    auto field=std::make_unique<FullMappingSlicer>();full=field.get();band=field.get();
    auto mapping=full->getMappingSettings();mapping.VerifyDerivatives=true;full->setMappingSettings(mapping);
    auto config=band->getBandSettings();config.TimeLimitMs=budget;config.Iterations=iterations;config.MaxFeedbackRebuilds=feedback;band->setBandSettings(config);owned=std::move(field);
  } else if(mode=="original-harmonic") {
    // Match the desktop Harmonic class, including its component policy.
    owned=std::make_unique<HarmonicSlicer>();
  } else if(mode=="harmonic") {
    auto seed=std::make_unique<alice2::slicing::BidirectionalExperiment>();
    seed->SeedOnly=true;owned=std::move(seed);
  } else {
    auto field=std::make_unique<ReviewBand>();band=reviewBand=field.get();
    reviewBand->SeedMode=seedMode;
    auto config=band->getBandSettings();config.Enabled=mode=="band"||mode=="smooth";config.SmoothMapping=mode=="smooth";config.TimeLimitMs=budget;config.Iterations=iterations;config.MaxFeedbackRebuilds=feedback;
    config.FieldSmoothnessLength=smoothness;config.TrainOnPrintedSurface=coverage;
    band->setBandSettings(config);owned=std::move(field);
  }
  auto& session=*owned;
  session.getSettings()=in.settings;
  session.getSettings().HPrintHeight.OptimizeSurfaces=false;
  if(forcedSections>0)session.getSettings().HPrintHeight.AllowLayerCountChange=false;
  session.setInputMesh(in.usd.Block,in.usd.FaceTags,in.usd.FaceWidthIds);session.setSlotAnchor(in.usd.StartPoint);
  zObjGraph ribs;zTsUtils::combineGraphObjects(in.usd.BracingCurves,ribs);
  if(zFnGraph(ribs).numEdges())session.setBracingGraph(ribs);
  zObjGraph topRibs;zTsUtils::combineGraphObjects(in.usd.TopBracingCurves,topRibs);
  if(zFnGraph(topRibs).numEdges())session.setTopBracingGraph(topRibs);
  J result={{"method",mode},{"repeat",repeat},{"threads",omp_get_max_threads()},
    {"metersPerUnit",in.usd.MetersPerUnit},{"inputSettings",in.json},
    {"inputSourceMesh",meshes(zObjMeshArray{in.usd.Block})[0]},
    {"heightContract","Exact current-geometry TCP normal ray to previous complete section"},
    {"effective",{{"minimum",in.settings.HPrintHeight.Minimum},{"maximum",in.settings.HPrintHeight.Maximum},
      {"tolerance",in.settings.HPrintHeight.Tolerance},{"fieldCellSize",in.settings.FieldCellSize},
      {"timeLimitMs",budget},{"iterations",iterations},{"profile","rectangle"},{"profileSides",4},
      {"legacySurfaceOptimizer",false},{"retainAllPrintComponents",mode!="original-harmonic"},{"bandEnabled",mode=="band"||mode=="smooth"},
      {"smoothMapping",mode=="smooth"},{"smoothMappingLimits",{{"maxLayerDihedralDegrees",35},{"maxLayerRmsCurvature",0.01},{"maxRelativeMapStretch",2}}},
      {"tetEdgeLengthScale",in.settings._HTetEdgeLengthScale},{"forcedSections",forcedSections},
      {"maxDisplacement",in.settings.HPrintHeight.MaxDisplacement},
      {"seed",seedMode},
      {"seedCarrier","Harmonic UV computed before optional nodal seed"},
      {"fieldSmoothnessLength",smoothness},{"effectiveSmoothnessLength",smoothness<0?2*in.settings.HPrintHeight.Maximum:smoothness},
      {"trainOnPrintedSurface",coverage},
      {"allowLayerCountChange",session.getSettings().HPrintHeight.AllowLayerCountChange},
      {"maxFeedbackRebuilds",band?band->getBandSettings().MaxFeedbackRebuilds:0}}},
    {"pipelineContract","Pipeline includes native rectangular print mesh; import and diagnostic audits excluded"}};
  zTsUtils::clearSlicingTimings();zTsUtils::setSlicingTimingsEnabled(true);
  const auto started=Clock::now();
  try {
    const auto stage=[&](const char* name,auto action) {
      const auto time=Clock::now();std::cout<<"[band review] "<<name<<" begin"<<std::endl;
      const bool ok=action();result["stages"][name]={{"ok",ok},{"ms",std::chrono::duration<double,std::milli>(Clock::now()-time).count()},{"status",session.getStatus()}};
      if(!ok)throw std::runtime_error(std::string(name)+": "+session.getStatus());
    };
    stage("structure",[&]{return session.computeBasicStructure(true);});
    stage("layeringField",[&]{return session.computeLayeringField();});
    stage("designCoordinates",[&]{return session.computeVolumetricParameterization(true);});
    stage("initializeFieldSeed",[&]{return !reviewBand||reviewBand->initializeReviewSeed();});
    stage("sectionsAndCharts",[&]{if(reviewBand&&forcedSections>0)reviewBand->requestSections(forcedSections);return session.computeContours(true);});
    stage("sdfFields",[&]{return session.computeField(true);});
    stage("postprocess",[&]{return session.computePostProcess(in.print,true);});result["success"]=true;
  } catch(const std::exception& error) {result["success"]=false;result["error"]=error.what();}
  result["pipelineWithoutPrintMeshMs"]=std::chrono::duration<double,std::milli>(Clock::now()-started).count();
  if(!session.getPrintPaths3D().empty()) {
    zObjMesh mesh;std::string error;const auto time=Clock::now();
    const bool ok=zTsUtils::buildPrintMesh(session.getPrintPaths3D(),mesh,&error);
    result["printMesh"]={{"ok",ok},{"ms",std::chrono::duration<double,std::milli>(Clock::now()-time).count()},
      {"vertices",zFnMesh(mesh).numVertices()},{"faces",zFnMesh(mesh).numPolygons()},{"error",error}};
    if(!ok){result["success"]=false;result["error"]="Print mesh: "+error;}
  }
  result["pipelineMs"]=std::chrono::duration<double,std::milli>(Clock::now()-started).count();result["status"]=session.getStatus();
  if(band)result["bandReport"]=bandReport(band->getBandReport());
  if(full){const auto& r=full->getMappingReport();result["fullMapping"]={{"improved",r.Improved},{"seedQualified",r.SeedQualified},{"dof",r.DegreesOfFreedom},{"iterations",r.Iterations},{"accepted",r.Accepted},{"trials",r.Trials},{"seedMinimum",r.SeedMinimum},{"seedMaximum",r.SeedMaximum},{"minimum",r.Minimum},{"maximum",r.Maximum},{"seedBending",r.SeedBending},{"bending",r.Bending},{"maxStretch",r.MaxStretch},{"minimumJacobian",r.MinimumJacobian},{"boundaryDrift",r.MaxBoundaryDrift},{"maxDisplacement",r.MaxDisplacement},{"coordinateMovement",r.CoordinateMovement},{"milliseconds",r.Milliseconds},{"status",r.Status},{"lastRejected",r.LastRejected}};}
  if(full){const auto& r=full->getMappingReport();auto& m=result["fullMapping"];
    m["boundaryNodeTravel"]=r.MaxBoundaryTravel;m["seedStackBending"]=r.SeedStackBending;m["stackBending"]=r.StackBending;
    m["seedBoundaryBending"]=r.SeedBoundaryBending;m["boundaryBending"]=r.BoundaryBending;
    m["referenceChartConsistent"]=r.ReferenceChartConsistent;m["negativeChartElements"]=r.NegativeChartElements;m["positiveChartElements"]=r.PositiveChartElements;m["chordBandSatisfied"]=r.ChordBandSatisfied;m["unresolvedConflict"]=r.UnresolvedConflict;
    m["seedChordMinimum"]=r.SeedChordMinimum;m["seedChordMaximum"]=r.SeedChordMaximum;m["chordMinimum"]=r.ChordMinimum;m["chordMaximum"]=r.ChordMaximum;
    m["seedMaxDihedral"]=r.SeedMaxDihedral;m["maxDihedral"]=r.MaxDihedral;m["seedRmsCurvature"]=r.SeedRmsCurvature;m["rmsCurvature"]=r.RmsCurvature;
    m["printReady"]=false;m["qualificationNote"]="Experimental candidate: inspect independent straight-chord, path-curvature and native bead-envelope audits. Solver improvement is not fabrication approval.";
    result["effective"]["bandEnabled"]=!full->getMappingSettings().HarmonicSeed;result["effective"]["mappingSeed"]=full->getMappingSettings().HarmonicSeed?"original_harmonic_complete_components":"height_band";result["effective"]["fullXYZMapping"]=true;
  }
  for(const auto& row:zTsUtils::getSlicingTimings())result["methods"][row.name]={{"calls",row.calls},{"ms",row.totalMilliseconds},{"maxMs",row.maxMilliseconds},{"workerSum",row.workerAggregate}};
  zTsUtils::setSlicingTimingsEnabled(false);const auto diagnostic=Clock::now();
  result["sections"]=meshes(session.getIsoMeshes());result["charts"]=meshes(session.getIsoMeshes2D());
  result["paths2D"]=paths(session.getPrintPaths2D());result["paths3D"]=paths(session.getPrintPaths3D());
  result["invariants"]=invariants(session.getPrintPaths3D());
  result["previousRays"]=reviewPreviousRays(session.getPrintPaths3D(),session.getIsoMeshes());
  result["bounds"]=heightBounds(result["previousRays"],session.getSettings());
  if(reviewBand){result["fieldConsistency"]=reviewBand->fieldConsistency();result["seedReport"]=reviewBand->SeedReport;}
  result["isoValues"]=session.getIsoValues();
  const auto graphJSON=[](const zObjGraph& source){zPointArray p;zIntArray e;
    zFnGraph g(const_cast<zObjGraph&>(source));g.getVertexPositions(p);g.getEdgeData(e);
    return J{{"positions",points(p)},{"edges",e}};};
  auto& paired=result["pairedBracing"];
  paired["inputBottom"]=J::array();paired["inputTop"]=J::array();
  for(const auto& g:in.usd.BracingCurves)paired["inputBottom"].push_back(graphJSON(g));
  for(const auto& g:in.usd.TopBracingCurves)paired["inputTop"].push_back(graphJSON(g));
  paired["graphs2D"]=J::array();
  for(const auto& g:session.getBracingGraphs2D())paired["graphs2D"].push_back(graphJSON(g));
  paired["layerUV"]=J::array();
  for(const auto& uv:session.getIsoMeshUV())paired["layerUV"].push_back(points(uv));
  paired["bottomUV"]=graphJSON(session.getBottomBracingUV());
  paired["topUV"]=graphJSON(session.getTopBracingUV());
  paired["weights"]=session.getBracingBlendWeights();
  paired["projectionResiduals"]=session.getBracingProjectionResiduals();
  paired["projectionCounts"]=session.getBracingProjectionCounts();
  J braces=J::array();for(const auto& source:session.getFaceTagSources()) {
    J layer=J::array();for(const auto& rib:source.bracing) {
      zPointArray p;zIntArray edges;zFnGraph fn(const_cast<zObjGraph&>(rib.graph));fn.getVertexPositions(p);fn.getEdgeData(edges);
      layer.push_back({{"positions",points(p)},{"edges",edges},{"width",rib.width},{"trim",rib.trim}});
    } braces.push_back(layer);
  }
  result["bracing2D"]=braces;result["diagnosticMs"]=std::chrono::duration<double,std::milli>(Clock::now()-diagnostic).count();
  if(full){J seed=result;seed["method"]="same-run mapping seed; qualification is separate";seed["sections"]=meshes(full->getMappingSeedMeshes());seed["paths3D"]=paths(full->getMappingSeedPaths());std::ofstream(prefix+"-seed.json")<<seed.dump();
    J volume;volume["reference"]=points(full->getMappingReference());zPointArray mapped;for(const auto& v:full->getTetVolume().Vertices)mapped.push_back(v.Position);volume["mapped"]=points(mapped);for(const auto& t:full->getTetVolume().Volumes)volume["tetrahedra"].push_back(t.VertexIds);volume["materialUVW"]=points(full->getTetVolume().UVW);
    for(const auto& layer:full->getMappingBindings()){J bindings=J::array();for(const auto& binding:layer)bindings.push_back({{"ids",binding.Ids},{"weights",binding.Weights}});volume["sectionBindings"].push_back(bindings);}std::ofstream(prefix+"-volume.json")<<volume.dump();}
  std::ofstream(prefix+".json")<<result.dump();J summary=result;
  for(const char* key:{"sections","charts","paths2D","paths3D","inputSettings","inputSourceMesh","bracing2D"})summary.erase(key);
  summary["previousRays"].erase("values");std::ofstream(prefix+"-summary.json")<<summary.dump(2);
  std::cout<<summary.dump(2)<<std::endl;return summary;
}

int main(int argc,char** argv) {
  try {
    if(argc<4)throw std::runtime_error("input.usda output-prefix baseline|band|harmonic [runs] [correction-ms] [threads] [iterations] [feedback-rebuilds] [tet-scale] [forced-sections] [max-displacement] [harmonic|cap_distance|cap_graph] [smoothness-length] [printed-surface-training:0|1]");
    const int threads=argc>6?std::stoi(argv[6]):20;
    const std::string mode=argv[3];if(mode!="baseline"&&mode!="band"&&mode!="harmonic"&&mode!="original-harmonic"&&mode!="smooth"&&mode!="full")throw std::runtime_error("Invalid method");
    const auto loadStart=Clock::now();auto input=loadInput(argv[1]);
    const double loadMs=std::chrono::duration<double,std::milli>(Clock::now()-loadStart).count();
    const VolumetricBandSettings defaults;
    const int runs=argc>4?std::stoi(argv[4]):1,iterations=argc>7?std::stoi(argv[7]):defaults.Iterations;
    const double budget=argc>5?std::stod(argv[5]):defaults.TimeLimitMs;
    const int feedback=argc>8?std::stoi(argv[8]):defaults.MaxFeedbackRebuilds,forcedSections=argc>10?std::stoi(argv[10]):0;
    const double tetScale=argc>9?std::stod(argv[9]):input.settings._HTetEdgeLengthScale;
    const double displacement=argc>11?std::stod(argv[11]):input.settings.HPrintHeight.MaxDisplacement;
    const std::string seedMode=argc>12?argv[12]:"harmonic";
    const double smoothness=argc>13?std::stod(argv[13]):-1;
    const int coverage=argc>14?std::stoi(argv[14]):1;
    if((seedMode!="harmonic"&&seedMode!="cap_distance"&&seedMode!="cap_graph")||(mode=="harmonic"&&seedMode!="harmonic"))
      throw std::runtime_error("Invalid initial field choice");
    if(runs<1||runs>100||threads<1||threads>256||iterations<1||!std::isfinite(budget)||budget<=0||feedback<0||feedback>8||!std::isfinite(tetScale)||tetScale<=0||forcedSections<0||forcedSections==1||!std::isfinite(displacement)||displacement<0||!std::isfinite(smoothness)||(smoothness<0&&smoothness!=-1)||coverage<0||coverage>1)
      throw std::runtime_error("Invalid repetition, thread, iteration or time budget");
    input.settings._HTetEdgeLengthScale=tetScale;
    input.settings.HPrintHeight.MaxDisplacement=displacement;
    omp_set_dynamic(0);omp_set_nested(0);omp_set_num_threads(threads);J records=J::array();
    for(int i=0;i<runs;++i)records.push_back(runBand(input,mode,i,std::string(argv[2])+"-run"+std::to_string(i),budget,iterations,feedback,forcedSections,seedMode,smoothness,coverage!=0));
    std::ofstream(std::string(argv[2])+"-runs.json")<<J({{"loadMs",loadMs},{"runs",records}}).dump(2);
    return records.back().at("success").get<bool>()?0:1;
  } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
