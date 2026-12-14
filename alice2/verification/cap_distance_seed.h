#pragma once
#include <zspace/slicing.h>
#include <nlohmann/json.hpp>
#include <limits>

namespace reviewSeed {
using V=Eigen::Vector3d;
struct Triangle { V a,b,c; };
inline V closest(const V& p,const Triangle& t) {
  const V ab=t.b-t.a,ac=t.c-t.a,ap=p-t.a;
  const double d1=ab.dot(ap),d2=ac.dot(ap);
  if(d1<=0&&d2<=0)return t.a;
  const V bp=p-t.b;const double d3=ab.dot(bp),d4=ac.dot(bp);
  if(d3>=0&&d4<=d3)return t.b;
  const double vc=d1*d4-d3*d2;
  if(vc<=0&&d1>=0&&d3<=0)return t.a+(d1/(d1-d3))*ab;
  const V cp=p-t.c;const double d5=ab.dot(cp),d6=ac.dot(cp);
  if(d6>=0&&d5<=d6)return t.c;
  const double vb=d5*d2-d1*d6;
  if(vb<=0&&d2>=0&&d6<=0)return t.a+(d2/(d2-d6))*ac;
  const double va=d3*d6-d5*d4;
  if(va<=0&&d4-d3>=0&&d5-d6>=0)return t.b+((d4-d3)/((d4-d3)+(d5-d6)))*(t.c-t.b);
  const double inverse=1/(va+vb+vc);return t.a+(vb*inverse)*ab+(vc*inverse)*ac;
}
inline bool applyCapDistanceSeed(zSpace::HarmonicField& tet,nlohmann::json& report,std::string& error) {
  using namespace zSpace;
  std::vector<Triangle> bottom,top;
  for(size_t f=0;f<tet.Faces.size();++f) {
    const auto tag=tet.FaceTags[f];if(tag!=HarmonicField::TetFaceTag::Bottom&&tag!=HarmonicField::TetFaceTag::Top)continue;
    const auto& ids=tet.Faces[f].VertexIds;
    Triangle t{zTsUtils::toEigenVec(tet.Vertices[ids[0]].Position),zTsUtils::toEigenVec(tet.Vertices[ids[1]].Position),zTsUtils::toEigenVec(tet.Vertices[ids[2]].Position)};
    if((t.b-t.a).cross(t.c-t.a).squaredNorm()<=0)continue;
    (tag==HarmonicField::TetFaceTag::Bottom?bottom:top).push_back(t);
  }
  if(bottom.empty()||top.empty()){error="Distance seed needs both nondegenerate caps";return false;}
  zFloatArray values(tet.Vertices.size());double minimum=1,maximum=0;
  for(size_t i=0;i<values.size();++i) {
    if(tet.vertextag[i]==int(VertexTag::Bottom))values[i]=0;
    else if(tet.vertextag[i]==int(VertexTag::Top))values[i]=1;
    else {
      const V p=zTsUtils::toEigenVec(tet.Vertices[i].Position);
      double a=INFINITY,b=INFINITY;
      for(const auto& t:bottom)a=(std::min)(a,(p-closest(p,t)).squaredNorm());
      for(const auto& t:top)b=(std::min)(b,(p-closest(p,t)).squaredNorm());
      a=std::sqrt(a);b=std::sqrt(b);const double phi=a/(a+b);
      if(!std::isfinite(phi)||phi<0||phi>1){error="Invalid nearest-cap distance fraction";return false;}
      values[i]=float(phi);
    }
    minimum=(std::min)(minimum,double(values[i]));maximum=(std::max)(maximum,double(values[i]));
  }
  for(size_t i=0;i<values.size();++i)tet.UVW[i].z=values[i];
  report={{"method","Euclidean distance to the two fixed cap triangle sets"},{"bottomTriangles",bottom.size()},
    {"topTriangles",top.size()},{"minimumPhi",minimum},{"maximumPhi",maximum},{"clamped",false}};
  return true;
}
}
