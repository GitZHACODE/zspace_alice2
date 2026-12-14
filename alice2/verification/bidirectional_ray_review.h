#pragma once
// Independent diagnostic rays from actual TCP targets to the previous section.
// Misses remain null; they are not converted into fabricated/clamped heights.
inline nlohmann::json reviewPreviousRays(const zSpace::PrintPathArray& paths,
    const zSpace::zObjMeshArray& meshes) {
  using namespace zSpace;using V=Eigen::Vector3d;using J=nlohmann::json;
  struct Triangle{V a,e1,e2;};
  J result,all=J::array();int hits=0,misses=0;double lo=INFINITY,hi=0,maxInterpolationDifference=0;
  for(size_t l=0;l<paths.size();++l){std::vector<Triangle> triangles;
    if(l>=meshes.size())throw std::runtime_error("Missing previous TCP section");
    zPointArray vertices;zIntArray connects,counts;zFnMesh fn(const_cast<zObjMesh&>(meshes[l]));
    fn.getVertexPositions(vertices);fn.getPolygonData(connects,counts);size_t offset=0;
    for(int count:counts){for(int j=1;j+1<count;++j){const V a=zTsUtils::toEigenVec(vertices[connects[offset]]);
      triangles.push_back({a,zTsUtils::toEigenVec(vertices[connects[offset+j]])-a,zTsUtils::toEigenVec(vertices[connects[offset+j+1]])-a});}offset+=count;}
    J layer=J::array();for(const auto& path:paths[l]){zPointArray p;zFnGraph(const_cast<zObjGraph&>(path.graph)).getVertexPositions(p);J values=J::array();
      for(size_t i=0;i<p.size();++i){const V origin=zTsUtils::toEigenVec(p[i]);const V direction=-zTsUtils::toEigenVec(path.normals.at(i)).normalized();double best=INFINITY;
        for(const auto& t:triangles){const V crossed=direction.cross(t.e2);const double det=t.e1.dot(crossed);
          if(std::abs(det)<1e-12*t.e1.norm()*t.e2.norm())continue;const double inv=1/det;
          const V delta=origin-t.a;const double u=delta.dot(crossed)*inv;if(u<-1e-8||u>1+1e-8)continue;
          const V q=delta.cross(t.e1);const double v=direction.dot(q)*inv;if(v<-1e-8||u+v>1+1e-8)continue;
          const double distance=t.e2.dot(q)*inv;if(distance>1e-6)best=(std::min)(best,distance);}
        if(std::isfinite(best)){values.push_back(best);++hits;lo=(std::min)(lo,best);hi=(std::max)(hi,best);
          if(i<path.heights.size())maxInterpolationDifference=(std::max)(maxInterpolationDifference,std::abs(best-path.heights[i]));}
        else{values.push_back(nullptr);++misses;}
      }layer.push_back(values);
    }all.push_back(layer);
  }
  result={{"values",all},{"hits",hits},{"misses",misses},{"minimum",lo},{"maximum",hi},{"maxDifferenceFromInterpolatedHeight",maxInterpolationDifference}};
  return result;
}
