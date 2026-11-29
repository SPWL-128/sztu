#pragma once
#include <algorithm>
#include <octomap/OcTree.h>
#include <cmath>
#include <functional>
#include <memory>

namespace octo_planner {
// Common body / support checks for global search and local trajectory validation.
struct GroundGeometry {
  // `below` is the physical clearance below the body centre; support is
  // checked independently by traversable().  collision_epsilon absorbs the
  // quantization overlap at a 10 cm voxel boundary, rather than disabling
  // lower-body collision checking while climbing stairs.
  double radius{.22}, height{.30}, below{.08}, above{.15}, height_tolerance{.15};
  // A support search may look farther vertically to tolerate sparse voxels,
  // but the accepted body centre must still stay near the support surface's
  // nominal height.  Otherwise a continuous local pose check can "climb"
  // through free air beside a wall merely because the lower floor is inside
  // height_tolerance.
  double support_height_tolerance{.15};
  double collision_epsilon{.02};
};
class GroundGrid {
public:
  GroundGrid(std::shared_ptr<octomap::OcTree> tree, GroundGeometry geometry)
  : tree_(std::move(tree)), geometry_(geometry), r_(tree_->getResolution()) {}
  bool occupied(int x, int y, int z) const {
    const auto * n=tree_->search((x+.5)*r_,(y+.5)*r_,(z+.5)*r_);
    return n && tree_->isNodeOccupied(n);
  }
  bool findSupport(int x, int y, int z, int & support_z) const {
    const int offset=std::lround(geometry_.height/r_);
    const int tolerance=std::ceil(geometry_.height_tolerance/r_);
    const int expected=z-offset;
    // Prefer the nominal terrain elevation, then lower and higher candidates
    // by distance.  Searching from the top down can mistake a wall above the
    // real tread for ground support.
    for(int distance=0;distance<=tolerance;++distance) {
      const int candidates[2]={expected-distance,expected+distance};
      const int count=distance==0?1:2;
      for(int i=0;i<count;++i) {
        const int candidate=candidates[i];
        if(isSupportCandidate(x,y,candidate)) {support_z=candidate;return true;}
      }
    }
    return false;
  }
  bool hasSupport(int x, int y, int z) const {
    int support_z=0;
    return findSupport(x,y,z,support_z);
  }
  bool findTopSupport(int x,int y,int z,int & support_z) const {
    const int offset=std::lround(geometry_.height/r_);
    const int tolerance=std::ceil(geometry_.height_tolerance/r_);
    const int expected=z-offset;
    for(int distance=0;distance<=tolerance;++distance) {
      const int candidates[2]={expected-distance,expected+distance};
      const int count=distance==0?1:2;
      for(int i=0;i<count;++i) {
        if(isTopSupport(x,y,candidates[i])) {support_z=candidates[i];return true;}
      }
    }
    return false;
  }
  bool traversable(int x, int y, int z,
      const std::function<bool(int,int,int)> &blocked={}) const {
    // Discrete global states always sit exactly above a measured top surface.
    // A stair's clearance manoeuvre is an edge-level check in JiePathNode;
    // keeping it out of the node set prevents a wall from becoming a chain of
    // fake elevated terrain states.
    return hasCanonicalSupport(x,y,z) && bodyFree(x,y,z,blocked);
  }
  bool bodyFree(int x,int y,int z,
      const std::function<bool(int,int,int)> &blocked={}) const {
    return bodyFree((x+.5)*r_,(y+.5)*r_,(z+.5)*r_,blocked);
  }
  bool bodyFree(double x,double y,double z,
      const std::function<bool(int,int,int)> &blocked) const {
    if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)) {return false;}
    const int min_x=static_cast<int>(std::floor((x-geometry_.radius)/r_));
    const int max_x=static_cast<int>(std::floor((x+geometry_.radius)/r_));
    const int min_y=static_cast<int>(std::floor((y-geometry_.radius)/r_));
    const int max_y=static_cast<int>(std::floor((y+geometry_.radius)/r_));
    const int min_z=static_cast<int>(std::floor((z-geometry_.below)/r_));
    const int max_z=static_cast<int>(std::floor((z+geometry_.above)/r_));
    for(int ix=min_x;ix<=max_x;++ix) for(int iy=min_y;iy<=max_y;++iy) {
      const double near_x=std::clamp(x,ix*r_,(ix+1)*r_);
      const double near_y=std::clamp(y,iy*r_,(iy+1)*r_);
      if(std::hypot(near_x-x,near_y-y)>geometry_.radius) {continue;}
      for(int iz=min_z;iz<=max_z;++iz) {
        const double overlap=std::min(z+geometry_.above,(iz+1)*r_)-
          std::max(z-geometry_.below,iz*r_);
        if(overlap<=geometry_.collision_epsilon) {continue;}
        if(occupied(ix,iy,iz) || (blocked && blocked(ix,iy,iz))) {return false;}
      }
    }
    return true;
  }
  bool traversable(double x,double y,double z) const {
    if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)) {return false;}
    const int ix=static_cast<int>(std::floor(x/r_));
    const int iy=static_cast<int>(std::floor(y/r_));
    const int iz=static_cast<int>(std::floor(z/r_));
    int support_z=0;
    if(!bodyFree(x,y,z)) {return false;}
    if(findTopSupport(ix,iy,iz,support_z) && bodyHeightMatchesSupport(z,support_z)) {
      return true;
    }
    return false;
  }
  bool bodyFree(double x,double y,double z) const {
    return bodyFree(x,y,z,{});
  }
private:
  bool isSupportCandidate(int x,int y,int z) const {
    if(!occupied(x,y,z)) {return false;}
    int supported=0;
    const int directions[4][2]={{1,0},{-1,0},{0,1},{0,-1}};
    for(const auto & d:directions) for(int dz=-1;dz<=1;++dz) {
      if(occupied(x+d[0],y+d[1],z+dz)) {++supported;break;}
    }
    return supported>=2;
  }
  bool isTopSupport(int x,int y,int z) const {
    // A climb target must be the top of a horizontally continuous surface,
    // not a voxel halfway up a vertical riser or a wall.
    if(!occupied(x,y,z) || occupied(x,y,z+1)) {return false;}
    int supported=0;
    const int directions[4][2]={{1,0},{-1,0},{0,1},{0,-1}};
    for(const auto & d:directions) {
      for(int dz=-1;dz<=1;++dz) {
        const int neighbor_z=z+dz;
        if(occupied(x+d[0],y+d[1],neighbor_z)) {
          ++supported;
          break;
        }
      }
    }
    return supported>=2;
  }
  bool hasCanonicalSupport(int x,int y,int z) const {
    const int offset=std::lround(geometry_.height/r_);
    return isTopSupport(x,y,z-offset);
  }
  bool bodyHeightMatchesSupport(int body_z, int support_z) const {
    return std::abs((body_z-support_z)*r_-geometry_.height) <=
      std::max(0.0,geometry_.support_height_tolerance)+1.e-9;
  }
  bool bodyHeightMatchesSupport(double body_z, int support_z) const {
    const double expected=(support_z+.5)*r_+geometry_.height;
    return std::abs(body_z-expected) <=
      std::max(0.0,geometry_.support_height_tolerance)+1.e-9;
  }
  std::shared_ptr<octomap::OcTree> tree_;
  GroundGeometry geometry_;
  double r_;
};
}
