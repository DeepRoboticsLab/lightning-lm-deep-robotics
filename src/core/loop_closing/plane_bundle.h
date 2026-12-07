// Independent experimental implementation of multi-view point/plane factors.
// Method references: GLIM (2024), BALM 2.0, X-ICP. No third-party code copied.
#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <vector>
#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>
#include "common/keyframe.h"
#include "utils/pointcloud_utils.h"
#include "core/graph/base_binary_edge.h"
#include "core/graph/optimizer.h"
#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/vertex_se3.h"
#include "core/types/edge_se3.h"

namespace lightning::plane_bundle {
class PointPlaneEdge : public miao::BaseBinaryEdge<1,double,miao::VertexSE3,miao::VertexSE3> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Vec3d point=Vec3d::Zero(),center=Vec3d::Zero(),normal=Vec3d::UnitZ();
  void ComputeError() override {
    const auto& a=static_cast<miao::VertexSE3*>(vertices_[0])->Estimate();
    const auto& b=static_cast<miao::VertexSE3*>(vertices_[1])->Estimate();
    error_[0]=normal.dot(a.inverse()*(b*point)-center);
  }
  void LinearizeOplus() override {
    const auto& a=static_cast<miao::VertexSE3*>(vertices_[0])->Estimate();
    const auto& b=static_cast<miao::VertexSE3*>(vertices_[1])->Estimate();
    const Mat3d Ra=a.rotationMatrix().transpose();
    const Vec3d q=a.inverse()*(b*point);
    jacobian_oplus_xi_.head<3>()=-normal.transpose()*Ra;
    jacobian_oplus_xi_.tail<3>()=normal.transpose()*SO3::hat(q);
    jacobian_oplus_xj_.head<3>()=normal.transpose()*Ra;
    jacobian_oplus_xj_.tail<3>()=-normal.transpose()*Ra*b.rotationMatrix()*SO3::hat(point);
  }
  Eigen::Matrix<double,1,6> Ja()const{return jacobian_oplus_xi_;}
  Eigen::Matrix<double,1,6> Jb()const{return jacobian_oplus_xj_;}
  double Residual(){ComputeError();return error_[0];}
};
struct FrameData {
  CloudPtr cloud;
  pcl::KdTreeFLANN<PointType> tree;
  std::vector<Vec3d,Eigen::aligned_allocator<Vec3d>> centers,normals;
  std::vector<bool> valid;
};
struct Params {
  double pair_information=100.;
  double voxel_size=.6;
  int rounds=3;
  int maximum_factors_per_pair=160;
  int keyframe_stride=3;
};
struct Result {int rounds=0;size_t pairs=0,factors=0;bool changed=false;};

inline std::unique_ptr<FrameData> Prepare(const Keyframe::Ptr& frame,double voxel) {
  auto data=std::make_unique<FrameData>();
  CloudPtr body(new PointCloudType);
  const auto state=frame->GetState();const SE3 extr(state.offset_R_lidar_,state.offset_t_lidar_);
  if(!frame->GetCloud())return data;
  for(const auto& p:*frame->GetCloud()) {
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
    const Vec3d q=extr*p.getVector3fMap().cast<double>();
    if(q.norm()<2.||q.norm()>45.)continue;
    PointType v{};v.x=q.x();v.y=q.y();v.z=q.z();v.data[3]=1;v.intensity=p.intensity;body->push_back(v);
  }
  data->cloud=VoxelGrid(body,voxel);
  if(data->cloud->empty())return data;
  data->tree.setInputCloud(data->cloud);
  const size_t n=data->cloud->size();
  data->valid.assign(n,false);data->normals.resize(n);data->centers.resize(n);
  std::vector<int> indices(8);std::vector<float> distances(8);
  for(size_t i=0;i<n;++i) {
    if(data->tree.nearestKSearch((*data->cloud)[i],8,indices,distances)<6||distances[5]>1.5*1.5)continue;
    Vec3d center=Vec3d::Zero();int count=0;
    for(size_t k=0;k<indices.size()&&distances[k]<=1.5*1.5;++k){center+=(*data->cloud)[indices[k]].getVector3fMap().cast<double>();++count;}
    center/=count;Mat3d C=Mat3d::Zero();
    for(int k=0;k<count;++k){const Vec3d d=(*data->cloud)[indices[k]].getVector3fMap().cast<double>()-center;C+=d*d.transpose();}
    C/=count;Eigen::SelfAdjointEigenSolver<Mat3d> es(C);
    const Vec3d ev=es.eigenvalues();
    if(ev[1]<.02||ev[0]>.025*ev.sum()||ev[0]>.025*.025)continue;
    data->valid[i]=true;data->normals[i]=es.eigenvectors().col(0);data->centers[i]=center;
  }
  return data;
}

// Expand in frame-pair topology, never by scene coordinates or selected roads.
// Keep a bounded temporary set; failure leaves the original seed set intact.
inline bool ExpandRevisitPairs(
        const std::vector<Vec3d,Eigen::aligned_allocator<Vec3d>>& locations,
        std::set<std::pair<int,int>>& pairs) {
  const size_t budget=std::max(pairs.size(),locations.size()*size_t(64));
  auto proposed=pairs;
  std::vector<std::pair<int,int>> pending(pairs.begin(),pairs.end());
  for(size_t next=0;next<pending.size();++next) {
    const auto [a,b]=pending[next];
    for(int da=-1;da<=1;++da)for(int db=-1;db<=1;++db) {
      if(da==0&&db==0)continue;
      const int i=a+da,j=b+db;
      if(i<0||j<0||i>=int(locations.size())||j>=int(locations.size())||j-i<20)continue;
      if(!locations[i].allFinite()||!locations[j].allFinite()||
         (locations[i]-locations[j]).norm()>20.)continue;
      if(proposed.emplace(i,j).second) {
        if(proposed.size()>budget)return false;
        pending.emplace_back(i,j);
      }
    }
  }
  pairs.swap(proposed);
  return true;
}

inline Result Refine(const std::vector<Keyframe::Ptr>& frames,
                     const std::vector<std::shared_ptr<miao::EdgeSE3>>& loops,
                     const Mat6d& motion_information,const Mat6d& loop_information,
                     const Params& params=Params()) {
  Result result;if(frames.size()<3)return result;
  if(params.keyframe_stride<1)throw std::invalid_argument("Keyframe stride must be positive");
  std::set<std::pair<int,int>> eligible;
  // Geometry is only associated around an already accepted revisit; no scene coordinates.
  for(const auto& loop:loops) {
    if(loop->Level()!=0)continue;
    const int a=loop->GetVertex(0)->GetId(),b=loop->GetVertex(1)->GetId();
    for(int db=-12;db<=12;db+=params.keyframe_stride)for(int da=-12;da<=12;da+=params.keyframe_stride) {
      const int i=a+da,j=b+db;
      if(i<0||j<0||i>=int(frames.size())||j>=int(frames.size())||j-i<20)continue;
      if((frames[i]->GetOptPose().translation()-frames[j]->GetOptPose().translation()).norm()>20.)continue;
      eligible.emplace(i,j);
    }
  }
  if(eligible.empty())return result;
    // Follow contiguous revisits in the already loop-corrected graph. Sparse
    // loop cooldown windows alone leave nearby revisited surfaces unconstrained
    // while their poses still move through the odometry graph.
    std::vector<Vec3d,Eigen::aligned_allocator<Vec3d>> locations;
    for(const auto& frame:frames) locations.push_back(frame->GetOptPose().translation());
    const size_t seeded_pairs=eligible.size();
    const bool expanded = ExpandRevisitPairs(locations,eligible);
    LOG(INFO)<<"plane_bundle connected_coverage seeds="<<seeded_pairs<<" expanded="<<eligible.size()<<" completed="<<expanded;

  // Bound duplicated constraints: at most three spatially closest historical anchors per query.
  std::map<int,std::vector<std::pair<double,int>>> by_query;
  for(auto [i,j]:eligible)by_query[j].emplace_back((frames[i]->GetOptPose().translation()-frames[j]->GetOptPose().translation()).squaredNorm(),i);
  // Rank candidates first, but spend the three-anchor budget only on
  // pairs with valid geometric support. Empty or non-overlapping nearest
  // clouds must not starve a query of usable historical observations.
  std::vector<std::pair<int,int>> ordered_pairs;
  for(auto& [j,items]:by_query){std::sort(items.begin(),items.end());for(const auto& item:items)ordered_pairs.emplace_back(item.second,j);}
  std::map<int,std::unique_ptr<FrameData>> data;
  for(auto [i,j]:eligible)for(int k:{i,j})if(!data.count(k))data[k]=Prepare(frames[k],params.voxel_size);
  std::vector<SE3> initial;for(const auto& f:frames)initial.push_back(f->GetOptPose());
  for(int round=0;round<params.rounds;++round) {
    miao::OptimizerConfig cfg(miao::AlgorithmType::LEVENBERG_MARQUARDT,miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN,false);
    cfg.incremental_mode_=false;cfg.parallel_=false;
    auto opt=miao::SetupOptimizer<6,3>(cfg);
    std::vector<std::shared_ptr<miao::VertexSE3>> vertices;
    for(size_t i=0;i<frames.size();++i){auto v=std::make_shared<miao::VertexSE3>();v->SetId(i);v->SetEstimate(frames[i]->GetOptPose());if(i==0)v->SetFixed(true);opt->AddVertex(v);vertices.push_back(v);}
    for(size_t j=1;j<frames.size();++j)for(int lag=1;lag<3&&lag<=int(j);++lag){size_t i=j-lag;auto e=std::make_shared<miao::EdgeSE3>();e->SetVertex(0,vertices[i]);e->SetVertex(1,vertices[j]);e->SetMeasurement(frames[i]->GetLIOPose().inverse()*frames[j]->GetLIOPose());e->SetInformation(motion_information);opt->AddEdge(e);}
    // Preserve the actual accepted graph's information and robust-loss state.
    // v1 removes kernels after accepting a loop; silently reattaching Cauchy
    // would mix a loop-weighting change into the geometry experiment.
    for(const auto& old:loops){if(old->Level()!=0)continue;auto e=std::make_shared<miao::EdgeSE3>();e->SetVertex(0,vertices.at(old->GetVertex(0)->GetId()));e->SetVertex(1,vertices.at(old->GetVertex(1)->GetId()));e->SetMeasurement(old->GetMeasurement());e->SetInformation(old->Information());e->SetRobustKernel(old->GetRobustKernel());opt->AddEdge(e);}
    const double max_distance=round==0?.9:.6;
    size_t factor_count=0,pair_count=0;double before_cost=0.;
    std::vector<std::shared_ptr<PointPlaneEdge>> factors;
    std::map<int,int> accepted_anchors;
    for(auto [i,j]:ordered_pairs) {
      if(accepted_anchors[j]>=3)continue;
      const auto& target=*data.at(i);const auto& source=*data.at(j);
      if(!target.cloud||!source.cloud||target.cloud->empty()||source.cloud->empty())continue;
      const SE3 T=vertices[i]->Estimate().inverse()*vertices[j]->Estimate();
      std::vector<std::shared_ptr<PointPlaneEdge>> pair;
      const size_t stride=std::max(size_t(1),source.cloud->size()/size_t(params.maximum_factors_per_pair));
      std::vector<int> idx(1);std::vector<float> d2(1);
      for(size_t k=0;k<source.cloud->size();k+=stride){
        const Vec3d p=(*source.cloud)[k].getVector3fMap().cast<double>();const Vec3d q=T*p;PointType qp{};qp.x=q.x();qp.y=q.y();qp.z=q.z();
        if(target.tree.nearestKSearch(qp,1,idx,d2)<1||d2[0]>max_distance*max_distance||!target.valid[idx[0]])continue;
        const Vec3d n=target.normals[idx[0]],c=target.centers[idx[0]];
        if(std::abs(n.dot(q-c))>.6)continue;
        auto e=std::make_shared<PointPlaneEdge>();e->SetVertex(0,vertices[i]);e->SetVertex(1,vertices[j]);e->point=p;e->normal=n;e->center=c;pair.push_back(e);
      }
      LOG(INFO)<<"plane_bundle support i="<<i<<" j="<<j<<" matches="<<pair.size();
      if(pair.size()<25)continue;
      ++accepted_anchors[j];
      const double info=params.pair_information/pair.size();
      // Zero is an explicit graph-only ablation: no zero-scale robust kernels.
      if(info>0.) for(auto& e:pair){e->SetInformation(Mat1d::Identity()*info);auto rk=std::make_shared<miao::RobustKernelCauchy>();rk->SetDelta(.15*std::sqrt(info));e->SetRobustKernel(rk);const double r=e->Residual();before_cost+=r*r*info;opt->AddEdge(e);factors.push_back(e);}
      ++pair_count;factor_count+=pair.size();
    }
    if(factor_count<100)break;
    opt->InitializeOptimization();opt->SetVerbose(false);const int iterations=opt->Optimize(12);
    double after_cost=0.,max_translation=0.,max_angle=0.;bool finite=iterations>=0;
    for(const auto& e:factors){const double r=e->Residual();after_cost+=r*r*e->Information()(0,0);}
    for(size_t i=0;i<frames.size();++i){const SE3 d=initial[i].inverse()*vertices[i]->Estimate();finite=finite&&d.matrix().allFinite();max_translation=std::max(max_translation,d.translation().norm());max_angle=std::max(max_angle,d.so3().log().norm());}
    LOG(INFO)<<"plane_bundle round="<<round<<" pairs="<<pair_count<<" factors="<<factors.size()<<" information_budget="<<params.pair_information<<" before="<<before_cost<<" after="<<after_cost<<" max_dt="<<max_translation<<" max_angle="<<max_angle;
    if(!finite||!std::isfinite(after_cost)||after_cost>before_cost||max_translation>2.||max_angle>.2)break;
    for(size_t i=0;i<frames.size();++i)frames[i]->SetOptPose(vertices[i]->Estimate());
    result.rounds=round+1;result.pairs=pair_count;result.factors=factor_count;result.changed=true;
  }
  return result;
}
} // namespace lightning::plane_bundle
