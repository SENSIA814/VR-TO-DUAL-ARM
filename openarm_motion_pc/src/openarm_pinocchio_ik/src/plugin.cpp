#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_state/robot_state.h>
#include <pluginlib/class_list_macros.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

namespace openarm_pinocchio_ik {
using Pose=geometry_msgs::msg::Pose;
using Error=moveit_msgs::msg::MoveItErrorCodes;
using Options=kinematics::KinematicsQueryOptions;
class PinocchioIK final : public kinematics::KinematicsBase {
  pinocchio::Model model_;
  std::vector<std::string> joints_,links_;
  std::vector<int> qi_,vi_;
  std::vector<pinocchio::FrameIndex> tips_;
  pinocchio::FrameIndex base_;
  Eigen::VectorXd lower_,upper_;
  static pinocchio::SE3 transform(const Pose& p) {
    Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
    if(!q.coeffs().allFinite() || q.norm()<1e-8) throw std::runtime_error("Invalid quaternion");
    Eigen::Vector3d t(p.position.x,p.position.y,p.position.z);
    if(!t.allFinite()) throw std::runtime_error("Invalid position");
    return {q.normalized().toRotationMatrix(),t};
  }
  Eigen::VectorXd full(const std::vector<double>& group,const moveit::core::RobotState* context=nullptr) const {
    Eigen::VectorXd q=pinocchio::neutral(model_);
    if(context) for(pinocchio::JointIndex j=1;j<model_.joints.size();++j)
      if(model_.joints[j].nq()==1 && context->getRobotModel()->hasJointModel(model_.names[j]))
        q[model_.joints[j].idx_q()]=context->getVariablePosition(model_.names[j]);
    for(size_t i=0;i<joints_.size();++i) q[qi_[i]]=group[i];
    return q;
  }
  bool solve(const std::vector<Pose>& poses,const std::vector<double>& seed,double timeout,
      const std::vector<double>& consistency,std::vector<double>& solution,const IKCallbackFn& callback,
      Error& code,const Options& options,const moveit::core::RobotState* context,bool restart) const {
    solution.clear();code.val=Error::NO_IK_SOLUTION;
    if(poses.size()!=tips_.size() || seed.size()!=joints_.size() || !std::isfinite(timeout) || timeout<=0 ||
       (!consistency.empty() && consistency.size()!=seed.size()) ||
       !std::all_of(seed.begin(),seed.end(),[](double x){return std::isfinite(x);})) return false;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(timeout);
    const int n=seed.size(),rows=6*tips_.size();
    Eigen::VectorXd lo=lower_,hi=upper_;
    if(!consistency.empty()) for(int i=0;i<n;++i) {
      if(!std::isfinite(consistency[i]) || consistency[i]<0) return false;
      lo[i]=std::max(lo[i],seed[i]-consistency[i]);hi[i]=std::min(hi[i],seed[i]+consistency[i]);
    }
    if(options.lock_redundant_joints) for(auto i:redundant_joint_indices_) if(i<seed.size()) {
      if(seed[i]<lo[i] || seed[i]>hi[i]) return false;
      lo[i]=hi[i]=seed[i];
    }
    if((lo.array()>hi.array()).any()) return false;
    pinocchio::Data data(model_);
    Eigen::VectorXd q=full(seed,context);
    pinocchio::forwardKinematics(model_,data,q);pinocchio::updateFramePlacements(model_,data);
    const auto world_base=data.oMf[base_];
    std::vector<pinocchio::SE3> goals;
    try {for(const auto& p:poses) goals.push_back(world_base*transform(p));} catch(...) {return false;}
    Eigen::VectorXd e(rows);Eigen::MatrixXd J(rows,n);
    Eigen::Matrix<double,6,Eigen::Dynamic> jf(6,model_.nv);
    auto evaluate=[&](const Eigen::VectorXd& state,bool jac) {
      if(jac)pinocchio::computeJointJacobians(model_,data,state);
      else pinocchio::forwardKinematics(model_,data,state);
      pinocchio::updateFramePlacements(model_,data);
      for(size_t k=0;k<tips_.size();++k) {
        const auto delta=data.oMf[tips_[k]].actInv(goals[k]);
        e.segment<6>(6*k)=pinocchio::log6(delta).toVector();
        if(jac) {
          jf.setZero();pinocchio::getFrameJacobian(model_,data,tips_[k],pinocchio::LOCAL,jf);
          Eigen::Matrix<double,6,6> log_j;pinocchio::Jlog6(delta.inverse(),log_j);
          for(int j=0;j<n;++j)J.block<6,1>(6*k,j)=-log_j*jf.col(vi_[j]);
        }
      }
      return e.squaredNorm();
    };
    std::mt19937 rng(1827);std::uniform_real_distribution<double> rnd(-1.,1.);
    for(int attempt=0;std::chrono::steady_clock::now()<deadline;++attempt) {
      if(attempt>0 && !restart) break;
      for(int i=0;i<n;++i) q[qi_[i]]=std::clamp(seed[i]+(attempt?rnd(rng)*std::min(1.5,.15*attempt):0),lo[i],hi[i]);
      double lambda=1e-5;
      for(int it=0;it<180 && std::chrono::steady_clock::now()<deadline;++it) {
        const double cost=evaluate(q,true);
        bool precise=true;
        for(size_t k=0;k<tips_.size();++k)
          precise &= e.segment<3>(6*k).norm()<1e-4 && e.segment<3>(6*k+3).norm()<5e-4;
        if(precise) {
          std::vector<double> candidate(n);for(int i=0;i<n;++i)candidate[i]=q[qi_[i]];
          code.val=Error::SUCCESS;
          if(callback)callback(poses.front(),candidate,code);
          if(code.val==Error::SUCCESS){solution=std::move(candidate);return true;}
          break;
        }
        Eigen::MatrixXd H=J.transpose()*J;H.diagonal().array()+=lambda;
        Eigen::VectorXd step=-H.ldlt().solve(J.transpose()*e);
        if(!step.allFinite()) break;
        const double largest=step.cwiseAbs().maxCoeff();if(largest>.2)step*=.2/largest;
        bool accepted=false;
        for(double scale:{1.,.5,.25,.1}) {
          Eigen::VectorXd trial=q;
          for(int i=0;i<n;++i)trial[qi_[i]]=std::clamp(q[qi_[i]]+scale*step[i],lo[i],hi[i]);
          if(evaluate(trial,false)<cost-1e-14){q=trial;accepted=true;lambda=std::max(1e-7,lambda*.6);break;}
        }
        if(!accepted){lambda*=10;if(lambda>1e2)break;}
      }
    }
    code.val=Error::NO_IK_SOLUTION;return false;
  }
public:
  bool initialize(const rclcpp::Node::SharedPtr& node,const moveit::core::RobotModel& robot,
      const std::string& group,const std::string& base,const std::vector<std::string>& tips,double resolution) override {
    try {
      storeValues(robot,group,base,tips,resolution);
      const auto* g=robot.getJointModelGroup(group);if(!g || !supportsGroup(g))return false;
      pinocchio::urdf::buildModelFromXML(node->get_parameter("robot_description").as_string(),model_,false,false);
      joints_=g->getActiveJointModelNames();links_=g->getLinkModelNames();
      lower_.resize(joints_.size());upper_.resize(joints_.size());
      for(size_t i=0;i<joints_.size();++i){
        const auto id=model_.getJointId(joints_[i]);if(id>=model_.njoints || model_.joints[id].nq()!=1)return false;
        qi_.push_back(model_.joints[id].idx_q());vi_.push_back(model_.joints[id].idx_v());
        const auto& b=robot.getVariableBounds(joints_[i]);lower_[i]=b.min_position_;upper_[i]=b.max_position_;
      }
      // Per-group IK bounds may narrow the planning model's joint ranges.
      const auto prefix="robot_description_kinematics."+group+".";
      if(node->has_parameter(prefix+"nominal_lower") && node->has_parameter(prefix+"nominal_upper")) {
        const auto lo=node->get_parameter(prefix+"nominal_lower").as_double_array();
        const auto hi=node->get_parameter(prefix+"nominal_upper").as_double_array();
        if(lo.size()!=joints_.size() || hi.size()!=joints_.size())return false;
        for(size_t i=0;i<lo.size();++i){
          if(!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i]>hi[i])return false;
          lower_[i]=std::max(lower_[i],lo[i]);upper_[i]=std::min(upper_[i],hi[i]);
          if(lower_[i]>upper_[i])return false;
        }
      }
      base_=model_.getFrameId(getBaseFrame(),pinocchio::BODY);if(base_>=model_.nframes)return false;
      for(const auto& tip:getTipFrames()){const auto id=model_.getFrameId(tip,pinocchio::BODY);if(id>=model_.nframes)return false;tips_.push_back(id);}
      RCLCPP_INFO(node->get_logger(),"Pinocchio IK loaded: %s, %zu joints, %zu tips",group.c_str(),joints_.size(),tips_.size());
      return !tips_.empty();
    } catch(const std::exception& e){RCLCPP_ERROR(node->get_logger(),"Pinocchio IK initialization: %s",e.what());return false;}
  }
  bool supportsGroup(const moveit::core::JointModelGroup* g,std::string* error=nullptr) const override {
    const bool ok=g && (g->getName()=="left_arm" || g->getName()=="right_arm" || g->getName()=="both_arms");
    if(!ok && error)*error="OpenArm arm groups only";return ok;
  }
  const std::vector<std::string>& getJointNames()const override{return joints_;}
  const std::vector<std::string>& getLinkNames()const override{return links_;}
  bool getPositionFK(const std::vector<std::string>& links,const std::vector<double>& q,std::vector<Pose>& out) const override {
    out.clear();if(q.size()!=joints_.size())return false;
    pinocchio::Data d(model_);pinocchio::forwardKinematics(model_,d,full(q));pinocchio::updateFramePlacements(model_,d);
    for(const auto& name:links){auto id=model_.getFrameId(name,pinocchio::BODY);if(id>=model_.nframes)return false;
      const auto t=d.oMf[base_].actInv(d.oMf[id]);Eigen::Quaterniond rot(t.rotation());Pose p;
      p.position.x=t.translation().x();p.position.y=t.translation().y();p.position.z=t.translation().z();
      p.orientation.x=rot.x();p.orientation.y=rot.y();p.orientation.z=rot.z();p.orientation.w=rot.w();out.push_back(p);}
    return true;
  }
  bool getPositionIK(const Pose& p,const std::vector<double>& s,std::vector<double>& o,Error& e,const Options& x)const override{return solve({p},s,getDefaultTimeout(),{},o,{},e,x,nullptr,false);}
  bool searchPositionIK(const Pose& p,const std::vector<double>& s,double t,std::vector<double>& o,Error& e,const Options& x)const override{return solve({p},s,t,{},o,{},e,x,nullptr,true);}
  bool searchPositionIK(const Pose& p,const std::vector<double>& s,double t,const std::vector<double>& c,std::vector<double>& o,Error& e,const Options& x)const override{return solve({p},s,t,c,o,{},e,x,nullptr,true);}
  bool searchPositionIK(const Pose& p,const std::vector<double>& s,double t,std::vector<double>& o,const IKCallbackFn& f,Error& e,const Options& x)const override{return solve({p},s,t,{},o,f,e,x,nullptr,true);}
  bool searchPositionIK(const Pose& p,const std::vector<double>& s,double t,const std::vector<double>& c,std::vector<double>& o,const IKCallbackFn& f,Error& e,const Options& x)const override{return solve({p},s,t,c,o,f,e,x,nullptr,true);}
  bool searchPositionIK(const std::vector<Pose>& p,const std::vector<double>& s,double t,const std::vector<double>& c,std::vector<double>& o,const IKCallbackFn& f,Error& e,const Options& x,const moveit::core::RobotState* context)const override{return solve(p,s,t,c,o,f,e,x,context,true);}
  bool getPositionIK(const std::vector<Pose>& p,const std::vector<double>& s,std::vector<std::vector<double>>& o,kinematics::KinematicsResult& r,const Options& x)const override{
    std::vector<double> q;Error e;const bool ok=solve(p,s,getDefaultTimeout(),{},q,{},e,x,nullptr,false);o.clear();if(ok)o.push_back(q);
    r.kinematic_error=ok?kinematics::KinematicErrors::OK:kinematics::KinematicErrors::NO_SOLUTION;r.solution_percentage=ok?1.:0.;return ok;}
};
}
PLUGINLIB_EXPORT_CLASS(openarm_pinocchio_ik::PinocchioIK,kinematics::KinematicsBase)
