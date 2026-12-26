#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Joint.hh>
#include <array>
#include <algorithm>
#include <cmath>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Model.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <condition_variable>
#include <mutex>
#include <iostream>

using namespace gz::sim;
class CellLock final : public System, public ISystemPreUpdate {
  std::mutex mutex;
  std::condition_variable cv;
  std::string request, tool, cargo;
  bool success=false;
  Entity wrist=0,toolJoint=0,cargoJoint=0,toolBody=0;
  gz::math::Pose3d reference;
  double drift=0;
  Entity parkedBody=0;
  unsigned brakeSteps=0;
  gz::transport::Node node;
  struct Drive {
    std::array<Entity,3> axes{};
    double travel=0;
    bool ready=false;
    void tick(EntityComponentManager &ecm, const std::string &name, double target, double dt){
      if(!axes[0]){
        auto id=ecm.EntityByComponents(components::Name(name),components::Model());
        if(!id)return;
        Model m(id);
        axes={m.JointByName(ecm,"left_drive"),m.JointByName(ecm,"right_drive"),m.JointByName(ecm,"pinion_drive")};
        if(!axes[0] || !axes[1] || !axes[2]){axes={};return;}
        for(auto axis:axes)Joint(axis).EnablePositionCheck(ecm);
      }
      travel+=std::clamp(target-travel,-.008*dt,.008*dt);
      bool settled=std::abs(travel-target)<1e-8;
      std::array<double,3> actual{};
      for(int i=0;i<3;++i){
        Joint joint(axes[i]);
        auto position=joint.Position(ecm);
        double ratio=i==2?100.:1.;
        if(!position || position->empty()) settled=false;
        else {
          actual[i]=position->front();
          if(std::abs(actual[i]/ratio-target)>.00002)settled=false;
        }
        joint.ResetPosition(ecm,{travel*ratio});
        joint.ResetVelocity(ecm,{0.});
      }
      if(settled && !ready)
        std::cout<<"CellLock "<<name<<" rack_mm="<<actual[0]*1000<<","<<actual[1]*1000
                 <<" pinion_rad="<<actual[2]<<std::endl;
      ready=settled;
    }
  };
  Drive flat,round;
  bool closing=false;
  bool Handle(const gz::msgs::StringMsg &msg, gz::msgs::Boolean &out) {
    std::unique_lock<std::mutex> lk(mutex);
    if (!request.empty() || msg.data().empty()) return false;
    request=msg.data();
    bool done=cv.wait_for(lk,std::chrono::seconds(3),[this]{return request.empty();});
    if(!done) request.clear();
    out.set_data(done && success);
    return true;
  }
  Entity link(EntityComponentManager &ecm,const std::string &name,const std::string &body){
    auto model=ecm.EntityByComponents(components::Name(name),components::Model());
    return model?Model(model).LinkByName(ecm,body):0;
  }
  bool apply(EntityComponentManager &ecm) {
    if(!wrist) wrist=link(ecm,"modular_arm","gripper_link");
    if(!wrist) return false;
    auto &drive=tool=="tool_flat"?flat:round;
    if(request=="close" || request=="open"){
      if(!toolJoint || cargoJoint || !drive.ready)return false;
      closing=request=="close";
      return true;
    }
    if(request=="release" && cargoJoint){
      ecm.RequestRemoveEntity(cargoJoint); cargoJoint=0; cargo.clear(); return true;
    }
    if(request=="park" && toolJoint && !cargoJoint && !closing && drive.ready){
      // A detached DART body retains the final wrist velocity. Brake only
      // the seated tool once the detachable joint has been removed.
      parkedBody=toolBody;
      brakeSteps=10;
      ecm.RequestRemoveEntity(toolJoint); toolJoint=0; tool.clear(); return true;
    }
    bool head=request=="tool_flat" || request=="tool_round";
    bool item=request=="block_1" || request=="block_2" || request=="cylinder_1";
    if(item && (!closing || !drive.ready || ((request=="cylinder_1")!=(tool=="tool_round"))))return false;
    if((!head && !item) || (head && toolJoint) || (item && (!toolJoint || cargoJoint))) return false;
    auto body=link(ecm,request,"body");
    if(!body) return false;
    auto relative=worldPose(wrist,ecm).Inverse()*worldPose(body,ecm);
    double dist=head?.0707:(request=="cylinder_1"?.197:.125);
    auto gap=relative.Pos().Distance(gz::math::Vector3d(0,0,-dist));
    std::cout<<"CellLock "<<request<<" gap_mm="<<gap*1000<<std::endl;
    if(gap>.004 || (head && std::abs(relative.Rot().W())<.999)) return false;
    auto joint=ecm.CreateEntity();
    ecm.CreateComponent(joint,components::DetachableJoint({wrist,body,"fixed"}));
    if(head){if(body==parkedBody)brakeSteps=0;toolJoint=joint;toolBody=body;tool=request;reference=relative;drift=0;}
    else{cargoJoint=joint;cargo=request;}
    return true;
  }
 public:
  CellLock(){node.Advertise("/cell/lock",&CellLock::Handle,this);}
  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if(info.paused) return;
    std::lock_guard<std::mutex> lk(mutex);
    double dt=std::chrono::duration<double>(info.dt).count();
    if(dt<=0)return;
    flat.tick(ecm,"tool_flat",closing && tool=="tool_flat"?.005:0.,dt);
    round.tick(ecm,"tool_round",closing && tool=="tool_round"?.005:0.,dt);
    if(brakeSteps && parkedBody){
      Link held(parkedBody);
      held.SetLinearVelocity(ecm,gz::math::Vector3d::Zero);
      held.SetAngularVelocity(ecm,gz::math::Vector3d::Zero);
      --brakeSteps;
    }
    if(toolJoint){
      auto pose=worldPose(wrist,ecm).Inverse()*worldPose(toolBody,ecm);
      drift=std::max(drift,pose.Pos().Distance(reference.Pos()));
    }
    if(request.empty())return;
    success=apply(ecm);
    std::cout<<"CellLock command="<<request<<" accepted="<<success<<" max_drift_mm="<<drift*1000<<std::endl;
    request.clear();cv.notify_one();
  }
};
GZ_ADD_PLUGIN(CellLock,System,ISystemPreUpdate)
