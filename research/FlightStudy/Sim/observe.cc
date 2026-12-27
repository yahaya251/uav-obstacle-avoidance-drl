// Read-only Gazebo observer for the isolated project simulator.
// High-rate contact messages stay in native code. ROS sees the latest pose
// instead of draining a Python queue of old floor-contact callbacks.
#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#if __has_include("mid360_receiver.hh")
#include "mid360_receiver.hh"
#define WIA_PLATFORM 1
#endif

namespace {
using Clock=std::chrono::steady_clock;
double elapsed(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
template<class H> double stamp(const H& hdr){return hdr.stamp().sec()+hdr.stamp().nsec()*1e-9;}
struct Reader {
  std::mutex lock;
  std::array<double,6> state{{-1.,0.,0.,0.,-1.,-1.}};
  std::ofstream hits{"capture/contacts.csv"};
  std::ofstream truth{"capture/poses.csv"};
  gz::transport::Node bus;
  bool subscribe(const std::string& labels) {
    hits<<"sensor,sim_s,a,b,points\n"<<std::setprecision(12);
    truth<<"sim_s,x,y,z,monotonic_s\n"<<std::setprecision(16);
    if(!hits||!truth)return false;
    std::function<void(const gz::msgs::Pose_V&)> pose=[this](const auto& msg){
        for(const auto& p:msg.pose()){
#ifdef WIA_PLATFORM
            if(p.name()!="wia_qingyun2")continue;
#else
            if(p.name()!="wia_link_x500")continue;
#endif
            auto t=stamp(msg.header());
            std::lock_guard<std::mutex> guard(lock);
            if(t<=state[0])return;
            state[0]=t;state[1]=p.position().x();state[2]=p.position().y();state[3]=p.position().z();state[4]=elapsed();
            truth<<state[0]<<','<<state[1]<<','<<state[2]<<','<<state[3]<<','<<state[4]<<'\n';
            break;
        }
    };
    if(!bus.Subscribe<gz::msgs::Pose_V>("/world/wia_link/dynamic_pose/info",pose))return false;
#ifdef WIA_PLATFORM
    if(!wia::connectCloud(bus))return false;
#endif
    std::istringstream stream(labels);
    std::string label;
    while(stream>>label){
      std::function<void(const gz::msgs::Contacts&)> handler=[label,this](const auto& msg){
          if(!msg.contact_size())return;
          auto t=stamp(msg.header());
          std::lock_guard<std::mutex> guard(lock);
          for(const auto& hit:msg.contact()){
              const auto &a=hit.collision1().name(),&b=hit.collision2().name();
#ifdef WIA_PLATFORM
              if(a.find("wia_qingyun2")==std::string::npos&&b.find("wia_qingyun2")==std::string::npos)continue;
#else
              if(a.find("wia_link_x500")==std::string::npos&&b.find("wia_link_x500")==std::string::npos)continue;
#endif
              if(label!="floor")state[5]=std::max(state[5],t);
              hits<<label<<','<<t<<','<<a<<','<<b<<','<<hit.position_size()<<'\n';
          }
      };
      if(!bus.Subscribe<gz::msgs::Contacts>("/wia/contact/"+label,handler))return false;
    }
    return true;
  }
};
std::unique_ptr<Reader> reader;
}
extern "C" int observe(const char* labels){
  try{reader=std::make_unique<Reader>();return reader->subscribe(labels)?1:0;}catch(...){return 0;}
}
extern "C" void snapshot(double* data){
  std::lock_guard<std::mutex> guard(reader->lock);
  std::copy(reader->state.begin(),reader->state.end(),data);
}
extern "C" void finish_observer(){reader.reset();}
