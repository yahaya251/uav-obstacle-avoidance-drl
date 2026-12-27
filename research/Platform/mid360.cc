// Gazebo Sim 8 bounded-arena ray sensor. No rendering backend is required.
// This analytic system supports vertical posts, the four walls and the floor.
// It publishes observed points, never obstacle labels, to the policy process.
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/msgs/PointCloudPackedUtils.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

namespace wia {
using V = gz::math::Vector3d;
using Cloud = gz::msgs::PointCloudPacked;
class Mid360 final : public gz::sim::System, public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPostUpdate {
  gz::sim::Entity model{};
  gz::transport::Node bus;
  gz::transport::Node::Publisher output;
  Cloud msg;
  std::array<std::vector<V>, 2> rays;
  std::vector<V> posts;
  V offset;
  double radius{}, wall{}, height{}, minDist{}, maxDist{};
  long long period{}, next{};
  int frame{};

 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &config,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    model = entity;
    const auto p = config->Clone();
    radius = p->Get<double>("room_half");
    height = p->Get<double>("post_height");
    wall = p->Get<double>("wall_top");
    minDist = p->Get<double>("min_range");
    maxDist = p->Get<double>("max_range");
    offset = p->Get<V>("origin");
    const auto rpy = p->Get<V>("mount_rpy");
    gz::math::Quaterniond mount(rpy.X(), rpy.Y(), rpy.Z());
    const int na = p->Get<int>("columns"), ne = p->Get<int>("rows");
    const double lo = p->Get<double>("vertical_min"), hi = p->Get<double>("vertical_max");
    int hz = p->Get<int>("rate");
    if (na <= 0 || ne < 2 || hz <= 0 || na*ne*hz != 200000 || hi <= lo ||
        !(maxDist > minDist && minDist > 0) || !(wall > height && height > 0 && radius > 0))
      throw std::runtime_error("Invalid local Mid-360 profile");
    period = 1000000000LL / hz;
    if (p->HasElement("post")) {
      for (auto v = p->GetElement("post"); v; v = v->GetNextElement("post"))
        posts.push_back(v->Get<V>());
    }
    for (int phase=0; phase<2; ++phase) {
      for (int j=0; j<ne; ++j) {
        const double el = lo + (hi-lo)*j/(ne-1), ce=std::cos(el);
        for (int i=0; i<na; ++i) {
          const double a=2*M_PI*(i+0.25+0.5*phase)/na;
          rays[phase].push_back(mount.RotateVector(V(ce*std::cos(a),ce*std::sin(a),std::sin(el))));
        }
      }
    }
    gz::msgs::InitPointCloudPacked(msg,"qy2_enu_center",false,{{"xyz",Cloud::Field::FLOAT32}});
    msg.set_is_dense(true);
    msg.set_is_bigendian(false);
    msg.set_height(1);
    auto meta = msg.mutable_header()->add_data();
    meta->set_key("exposure");
    meta->add_value("");
    output = bus.Advertise<Cloud>("/wia/mid360/points");
    std::cerr<<"WIA Mid-360 system active "<<hz<<" Hz "<<na*ne<<" rays per frame\n";
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (info.paused || ns<next) return;
    const auto pose = ecm.Component<gz::sim::components::Pose>(model);
    if (!pose) return;
    next=(ns/period+1)*period;
    const auto &body=pose->Data();
    const V off=body.Rot().RotateVector(offset), origin=body.Pos()+off;
    int phase=(ns/period)%2;
    auto *stamp=msg.mutable_header()->mutable_stamp();
    stamp->set_sec(ns/1000000000LL);
    stamp->set_nsec(ns%1000000000LL);
    auto euler = body.Rot().Euler();
    std::ostringstream metadata;
    metadata<<std::setprecision(16)<<phase;
    for (const V &v: {body.Pos(),euler,off})
      metadata<<' '<<v.X()<<' '<<v.Y()<<' '<<v.Z();
    msg.mutable_header()->mutable_data(1)->set_value(0,metadata.str());
    auto &data = *msg.mutable_data();
    data.resize(rays[phase].size()*12);
    size_t written=0;
    for (auto &beam:rays[phase]) {
      V ray=body.Rot().RotateVector(beam);
      const double x=ray.X(), y=ray.Y(), z=ray.Z();
      double t=std::numeric_limits<double>::infinity();
      if (std::abs(x)>1e-12) t=(std::copysign(radius,x)-origin.X())/x;
      if (std::abs(y)>1e-12) t=std::min(t,(std::copysign(radius,y)-origin.Y())/y);
      if (origin.Z()+z*t>wall) t=std::numeric_limits<double>::infinity();
      if (z<-1e-12) t=std::min(t,-origin.Z()/z);
      const double aa=x*x+y*y;
      for (const auto &p:posts) {
        double dx=p.X()-origin.X(),dy=p.Y()-origin.Y(),rr=p.Z()*p.Z();
        double dot=x*dx+y*dy,disc=dot*dot-aa*(dx*dx+dy*dy-rr);
        if (disc>=0 && dot>=0 && aa>1e-16) {
          double h=(dot-std::sqrt(disc))/aa;
          double high=origin.Z()+h*z;
          if (h>=0 && h<t && high>=0 && high<=height) t=h;
        }
        if (origin.Z()>height && z<0) {
          double top=(height-origin.Z())/z, ex=top*x-dx, ey=top*y-dy;
          if (top<t && ex*ex+ey*ey<=rr) t=top;
        }
      }
      if (!(t>=minDist && t<=maxDist)) continue;
      const float xyz[3]={float(off.X()+t*x),float(off.Y()+t*y),float(off.Z()+t*z)};
      std::memcpy(data.data()+written, xyz, 12);
      written+=12;
    }
    data.resize(written);
    msg.set_width(written/12);
    msg.set_row_step(written);
    output.Publish(msg);
    ++frame;
  }
};
}
GZ_ADD_PLUGIN(wia::Mid360, gz::sim::System, wia::Mid360::ISystemConfigure, wia::Mid360::ISystemPostUpdate)
