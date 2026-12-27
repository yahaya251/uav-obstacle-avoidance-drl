// The original observer ABI stays unchanged for the archived X500 replay.
#pragma once
#include <gz/msgs/pointcloud_packed.pb.h>
#include <cmath>
#include <cstring>
#include <deque>
#include <vector>
namespace wia {
using Cloud = gz::msgs::PointCloudPacked;
struct Exposure {
  double stamp, geometry[10];
  std::string points;
};
static std::deque<Exposure> history;
static std::mutex cloudLock;
static bool connectCloud(gz::transport::Node &node) {
  std::function<void(const Cloud&)> onFrame=[](const Cloud &msg) {
    if (msg.header().data_size()!=2 || msg.header().data(0).value_size()!=1 ||
        msg.header().data(0).value(0)!="qy2_enu_center" || msg.header().data(1).value_size()!=1 ||
        msg.header().data(1).key()!="exposure" || msg.is_bigendian() || msg.height()!=1 ||
        msg.width()>10000 || msg.width()==0 || msg.point_step()!=12 ||
        msg.data().size()!=msg.width()*12) return;
    Exposure frame;
    frame.stamp=msg.header().stamp().sec()+msg.header().stamp().nsec()*1e-9;
    std::istringstream stream(msg.header().data(1).value(0));
    for (auto &x:frame.geometry) if (!(stream>>x) || !std::isfinite(x)) return;
    frame.points=msg.data();
    std::lock_guard<std::mutex> guard(cloudLock);
    if (!history.empty() && history.back().stamp>=frame.stamp) return;
    history.push_back(std::move(frame));
    while (history.size()>10) history.pop_front();
  };
  return node.Subscribe<Cloud>("/wia/mid360/points",onFrame);
}
}
extern "C" int latest_cloud(double now,double *out,float *points,int capacity) {
  std::lock_guard<std::mutex> guard(wia::cloudLock);
  for (auto it=wia::history.rbegin();it!=wia::history.rend();++it) {
    if (it->stamp>now+1e-7) continue;
    auto n=it->points.size()/12;
    if (capacity<0 || n>static_cast<unsigned>(capacity))return -1;
    out[0]=it->stamp;
    std::copy(it->geometry,it->geometry+10,out+1);
    std::memcpy(points,it->points.data(),it->points.size());
    return int(n);
  }
  return 0;
}
