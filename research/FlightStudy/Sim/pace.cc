// Wall-clock pacing only. The physics time step, forces, model and sensors are unchanged.
// Avoid short bursts of catch-up iterations in the emulated ARM guest.
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <chrono>
#include <thread>
#include <iostream>

namespace wia {
class Pace final : public gz::sim::System, public gz::sim::ISystemPreUpdate {
    using Clock=std::chrono::steady_clock;
    Clock::time_point last{};
    bool started=false;
public:
    void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager&) override {
        if(info.paused || info.dt.count()<=0) return;
        if(started) {
            // Each 4 ms of simulation takes at least 8 ms on the guest.
            const auto due=last+2*info.dt;
            if(Clock::now()<due) std::this_thread::sleep_until(due);
        } else {
            std::cerr<<"WIA paced physics active (2:1 minimum wall to simulation time)"<<std::endl;
            started=true;
        }
        last=Clock::now();
    }
};
}
GZ_ADD_PLUGIN(wia::Pace, gz::sim::System, wia::Pace::ISystemPreUpdate)
