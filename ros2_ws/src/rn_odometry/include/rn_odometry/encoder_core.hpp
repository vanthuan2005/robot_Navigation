#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace rn_odometry {
inline int64_t delta32(uint32_t a, uint32_t b) {
  const uint32_t value=a-b;
  return value>=0x80000000U ? int64_t(value)-0x100000000LL : value;
}
struct Wheel {
  uint32_t boot=0, sequence=0, uptime=0;
  std::array<int32_t,2> counts{};
  double stamp=0, receipt=0;
  int64_t stamp_ns=0;
  unsigned clock_model_version=1;
  std::array<double,2> targets{};
};
struct Pose {
  double stamp=0,x=0,y=0,yaw=0,v=0,w=0,wheel_yaw_rate=0;
  std::array<double,3> variance{};
};
struct Parameters {
  double radius=.0325,track=.273,cpr=330,wheel_timeout=.2;
  double max_interval=.15,max_wheel_speed=.25,max_yaw_rate=2.;
  double stationary_duration=2.,velocity_window=.1;
};
class EncoderCore {
 public:
  explicit EncoderCore(Parameters parameters):p(parameters) {
    const double values[]={p.radius,p.track,p.cpr,p.wheel_timeout,p.max_interval,
      p.max_wheel_speed,p.max_yaw_rate,p.stationary_duration,p.velocity_window};
    for (double value:values) if(!std::isfinite(value)||value<=0)throw std::invalid_argument("Invalid odometry parameter");
    tick_m=2*std::acos(-1.)*p.radius/p.cpr;
    variance={1e-4,1e-4,.05*.05};
    reason="waiting_for_stationary_wheels";
  }
  Parameters p;
  double tick_m=0,x=0,y=0,yaw=0;
  double last_wheel_receipt=-INFINITY;
  std::optional<double> still_since;
  std::optional<Wheel> last_wire,previous;
  std::optional<Pose> last_output;
  std::array<double,3> variance{};
  bool active=false,initialized=false,unknown_motion=false;
  std::string fault,reason;
  unsigned epoch=0;
  std::deque<Wheel> pending;
  void fail(const std::string &value) {
    if(active||previous||!fault.empty()){if(fault.empty())fault=value;unknown_motion=true;}
    active=false;reason=fault.empty()?value:fault;pending.clear();previous.reset();velocity.clear();
  }
  bool source_initialized()const{return initialized;}
  bool wheel(Wheel sample) {
    const auto old=last_wire;
    if(old&&sample.boot==old->boot&&delta32(sample.sequence,old->sequence)<=0)return false;
    if(old&&sample.boot!=old->boot){fail("encoder_reboot");initialized=false;still_since.reset();}
    std::optional<double> dt;
    if(old&&sample.boot==old->boot)dt=delta32(sample.uptime,old->uptime)*.001;
    if(dt&&(*dt<=0||*dt>p.max_interval))fail("wheel_time_gap");
    // Preserve integer ROS/MCU time. Repeated double(epoch + 20 ms) would
    // accumulate rounding drift even with a perfectly regular encoder clock.
    if(!sample.stamp_ns)sample.stamp_ns=int64_t(std::llround(sample.stamp*1e9));
    int64_t mapped_ns=sample.stamp_ns;
    if(sample.clock_model_version!=1&&sample.clock_model_version!=2){fail("wheel_clock_model_invalid");return false;}
    if(dt&&sample.clock_model_version!=old->clock_model_version){fail("wheel_clock_model_changed");return false;}
    if(sample.clock_model_version==2){
      // The host already maps MCU acquisition time with oscillator drift.
      // Rebuilding a second fixed 1ms clock here would undo that correction.
      if(dt&&(previous||active||!fault.empty())){
        const int64_t nominal=delta32(sample.uptime,old->uptime)*1000000LL;
        const int64_t interval=sample.stamp_ns-old->stamp_ns;
        if(interval<=0||std::abs(double(interval-nominal))>std::abs(double(nominal))*.002+4.){
          fail("wheel_clock_skew");return false;
        }
      }
    }else{
      mapped_ns=dt?old->stamp_ns+delta32(sample.uptime,old->uptime)*1000000LL:sample.stamp_ns;
      if(!previous&&fault.empty())mapped_ns=std::min(mapped_ns,sample.stamp_ns);
    }
    const double mapped=double(mapped_ns)*1e-9;
    if(std::abs(sample.stamp-mapped)>.1)fail("wheel_clock_skew");
    sample.stamp=mapped;sample.stamp_ns=mapped_ns;
    const bool stationary=old&&old->boot==sample.boot&&old->counts==sample.counts&&
      std::max(std::abs(sample.targets[0]),std::abs(sample.targets[1]))<.01&&dt&&*dt>0&&*dt<=p.max_interval;
    if(stationary){if(!still_since)still_since=mapped;}else still_since.reset();
    last_wire=sample;last_wheel_receipt=sample.receipt;
    const bool stationary_ready=still_since&&mapped-*still_since>=p.stationary_duration;
    if(stationary_ready)initialized=true;
    if(!fault.empty()||!source_initialized())return true;
    if(pending.size()>=32){fail("wheel_queue_overflow");return false;}
    pending.push_back(sample);return true;
  }
  void watchdog(double now) {
    if(now-last_wheel_receipt>=p.wheel_timeout)fail("wheel_stale");
    else if(fault.empty()&&!source_initialized())reason="waiting_for_stationary_wheels";
  }
  void drain(double now) {
    watchdog(now);if(!fault.empty())return;
    while(!pending.empty()){
      const auto sample=pending.front();
      pending.pop_front();if(!previous){previous=sample;continue;}
      const auto old=*previous;const double dt=sample.stamp-old.stamp;
      if(dt<=0||dt>p.max_interval){fail("wheel_time_gap");break;}
      std::array<double,2> distances;
      for(size_t i=0;i<2;++i)distances[i]=delta32(uint32_t(sample.counts[i]),uint32_t(old.counts[i]))*tick_m;
      if(std::max(std::abs(distances[0]),std::abs(distances[1]))>p.max_wheel_speed*dt+2*tick_m){fail("encoder_speed_limit");break;}
      const double wheel_angle=(distances[1]-distances[0])/p.track;double angle=wheel_angle;
      if(std::abs(angle)>p.max_yaw_rate*dt+4*tick_m/p.track){fail("encoder_yaw_rate_limit");break;}
      const double distance=(distances[0]+distances[1])*.5,half=angle*.5;
      const double scale=std::abs(half)>1e-8?std::sin(half)/half:1.;
      x+=distance*scale*std::cos(yaw+half);y+=distance*scale*std::sin(yaw+half);
      yaw=std::atan2(std::sin(yaw+angle),std::cos(yaw+angle));previous=sample;
      velocity.push_back({sample.stamp,dt,distance,angle});
      while(velocity.size()>1&&sample.stamp-velocity.front()[0]>=p.velocity_window)velocity.pop_front();
      double duration=0,distance_sum=0,angle_sum=0;
      for(const auto &item:velocity){duration+=item[1];distance_sum+=item[2];angle_sum+=item[3];}
      variance[0]+=std::abs(distance)*.002+dt*1e-6;variance[1]+=std::abs(distance)*.002+dt*1e-6;
      variance[2]+=std::abs(angle)*.002+dt*.0004;
      variance[2]+=.01*std::abs(distance)+.02*std::abs(angle);
      active=true;reason="tracking";last_output=Pose{sample.stamp,x,y,yaw,distance_sum/duration,angle_sum/duration,wheel_angle/dt,variance};
    }
  }
  bool acknowledge(double now) {
    if(fault.empty()||!source_initialized()||!last_wire||!still_since||last_wire->stamp-*still_since<p.stationary_duration||now-last_wheel_receipt>=p.wheel_timeout)return false;
    fault.clear();reason="recovering_unknown_motion";++epoch;previous.reset();pending.clear();velocity.clear();for(auto &v:variance)v+=1.;return true;
  }
 private:
  std::deque<std::array<double,4>> velocity;
};
} // namespace rn_odometry
