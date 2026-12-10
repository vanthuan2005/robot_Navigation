#include <cassert>
#include "rn_odometry/encoder_core.hpp"
#include "rn_odometry/clock_continuity.hpp"
using namespace rn_odometry;
void init(EncoderCore &c,int32_t count=0){for(unsigned i=0;i<=30;++i){Wheel w;w.boot=7;w.sequence=i;w.uptime=i*20;w.stamp=w.receipt=10+i*.02;w.counts={count,count};c.wheel(w);c.drain(w.receipt);}assert(c.active&&c.fault.empty());}
int main(){
 Parameters p;p.stationary_duration=.2;EncoderCore c(p);init(c);
 for(int i=1;i<=20;++i){auto w=*c.last_wire;w.sequence++;w.uptime+=20;w.stamp+=.02;w.receipt+=.02;w.counts={i,i};assert(c.wheel(w));c.drain(w.receipt);}
 assert(std::abs(c.x-20*c.tick_m)<1e-9&&std::abs(c.y)<1e-9&&std::abs(c.yaw)<1e-9);
 auto duplicate=*c.last_wire;duplicate.receipt+=.01;assert(!c.wheel(duplicate));
 c.drain(c.last_wheel_receipt+.21);assert(c.fault=="wheel_stale"&&c.unknown_motion&&!c.active);
 for(int i=0;i<30;++i){auto w=*c.last_wire;w.sequence++;w.uptime+=20;w.stamp+=.02;w.receipt+=.02;c.wheel(w);c.drain(w.receipt);}
 assert(c.acknowledge(c.last_wheel_receipt)&&c.unknown_motion&&c.epoch==1);
 EncoderCore turn(p);init(turn);
 for(int i=1;i<=20;++i){auto w=*turn.last_wire;w.sequence++;w.uptime+=20;w.stamp+=.02;w.receipt+=.02;w.counts={i,3*i};turn.wheel(w);turn.drain(w.receipt);}
 assert(std::abs(turn.yaw-40*turn.tick_m/p.track)<1e-8);
 EncoderCore wrap(p);init(wrap,INT32_MAX-1);auto w=*wrap.last_wire;w.sequence++;w.uptime+=20;w.stamp+=.02;w.receipt+=.02;w.counts={INT32_MIN,INT32_MIN};wrap.wheel(w);wrap.drain(w.receipt);assert(std::abs(wrap.x-2*wrap.tick_m)<1e-9);
 EncoderCore clock(p);const int64_t epoch=1796819640000000000LL;
 for(unsigned i=0;i<=90000;++i){Wheel sample;sample.boot=1;sample.sequence=i;sample.uptime=i*20;sample.clock_model_version=2;sample.stamp_ns=epoch+int64_t(i)*19999200;sample.stamp=double(sample.stamp_ns)*1e-9;sample.receipt=i*.0199992;clock.wheel(sample);clock.drain(sample.receipt);}
 assert(clock.active&&clock.fault.empty()&&clock.last_wire->stamp_ns==epoch+90000LL*19999200);
 auto step=*clock.last_wire;step.sequence++;step.uptime+=20;step.stamp_ns+=22000000;step.stamp=double(step.stamp_ns)*1e-9;step.receipt+=.02;assert(!clock.wheel(step)&&clock.unknown_motion&&clock.fault=="wheel_clock_skew");
 ClockContinuity guard;assert(!guard.observe(epoch,1000000000));assert(!guard.observe(epoch+3746000000LL,4746000000LL));assert(guard.observe(epoch+5766000000LL,4766000000LL));
}
