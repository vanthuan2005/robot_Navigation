"""Long virtual runs: oscillator drift must not become latency or future data."""
import copy
import math
from pathlib import Path
import random
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/rn_base/scripts'))
sys.path.insert(0,str(ROOT/'src/rn_odometry/scripts'))
from base_host import McuClock


class ClockDriftTests(unittest.TestCase):
    EPOCH=1_796_816_000_000_000_000

    def feed(self,clock,i,ppm=40.,delay_ns=0):
        real=round(i*20_000_000/(1+ppm/1e6))
        return clock.observe(7,i*20,self.EPOCH+real+delay_ns,1_000_000_000+real+delay_ns,refine=i<25)

    def test_thirty_minute_fast_and_slow_oscillators_stay_fresh(self):
        for ppm in (-500.,-40.,40.,500.):
            rng=random.Random(19);clock=McuClock();last=None;ages=[]
            for i in range(90001):
                stamp,mono,age=self.feed(clock,i,ppm,round(rng.random()*3_000_000))
                if i==25:clock.freeze()
                if last is not None and i>25:self.assertGreater(stamp,last)
                last=stamp;ages.append(age)
            self.assertGreater(min(ages),-15.,ppm)
            self.assertLess(max(ages),20.,ppm)
            self.assertGreater(clock.fit_count,1000)
            expected=1_000_000/(1+ppm/1e6)-1_000_000
            self.assertLess(abs(clock.diagnostics()['base_rate_ppm']-expected),25.)

    def test_delayed_packets_do_not_update_clock_or_acquire_receipt_time(self):
        clock=McuClock()
        for i in range(3001):
            self.feed(clock,i)
            if i==25:clock.freeze()
        rate=clock.rate_ns_per_ms;trained=clock.fit_count
        reference=copy.deepcopy(clock)
        fresh=self.feed(reference,3001)
        delayed=self.feed(clock,3001,delay_ns=80_000_000)
        self.assertEqual(delayed[:2],fresh[:2])
        self.assertAlmostEqual(delayed[2]-fresh[2],80.,places=5)
        for i in range(3002,3500):
            _,_,age=self.feed(clock,i,delay_ns=80_000_000)
            self.assertGreater(age,75.)
        self.assertEqual(clock.rate_ns_per_ms,rate)
        self.assertEqual(clock.fit_count,trained)
        with self.assertRaisesRegex(ValueError,'backlog'):
            self.feed(clock,3500,delay_ns=200_000_000)
        with self.assertRaises(ValueError):self.feed(clock,3501,delay_ns=200_000_000)

    def test_clock_jump_and_reboot_do_not_silently_retime_a_session(self):
        clock=McuClock();self.feed(clock,0);clock.freeze()
        with self.assertRaises(ValueError):clock.observe(7,1000,self.EPOCH+20_000_000,1_020_000_000)
        stamp,mono,age=clock.observe(8,10,self.EPOCH+30_000_000,1_030_000_000)
        self.assertEqual(stamp,self.EPOCH+30_000_000)
        self.assertFalse(clock.frozen)
        self.assertEqual(clock.fit_count,0)



if __name__=='__main__':unittest.main()
