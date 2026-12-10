#!/usr/bin/env python3
"""Display-only laptop heartbeat; no lease for Jetson motion."""
import json,time,uuid
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from pathlib import Path
import sys
from ament_index_python.packages import get_package_prefix
sys.path.insert(0,str(Path(get_package_prefix('rn_safety'))/'lib/rn_safety'))
from runtime_config import RuntimeConfig
class LaptopHealth(Node):
    def __init__(self):
        super().__init__('rn_laptop_health');self.config=RuntimeConfig();self.session=uuid.uuid4().hex;self.sequence=0;self.pub=self.create_publisher(String,'/navigation/laptop_health',1);self.create_timer(.1,self.tick)
    def tick(self):
        self.sequence+=1;self.pub.publish(String(data=json.dumps({'version':1,'session':self.session,'sequence':self.sequence,'stamp':self.get_clock().now().nanoseconds*1e-9,'config_fingerprint':self.config.fingerprint})))
def main():
    rclpy.init();n=LaptopHealth()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
