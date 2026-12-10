#!/usr/bin/env python3
"""Start Nav2 once after a live manual anchor. This node never requests AUTO."""
import json,time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String
from nav2_msgs.srv import ManageLifecycleNodes
class NavigationStart(Node):
    def __init__(self):
        super().__init__('rn_navigation_start');self.anchor={};self.at=0.;self.index=0;self.pending=None;self.failed=False
        self.lifecycle_clients=[self.create_client(ManageLifecycleNodes,'/lifecycle_manager_'+r+'/manage_nodes') for r in ['local','global']]
        self.create_subscription(String,'/navigation/session_status',self.receive,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));self.create_timer(.2,self.tick)
    def receive(self,m):
        try:self.anchor=json.loads(m.data);self.at=time.monotonic()
        except ValueError:pass
    def tick(self):
        if self.failed or self.index==len(self.lifecycle_clients):return
        if self.pending is not None:
            if time.monotonic()-self.pending[0]>30:
                self.failed=True;self.lifecycle_clients[self.index].remove_pending_request(self.pending[1]);self.get_logger().error('Nav2 startup timed out; start a new session after diagnosis')
            return
        if not self.anchor.get('ready') or time.monotonic()-self.at>.3:return
        client=self.lifecycle_clients[self.index]
        if not client.service_is_ready():return
        req=ManageLifecycleNodes.Request();req.command=req.STARTUP;f=client.call_async(req);self.pending=(time.monotonic(),f)
        def done(f):
            if self.failed:return
            self.pending=None
            try:
                if not f.result().success:raise RuntimeError('Nav2 refused startup')
                self.index+=1
            except Exception as e:self.failed=True;self.get_logger().error(str(e))
        f.add_done_callback(done)
def main():
    rclpy.init();n=NavigationStart()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
