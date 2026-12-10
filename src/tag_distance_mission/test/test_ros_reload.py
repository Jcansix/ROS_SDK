"""Reference reload tests; all robot-facing topics/services are remapped."""
import copy
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.references import load_calibration, yaml

try:
    import rclpy
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'requires ROS2 Humble')
class ReferenceReloadTests(unittest.TestCase):
    def setUp(self):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from tag_distance_mission.mission_node import MissionNode
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name)/'refs.yaml'
        identity = [[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]
        self.doc = dict(calibration_verified=True,tag_size_m=.05,image_width=640,image_height=480,
                        camera_frame='camera',camera_matrix=[400.,0.,320.,0.,400.,240.,0.,0.,1.],
                        distortion_coefficients=[0.]*5,base_from_camera=identity,
                        stations={str(t):dict(camera_from_tag=copy.deepcopy(identity),recorded_stamp=1.,sample_count=30)
                                  for t in (0,1)})
        self.path.write_text(yaml.safe_dump(self.doc),encoding='utf-8')
        prefix = f'/reload_test_{os.getpid()}'
        topics = ['/cmd_vel','/odom','/em_line','/distance/follow_cmd','/distance/status',
                  '/distance/start','/distance/stop','/distance/reset','/distance/reload_references',
                  '/distance/tag_0/pose','/distance/tag_1/pose']
        args = ['--ros-args','-p',f'references_file:={self.path}','-p','route:=[0,1]']
        for topic in topics:args += ['-r',f'{topic}:={prefix}{topic}']
        rclpy.init(args=args)
        self.node = MissionNode()
        self.harness = Node('reload_test_inputs')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node);self.executor.add_node(self.harness)
        self.publisher = self.harness.create_publisher(Odometry,'/odom',10)
        self.outputs=[]
        self.subscription = self.harness.create_subscription(
            Twist,'/cmd_vel',lambda m:self.outputs.append((m.linear.x,m.angular.z)),10)
        self.pump(1.)

    def tearDown(self):
        self.executor.shutdown();self.node.destroy_node();self.harness.destroy_node()
        rclpy.shutdown();self.tmp.cleanup()

    def pump(self,duration):
        from nav_msgs.msg import Odometry
        end=time.monotonic()+duration
        while time.monotonic()<end:
            m=Odometry();m.header.stamp=self.harness.get_clock().now().to_msg()
            m.header.frame_id='odom';m.child_frame_id='base_footprint';m.pose.pose.orientation.w=1.
            self.publisher.publish(m)
            for _ in range(12):self.executor.spin_once(timeout_sec=0.)
            time.sleep(.02)

    def change_station(self):
        doc=copy.deepcopy(self.doc);doc['stations']['1']['camera_from_tag'][0][3]=.03
        self.path.write_text(yaml.safe_dump(doc),encoding='utf-8')

    def reload(self):
        from std_srvs.srv import Trigger
        return self.node.reload_references_callback(Trigger.Request(),Trigger.Response())

    def test_stopped_service_reload_applies_reference_and_stays_idle(self):
        from std_srvs.srv import Trigger
        self.change_station()
        client=self.harness.create_client(Trigger,'/distance/reload_references')
        self.assertTrue(client.wait_for_service(timeout_sec=2.))
        future=client.call_async(Trigger.Request())
        end=time.monotonic()+3.
        while not future.done() and time.monotonic()<end:self.pump(.05)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success,future.result().message)
        self.assertEqual(self.node.calibration['stations']['1']['camera_from_tag'][0][3],.03)
        self.assertEqual(self.node.controller.state,'IDLE')
        self.assertTrue(self.outputs)
        self.assertTrue(all(v==(0.,0.) for v in self.outputs))

    def test_active_task_cannot_reload(self):
        self.change_station();self.node.controller.state='DRIVING'
        result=self.reload()
        self.assertFalse(result.success)
        self.assertEqual(self.node.calibration,self.doc)

    def test_unconfirmed_standstill_cannot_reload(self):
        self.change_station();self.node.controller.still_since=None
        result=self.reload()
        self.assertFalse(result.success)
        self.assertEqual(self.node.calibration,self.doc)

    def test_camera_change_is_rejected(self):
        doc=copy.deepcopy(self.doc);doc['tag_size_m']=.10
        self.path.write_text(yaml.safe_dump(doc),encoding='utf-8')
        result=self.reload()
        self.assertFalse(result.success)
        self.assertEqual(self.node.calibration,self.doc)

    def test_missing_reference_is_rejected(self):
        doc=copy.deepcopy(self.doc);del doc['stations']['1']
        self.path.write_text(yaml.safe_dump(doc),encoding='utf-8')
        self.assertFalse(self.reload().success)
        self.assertEqual(self.node.calibration,self.doc)

    def test_malformed_yaml_is_rejected_without_crashing(self):
        self.path.write_text('stations: [unterminated',encoding='utf-8')
        self.assertFalse(self.reload().success)
        self.assertEqual(self.node.calibration,self.doc)


if __name__ == '__main__':
    unittest.main()
