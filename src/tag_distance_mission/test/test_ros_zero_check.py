"""CLI tests with synthetic sensors in a forced localhost-only DDS domain.

Real reference files and the real robot's domain are never used.
"""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.references import load_calibration,yaml
from tag_distance_mission.reflector import layout_parameters

try:
    import rclpy
except ImportError:
    rclpy=None


@unittest.skipIf(rclpy is None,'requires ROS2 Humble')
class ZeroCheckCliTests(unittest.TestCase):
    def run_case(self,write,answer='',move_after_confirmation=False,reload_delay=0.):
        from geometry_msgs.msg import PoseStamped,Twist
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        previous={k:os.environ.get(k) for k in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY')}
        os.environ['ROS_DOMAIN_ID']='186';os.environ['ROS_LOCALHOST_ONLY']='1'
        node=process=None
        initialized=False
        try:
            with tempfile.TemporaryDirectory() as directory:
                root=Path(directory);refs=root/'refs.yaml';log=root/'output.txt'
                identity=[[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]
                old=copy.deepcopy(identity);old[0][3]=.1;old[2][3]=.3
                doc=dict(calibration_verified=True,tag_size_m=.05,image_width=640,image_height=480,
                         camera_frame='camera',camera_matrix=[400.,0.,320.,0.,400.,240.,0.,0.,1.],
                         distortion_coefficients=[0.]*5,base_from_camera=identity,
                         stations={str(t):dict(camera_from_tag=copy.deepcopy(old),sample_count=30,
                                               recorded_stamp=1.,observation_tag_id=t-1)
                                   for t in (16,15)})
                doc.update(layout_parameters({'reference_mode':'reflector_next_tag',
                                              'reflector_camera_x_m':-.375}))
                refs.write_text(yaml.safe_dump(doc),encoding='utf-8');before=refs.read_bytes()
                assert os.environ['ROS_DOMAIN_ID']=='186' and os.environ['ROS_LOCALHOST_ONLY']=='1'
                rclpy.init();initialized=True;node=Node('tag_distance_mission')
                node.declare_parameter('references_file',str(refs));reloaded=[]
                def reload(request,response):
                    if reload_delay:time.sleep(reload_delay)
                    reloaded.append(load_calibration(refs));response.success=True;return response
                service=node.create_service(Trigger,'/distance/reload_references',reload)
                odom_pub=node.create_publisher(Odometry,'/odom',10)
                pose_pub=node.create_publisher(PoseStamped,'/distance/tag_14/pose',10)
                status_pub=node.create_publisher(String,'/distance/status',10)
                cmd_pub=node.create_publisher(Twist,'/cmd_vel',10)
                package=Path(__file__).resolve().parents[1]
                command=[sys.executable,str(package/'tools/check_station_zero.py'),
                         '--references-file',str(refs),'--target-tag','15','--samples','3','--timeout','12']
                if write:command.append('--write')
                env=os.environ.copy();env['PYTHONPATH']=str(package)+os.pathsep+env.get('PYTHONPATH','')
                env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
                with log.open('w',encoding='utf-8') as out:
                    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=out,
                                             stderr=subprocess.STDOUT,text=True,env=env)
                    if write and not move_after_confirmation:
                        process.stdin.write(answer);process.stdin.flush()
                    deadline=time.monotonic()+30;next_pose=0.;confirmation_time=None
                    while process.poll() is None and time.monotonic()<deadline:
                        now=time.monotonic();stamp=node.get_clock().now().to_msg()
                        if (move_after_confirmation and confirmation_time is None and
                                's=重新采样并写入本站' in log.read_text(encoding='utf-8')):
                            process.stdin.write('s\n');process.stdin.flush();confirmation_time=now
                        moving=confirmation_time is not None and now-confirmation_time<1.
                        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom'
                        odom.child_frame_id='base_footprint';odom.pose.pose.orientation.w=1.
                        odom.twist.twist.linear.x=.02 if moving else 0.
                        odom_pub.publish(odom);cmd_pub.publish(Twist())
                        status_pub.publish(String(data=json.dumps({'state':'IDLE'})))
                        if now>=next_pose:
                            pose=PoseStamped();captured=node.get_clock().now().nanoseconds-380000000
                            pose.header.stamp.sec=captured//1000000000
                            pose.header.stamp.nanosec=captured%1000000000
                            pose.header.frame_id='camera';pose.pose.orientation.w=1.
                            pose.pose.position.x=.12;pose.pose.position.z=.3
                            pose_pub.publish(pose);next_pose=now+.2
                        for _ in range(10):rclpy.spin_once(node,timeout_sec=0.)
                        time.sleep(.02)
                    self.assertIsNotNone(process.poll(),log.read_text(encoding='utf-8'))
                output=log.read_text(encoding='utf-8')
                if not write or not answer.strip() or move_after_confirmation:
                    self.assertEqual(refs.read_bytes(),before,output)
                    self.assertFalse(list((root/'reference_backups').glob('*')))
                    self.assertEqual(process.returncode,1 if move_after_confirmation else 0,output)
                else:
                    self.assertEqual(process.returncode,2 if reload_delay else 0,output)
                    after=load_calibration(refs)
                    self.assertEqual(after['stations']['16'],doc['stations']['16'])
                    self.assertAlmostEqual(after['stations']['15']['camera_from_tag'][0][3],.12)
                    self.assertEqual(len(list((root/'reference_backups').glob('*'))),1)
                    self.assertTrue(reloaded,output)
                    self.assertEqual(reloaded[-1]['stations']['15'],after['stations']['15'])
                    self.assertIn('写入后的独立复核',output)
                    if reload_delay:
                        self.assertIn('重载结果尚未确认',output)
                        self.assertNotIn('任务尚未应用',output)
                self.assertEqual(node.count_publishers('/cmd_vel'),1)
        finally:
            if process is not None and process.poll() is None:
                process.terminate();process.wait(timeout=5)
            if node is not None:node.destroy_node()
            if initialized:rclpy.shutdown()
            for key,value in previous.items():
                if value is None:os.environ.pop(key,None)
                else:os.environ[key]=value

    def test_default_command_remains_read_only(self):
        self.run_case(False)

    def test_enter_at_confirmation_does_not_write(self):
        self.run_case(True,'\n')

    def test_remeasure_then_confirm_saves_only_selected_point_and_verifies(self):
        self.run_case(True,'r\ns\n')

    def test_motion_after_confirmation_cancels_write(self):
        self.run_case(True,move_after_confirmation=True)

    def test_delayed_reload_response_reports_unknown_outcome(self):
        self.run_case(True,'s\n',reload_delay=4.)


if __name__=='__main__':
    unittest.main()
