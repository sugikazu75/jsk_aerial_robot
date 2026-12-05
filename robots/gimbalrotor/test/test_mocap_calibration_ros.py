#!/usr/bin/env python3
"""Explicit integration test on an isolated master, with synthetic hardware only."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import xmlrpc.client


class RosTest(unittest.TestCase):
    def test_collection_tf_update_and_abort(self):
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0))
            port=sock.getsockname()[1]
        with tempfile.TemporaryDirectory(prefix='mocap_calibration_test_') as directory:
            root=Path(directory)
            os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d'%port,ROS_HOSTNAME='127.0.0.1',ROS_IP='127.0.0.1',ROS_HOME=str(root/'ros'))
            log=(root/'ros.log').open('w')
            master=subprocess.Popen(['roscore','-p',str(port)],stdout=log,stderr=log)
            children=[]
            timer=None
            try:
                deadline=time.monotonic()+15
                while True:
                    try:
                        if xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/test')[0]==1:
                            break
                    except OSError:
                        pass
                    if time.monotonic()>deadline:
                        self.fail('isolated master did not start')
                    time.sleep(.05)
                import numpy as np
                import rospy
                import tf2_ros
                import rospkg
                import xacro
                import yaml
                from sensor_msgs.msg import JointState
                from geometry_msgs.msg import PointStamped, PoseStamped
                from std_msgs.msg import UInt8
                from gimbalrotor.mocap_hand_calibration import HandModel,transform,transform_dict
                rospy.init_node('synthetic_calibration_test',disable_signals=True)
                package=Path(rospkg.RosPack().get_path('gimbalrotor'))
                source=Path(os.environ.get('CALIBRATION_SOURCE',str(package)))
                urdf=xacro.process_file(str(package/'robots/quad_with_dual_arm/gimbalrotor.urdf.xacro')).toxml()
                rospy.set_param('/robot_description',urdf)
                config=yaml.safe_load((source/'config/quad_with_dual_arm/back_arm_mocap_calibration.yaml').read_text())
                config.update(max_joint_speed_rad_s=10.,max_joint_acceleration_rad_s2=100.,motion_rate_hz=100.,
                              settle_time_s=.08,sample_time_s=.22,minimum_samples=15,sample_timeout_s=2.,
                              output_dir=str(root/'result'),robot_description_param='/robot_description')
                config_file=root/'settings.yaml'
                config_file.write_text(yaml.safe_dump(config))
                result_file=root/'latest.yaml'
                model=HandModel(urdf)
                back=[.4,-1.9,-.6]
                front=[.6,-2.4,-.85]
                back_names=[f'back_arm_joint{i}' for i in (1,2,3)]
                front_names=[f'front_arm_joint{i}' for i in (1,2,3)]
                gimbal_names=[n for n in model.indices if n.startswith('gimbal')]
                commands=[]
                flight=[0]
                abort=[False]
                def command(msg):
                    commands.append(msg)
                    back[:]=msg.position
                    if abort[0]:
                        flight[0]=5
                subscriber=rospy.Subscriber('/gimbalrotor/arm_joints_ctrl',JointState,command,queue_size=100)
                joints_pub=rospy.Publisher('/gimbalrotor/joint_states',JointState,queue_size=100)
                state_pub=rospy.Publisher('/gimbalrotor/flight_state',UInt8,queue_size=10)
                base_pub=rospy.Publisher('/gimbalrotor/mocap/pose',PoseStamped,queue_size=10)
                hand_pub=rospy.Publisher(config['hand_point_topic'],PointStamped,queue_size=10)
                W_B=transform([.1,.2,.185],[0,0,0,1])
                Y=transform([.025,.01,-.01],[.1,.2,.05,.97])
                def pose(T,stamp):
                    msg=PoseStamped()
                    msg.header.frame_id='world'
                    msg.header.stamp=stamp
                    d=transform_dict(T)
                    msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=d['xyz']
                    msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=d['xyzw']
                    return msg
                def tick(_):
                    stamp=rospy.Time.now()
                    values=dict(zip(back_names,back))|dict(zip(front_names,front))|dict.fromkeys(gimbal_names,0.)
                    for names in (back_names,front_names,gimbal_names):
                        msg=JointState()
                        msg.header.stamp=stamp
                        msg.name=names
                        msg.position=[values[n] for n in names]
                        joints_pub.publish(msg)
                    state_pub.publish(UInt8(data=flight[0]))
                    base_pub.publish(pose(W_B,stamp))
                    point=PointStamped()
                    point.header.stamp,point.header.frame_id=stamp,'world'
                    T=W_B@model.fk(model.configuration(values),[.006,-.004])@Y
                    point.point.x,point.point.y,point.point.z=T[:3,3]
                    hand_pub.publish(point)
                timer=rospy.Timer(rospy.Duration(.01),tick)
                def launch(publish_only=False):
                    child=subprocess.Popen([sys.executable,str(source/'scripts/execution/calibrate_back_arm_mocap.py'),
                        '__ns:=/gimbalrotor','_config:='+str(config_file),'_result_file:='+str(result_file),
                        '_publish_only:='+str(publish_only).lower()],stdout=log,stderr=log)
                    children.append(child)
                    return child
                def wait_for(predicate,timeout=15):
                    end=time.monotonic()+timeout
                    while not predicate():
                        if time.monotonic()>end:
                            log.flush()
                            self.fail('timeout; log:\n'+(root/'ros.log').read_text()[-7000:])
                        time.sleep(.03)
                buffer=tf2_ros.Buffer()
                listener=tf2_ros.TransformListener(buffer)
                # An out-of-range initial encoder value must never issue a command.
                back[0]=.51
                unsafe=launch()
                wait_for(lambda:unsafe.poll() is not None)
                self.assertNotEqual(unsafe.returncode,0)
                self.assertEqual(len(commands),0)
                self.assertFalse(result_file.exists())
                back[0]=.4
                time.sleep(.1)
                first=launch()
                wait_for(result_file.exists,40)
                result=yaml.safe_load(result_file.read_text())
                np.testing.assert_allclose(result['length_corrections_m'],[.006,-.004],atol=1e-5)
                np.testing.assert_allclose(back,[.4,-1.9,-.6],atol=1e-6)
                self.assertGreater(len(commands),20)
                for msg in commands:
                    self.assertLessEqual(msg.position[0],.5)
                    self.assertEqual(msg.name,back_names)
                    self.assertEqual(list(msg.effort),[])
                self.assertIsNone(first.poll())
                frames=result['frames']
                parent,child=frames['base_marker'],frames['base']
                def x_of(buf):
                    try:
                        return buf.lookup_transform(parent,child,rospy.Time()).transform.translation.x
                    except (tf2_ros.LookupException,tf2_ros.ConnectivityException,tf2_ros.ExtrapolationException):
                        return None
                wait_for(lambda:x_of(buffer) is not None)
                before=x_of(buffer)
                result['base_marker_to_base']['xyz'][0]+=.012
                result_file.write_text(yaml.safe_dump(result))
                second=launch(True)
                wait_for(lambda:x_of(buffer) is not None and abs(x_of(buffer)-before-.012)<1e-8)
                wait_for(lambda:first.poll() is not None)
                buffer2=tf2_ros.Buffer()
                listener2=tf2_ros.TransformListener(buffer2)
                wait_for(lambda:x_of(buffer2) is not None)
                self.assertAlmostEqual(x_of(buffer2),before+.012,places=8)
                wait_for(lambda:buffer2.can_transform(frames['base_marker'],frames['base'],rospy.Time()))
                wait_for(lambda:buffer2.can_transform('world',frames['base'],rospy.Time()))
                self.assertIsNone(second.poll())
                self.assertIsNone(master.poll())
                saved=result_file.read_bytes()
                count_before=len(commands)
                abort[0]=True
                third=launch()
                wait_for(lambda:third.poll() is not None,20)
                self.assertNotEqual(third.returncode,0)
                self.assertGreater(len(commands),count_before)
                count_after=len(commands)
                time.sleep(.15)
                self.assertEqual(len(commands),count_after)
                self.assertEqual(result_file.read_bytes(),saved)
                print('Collection/return, same-child TF replacement, late listener and flight-state abort: OK')
            finally:
                if timer:
                    timer.shutdown()
                for process in children+[master]:
                    if process.poll() is None:
                        process.terminate()
                for process in children+[master]:
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                log.close()


if __name__=='__main__':
    unittest.main()
