"""Independent synthetic bag: rotating base and arm, native points, feedback gaps."""
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import rosbag
import rospkg
import rospy
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from scipy.spatial.transform import Rotation
import xacro
import yaml

from gimbalrotor.mocap_hand_calibration import HandModel, transform

SCRIPT = Path(__file__).resolve().parents[1]/'scripts/analysis/evaluate_calibrated_hand_bag.py'
sys.path.insert(0,str(SCRIPT.parent))
spec = importlib.util.spec_from_file_location('calibrated_bag',SCRIPT)
analysis = importlib.util.module_from_spec(spec)
spec.loader.exec_module(analysis)


class BagCalibrationTest(unittest.TestCase):
    def test_rotation_offset_and_missing_feedback(self):
        package=Path(rospkg.RosPack().get_path('gimbalrotor'))
        urdf=xacro.process_file(str(package/'robots/quad_with_dual_arm/gimbalrotor.urdf.xacro')).toxml()
        model=HandModel(urdf)
        offset=np.array([.04,.01,-.02])
        expected=[]
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            (root/'original_robot.urdf').write_text(urdf)
            result=dict(schema=2,urdf_sha256=hashlib.sha256(urdf.encode()).hexdigest(),
                        base_frame='fc',tip_frame='back_arm_end_effector',world_frame='world',
                        base_pose_topic='/base',joint_states_topic='/joints',
                        base_marker_to_base=dict(xyz=[0,0,0],xyzw=[0,0,0,1]),
                        length_corrections_m=[.006,-.004],tip_to_marker_xyz_m=offset.tolist())
            (root/'result.yaml').write_text(yaml.safe_dump(result))
            with rosbag.Bag(str(root/'test.bag'),'w') as bag:
                for t in np.arange(10,10.201,.02):
                    t=round(float(t),6)
                    stamp=rospy.Time.from_sec(t)
                    row=dict(t=stamp.to_sec(),phase='measure',rep=0,index=0,goal_x_world=0,
                             goal_y_world=0,goal_z_world=0)
                    bag.write('/gimbalrotor/hand_accuracy_test/sample',String(data=json.dumps(row)),stamp)
                    qvals={f'back_arm_joint{i}':v for i,v in enumerate([.2+t*.1,-1.5,-.9],1)}
                    joint=JointState();joint.header.stamp=stamp
                    joint.name=list(qvals);joint.position=list(qvals.values())
                    bag.write('/joints',joint,stamp)
                    quat=Rotation.from_euler('xyz',[.1,-.2,t]).as_quat()
                    base=PoseStamped();base.header.stamp=stamp;base.header.frame_id='world'
                    base.pose.orientation.x,base.pose.orientation.y,base.pose.orientation.z,base.pose.orientation.w=quat
                    bag.write('/base',base,stamp)
                    bag.write('/gimbalrotor/hand_accuracy_test/target_pose',base,stamp)
                    F=model.fk(model.configuration(qvals),[.006,-.004])
                    R=Rotation.from_quat(quat).as_matrix()
                    tip=np.array([.002,-.003,.001])
                    point=PointStamped();point.header=base.header
                    point.point.x,point.point.y,point.point.z=tip+R@F[:3,:3]@offset
                    bag.write('/point',point,stamp)
                    expected.append(tip)
                # Within the MEASURE window but outside the tight feedback tolerance.
                point.header.stamp=rospy.Time.from_sec(10.011)
                t=point.header.stamp.to_sec()
                qvals={f'back_arm_joint{i}':v for i,v in enumerate([.2+t*.1,-1.5,-.9],1)}
                F=model.fk(model.configuration(qvals),[.006,-.004])
                R=Rotation.from_euler('xyz',[.1,-.2,t]).as_matrix()
                point.point.x,point.point.y,point.point.z=tip+R@F[:3,:3]@offset
                bag.write('/point',point,point.header.stamp)
            report=analysis.evaluate_bag(root/'test.bag',root/'result.yaml',['/point'],tolerance=.005)
            self.assertEqual(report['accepted_points'],10)
            self.assertEqual(sum(report['rejected_points'].values()),1)
            actual=[r['tip_world_m'] for r in report['corrected_samples']]
            np.testing.assert_allclose(actual,expected[:10],atol=1e-12)
            self.assertAlmostEqual(report['calibrated']['all_position']['rms'],np.sqrt(14),places=8)
            self.assertGreater(report['raw_same_timestamps']['all_position']['rms'],20)
            json.dumps(report,allow_nan=False)
            interpolated=analysis.evaluate_bag(root/'test.bag',root/'result.yaml',['/point'],tolerance=.02)
            self.assertEqual(interpolated['accepted_points'],11)
            motion=analysis.evaluate_bag(root/'test.bag',root/'result.yaml',['/point'],
                                         tolerance=.02,include_motion=True)
            self.assertEqual(motion['accepted_points'],12)
            self.assertEqual(motion['measurement_points'],11)
            self.assertEqual(len(motion['published_targets']),11)
            self.assertEqual(motion['observation_scope'],'target_publication')
            self.assertEqual(motion['calibrated']['all_position']['samples'],11)
            for row in interpolated['corrected_samples']:
                np.testing.assert_allclose(row['tip_world_m'],tip,atol=1e-10)

    def test_no_extrapolation(self):
        for stamp in [-1,2,.4]:
            with self.assertRaises(ValueError):
                analysis.bracket(np.array([0.,1.]),stamp,.1)


if __name__=='__main__':
    unittest.main()
