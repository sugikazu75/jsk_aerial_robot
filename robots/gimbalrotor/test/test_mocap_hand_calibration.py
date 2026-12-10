#!/usr/bin/env python3
"""Synthetic independently constructed physical URDF and degenerate/noisy samples."""
import os
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import pinocchio as pin
import rospkg
from scipy.spatial.transform import Rotation
import xacro
import yaml
from gimbalrotor.mocap_hand_calibration import check_back_arm_joint1, HandModel, Observation, fit_positions, fit, smooth_segment, transform, WorkingArmCollision


class CalibrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package=Path(rospkg.RosPack().get_path('gimbalrotor'))
        cls.urdf=xacro.process_file(str(package/'robots/quad_with_dual_arm/gimbalrotor.urdf.xacro')).toxml()
        cls.config=yaml.safe_load((Path(os.environ.get('CALIBRATION_SOURCE',str(package)))/
                                  'config/quad_with_dual_arm/back_arm_mocap_calibration.yaml').read_text())

    def data(self,noise=0.,degenerate=False):
        model=HandModel(self.urdf)
        lengths=[.006,-.004]
        root=ET.fromstring(self.urdf)
        for name,delta in zip(model.length_joints,lengths):
            node=root.find("./joint[@name='%s']/origin" % name)
            xyz=np.fromstring(node.get('xyz'),sep=' ')
            xyz[0]+=delta
            node.set('xyz',' '.join(map(str,xyz)))
        physical=pin.buildModelFromXML(ET.tostring(root,encoding='unicode'))
        pdata=physical.createData()
        mount=transform([.04,.015,-.02],Rotation.from_euler('xyz',[.3,-.2,.4]).as_quat())
        base_extrinsic=transform([.02,-.01,.03],Rotation.from_euler('xyz',[.1,.08,-.15]).as_quat())
        rng=np.random.default_rng(1729)
        samples=[]
        for k,angles in enumerate(self.config['poses']):
            if degenerate:
                angles=self.config['poses'][0]
            q=model.configuration({f'back_arm_joint{i}':v for i,v in enumerate(angles,1)})
            pin.framesForwardKinematics(physical,pdata,q)
            F=(pdata.oMf[physical.getFrameId('fc')].inverse()*pdata.oMf[physical.getFrameId('back_arm_end_effector')]).homogeneous
            W_B=transform(rng.normal(0,.1,3),Rotation.from_rotvec(rng.normal(0,.2,3)).as_quat())
            W_base_marker=W_B@np.linalg.inv(base_extrinsic)
            W_hand_marker=W_B@F@mount
            W_hand_marker[:3,3]+=rng.normal(0,noise,3)
            W_hand_marker[:3,:3]=W_hand_marker[:3,:3]@Rotation.from_rotvec(rng.normal(0,noise,3)).as_matrix()
            Z=np.linalg.inv(W_base_marker@base_extrinsic)@W_hand_marker
            samples.append(Observation(q,Z,k))
        return model,samples,lengths,mount

    def test_point_only_recovery_and_holdout(self):
        model,samples,lengths,mount=self.data()
        # Marker orientation is unavailable and must not influence the fit.
        for sample in samples:
            sample.marker_in_base[:3,:3] = np.eye(3)
        result=fit_positions(model,samples)
        np.testing.assert_allclose(result['length_corrections_m'],lengths,atol=1e-7)
        np.testing.assert_allclose(result['tip_to_marker_xyz_m'],mount[:3,3],atol=1e-7)
        self.assertLess(result['validation']['position_rmse_m'],1e-7)
        for k in (3,7,11):
            samples[k].marker_in_base[:3,3] += [.03,.02,-.01]
        result=fit_positions(model,samples)
        np.testing.assert_allclose(result['length_corrections_m'],lengths,atol=1e-7)
        self.assertGreater(result['validation']['position_rmse_m'],.03)

    def test_point_only_degenerate_rejected(self):
        model,samples,_,_=self.data(degenerate=True)
        with self.assertRaisesRegex(ValueError,'excitation|unobservable'):
            fit_positions(model,samples)

    def test_recover_lengths_and_mount(self):
        model,samples,lengths,mount=self.data()
        result=fit(model,samples)
        np.testing.assert_allclose(result['length_corrections_m'],lengths,atol=1e-7)
        np.testing.assert_allclose(transform(**result['tip_to_marker']),mount,atol=1e-7)
        np.testing.assert_allclose(transform(**result['marker_to_tip'])@mount,np.eye(4),atol=1e-7)
        self.assertLess(result['validation']['position_rmse_m'],1e-7)
        self.assertGreater(result['nominal_validation']['position_rmse_m'],.001)
        corrected=HandModel(model.corrected_urdf(lengths))
        np.testing.assert_allclose(corrected.fk(samples[3].q,[0,0]),model.fk(samples[3].q,lengths),atol=1e-10)

    def test_noise_and_validation(self):
        model,samples,lengths,_=self.data(noise=.0001)
        result=fit(model,samples)
        np.testing.assert_allclose(result['length_corrections_m'],lengths,atol=.001)
        self.assertEqual(result['validation']['samples'],3)
        self.assertLess(result['validation']['position_rmse_m'],.001)
        self.assertEqual(len(result['validation']['rmse_components']),6)
        self.assertGreater(result['nominal_validation']['position_rmse_m'],result['validation']['position_rmse_m'])

    def test_validation_is_not_used_to_fit(self):
        model,samples,lengths,_=self.data()
        for k in (3,7,11):
            samples[k].marker_in_base[:3,3] += [.03,.02,-.01]
        result=fit(model,samples)
        np.testing.assert_allclose(result['length_corrections_m'],lengths,atol=1e-7)
        self.assertGreater(result['validation']['position_rmse_m'],.03)
        self.assertEqual(len(result['nominal_per_pose']),12)

    def test_degenerate_poses_rejected(self):
        model,samples,_,_=self.data(degenerate=True)
        with self.assertRaisesRegex(ValueError,'excitation|unobservable'):
            fit(model,samples)

    def test_not_enough_poses(self):
        model,samples,_,_=self.data()
        with self.assertRaises(ValueError):
            fit(model,samples[:7])

    def test_bound_rejected(self):
        model,samples,_,_=self.data()
        with self.assertRaisesRegex(ValueError,'bound'):
            fit(model,samples,length_bound=.001)

    def test_motion_limits(self):
        points,dt=smooth_segment([.6,-2.4,-.85],[.1,-1.5,-1.6],.2,.5,100)
        np.testing.assert_allclose(points[0],[.6,-2.4,-.85])
        np.testing.assert_allclose(points[-1],[.1,-1.5,-1.6])
        self.assertLessEqual(np.abs(np.diff(points,axis=0)/dt).max(),.2+1e-6)
        self.assertLessEqual(np.abs(np.diff(points,n=2,axis=0)/dt**2).max(),.5+1e-6)

    def test_calibration_joint1_cap(self):
        check_back_arm_joint1(.5)
        for value in (.500001,.6,np.nan,np.inf):
            with self.assertRaisesRegex(ValueError,'<= 0.5 rad'):
                check_back_arm_joint1(value)
        self.assertLessEqual(max(p[0] for p in self.config['poses']),.45)

    def test_folded_hand_envelope_rejected(self):
        model=HandModel(self.urdf)
        collision=WorkingArmCollision(model,self.config['hand_collision_radius_m'])
        values={f'front_arm_joint{i}':v for i,v in enumerate([.6,-2.4,-.85],1)}
        values.update({f'back_arm_joint{i}':v for i,v in enumerate([.1,-2.2,-1.6],1)})
        blocked=collision.check(model.configuration(values),self.config['collision_margin_m'])
        self.assertTrue(any(set(pair)=={'back_arm_link1','back_arm_end_effector'} for pair in blocked))

    def test_default_path_self_collision(self):
        model=HandModel(self.urdf)
        collision=WorkingArmCollision(model, self.config['hand_collision_radius_m'])
        initial=[.4,-1.9,-.6]
        joints={f'{arm}_arm_joint{i}':v for arm in ('front','back') for i,v in enumerate(initial,1)}
        previous=initial
        for goal in self.config['poses']+[initial]:
            points,_=smooth_segment(previous,goal,.2,.5,50)
            for point in points:
                q=model.configuration(joints)
                for i,v in enumerate(point,1):
                    q[model.indices[f'back_arm_joint{i}']]=v
                    self.assertGreaterEqual(v,model.model.lowerPositionLimit[model.indices[f'back_arm_joint{i}']]-1e-6)
                self.assertEqual(collision.check(q,self.config['collision_margin_m']),[])
            previous=goal


if __name__=='__main__':
    unittest.main()
