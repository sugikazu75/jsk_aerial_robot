#!/usr/bin/env python3
"""Evaluate independent PointStamped observations with a saved schema-2 calibration.

No master or robot connection. No calibration parameters are fitted to the bag.
"""
import argparse
from collections import defaultdict
from datetime import datetime
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from gimbalrotor.mocap_hand_calibration import HandModel, transform
# catkin devel relays do not export functions when imported as modules.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from compare_hand_accuracy_bags import evaluate, measurement_windows, vector_stats


def bracket(times, stamp, tolerance):
    """Require bracketing observations, bounded on BOTH sides; no extrapolation."""
    i = int(np.searchsorted(times, stamp))
    if i < len(times) and times[i] == stamp:
        return i, i, 0.
    if i == 0 or i == len(times):
        raise ValueError("outside feedback range")
    if max(stamp-times[i-1], times[i]-stamp) > tolerance:
        raise ValueError("feedback gap exceeds tolerance")
    return i-1, i, (stamp-times[i-1])/(times[i]-times[i-1])


def history(rows):
    # Repeated messages at an identical stamp must agree.
    saved = {}
    for stamp, value in rows:
        value = np.asarray(value, float)
        if stamp in saved and not np.allclose(saved[stamp], value, atol=1e-12, rtol=0):
            raise ValueError("conflicting feedback at the same timestamp")
        saved[stamp] = value
    times = np.array(sorted(saved))
    return times, [saved[t] for t in times]


def evaluate_bag(bag_path, calibration_path, point_topics, ns='/gimbalrotor',
                 base_topic=None, joint_topic=None, tolerance=.05, sample_gap=.15, include_motion=False):
    import rosbag
    calibration_path = Path(calibration_path).expanduser().resolve()
    result = yaml.safe_load(calibration_path.read_text())
    if result.get('schema') != 2:
        raise ValueError('expected position calibration schema 2')
    urdf_path = calibration_path.parent/'original_robot.urdf'
    if not urdf_path.exists():
        urdf_path = Path(result['original_urdf_file']).expanduser()
    urdf = urdf_path.read_text()
    if hashlib.sha256(urdf.encode()).hexdigest() != result['urdf_sha256']:
        raise ValueError('calibration URDF hash mismatch')
    model = HandModel(urdf, result['base_frame'], result['tip_frame'])
    base_topic = base_topic or result['base_pose_topic']
    joint_topic = joint_topic or result['joint_states_topic']
    sample_topic = ns.rstrip('/')+'/hand_accuracy_test/sample'
    target_topic = ns.rstrip('/')+'/hand_accuracy_test/target_pose'
    points, bases, samples, targets = [], [], [], []
    joints = defaultdict(list)
    if not point_topics or len(set(point_topics)) != len(point_topics):
        raise ValueError('specify unique topics of the SAME physical hand marker')
    bag_path = Path(bag_path).expanduser().resolve()
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, receipt in bag.read_messages(topics=point_topics+[base_topic, joint_topic, sample_topic, target_topic]):
            if topic == sample_topic:
                samples.append(json.loads(msg.data))
                continue
            stamp = msg.header.stamp.to_sec()
            if stamp <= 0:
                raise ValueError(f'{topic}: zero header stamp')
            if topic == target_topic:
                if msg._type != 'geometry_msgs/PoseStamped' or msg.header.frame_id.lstrip('/') != result['world_frame']:
                    raise ValueError('published target must be PoseStamped in the calibration world frame')
                p = msg.pose.position
                targets.append([stamp,p.x,p.y,p.z])
                continue
            if topic == joint_topic:
                for name, value in zip(msg.name, msg.position):
                    if name in model.indices and np.isfinite(value):
                        joints[name].append((stamp, value))
                continue
            if msg.header.frame_id.lstrip('/') != result['world_frame']:
                raise ValueError(f'{topic}: world frame differs from calibration')
            if topic == base_topic:
                if msg._type != 'geometry_msgs/PoseStamped':
                    raise ValueError('base topic must be PoseStamped of the calibrated base marker')
                p, q = msg.pose.position, msg.pose.orientation
                T = transform([p.x,p.y,p.z], [q.x,q.y,q.z,q.w])
                bases.append((stamp, T.ravel()))
            else:
                if msg._type != 'geometry_msgs/PointStamped':
                    raise ValueError('hand topic must be PointStamped')
                xyz = np.array([msg.point.x,msg.point.y,msg.point.z])
                if not np.isfinite(xyz).all():
                    raise ValueError('nonfinite hand point')
                points.append((stamp, xyz, topic))
    samples.sort(key=lambda s:s['t'])
    windows = measurement_windows(samples, sample_gap)
    if not windows or not points or not bases:
        raise ValueError('missing MEASURE windows, hand points or base mocap')
    points.sort(key=lambda p:p[0])
    if len({p[0] for p in points}) != len(points):
        raise ValueError('overlapping marker topics or duplicate point timestamps')
    bt, bv = history(bases)
    bv = np.array(bv).reshape(-1,4,4)
    rotations = Rotation.from_matrix(bv[:,:3,:3])
    slerp = Slerp(bt, rotations) if len(bt) > 1 else None
    # Only encoder joints on the base->tip path affect the marker rotation.
    # The fixed-base model's back arm has three revolute joints.
    required = ['back_arm_joint%d'%i for i in (1,2,3)]
    jhist = {n:history(joints[n]) for n in required}
    if any(not len(t) for t,v in jhist.values()):
        raise ValueError('missing measured back-arm joint feedback')
    extrinsic = transform(**result['base_marker_to_base'])
    offset = np.asarray(result['tip_to_marker_xyz_m'])
    targets.sort(key=lambda p:p[0])
    observation_windows = windows
    if include_motion:
        if not targets:
            raise ValueError('include_motion requires published target_pose messages')
        observation_windows = [dict(start=targets[0][0], end=np.nextafter(targets[-1][0], np.inf))]
    corrected, raw, paired_raw = [], [], []
    rejected = defaultdict(int)
    rows = []
    for stamp, point, topic in points:
        if not any(w['start'] <= stamp < w['end'] for w in observation_windows):
            continue
        raw.append((stamp,point,topic))
        try:
            a,b,u = bracket(bt,stamp,tolerance)
            R = rotations[a].as_matrix() if a == b else slerp([stamp]).as_matrix()[0]
            values = {}
            for name,(jt,jv) in jhist.items():
                i,j,v = bracket(jt,stamp,tolerance)
                values[name] = float((1-v)*jv[i]+v*jv[j])
        except ValueError as error:
            rejected[str(error)] += 1
            continue
        F = model.fk(model.configuration(values), result['length_corrections_m'])
        # Subtract ONLY the rotated mount offset, retaining measured translation.
        tip = point - R @ extrinsic[:3,:3] @ F[:3,:3] @ offset
        corrected.append((stamp,tip,topic))
        paired_raw.append((stamp,point,topic))
        rows.append(dict(stamp=stamp,topic=topic,marker_world_m=point.tolist(),tip_world_m=tip.tolist()))
    if not corrected:
        raise ValueError('no synchronized measured points in MEASURE intervals')
    config = dict(label=bag_path.stem,max_sample_gap=sample_gap)
    def summary(data):
        summary = evaluate(config,samples,data,windows,[])
        for key, select in [('all_position', lambda i:i >= 0), ('return_position', lambda i:i < 0)]:
            errors = [(point-w['goal'])*1000 for w in windows if select(w['index'])
                      for stamp,point,_ in data if w['start'] <= stamp < w['end']]
            summary[key] = vector_stats(errors)
        return summary
    return dict(schema=1, bag=str(bag_path), calibration=str(calibration_path),
                calibration_sha256=hashlib.sha256(calibration_path.read_bytes()).hexdigest(),
                urdf_sha256=result['urdf_sha256'], base_pose_topic=base_topic,
                joint_states_topic=joint_topic, point_topics=point_topics,
                feedback_tolerance_s=tolerance,max_sample_gap_s=sample_gap,
                observation_scope='target_publication' if include_motion else 'measure_only',
                input_points=len(raw),
                measurement_points=sum(any(w['start'] <= t < w['end'] for w in windows) for t,_,_ in raw),
                accepted_points=len(corrected),rejected_points=dict(rejected),
                method='measured point minus mount rotated by base mocap and encoder FK; no bag fitting',
                calibrated=summary(corrected),raw_same_timestamps=summary(paired_raw),raw_all=summary(raw),
                corrected_samples=rows, published_targets=targets,
                plot_samples=[{k:s[k] for k in ('t','phase','index','rep')} for s in samples])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path)
    parser.add_argument('--bag-dir', type=Path, default=Path.home()/'bagdata'/
                        (datetime.now().strftime('%Y%m%d')+'_quad_dual_arm_ik'))
    parser.add_argument('--list', action='store_true', help='list point topics in the selected bags')
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--point-topic', action='append', default=[])
    parser.add_argument('--ns', default='/gimbalrotor')
    parser.add_argument('--base-topic')
    parser.add_argument('--joint-topic')
    parser.add_argument('--feedback-tolerance', type=float, default=.05)
    parser.add_argument('--sample-gap', type=float, default=.15)
    parser.add_argument('--out', type=Path, default=Path('calibrated_hand_evaluation'))
    args = parser.parse_args()
    bags = [args.bag] if args.bag else sorted(args.bag_dir.expanduser().glob('*.bag'))
    if not bags:
        parser.error('no bags found')
    if args.list:
        import rosbag
        for path in bags:
            with rosbag.Bag(str(path), skip_index=True) as bag:
                print(path)
                for topic, info in bag.get_type_and_topic_info().topics.items():
                    if info.msg_type == 'geometry_msgs/PointStamped':
                        print(' ',topic,info.message_count)
        return
    if not args.bag or not args.calibration or not args.point_topic:
        parser.error('evaluation requires --bag, --calibration and --point-topic; choose marker explicitly per bag')
    if min(args.feedback_tolerance,args.sample_gap) <= 0:
        parser.error('time tolerances must be positive')
    result = evaluate_bag(args.bag,args.calibration,args.point_topic,args.ns,args.base_topic,
                          args.joint_topic,args.feedback_tolerance,args.sample_gap)
    args.out.mkdir(parents=True,exist_ok=True)
    path = args.out/(args.bag.stem+'.json')
    path.write_text(json.dumps(result,indent=2,allow_nan=False))
    print(path)
    print('Accepted',result['accepted_points'],'/',result['measurement_points'],
          'points; rejected:',result['rejected_points'])
    for target in result['calibrated']['targets']:
        print('target',target['index'],'position [mm]:',target['position'])


if __name__ == '__main__':
    main()
