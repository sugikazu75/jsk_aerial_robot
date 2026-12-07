# gimbalrotor

既存の双腕機は `airframe:=quad_with_dual_arm` で `variant:=default` を使用します。サーボ・飛行制御・全身制御・ナビゲーションの機体別設定は `config/quad_with_dual_arm/default/`、モータ設定は `config/quad_with_dual_arm/MotorInfo.yaml` にあります。動作生成や実験の設定は従来のパスを使用し、軌道はvariantごとに保存します。飛行機能は `develop/grape_rebase`、動作固有の機能はそれをマージした `develop/dual_arm_perching` で管理します。

[English](README.md)

ロータをジンバルで傾けられるマルチロータです。機体は `robots/<airframe>/` にあります。このページでは `quad_with_dual_arm`(ジンバル付きロータ 4 つ、3 自由度のピッチアーム 2 本、前アームにフックモジュール)と、そのぶら下がり止まり(perching)動作を扱います。

## 起動

```bash
# 実機
roslaunch gimbalrotor bringup.launch airframe:=quad_with_dual_arm
# シミュレーション(Gazebo)
roslaunch gimbalrotor bringup.launch airframe:=quad_with_dual_arm real_machine:=false simulation:=true headless:=false
# シミュレーション(MuJoCo、止まり動作用のバーつき)
roslaunch gimbalrotor bringup.launch airframe:=quad_with_dual_arm real_machine:=false simulation:=true headless:=false \
  mujoco:=true mujoco_world:=quad_with_dual_arm_perching
# ジョイスティック(/gimbalrotor/joy)
roslaunch aerial_robot_base joy_stick.launch robot_name:=gimbalrotor
```

MuJoCo モデル(`mujoco/quad_with_dual_arm/`)は、`config/mujoco_model.yaml` から `catkin build` で生成されます。ワールド `worlds/quad_with_dual_arm_perching.xml` はこのモデルを読み込み、初期状態は `worlds/quad_with_dual_arm_perching.yaml` で与えます。

## AR2026 最終実験: 支持下の把持から運搬・着陸まで

`~/paper/ar2026` の最終実験では、次の流れを使います。
これは実行手順であり、この一連の把持・運搬実験を実施済みという記録ではありません。

```text
計画・最適化 → 離陸・パーチング → 支持下で手先を全身IKテレオペ
→ グリッパで把持 → back_armを指定角へ移す → 計画フック姿勢へ復帰
→ 荷重をロータへ移す → unhook → 通常テレオペで運搬 → 開放 → 着陸
```

後腕を保持するための新しいunhook分岐は設けません。把持後も前後の腕が既存の離脱軌道に
従って動くことを許容します。グリッパの開閉指令はアームと別のグループなので、unhookは
グリッパの閉指令を上書きしません。

### 事前準備: 計画・最適化

下の「parallel_gripper の計画・最適化・確認」のコマンドで、
`parallel_gripper/trajectories/perching_motion_optimized.json` を作成し、RVizで確認します。
最適化は収束した出力を使用します。`--allow-stopped` は未収束候補の調査用で、実機用の
出力として扱いません。計画時の衝突ゼロの確認は、最適化後の衝突ゼロを保証しません。

把持後に指定する角度はback_armの3関節だけです。実験で使う値は未確定なので、下の指令値は
例として置いています。一方、**unhookの復帰先は最適化軌道の最初のフック接触フレーム**です。
その計画の初期値は `perching_motion.yaml` の `hang_rear_joints`（現在は
`[0.0, 1.2, -1.2]` rad）で、最適化後の実際の復帰角はJSONで決まります。
把持後の指定角とunhookの復帰角は別でよく、unhook中にback_armが再度動くことを許容します。
新しい保持モードや分岐パラメータは追加しません。

各端末でワークスペースを読み込み、軌道を使う端末では次も設定します。

```bash
source /home/sugihara/ros/grape_ws/devel/setup.bash
trajectory_dir="$(rospack find gimbalrotor)/config/quad_with_dual_arm/parallel_gripper/trajectories"
trajectory_file="$trajectory_dir/perching_motion_optimized.json"
```

### 1. 実機起動と記録

```bash
# 実機、グリッパ付き、接触を扱う全身制御器
roslaunch gimbalrotor bringup.launch airframe:=quad_with_dual_arm \
  variant:=parallel_gripper whole_body:=true real_machine:=true simulation:=false
```

別端末でジョイスティックと記録を起動します。

```bash
roslaunch aerial_robot_base joy_stick.launch robot_name:=gimbalrotor
# 記録用の別端末。カメラ動画は別途収録する
rosrun gimbalrotor rosbag_record.sh ar2026_grasp_transport
```

以下の開度の単位は**片側の移動量[m]**です。`0.045`で両指間90 mm、`0.0`が閉側目標です。
`back_arm_gripper_joint1`だけを駆動し、もう一方の指はmimicします。
離陸前は計画に合わせて片側5 mmにします。

```bash
rosservice call /gimbalrotor/gripper/torque_enable 'data: true'
rostopic pub -1 /gimbalrotor/gripper_ctrl sensor_msgs/JointState \
  '{name: [back_arm_gripper_joint1], position: [0.005]}'
```

### 2. パーチングして保持

```bash
rosrun gimbalrotor perching_task.py __ns:=gimbalrotor \
  _trajectory_file:="$trajectory_file" _takeoff:=true _after_hook:=stop
```

このコマンドが離陸とパーチングを行います。すでにホバリング中なら `_takeoff:=false` にします。
「Hooked on the bar?」でフックの成立を確認してR1を押します。トピックでも同じ操作ができます。

```bash
rostopic pub -1 /gimbalrotor/perching_task/ok std_msgs/Empty '{}'
```

フック接触を有効にして姿勢を保持し、`perching_task`が終了してから次へ進みます。
グリッパ付きでも、既定の軌道参照先は `default` なので `_trajectory_file` を毎回明示します。

### 3. 支持下で手先を操作して把持

```bash
# フック接触は前段で有効化済み
rosrun gimbalrotor hanging_teleop.py __ns:=gimbalrotor _activate_hook:=false
```

L1を押しながら、左スティック上下で前後、右スティック上下で高さ、右スティック左右で
手先の向きを指令します。機体と両腕を使った全身IKが目標を追従します。
RVizのInteractiveMarkersは `/gimbalrotor/hanging_teleop/target_marker/update` を表示します。
目標はアーム面内に射影され、現在の目標フレームは `back_arm_end_effector`（グリッパ取付部）です。
把持中心そのものではないため、対象への位置合わせではグリッパ先端までのオフセットを考慮します。

接近前に対象に合わせてグリッパを開き、位置合わせ後に閉じます。下記の開度は例です。

```bash
# 開く（最大開度の例）
rostopic pub -1 /gimbalrotor/gripper_ctrl sensor_msgs/JointState \
  '{name: [back_arm_gripper_joint1], position: [0.045]}'
# 対象へ位置合わせ後、閉じる
rostopic pub -1 /gimbalrotor/gripper_ctrl sensor_msgs/JointState \
  '{name: [back_arm_gripper_joint1], position: [0.0]}'
```

把持成立はオペレータが確認します。閉側指令を送るだけでは把持判定になりません。

### 4. back_armを指定角へ移す

把持したままIKテレオペを終了し、既存のアーム指令トピックへback_armの3関節だけを送ります。
`hanging_teleop`を残すと全身IKが同じ関節に指令を送り続けるため、先に停止します。

```bash
rosnode kill /gimbalrotor/hanging_teleop
# positionは例。実験用の指定角[rad]に置き換える
rostopic pub -1 /gimbalrotor/arm_joints_ctrl sensor_msgs/JointState \
  '{name: [back_arm_joint1, back_arm_joint2, back_arm_joint3], position: [0.0, 1.2, -1.2]}'
# 関節名とpositionを対応させ、実測が目標に到達したことを確認する
rostopic echo -n 1 /gimbalrotor/joint_states
```

このトピックは位置目標を直接送るもので、支持点拘束付きの補間軌道を作る機能ではありません。
この区間は全身IKによる手先追従を終了し、全身制御器のフック接触と最後の機体目標を維持します。
グリッパ指令は変更しません。指定角とそこまでの移行動作は実験姿勢で確認する必要があります。

### 5. 計画姿勢へ戻してunhook

```bash
rosrun gimbalrotor unhook.py __ns:=gimbalrotor _trajectory_file:="$trajectory_file"
```

動作ノードの停止・切り替えはオペレータが管理します。`unhook.py`は他ノードの停止や
Publisherの消滅待ちを行いません。前段で`hanging_teleop`を終了した状態で起動します。
前後アームを含む計画フック姿勢へ速度制限付きで戻し、実測の収束後にフック接触を解除します。
荷重移行待ちの後、接近軌道を逆再生して終了します。**back_armもこの間に動きます**。
このコマンドは前段の指定角を保持する処理ではありません。別のアーム指令を同時には送信しません。

この手順では `hanging_teleop` のL1+R1による別の離脱操作は使いません。
そちらは手先をテレオペ開始時へ戻して機体を平行移動する処理であり、
ここで使用する最適化軌道への復帰・逆再生とは異なります。

### 6. 運搬・開放・着陸

`unhook complete`でノードが終了すると、ナビゲーションは最後のホバリング目標を保持します。
L1を離し、通常のジョイスティック操縦でバーから離れて運搬します。
アームは最後の目標を保持し、グリッパは閉側指令を維持します。
開放位置へ到達したら、対象に必要な開度を指令します。

```bash
rostopic pub -1 /gimbalrotor/gripper_ctrl sensor_msgs/JointState \
  '{name: [back_arm_gripper_joint1], position: [0.045]}'
```

その後はジョイスティックで着陸します。明示的な着陸トピックを使う場合は次です。

```bash
rostopic pub -1 /gimbalrotor/teleop_command/land std_msgs/Empty '{}'
```

現在の機体URDFと事前の軌道検証には把持物の質量・形状を含めていません。
記録時には対象、把持・開放の時刻、使用した軌道、実際の開度も残します。

## 止まり動作: 計画 → 最適化 → 実行

| 手順 | コマンド | パラメータ | 出力 |
|---|---|---|---|
| 1. 計画 | `rosrun gimbalrotor plan_perching_motion.py` | `config/quad_with_dual_arm/perching_motion.yaml` | `config/quad_with_dual_arm/default/trajectories/perching_motion.json`(+ `.png`) |
| 2. 最適化 | `rosrun aerial_to_solver optimize_trajectory.py <1 の json>` | `aerial_to_solver/config/optimize_trajectory.yaml` | `perching_motion_optimized.json`(+ `.png`) |
| 3. 確認 | `roslaunch gimbalrotor perching_motion.launch trajectory_file:=<json>` | launch の引数 | RViz で再生 |
| 4. 実行 | `rosrun gimbalrotor perching_task.py __ns:=gimbalrotor [_takeoff:=true]` | `config/quad_with_dual_arm/follow_trajectory.yaml`、`perching_task.yaml` | ロボット(シミュレーションまたは実機) |

パラメータはすべて各 YAML にあり、個別に上書きできます。手順 1・2 は `--key value`、手順 4 は `_key:=value` で上書きします。手順 2 の詳細は `aerial_to_solver/README.ja.md` を見てください。

### スクリプト

`scripts/` は `planning/`（軌道計画）、`execution/`（軌道実行とタスク）、
`visualization/`（RViz 表示）、`simulation/`（MuJoCo モデルとワールド生成）に分けています。
`rosrun gimbalrotor <スクリプト名>.py` の呼び方は変わりません。

**`plan_perching_motion.py`** はバーまでの飛行を衝突判定付きで探索し、フック接触、ぶら下がり、離脱を IK で作ります。各フレームのロータ推力と接触力も静力学で計算し、JSON 軌道と、`--no-plot` を指定しなければ図を出力します。ROS master なしで実行できます。シーン、制約、時間配分、出力先は `perching_motion.yaml` にあり、コマンドラインで個別に上書きできます。衝突や静力学の失敗は集計して表示しますが、確認用の軌道出力は続けます。

**`trajectory_playback.py`** は計画または最適化した JSON 軌道から、ルートの TF、関節状態、ロータ推力、接触レンチ、接触状態で色分けした経路を RViz 向けに配信します。ロボットへの指令は送りません。`perching_motion.launch` から起動でき、再生速度、繰り返し、停止時間は `~speed`、`~loop`、`~pause` で設定します。

**`follow_trajectory.py`** は軌道ファイルの重心、機体姿勢、アーム関節の目標をロボットに送ります。必要ならモータ始動と離陸を行い、最初のフレームへ移動して静止したあと、`~end_frame` まで再生してその姿勢を保持します。接触の成否は判断せず、制御器の接触も切り替えません。ファイル、速度、送信周期、初期移動は `follow_trajectory.yaml` で設定します。ファイル中の推力とジンバル角は送信しません。

**`perching_task.py`** は同じ軌道追従に、フック接近前の収束待ち、低速接近、オペレータの OK/NG、接触の切り替え、その後の軌道再生を加えた SMACH の状態遷移です。NG のときは目標送信を止めて手動操縦に移り、接近開始点へ戻って再試行できます。判断と切り替えは `perching_task.yaml` で設定します。`after_hook: stop` ならフックを掛けた姿勢で終え、次のタスクへ引き継げます。パーチングしてそのまま離脱するだけなら `after_hook: unhook` を与えます。フック接触を有効にしてフックを掛けた姿勢を保持し、オペレータの OK で接触を無効にしてアプローチを逆再生し、フックをバーから抜いて終了します(その後はテレオペ)。

```bash
rosrun gimbalrotor perching_task.py __ns:=gimbalrotor _after_hook:=unhook
```

**`hanging_teleop.py`** は RViz の Interactive Marker または `~target` (`PoseStamped`) から後ろの手先目標を受けます。全身 IK で前アームのフックをバー上に保ちながら、ルート、機体ピッチ、両アームを動かし、関節・トルク・衝突の制約を考慮します。重心、姿勢、アーム関節の目標を `~rate` で送り、速度、制限、IK の重みは `hanging_teleop.yaml` で設定します。

**`contact_wrench_visualizer.py`** は全身制御器が公開する各接触力を購読し、接触設定から接触フレームの TF を配信し、RViz 用の `~contact` に力を再配信します。制御指令は出さず、`bringup.launch` から起動されます。


軌道の生成先は `config/quad_with_dual_arm/<variant>/trajectories/` です。
`--variant` はモデルと出力先を同時に切り替えます。`--output` で任意の出力先も指定できます。

```bash
rosrun gimbalrotor plan_perching_motion.py --variant parallel_gripper
roslaunch gimbalrotor perching_motion.launch variant:=parallel_gripper
```

最適化後の軌道も同じ variant のディレクトリへ保存してください。
実行ノードの設定ファイルは既定で `default` の軌道を参照します。他の variant では
`_trajectory_file:=package://gimbalrotor/config/quad_with_dual_arm/<variant>/trajectories/perching_motion_optimized.json`
で切り替えます。

### parallel_gripper の計画・最適化・確認

ビルド済みワークスペースを読み込み、次の順に実行します。計画・最適化に ROS master は不要です。

```bash
source /home/sugihara/ros/grape_ws/devel/setup.bash
trajectory_dir="$(rospack find gimbalrotor)/config/quad_with_dual_arm/parallel_gripper/trajectories"

# 1. グリッパ搭載モデルで軌道計画
rosrun gimbalrotor plan_perching_motion.py --variant parallel_gripper

# 2. 計画軌道を初期解として最適化
rosrun aerial_to_solver optimize_trajectory.py \
  "$trajectory_dir/perching_motion.json" \
  --output "$trajectory_dir/perching_motion_optimized.json"

# 3. 最適化した軌道を同じ variant のモデルで RViz 再生
roslaunch gimbalrotor perching_motion.launch variant:=parallel_gripper \
  trajectory_file:="$trajectory_dir/perching_motion_optimized.json"
```

計画は `perching_motion.json`・`.png` と、variant を展開済みの `perching_motion.urdf` を保存します。
JSON の `robot` はこの URDF を参照するため、最適化側に `--variant` を渡す必要はありません。
最適化後の JSON も同じ URDF を参照するので、軌道と一緒に保持してください。
最適化の図は `perching_motion_optimized.png` に保存されます。
計画条件は `config/quad_with_dual_arm/perching_motion.yaml`、最適化条件は
`aerial_to_solver/config/optimize_trajectory.yaml` です。各スクリプトの `--config` で変更できます。
計画時の衝突・静力学の失敗集計と、最適化の収束・接触誤差を確認してから使用してください。

共通の計画条件は `config/quad_with_dual_arm/perching_motion.yaml` に設定しています。
初期の自己干渉を避けるため、両腕の折り畳み角は `[0.6, -2.1, -0.85]` rad、
グリッパの開度は片側 `0.005` m（両指間10 mm）です。グリッパなしの variant では開度は使いません。
離脱は `unhook_distance: 0.18` m、`unhook_drop: -0.02` m とし、機体を少し上げながらフックを抜きます。
負の `unhook_drop` は上昇の指定です。衝突確認の `resolution` は `0.002` にしています。
指は計画中に動かさず、JSON の `fixed_joints` に開度を保存して最適化・RViz再生でも維持します。
MuJoCo初期状態とシミュレーション用サーボ初期値もこの姿勢に合わせています。
実機で実行する場合もグリッパを同じ開度に合わせてください。軌道実行ノードはグリッパを開閉しません。

`seed: 1`、経路短縮ありの全計画を両variantで実行し、次を確認しました。

| variant | フレーム数 | 全フェーズの衝突フレーム | 静力学未解決 | 離脱時の最大IK位置誤差 |
| --- | ---: | ---: | ---: | ---: |
| `default` | 516 | 0 | 0 | 4.2 mm |
| `parallel_gripper` | 580 | 0 | 0 | 6.5 mm |

この確認は計画軌道に対するものです。最適化後の軌道は別途確認してください。

### 1. 計画(`perching_motion.yaml`)

コマンド用スクリプトは動作の各段階と軌道ファイル出力を定義します。パーチング固有のフレーム、IK タスク、接触方針は `src/gimbalrotor/perching_model.py`、タスク設定は `config/quad_with_dual_arm/perching_motion.yaml` に置きます。共通の IK、自由浮遊ベースの運動学、衝突シーン、軌道補間、静力学の基本処理は `aerial_motion_planning` パッケージに置き、ロータへの力配分と制約は `src/gimbalrotor/rotor_statics.py` に置きます。

動作の流れは、ホバリング → 飛行(RRTConnect)→ バーの手前で停止 → フックの開口部に沿って接近 → バーに荷重を移す → ぶら下がり(後アームは前に出した姿勢、`hang_rear_joints`)→ 荷重を戻す → 離脱、です。主なキーは次のとおりです。

- `bar_*`: シーン。`perching_motion.launch` と MuJoCo のワールドも同じ値にしてください。
- `start`、`hang_rear_joints`、`hook_tilt`、`approach`: タスク。
- `min_lift`、`max_effort_ratio`、`max_thrust_tilt`: 静力学(推力を上向きに保つ、トルクの余裕)。
- `reference_attitude`、`max_body_tilt`、`attitude_mask`、`attitude_weight`: IK と飛行での機体の姿勢。`attitude_mask` の各成分を 0 にすると、その軸を基準姿勢に固定します。
- `margin`、`bar_margin`: 飛行中の余裕(`bar_margin` はバーの上を越える前アームのもの)。
- `*_time`、`flight_*speed`: 時間配分(フレーム数 = 長さ × `rate`)。

### 4. 実行(`follow_trajectory.yaml`、`perching_task.yaml`)

#### 第1段階: フック手前までの変形飛行

```bash
rosrun gimbalrotor check_pre_hook_motion.py __ns:=gimbalrotor _takeoff:=true
```

既存のSMACHを `TAKEOFF → GO_TO_START → FLIGHT → PRE_HOOK_CHECK` まで実行します。最初の接触時刻から `approach_window` 秒前（現在の計画軌道では約11.4秒、228フレーム）の目標で停止し、重心位置・速度・アーム関節の収束を確認して終了します。フックへの接近や接触の有効化はしません。終了後もナビゲーションは最後の目標を保持するため、着陸は通常の操縦で行ってください。すでにホバリング中なら `_takeoff:=false` とします。既定では新しく計画した `perching_motion.json` を使い、`_trajectory_file:=...` で上書きできます。収束条件は `perching_task.yaml` にあります。

`perching_task.py` は SMACH の状態遷移です(`rosrun smach_viewer smach_viewer.py` で確認できます)。

```
TAKEOFF → GO_TO_START → FLIGHT → HOOK → JUDGE_HOOK ─OK→ AFTER_HOOK → succeeded
                                  ↑         │NG
                                RETURN ←OK─ TELEOP ─NG→ finished
```

- HOOK: バーの手前で、重心と関節が収束する(`converge_*`)まで待ちます。そのあと、接近を `approach_speed_scale` 倍速で流します。`converge_timeout` までに収束しなければ TELEOP に移ります。
- JUDGE_HOOK と TELEOP: オペレータの判断を待ちます。OK は R1(`ok_button`)、NG は R2(`ng_button`)です。トピックでも送れます。
  ```bash
  rostopic pub -1 /gimbalrotor/perching_task/ok std_msgs/Empty
  rostopic pub -1 /gimbalrotor/perching_task/ng std_msgs/Empty
  ```
- TELEOP: 目標を送らないので、スティックで操縦できます。OK を押すと、接近の開始点まで直線で戻ってやり直します。戻る前に、手動でフックをバーから外しておいてください。

`follow_trajectory.py` は指定フレームまでを再生するだけです。現行のサンプル軌道では最初の接触がフレーム 268 なので、接触前で止めるなら `_end_frame:=267` と指定できます。接近・収束待ち・オペレータの判断・接触の切り替えは `perching_task.py` にあり、その設定は `perching_task.yaml` (`_task_config:=...` で変更)に分けました。どちらも重心と姿勢を `uav/nav` に、アームの関節を `arm_joints_ctrl` に送ります。軌道ファイルの推力とジンバル角は使いません。

### 全身制御器(接触を考慮)

`bringup.launch whole_body:=true` で起動すると、gimbalrotor の制御器の配分を置き換えます。重心と姿勢の PID が求めるレンチを、全身の静力学の QP(摩擦円錐、関節トルクの上限、各ロータの最低揚力)で、ロータと有効な接触に配分します。接触が荷重を受けている間は、PID の積分を止めます。パラメータは `config/quad_with_dual_arm/default/GimbalrotorWholeBodyControl(_sim).yaml` の `controller/whole_body` にあり、接触の定義もここに書きます。接触は次のように切り替えます。

```bash
rosservice call /gimbalrotor/whole_body/contacts/hook_bar/activate true
```

有効にすると、`ramp_time` かけて荷重が移ります。`perching_task.py` はこれを自動で行います(`switch_contacts`)。フックはオペレータが成功を確認したとき、それ以外の接触は軌道ファイルで始まる・終わる時刻に切り替えます。

## ぶら下がり中の手先操作(全身 IK)

計画とぶら下がり操作の IK は、座標の範囲・マスク、任意の接触等式、任意の衝突確認を `aerial_motion_planning.ik.IKProblem` で共有します。計画では非線形最小二乗、操作では接触を厳密な等式にできる逐次 ProxQP を使います。点・方向・重心・トルクのタスクは各呼び出し側で指定します。

バーにぶら下がった状態で、`hanging_teleop.py` を使うと後ろのアームの手先を自由に動かせます。全身 IK(`src/gimbalrotor/hanging_ik.py`)はアームの面内で解きます。変数は、ルートの位置(機首方向と高さ)、機体のピッチ、アームの 6 関節です。フック点は等式制約でバー上に固定し、フックの角度と、フック直下の重心は重み付きのタスクとして保ちます。不等式制約は、関節の可動域、機体のピッチ(`max_pitch`)、後ろのアームの静的トルク(`max_effort_ratio`)、自己干渉です。届かない目標を与えると、手先は届く範囲で最も近い点で止まります。そのときもフックはバーから外れません。結果は毎周期、重心・姿勢・アーム関節の目標として送ります。

#### テレオペの実行手順(bringup 起動済み、ホバリング中)

1. バーまで飛んでフックを掛け、そこで止めます。
   ```bash
   rosrun gimbalrotor perching_task.py __ns:=gimbalrotor _after_hook:=stop
   ```
   計画した飛行を再生し、アプローチの手前で収束してから、ゆっくりバーに近づきます。「Hooked on the bar?」と聞かれたら R1(OK。`rostopic pub -1 /gimbalrotor/perching_task/ok std_msgs/Empty` でも可)を押します。フック接触が有効になり、フックを掛けた姿勢を保持したままノードが終了します。R2(NG)を押すとテレオペに移り、やり直せます。
2. 手先を動かします。
   ```bash
   rosrun gimbalrotor hanging_teleop.py __ns:=gimbalrotor
   ```
   ジョイスティック(L1 を押しながら。下記)、RViz のマーカー(InteractiveMarkers 表示を `/gimbalrotor/hanging_teleop/target_marker/update` に設定し、矢印をドラッグすると位置、リングを回すと向き)、またはトピックで目標を与えます。トピックの場合、手先の向きは orientation の x 軸で、位置も向きもアームの面に射影します。
   ```bash
   rostopic pub -1 /gimbalrotor/hanging_teleop/target geometry_msgs/PoseStamped \
     '{header: {frame_id: world}, pose: {position: {x: 0.6, y: 0.0, z: 0.7}, orientation: {y: 1.0, w: 0.0}}}'
   ```
3. バーから離れます。L1 と R1 を同時に 1 秒押し続けるか(`joy_unhook_button`、`joy_unhook_hold`)、次のトピックを送ります。
   ```bash
   rostopic pub -1 /gimbalrotor/hanging_teleop/unhook std_msgs/Empty
   ```
   IK で手先を開始時の位置(フックを掛けた姿勢)に戻します。次にフック接触を無効にし、`ramp_time` と `unhook_wait` の間その姿勢を保って、荷重を回転翼に戻します。最後に、姿勢を保ったままロボット全体をフックの開口に沿って `unhook_distance` だけ `unhook_speed` で動かします。計画のアプローチの逆向き(上へ、少し後ろへ)で、フックがバーから外れます。ノードはそこで終了し、ナビゲーションは最後の目標を保持します。着陸はジョイスティックで行います。手先が 30 秒以内に開始位置へ戻れない場合は、離脱せずに停止します(接触は有効のまま)。

IK はバーや環境との干渉を見ていません(見ているのは自己干渉だけです)。手先を前・上に出すと、IK は重心をフック直下に保つために機体をバーの方へ持ち上げることがあります。持ち上げ量は最大 0.3 m ほどで、プロペラがバーの数 cm 手前まで近づきます。手先が機体より上にあるときは、プロペラとバーの距離に注意してください。

ジョイスティックでは、L1 を押しながらスティックを動かします。左スティック上下で手先目標を機首方向に、右スティック上下で高さ方向に動かし、右スティック左右で手先の向きを回します。スティックをニュートラルに戻すか L1 を離すと、その時点の手先位置を目標にします。L1 を押している間、gimbalrotor のナビゲーションはスティックの飛行指令を 0 にする(`GimbalrotorNavigator::joyStickControl`)ので、重心は IK の指令だけで動きます。ボタンと軸は `hanging_teleop.yaml` の `joy_*`(PS4 の生のインデックス)で設定します。

フック点・アームの面・初期姿勢は、ノードを起動したときのロボットの状態から決めます。起動時には全身制御器のフック接触を有効にします(`activate_hook`)。パラメータ(速度、制限、IK の重み)は `config/quad_with_dual_arm/hanging_teleop.yaml` にあります。`~markers` には、フック点、IK の手先、IK の重心を表示します。

### 評価実験: バーの有無による手先精度の比較

途中で試験を中断してバーから離脱したい場合は、別ターミナルから独立したスクリプトを実行します。

```bash
rosrun gimbalrotor unhook.py __ns:=gimbalrotor
```

動作ノードの停止・切り替えはオペレータが管理します。`unhook.py`は他ノードを停止せず、Publisherの消滅も待ちません。精度試験の起動は不要で、試験側の緊急操作サービスやボタンにも依存しません。

その後、計画のフック姿勢へ速度を制限して戻り、実測の収束を確認して接触を解除し、ロータへの荷重移行を待ってアプローチを逆再生します。離脱位置で速度ゼロのホバリング指令を残して終了するので、続けてテレオペでバーから離れて着陸します。自動離陸・自動着陸は行いません。フィードバックの途切れでは進行を止め、収束タイムアウトや接触解除の失敗では再試行します。設定は `config/quad_with_dual_arm/unhook.yaml` です。

実行には現在の HOVER 状態と有効な計画ファイルが必要です。

両条件とも、`perching_task.py` で軌道ファイルの最初のフック接触フレーム(`start_frame: hook`)へ移動します。`hand_accuracy_test.py` は、既定では接触荷重が落ち着いた後の実測姿勢から IK を初期化し、後腕の手先を同じ世界座標の目標へ順に動かします(`start_from_measurement: true`)。フック点とアームの面も、その実測姿勢から決まります。両条件で目標リストを共通にし、初期姿勢の違いはログで確認します。

#### 評価実験の実行手順(bringup 起動済み、ホバリング中)

バーあり(ファイル名は `perching`):

1. テレオペと同じようにフックを掛けて止めます(「Hooked on the bar?」で R1)。
   ```bash
   rosrun gimbalrotor perching_task.py __ns:=gimbalrotor _after_hook:=stop
   ```
2. 目標を実行します。
   ```bash
   rosrun gimbalrotor hand_accuracy_test.py __ns:=gimbalrotor _contact:=true
   ```
   スクリプトはフック接触を有効にし、既存の指令を維持して荷重の移行を待ちます。その後、目標ごとに手先を動かし(MOVE、`settle_time` の SETTLE、`measure_time` の MEASURE)、最後に手先を実測の開始位置へ戻します。`finish: unhook`(既定)の場合は、続けて計画の開始フレームに収束させ、接触を無効にして荷重が回転翼に戻るのを待ち、アプローチを逆再生してフックをバーから抜きます。着陸はジョイスティックで行います。

バーなし(ファイル名は `hover`): バーを外し、接触を切り替えずに同じ動作をします。

目標に収束しなくても、`move_timeout`（既定 15 秒）で MOVE を終了し、SETTLE 3 秒・MEASURE 5 秒の後に次の目標へ進みます。記録直前だけフィードバックが古くなった場合は、その行を省いて続けます。起動時のフィードバックは 5 秒間（実時間）待ち直し、復旧しない場合や測定・IK・ファイル出力でエラーが起きた場合は、残りの試験を打ち切って `finish` に進みます。

`finish: unhook` では、計画姿勢への復帰を速度制限し、収束タイムアウトや接触解除サービスの失敗でノードを終了せず再試行します。新しい機体・CoG・関節フィードバックがない間は最後の指令を速度ゼロで保持し、接触解除や軌道の先送りをせず復旧を待ちます。接触解除に成功した後は、荷重移行待ちと逆アプローチを続けます。操縦者がホバリング以外の状態へ切り替えた場合と ROS 終了時には中断します。`return_to_start: false` でも unhook は実行します（省略されるのは測定用の手先復帰だけです）。

```bash
rosrun gimbalrotor perching_task.py __ns:=gimbalrotor _after_hook:=stop _switch_contacts:=false   # フック時フレームで R1
rosrun gimbalrotor hand_accuracy_test.py __ns:=gimbalrotor _contact:=false
```

`hand_accuracy_test.py` は運動と評価区間の生成を担当します。既定では CSV を保存せず、
各周期の目標・`move/settle/measure`・FK・IK・推力・トルクを JSON の `std_msgs/String` として
`/gimbalrotor/hand_accuracy_test/sample` に配信します。初期姿勢と設定は latched の
`/gimbalrotor/hand_accuracy_test/metadata`、目標 Pose は `.../target_pose` です。
外部の手先点は制御に入力しません。

rosbag には上記トピックに加えて、手先点と `/gimbalrotor/four_axes/command` を記録します。
`rosbag record -a` を使っていれば追加の CSV は不要です。トピックを限定している場合は、
点の ID が遮蔽後に変わるため、点トピックを正規表現でまとめて記録してください。

```bash
rosbag record -O hand_accuracy.bag -e '/gimbalrotor/hand_accuracy_test/.*|/gimbalrotor/mocap_node/markers/.*/point|/gimbalrotor/four_axes/command'
```

`scripts/analysis/compare_hand_accuracy_bags.py` 冒頭の `RUNS` に、各条件の bag ファイル名と
手先マーカーの `point_topics` をハードコードして実行します。1 条件だけでも実行できます。

```python
RUNS = [
    dict(label="hover", bag="/path/hover.bag",
         point_topics=["/gimbalrotor/mocap_node/markers/id_123/point"]),
    dict(label="perching", bag="/path/perching.bag",
         point_topics=["/gimbalrotor/mocap_node/markers/id_456/point"]),
]
```

```bash
rosrun gimbalrotor compare_hand_accuracy_bags.py
```

各目標の MEASURE 区間だけを使い、開始位置への復帰 (`rep=-1`) は除外します。
位置の3次元 RMSE・平均誤差のノルム・平均位置周りのばらつき・平均誤差 XYZ [mm]、
観測数と実効観測レート、推力指令の平均・標準偏差、FK・IKによる位置誤差、
実測点−IK指令の追従誤差（直前のIKサンプルと最大0.1秒で対応）、
接触力・トルク飽和・QP成否を `rosbag/hand_accuracy_comparison/summary.json` に保存し、
比較図を `comparison.png` に出力します。点は補間せず、点の元のサンプル数で評価します。
`expected_point_rate` [Hz] を設定すれば観測率も出力します。

古い bag に `sample` がない場合は、各 RUN に
`windows=[dict(start=30.0, end=35.0, index=0, goal=[0.65, 0.0, 0.60])]` のように
評価時間（bag 開始からの秒、終了時刻を含まない）と世界 XYZ 目標を指定できます。
この場合、FK・トルク等の `sample` 由来の指標は取得できません。

点の時刻はモーキャプノードのROS受信時刻を使います。必要なら各 RUN の `time_offset` [s] で
点時刻を補正します。点座標とIK目標の原点・軸が一致していることを確認してください。
マーカー中心と評価手先が離れている場合、固定向きに限り `marker_offset_world` [m] で
「マーカー位置 − 手先位置」を指定できます。点だけでは手先の姿勢を測れないため、
姿勢が変化する取付オフセットをこの定数で補正することはできません。
遮蔽後の別 ID を `point_topics` に追加する場合、同じ物理マーカーだけを指定します。

従来の CSV 解析・IK 計算時間の再計算・目標のオフライン検証を使う場合に限り、
試験実行時に `_save_csv:=true` を指定すると `~/.ros/hand_accuracy/` に CSV/YAML も保存します。
飛行せずに IK の計算時間を調べる場合は、同時に記録した rosbag とこの CSV（同名の YAML も必要）を使います。

```bash
rosrun gimbalrotor benchmark_hand_ik.py <take.bag> ~/.ros/hand_accuracy/<run>.csv --out-dir rosbag/ik_benchmark
```

ROS master や実機接続は不要で、制御指令は送信しません。記録した機体姿勢・関節角・接触力・トルクを入力し、実際の `HangingFollower.step` を再計算します。`timing.csv` に各サイクルと QP の実時間・CPU 時間、QP 反復数・終了状態、別 Python スレッドの実行間隔を記録し、`summary.json` に目標別の集計と最も遅い入力を繰り返し解いた結果を保存します。モデルは現在の xacro を使い、`--urdf` で展開済み URDF を指定できます。センサ入力時刻と内部フィルタ状態の復元には近似を含むため、元の callback 実行順序や閉ループ運動を再現するものではありません。

目標は手先の世界座標 `[x, z]` [m] で、向きのオフセットも指定できます(`[x, z, dangle]`)。既定の順序は `(0.650, 0.600) → (0.625, 0.550) → (0.550, 0.500) → (0.525, 0.525) → (0.575, 0.600) → 開始位置` です。take4 の手先開始位置は約 `(0.640, 0.635)` で、選定した 5 点はそこより低い領域です。腕の伸び切りと、上側へ折り畳んだ際の自己干渉を避け、胴体・支持腕を保持したまま後腕だけで動かす方針です。

目標や順序を変える場合は、`validate_hand_accuracy_targets.py` で開始位置への復帰まで確認します。ROS master・実機接続は不要です。

```bash
rosrun gimbalrotor validate_hand_accuracy_targets.py \
  --metadata ~/.ros/hand_accuracy/<run>.yaml \
  --config config/quad_with_dual_arm/hand_accuracy_test.yaml \
  --out-dir rosbag/hand_targets --scenarios all --grid
```

170 点の固定胴体ワークスペースと、実際の follower による 50 Hz の経路を調べます。サーボの一次遅れ、接触の有無、開始位置 ±10 mm・ピッチ ±0.02 rad の単独条件と組み合わせ、計画開始姿勢を含みます。ロボットの凸包・回転翼の掃引円柱と、現在のバー（円柱および 0.05 m 角柱）・支柱・床を照合します。`--static-path <scenario.csv>` で独立した静力学 QP、`--audit-results <results-dir>` で遅れを含む関節経路の 10 ms ごとの幾何検査、`--unhook-path <scenario.csv>` で計画への復帰と逆アプローチの非接触部分も調べられます。フックとバーの意図した接触は除外しており、フックの接触動力学や機体の飛行応答を再現する検証ではありません。

ログには、実測の手先(推定したベースリンク姿勢と関節角からの順運動学)、IK の手先、各ロータの推力指令、フック接触力、全身制御 QP の関節トルクを記録します。設定は `config/quad_with_dual_arm/hand_accuracy_test.yaml`、IK のパラメータは `hanging_teleop.yaml` のものを使います。IK は両腕の静的トルクを制約し、飽和付近では予測トルクを増やさない制約も使います。ただし接触力は各 IK 計算内で固定しており、荷重の再配分は全身制御 QP に依存します。推力を比較する前に `tau_sat` と `qp_fail` を確認してください。


## 離陸前の back_arm モーキャプ校正（PointStamped）

機体の `geometry_msgs/PoseStamped` と手先の `geometry_msgs/PointStamped` を使い、
位置だけで校正する。手先の姿勢メッセージは不要。関節のゼロ点は推定しない。

```bash
roslaunch gimbalrotor back_arm_mocap_calibration.launch \
  base_pose_topic:=/gimbalrotor/mocap/pose \
  hand_point_topic:=/gimbalrotor/mocap_node/markers/id_142167/point
```

`hand_point_topic` は**現在の実機で手先の玉を表すトピック**に置き換える。
ID は遮蔽で変わることがある。機体・手先の header は同じ world frame と有効な時刻が必要。
`robot_description_param` の既定値は `auto`。ノードの namespace から親へ検索し、
通常は `/gimbalrotor/robot_description`、なければ `/robot_description` を使う。
別の場所にある場合は `robot_description_param:=/actual/path` を指定する。
設定ファイルは `config/quad_with_dual_arm/back_arm_mocap_calibration.yaml`。
`config:=/absolute/path/settings.yaml` と private parameter で変更できる。

機体側 pose は `fc` として扱う。別原点なら既知の base marker → fc 変換を
`base_marker_to_base.xyz / xyzw` に設定する。ここは自動推定しない。

ロータ停止 (`flight_state=ARM_OFF(0)`)・サーボ操作可能な状態で、他の関節指令ノードを停止して実行する。
back_arm_joint1..3 のみを12姿勢に動かし、静止後に約2秒ずつ同期した実測角・点を収集する。
支持腕は保持し、完了後は開始角に戻る。
後腕は先に、手先をベースから離した `[0.4, -1.9, -0.6] rad` 付近へ準備する。
旧設定の最初の `[0.1, -2.2, -1.6] rad` は実機で手先とベースの干渉が報告されたため使用しない。
新しい12姿勢は joint1=0.3〜0.45、joint2=-1.9〜-1.7、joint3=-0.6〜-0.4 rad の範囲。
back_arm_joint1 は0.5 radを上限とし、目標指令には0.05 rad以上の余裕を残す。
開始角・生成経路・指令・実測角が0.5 radを超えている場合は指令を出さず停止する。
最初は `[0.4, -1.9, -0.6] rad`。速度上限は0.08 rad/s、加速度上限は0.2 rad/s²。
URDFで仮想フレームだった手先に半径30 mmの球を追加し、
開始姿勢・全経路・復帰・実測姿勢に20 mmの干渉余裕を要求する。
`hand_collision_radius_m` は実物の手先・マーカーを包む半径、`collision_margin_m` は追加の余裕。
開始姿勢が余裕不足なら、最初の指令を出す前に停止する。
モデル形状と実物には差があるため、この判定だけで実機の非干渉を保証するものではない。
床や後付け工具・マーカーは衝突モデルに含まれないため、`poses` を実機の余裕に合わせる。
飛行状態変更、古いフィードバック、非静止、到達失敗では指令を停止し、成功済みファイルを保持する。
収集失敗時には自動復帰しない。arm/takeoff/サーボトルク指令は送らない。

`joint target did not settle` は、既定で全関節が目標±0.03 rad以内に連続2秒入らず、
補間動作後8秒でタイムアウトしたことを示す。目標・実測・差は停止ログに出力する。
サーボの残留偏差が原因なら `joint_tolerance_rad:=0.03 reach_timeout_s:=15.0` を起動引数に追加できる。
校正には実測角を使う。収集時の実測角の静止判定（標準偏差0.005 rad）、
モーキャプの静止判定、位置RMSE、0.5 rad上限、干渉余裕はこの変更では緩めない。


位置モデルは `p_marker_base = FK(q_measured, Δl).translation + FK.rotation × marker_offset_tip`。
上流2リンクの長さ補正（back_arm_joint2/3 原点のローカルx）と、手先座標での
マーカー位置の計5パラメータを推定する。末端リンク長と取付位置は分離できない。
4姿勢ごとに1姿勢を検証専用にし、励起不足、長さ補正上限、学習・検証の位置 RMSE > 5 mm は不採用。
手先の姿勢誤差は評価・採否に使わない。

成功すると `~/.ros/back_arm_mocap_calibration/<timestamp>/` に以下を保存する。

- `result.yaml`（schema 2）：長さ補正、`tip_to_marker_xyz_m`、未使用姿勢の検証誤差、トピック名、URDFハッシュ。
- `original_robot.urdf` と `corrected_robot.urdf`：校正時の展開済みモデルと補正モデル。
- `samples.json`：収集時刻、実測角、機体 pose、手先の世界位置・機体相対位置。
- `settings.yaml`：実行時設定。

最新の成功結果は `~/.ros/back_arm_mocap_calibration/latest.yaml` にも保存する。
評価や他PCへのコピーには timestamp ディレクトリ全体を使う。
稼働中の URDF・IK は自動変更しない。点から手先の向きは計測できないので、手先の static TF は作らない。
既知の機体 marker→base の TF のみ配信する。保存結果の再配信は `publish_only:=true`。
旧 PoseStamped 校正の schema 1 は読み込まない。

### 保存した校正で今日の rosbag を位置評価する

ROS 環境を source して以下を実行する。ROS master や実機接続は不要。
今日の既定ディレクトリは `~/bagdata/20261201_quad_dual_arm_ik/`（実行日の日付で選択）。

```bash
# bag ごとの PointStamped トピックと点数を確認
rosrun gimbalrotor evaluate_calibrated_hand_bag.py --list

# take1 の例。CALIB の timestamp を実機実行で出力されたディレクトリへ置き換える
CALIB=~/.ros/back_arm_mocap_calibration/YYYYMMDD_HHMMSS_microseconds
rosrun gimbalrotor evaluate_calibrated_hand_bag.py \
  --bag ~/bagdata/20261201_quad_dual_arm_ik/20261201_quad_with_dual_arm_ik_wo_contact_1_2026-12-01-14-21-01.bag \
  --calibration "$CALIB/result.yaml" \
  --point-topic /gimbalrotor/mocap_node/markers/id_142167/point \
  --out /tmp/hand_evaluation
```

take2 の採用点は `id_142314`。他の試行は実際の手先点を明示して選ぶ。
遮蔽後の同じ物理マーカーを複数IDで記録した場合だけ `--point-topic` を複数指定できる。
同一時刻の点重複は拒否する。IDの自動付替え、外れ値除去、点の補間は行わない。

出力は `<bag名>.json`。目標ごとの3次元位置 RMSE・平均偏差・ばらつき [mm]、
補正済み世界XYZ、採用点数、同期不成立の除外数、校正ファイルとURDFのハッシュを保存する。
`calibrated`、同じ採用時刻での `raw_same_timestamps`、全計測点の `raw_all` を比較できる。
`all_position` は index ≥ 0 の目標のみ、`return_position` は開始位置への復帰を別集計する。
目標と区間は bag の `hand_accuracy_test/sample` から読み、連続する MEASURE の最初から最後までを使う。
既定の `--sample-gap .15` 秒より長いテレメトリ欠落は区間を分割する。

各点の時刻を挟む機体姿勢を SLERP、実測関節角を線形補間し、
`p_tip_world = p_marker_world - R_world_base × R_base_tip(q_measured) × marker_offset_tip`
で評価する。機体の並進や FK の位置を観測点に置き換えない。
機体・各関節の前後両側が `--feedback-tolerance .05` 秒以内にある点だけ採用し、外挿しない。
機体・関節のトピックは校正結果の値を使用し、必要なら `--base-topic` / `--joint-topic` で明示する。
機体トピックは校正と同じ剛体原点を表す PoseStamped が必要。

一点計測なので、取付補正の向きは機体モーキャプと関節FKに依存する。
物理的な工具先端の絶対位置を保証するには工具の幾何定義も必要で、リンク長と取付位置の分離限界が残る。
今日の bag に後から校正を適用する場合は、マーカー取付、機体剛体原点、関節ゼロ点、モデルが
収録時と同じであることが前提。評価 bag からのオフセット再推定は行わない。
校正ファイルのハッシュは保存モデルとの一致を検査するもので、過去の実機状態との一致を証明するものではない。

```bash
python3 test/test_mocap_hand_calibration.py -v
python3 test/test_evaluate_calibrated_hand_bag.py -v
python3 test/test_mocap_calibration_ros.py -v
```

最後のテストは独立ポートの ROS master と合成ハードウェアのみを使い、実機には接続しない。
Point の収集、開始角への復帰、機体 TF の再配信、飛行状態変更時の指令停止を確認する。
