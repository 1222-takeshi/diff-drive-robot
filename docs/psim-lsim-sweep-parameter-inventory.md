# スイープ対象パラメータの棚卸し（第3段階 設計2の前段）

本書は、第3段階設計（docs/psim-lsim-stage3-design.md）設計2の前段として、スイープで「実際に振れるパラメータ」を確定するための棚卸しである。設計文書の未決事項2への回答に当たり、分割案 D（Issue #292）の成果物として、分割案 E（Issue #293、スイープの実行）への入力になる。

確認の方法は、両リポジトリの一次情報（コードと設定ファイル）の読み取りである。対象時点は origin/main（diff-drive-robot 1114382、robots-unity-sim 5fce597）。パラメータの登録値そのものは変更していない。判定基準・合格条件も変更していない。

## 1. 個体プロファイルの棚卸し

個体プロファイル（robots-unity-sim `profiles/diffdrive/default.yaml`）で解決される値について、適用先と実効性を節ごとに確認した。適用は `DiffDriveProfileLoader`（DefaultExecutionOrder(-500) の Awake で解決し、対象コンポーネントより先に反映する）が担い、適用の単体テストは robots-unity-sim の `DiffDriveProfileTests` にある。

| 節・項目 | 適用先 | 実効性 |
|---|---|---|
| vehicle: wheel_diameter_m | `DiffDriveVehicle.dimensions`（wheelDiameter）、左右 `DiffDriveWheel.wheelRadius`、`VirtualPicoBehaviour` の幾何（半径は直径の半分）と `VirtualPicoBody` | あり |
| vehicle: wheel_separation_m | `DiffDriveVehicle.dimensions`（wheelSeparation）、`VirtualPicoBehaviour` の幾何と `VirtualPicoBody` | あり |
| wheels.left/right.motor: gain, deadband_rad_per_s, time_constant_s（左右×3） | `DiffDriveWheel` の motor* 項目。`DiffDriveWheel.SyncMotorModel` が `DiffDriveMotorModel` へ反映する | あり |
| firmware: target_rpm_max, ramp_rpm_per_step, control_period_s, watchdog_s | `VirtualPicoBehaviour.ConfigureProfile` 経由で `VirtualPicoWheelModel`（目標 RPM 上限、ランプ、ウォッチドッグ）。control_period_s は `VirtualPicoCore` のステップ周期と測定 RPM の換算にも使われる | あり |
| firmware.encoder: firmware_slits, true_slits, gear_ratio, edges_per_slit | 同モデル（ファームウェア側スリット数 F と、実スリット数×ギア比×エッジ数で決まる P_true） | あり |
| lidar: beam_count, range_min_m, range_max_m, publish_rate_hz | `DiffDriveLidarPublisher` の各フィールド。Start で検証と周期決定、PublishScan で使用する | あり |
| camera: image_width_px, image_height_px, horizontal_fov_deg, publish_rate_hz | `DiffDriveCameraPublisher` の各フィールド。Start で検証、RenderTexture と CameraInfo の構築、周期決定に使用する（PR #644） | あり |
| sonar: range_min_m, range_max_m, field_of_view_rad, range_variance_m2, publish_rate_hz | `DiffDriveSonarPublisher` の各フィールド。Start で検証と周期決定、発行処理で使用する（PR #644） | あり |
| sonar.mount: forward_m, side_m, up_m, yaw_deg, tilt_deg | 各ソナーパブリッシャの Transform（localPosition／localRotation。左右の符号は現在の配置から保持する）（PR #644） | あり |
| profile: robot, unit, schema_version | 識別と検証のための項目で、物理量ではない | 対象外 |

結論：プロファイルの物理量は全項目が適用済みである。設計2で「残りの適用範囲（lidar 節の扱いを含む）」としていた部分も、現行 main では適用が入っている（firmware と lidar は VirtualPico と lidar への伝播を入れた変更で、camera と sonar は PR #644 で、それぞれ適用済み）。

なお、robots-unity-sim の `profiles/diffdrive/default.yaml` の firmware／lidar 節のコメントと、`unity/Assets/Robots/DiffDrive/README.md` の「個体プロファイル（段階1）」の段落には「適用は後続段階」という古い記述が残っている。実態に合わせる追随を別 PR で行う（本書の範囲外）。

## 2. プロファイルに無い sim パラメータ

次は sim の挙動に効くが、個体プロファイルの schema に無いため、プロファイル経由では振れない項目である。振るには robots-unity-sim 側の schema 拡張が前提になるため、本棚卸しでは対象外とし、必要になった時点で別 Issue とする。

| 項目 | 置き場所 | 備考 |
|---|---|---|
| sonar の rayCount | `DiffDriveSonarPublisher` のシリアライズ項目 | parameter_profiles.md §2.1 の棚卸しでも schema 対象外と整理済み |
| camera の noiseStdDev／brightnessGain | `DiffDriveCameraPublisher` のシリアライズ項目 | schema に無い |
| camera の取り付け位置 | `DiffDriveCameraMath` の定数（暫定値） | schema に無い |
| imuYawOffsetDeg、quantize、signedEnc、fwStopDir | `VirtualPicoBehaviour` のシリアライズ項目 | プロファイルに節が無い |
| 車両寸法のうち wheelDiameter／wheelSeparation 以外 | `DiffDriveVehicleDimensions` の UrdfDefaults 側 | プロファイルで解決される寸法は2量のみ（寸法から決まる位置は連動して変わる） |

## 3. セッションへの供給経路（プロファイル）

プレイヤーは起動引数 `-profile <path>` で個体プロファイルを受けられる（`DiffDrivePlayerConfig` が読み、`DiffDriveProfileLoader` が個体プロファイルとして解決する）。一方、セッション実行系（tools/sim_eval）には供給経路が無い：

- `player_control.py` の `launch_player` は引数なしでプレイヤーを起動する。
- `run_session.py` の実行指示（format_version 1／2）にもプロファイルの項目は無い。

したがって現行のセッション実行では、型式既定（値はコード既定と同値）のみが効いており、個体プロファイルで値を変えた run はまだ作れない。プロファイル項目のスイープ可否は「プレイヤー内の適用は全項目済み、セッション供給経路の整備が前提」であり、その整備は設計2の決定（差し替えはセッションの外側で行い、被検証対象の版の内容そのものは書き換えない）に従って分割案 E（Issue #293）の範囲とする。

## 4. 対象パラメータファイルの棚卸し

セッション実行では、deploy の段階で対象コミットの ros2_ws/src がコンテナ /ddr_ws へコピーされ colcon build されるため、パラメータファイルは対象コミットの内容が package share 経由で効く。現行、実行ごとに値を変える公式の経路は無く、変えるには対象コミット側のファイルを変えるしかない。sim 用の4ファイルについて、効き方を確認した。

| ファイル | 消費ノードと launch | params_file 引数 | セッションスクリプトの受け渡し |
|---|---|---|---|
| ros2_ws/src/ddr_navigation/config/rtabmap_params_sim.yaml | rtabmap（rtabmap_sim.launch.py） | あり | run_mapping.sh は渡していない（既定値が効く） |
| ros2_ws/src/ddr_navigation/config/go_to_goal_params_sim.yaml | go_to_goal（go_to_goal_sim.launch.py） | あり | run_arrival.sh は渡していない（既定値が効く） |
| ros2_ws/src/ddr_navigation/config/synthetic_grid_params_sim.yaml | synthetic_grid（synthetic_grid_sim.launch.py） | あり | run_mapping.sh は渡していない（既定値が効く） |
| ros2_ws/src/ddr_base_driver/config/params_sim.yaml | base_driver（sim.launch.py → robot.launch.py → base_driver.launch.py） | robot.launch.py にはあるが、sim.launch.py が params_sim.yaml を固定で渡す | sim.launch 経由の差し替え口は無い |

ファイルごとの項目と可否は次のとおり。

### rtabmap_params_sim.yaml

- 入力設定（frame_id、map_frame_id、subscribe_*、approx_sync、topic_queue_size、sync_queue_size、qos_*、wait_for_transform、publish_tf、database_path 等）と、RTAB-Map コアの5件（Rtabmap/DetectionRate、Kp/MaxFeatures、VhEp/Enabled、RGBD/Enabled、Rtabmap/LoopThr）が対象にできる。
- コアの5件は被検証スタックの入力条件であり、判定基準ではない。値を変えた run は、どの値で走ったかを manifest に残すことが前提になる（設計2の決定どおり）。

### go_to_goal_params_sim.yaml

- 制御系の15件（control_period_sec、occupied_threshold、max_linear_speed、max_angular_speed、final_align_max_angular_speed、linear_gain、angular_gain、align_threshold_rad、goal_xy_tolerance、goal_yaw_tolerance、blocked_lookahead_m、sonar_stop_distance_m、sonar_resume_distance_m、sonar_timeout_sec、goal_timeout_sec）が対象にできる。トピック名と use_sim_time は配線のための項目であり対象に含めない。
- 注意：goal_timeout_sec は登録済みの試行上限（120 秒）に合わせて置かれた値である。変える場合は、登録済み基準との関係をスイープ実施の事前登録で明示すること。goal_xy_tolerance／goal_yaw_tolerance は登録済みの到達基準より厳しめに置かれた制御側の値であり、基準そのものではない。sonar_stop_distance_m／sonar_resume_distance_m は緊急停止の制御値であり、到達検証の接触判定（0.05 m）は評価側の別の値である。

### synthetic_grid_params_sim.yaml

- sonar_offset_x／sonar_offset_y／sonar_offset_yaw／sonar_offset_tilt、sonar_hit_weight、sonar_boundary_tolerance、sonar_stamp_deadline_sec、cloud_z_min、cloud_z_max、trajectory_radius、trajectory_period_sec が対象にできる。
- 格子形状（resolution、grid_width、grid_height、origin_x、origin_y）は、真値照合の幾何前提（maps/map_sim.yaml と同一形状）と直結するため対象外とする。publish_period_sec、save_period_sec、output_dir、map_name、sonar_record_* は運用・記録のための項目であり対象に含めない。

### params_sim.yaml（ddr_base_driver）

- wheel_separation、wheel_radius、encoder_slits、firmware_encoder_slits、max_linear_speed、odom_rate_hz が対象にできる。odom_source／yaw_source は値の列挙ではなくモードの切り替えであり、振る場合は格子ではなく組み合わせの列挙として扱う。reset_odom_on_sim_reset はハーネスの振る舞いであり対象に含めない。
- 差し替えには、sim.launch.py が robot.launch.py の params_file を外から受けられるようにする受け口の追加が前提になる（既定は現行の params_sim.yaml のままとする）。

### 重複する物理量の対応

同じ物理量が Unity 側（プロファイル）と ROS 側（パラメータファイル）の両方にあり、スイープでは揃えて変えるのが既定になる対応が3組ある。揃えずに変える格子は、実運動と計算側の食い違い自体を評価する意図がある場合に限
...[truncated 2987 chars]