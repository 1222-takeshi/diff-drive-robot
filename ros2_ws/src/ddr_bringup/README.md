# ddr_bringup

ロボット起動用launchパッケージ。

## 役割

- 全ノードの起動（base_driver、description）
- パラメータ読み込み

teleop は launch に含まれない。Docker コンテナ内で別途実行する（「teleop」参照）。

## 起動

実機:

```bash
ros2 launch ddr_bringup robot.launch.py
```

シミュレーション（mock_pico / Unity 仮想 Pico）:

```bash
ros2 launch ddr_bringup sim.launch.py
```

`sim.launch.py` は `robot.launch.py` へ `use_sim_time=true` と `config/params_sim.yaml` を固定で渡すラッパー。接続先は `pico_tcp` 引数で変更でき、既定は環境変数 `PICO_TCP`、無ければ `host.docker.internal:9000`。

```bash
ros2 launch ddr_bringup sim.launch.py pico_tcp:=127.0.0.1:9000
```

## teleop

別ターミナルで Docker コンテナ（`ddr-ros2`）に入り、実行する。

```bash
docker exec -it ddr-ros2 bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## 状態

実装済み。
