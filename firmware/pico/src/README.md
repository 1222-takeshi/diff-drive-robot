# Pico SDK Source

M1以降の本番ファームウェアソースコード。

## 実装状況

実装済み。

- L9110Sモーター制御（PWM + 方向、motor.cpp）
- 指令タイムアウト（300ms、main.cpp）
- 方向反転時の100ms停止（direction_gate.cpp、最終出力段で方向反転を抑止）
- USBシリアルプロトコル（VEL / ENC / IMU、protocol.cpp）
- エンコーダ読取と RPM 換算、PID 速度制御（encoder.cpp、pid.cpp）
- IMU 読取（imu.cpp、I2C）

設定値は config.h に集約されている。GPIO 割り当ては
`../../../hardware/pinmap.yaml` が正で、config.h はそれと一致させる。

ビルド手順と実機確認の手順は `../../../docs/mn1-session-procedure.md` を参照。
