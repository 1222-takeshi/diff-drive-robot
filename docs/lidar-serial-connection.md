# YDLIDAR X4 シリアル接続ガイド (macOS + Docker ROS 2)

2026-08-09、「モーターは回るがシリアルデータ0バイト」問題
(旧 `docs/lidar-troubleshooting-context.md`) をソフトウェアのみで解決した。
ハードウェアは無故障。本ガイドは根本原因の記録と、恒久的な接続手順。

## 根本原因 (2点の複合)

1. **無効な初期化コマンドを送っていた**
   過去の試行で送信していた `0xA5 0x01/0x02/0x03` は X4 のコマンドでは
   ない。X4 は有効なコマンドを受信するまで一切データを送信しない仕様の
   ため、「0バイト」は故障ではなく正常動作だった。

   | 正規コマンド | 機能 | 応答ヘッダ |
   |---|---|---|
   | `A5 60` | スキャン開始 | `A5 5A 05 00 00 40 81` + 点群 |
   | `A5 65` | スキャン停止 | なし |
   | `A5 90` | デバイス情報 | `A5 5A 14 00 00 00 04` + 20B |
   | `A5 91` | ヘルスステータス | `A5 5A 03 00 00 00 06` + 3B |
   | `A5 80` | ソフトリブート | 起動バナー (ASCII) |

2. **RTS アサートが測距を止めていた**
   RTS=True の間、X4 はスキャン応答ヘッダのみ返し点群を送信しない。
   macOS はポート open 時に DTR/RTS を両方アサートするため、明示的に
   **RTS=False** を設定する必要がある (DTR=True はモーター ON で正しい)。

## 検証結果 (2026-08-09, Apple Silicon Mac + Apple 純正 CP210x ドライバ)

- ボーレートは **128000** のみ応答 (バナーでも `USART_BaudRate is 128000!` を確認)
- `A5 90` → モデルコード 0x06 (=X4)、`A5 91` → ステータス 0 (正常)
- `A5 80` → `[Master]: Welcome to RayTouch!` 起動バナー受信
- DTR×RTS 4通り比較: **DTR=True / RTS=False のみ点群あり** (6秒で839パケット)
- 点群レート約 5,600 点/秒 = X4 定格サンプリングレート 5kHz と一致
- TCP ブリッジ経由でも 8 秒で 88,125 bytes / 1,099 パケット取得

Apple 純正ドライバ・`/dev/cu.usbserial-0001`・pyserial の組み合わせで
問題なし。Silicon Labs 公式 VCP ドライバのインストールは不要。

## 恒久接続構成

```
YDLIDAR X4 ─CP2102─ Mac: scripts/lidar_tcp_bridge.py ─TCP:9001─
  Docker: socat PTY ─/tmp/ttyV0─ ydlidar_ros2_driver → /scan
```

### Mac 側 (ブリッジ起動)

```bash
pip3 install pyserial
python3 scripts/lidar_tcp_bridge.py   # デフォルト: /dev/cu.usbserial-0001, tcp/9001
```

- ブリッジが DTR=True (モーター ON) / RTS=False (測距許可) を保証する
- クライアント切断時はスキャン停止コマンド送信+DTR=False でモーターを止める

### Docker 側 (PTY 化して serial のまま接続)

```bash
socat PTY,link=/tmp/ttyV0,raw,echo=0 TCP:host.docker.internal:9001
```

ydlidar パラメータ (`ddr_navigation/config/ydlidar_x4_params.yaml`):

- `port: /tmp/ttyV0` (PTY パスに合わせる)
- `baudrate: 128000` (現状のまま正しい)
- `device_type: 0` (serial)
- `support_motor_dtr: false` — PTY に制御線はなく、DTR/RTS は Mac 側
  ブリッジが管理するため false が正しい

### してはいけないこと

- 旧ブリッジコマンド
  `socat TCP-LISTEN:9001,... OPEN:/dev/cu.usbserial-0001,...,b115200` は
  **ボーレート誤り (115200≠128000)** かつ **RTS を制御できない** ため
  点群が流れない。使用しない。

## 動作確認スニペット (pyserial 直結)

```python
import serial, time
ser = serial.Serial("/dev/cu.usbserial-0001", 128000, timeout=0.2)
ser.dtr = True    # モーター ON
ser.rts = False   # 測距許可 (必須!)
time.sleep(4)     # スピンアップ待ち
ser.write(bytes([0xA5, 0x60]))            # スキャン開始
data = ser.read(20000)
print(len(data), "bytes,", data.count(b"\xaa\x55"), "packets")
ser.write(bytes([0xA5, 0x65]))            # 停止
ser.close()
```

期待値: 数千〜数万 bytes、`AA 55` パケット多数。

## 既知の制約

- `lidar_tcp_bridge.py` はターミナルでの手動起動を想定しており、プロセス監視・
  自動再起動の仕組みは組み込んでいない。シリアル側の致命的エラー(USB切断等)
  ではプロセスごと終了する。無人稼働で使う場合は launchd 等での監視を検討する。
