# pico_probe

Pico ファームウェアと USB シリアルで直接話すための対話ツール。
ROS を介さずに VEL 指令と ENC/IMU の確認ができる。実機 MN1 のセッション
（docs/mn1-session-procedure.md のフェーズ 0・1）で使う。

## 使い方

```
python3.11 tools/pico_probe/pico_probe.py --port /dev/tty.usbmodemXXXX
```

pyserial が必要。この Mac では Homebrew の `python3`（3.15）には
pyserial が入っていないため、`python3.11`（pyserial 3.5）を使う。
ポート名は Mac では /dev/tty.usbmodem*、
Linux では /dev/ttyACM0。

## コマンド

| 入力 | 動作 |
|------|------|
| `VEL l r` | VEL 行を 1 回送る（-255〜255） |
| `stream l r 秒` | 5 Hz で送り続け、指定秒数で送信を止める（300 ms タイムアウトの確認用） |
| `stop` | `VEL 0 0` を送る |
| `quit` | `VEL 0 0` を送って終了する |

受信した行は経過ミリ秒つきで表示される。

## テスト

```
python3 -m unittest discover -s tools/pico_probe/tests -t . -v
```

pty を使った疑似 Pico 相手のテストを含むため、実機なしで実行できる。
