# Firmware - Raspberry Pi Pico

Picoファームウェアのディレクトリ。

## 構成

```
firmware/pico/
├── micropython/   # MicroPython（スモークテスト用）
├── src/           # Pico SDK（本番ファームウェア）
└── tests/         # テスト
```

## 開発フェーズ

- M0: MicroPythonでスモークテスト
- M1: Pico SDKで本番ファームウェア

## 注意

- GPIO割り当ては `hardware/pinmap.yaml` がSSoT
- ファームウェアはpinmap.yamlと整合している必要がある
