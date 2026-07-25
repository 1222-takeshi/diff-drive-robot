# ADR-0002: Separate Motor Power

## Status

Accepted

## Context

Pico（ロジック系）とモーター（動力系）の電源を同一系統にするか、分離するかを決定する必要がある。

## Decision

ロジック系（Pico USB給電）とモーター系（単3電池パック）を分離し、GNDのみ共通接続する。

## Rationale

- モーターの逆起電力・ノイズがPicoの安定動作に影響する
- モーター拘束時の大電流でPicoがリセットするリスクを排除
- L9110S VCCをPico 3V3に接続するとPico破損の危険がある
- デバッグ時にモーター電源だけ切断できる（ESTOP）

## Consequences

- 電池パックが追加で必要
- GND共通接続を忘れると信号が不安定になる（チェックリストで管理）
- 将来Pi 4を追加する場合も同様の分離を維持する
