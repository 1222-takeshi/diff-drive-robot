# Hardware Documentation

このディレクトリはハードウェア構成の Single Source of Truth です。

## ファイル一覧

| ファイル | 役割 |
|---------|------|
| bom.yaml | 部品表 (Bill of Materials) |
| pinmap.yaml | GPIO割り当て（SSoT） |
| wiring.yaml | 配線情報・禁止接続 |
| power-budget.yaml | 電源ドメイン・消費電流 |
| revisions/ | HW構成のリビジョン管理 |

## ルール

- HW変更時はこのディレクトリのファイルを必ず更新する
- 不明な値は `null` または `unknown` とし、推測しない
- pinmap.yaml とファームウェアの不整合を許容しない
