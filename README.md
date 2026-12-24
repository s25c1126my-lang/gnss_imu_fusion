# gnss_imu_fusion

[![test](https://github.com/s25c1126my-lang/gnss_imu_fusion/actions/workflows/test.yml/badge.svg)](https://github.com/s25c1126my-lang/gnss_imu_fusion/actions/workflows/test.yml)

GNSSとIMUのセンサ情報を用いて、カルマンフィルタによる
2次元の自己位置推定を行うROS 2パッケージです。

GNSSから取得した緯度・経度をローカル座標に変換し、
IMUの加速度から位置と速度を予測します。
さらに、GNSSの観測位置を用いて推定位置を補正します。

## 機能

- GNSS測位データの受信
- 緯度・経度からローカルXY座標への変換
- IMU加速度データの受信
- カルマンフィルタによる位置・速度の推定
- GNSS観測値による推定位置の補正
- 推定位置のROS 2トピックへの出力
- 不正な測位データや加速度データの除外
- 測定時刻の逆転や長時間の測定間隔の検出

## 動作原理

最初に受信した有効なGNSS測位地点を原点とし、
東方向をX軸、北方向をY軸とします。

X方向とY方向にそれぞれカルマンフィルタを適用し、
IMUによる予測とGNSSによる補正を行います。

### ローカル座標への変換

地球の半径を6,371,000 mとする球体近似を用いて、
初期測位地点からの相対位置を算出します。

$$
x = R \cos(\phi_0)(\lambda - \lambda_0)
$$

$$
y = R(\phi - \phi_0)
$$

- R：地球の近似半径（m）
- φ：現在の緯度（rad）
- λ：現在の経度（rad）
- φ₀：初期緯度（rad）
- λ₀：初期経度（rad）

緯度・経度はラジアンに変換して計算します。
経度差は±πの範囲に正規化します。

### IMUによる位置・速度の予測

IMUから取得した加速度と測定時間の間隔を用いて、
各軸の位置と速度を予測します。

$$
p_k^- = p_{k-1} + v_{k-1}\Delta t + \frac{1}{2}a_k\Delta t^2
$$

$$
v_k^- = v_{k-1} + a_k\Delta t
$$

- p：位置（m）
- v：速度（m/s）
- a：加速度（m/s²）
- Δt：測定時間の間隔（s）
- k：現在の測定ステップ
- 上付きの −：観測値による補正前の予測値

### GNSSによる位置補正

IMUの加速度を積分して位置を求める場合、
加速度の測定誤差によって位置の推定誤差が蓄積します。

本パッケージでは、カルマンフィルタを用いて、
IMUから予測した位置とGNSSから取得した観測位置の差に基づき、
位置と速度の推定値を補正します。

## ノード

### fusion_node

GNSSとIMUのデータを受信し、推定した位置を出力するノードです。

### サブスクライブするトピック

| トピック名 | メッセージ型 | 内容 |
| --- | --- | --- |
| `/fix` | `sensor_msgs/msg/NavSatFix` | GNSS測位情報 |
| `/imu/data` | `sensor_msgs/msg/Imu` | ローカル座標系の加速度情報 |

### パブリッシュするトピック

| トピック名 | メッセージ型 | 内容 |
| --- | --- | --- |
| `/estimated_position` | `geometry_msgs/msg/PointStamped` | 推定したXY座標（m） |

## 使用方法

以下では、疑似的なGNSSおよびIMUデータを使用して、
自己位置推定の動作を確認します。

本パッケージを `~/ros2_ws/src/gnss_imu_fusion` に
配置した場合を例とします。

### ノードの起動

ターミナル1で以下を実行します。

```bash
$ source /opt/ros/jazzy/setup.bash
$ cd ~/ros2_ws
$ colcon build --packages-select gnss_imu_fusion
$ source install/setup.bash
$ ros2 run gnss_imu_fusion fusion_node
```

ノードを起動した状態で、次の操作を行います。

### 推定位置の確認

ターミナル2を開き、以下を実行します。

```bash
$ source ~/ros2_ws/install/setup.bash
$ ros2 topic echo /estimated_position
```

センサデータを受信すると、推定位置が表示されます。

### GNSS初期位置の設定

ターミナル3を開き、以下を実行します。

```bash
$ source ~/ros2_ws/install/setup.bash
$ ros2 topic pub --once --keep-alive 2 /fix sensor_msgs/msg/NavSatFix "{header: {stamp: {sec: 1}}, status: {status: 0, service: 1}, latitude: 35.68539, longitude: 140.02613}"
```

最初に受信した有効なGNSS測位地点が原点になります。

ターミナル1の出力例：

```text
Estimated position: x=0.000 m, y=0.000 m
```

### IMUによる位置予測

引き続きターミナル3で以下を実行します。

X方向に1.0 m/s²の加速度を設定します。

```bash
$ ros2 topic pub --once --keep-alive 2 /imu/data sensor_msgs/msg/Imu "{header: {stamp: {sec: 1}, frame_id: gnss_local}, linear_acceleration: {x: 1.0, y: 0.0, z: 0.0}}"
```

測定時刻が1秒後のIMUデータを送信します。

```bash
$ ros2 topic pub --once --keep-alive 2 /imu/data sensor_msgs/msg/Imu "{header: {stamp: {sec: 2}, frame_id: gnss_local}, linear_acceleration: {x: 1.0, y: 0.0, z: 0.0}}"
```

ターミナル1の出力例：

```text
Estimated position: x=0.500 m, y=0.000 m
```

初速度が0 m/sの状態から、X方向に1.0 m/s²の加速度で
1秒間移動した場合、移動距離は0.5 mとなります。

### GNSSによる位置補正

ターミナル3で初期位置と同じ緯度・経度の
GNSS測位データを送信します。

```bash
$ ros2 topic pub --once --keep-alive 2 /fix sensor_msgs/msg/NavSatFix "{header: {stamp: {sec: 2}}, status: {status: 0, service: 1}, latitude: 35.68539, longitude: 140.02613}"
```

ターミナル1の出力例：

```text
Estimated position: x=0.216 m, y=0.000 m
```

IMUによる予測位置が0.500 m、GNSSによる観測位置が0.000 m
であるため、カルマンフィルタによって推定位置が補正されます。

### 動作確認結果

| 処理 | X座標（m） | Y座標（m） |
| --- | ---: | ---: |
| GNSSによる初期位置の設定 | 0.000 | 0.000 |
| IMUによる位置予測 | 0.500 | 0.000 |
| GNSSによる位置補正 | 0.216 | 0.000 |

### ノードの終了

ターミナル1およびターミナル2で `Ctrl+C` を押してください。

## 注意事項

- 本パッケージは2次元の自己位置推定を対象としています。
- 高度および姿勢の推定には対応していません。
- GNSSの座標変換には地球の球体近似を使用しています。
- 原点からの距離が大きくなると、座標変換の近似誤差が大きくなる場合があります。
- IMUの入力には、東・北方向への座標変換および重力成分の除去が済んだ加速度を使用してください。
- IMUの `frame_id` は `gnss_local` としてください。
- GNSSとIMUには共通の時刻基準を使用してください。
- 測定時刻には0より大きいタイムスタンプを指定してください。
- 初回の有効なGNSS測位情報を受信するまで、IMUデータは処理されません。
- 直前に処理した測定時刻より古いデータは破棄されます。
- 測定間隔が2秒を超えた場合、次の有効なGNSS測位情報を用いて推定を再初期化します。
- カルマンフィルタのノイズ分散には固定値を使用しています。
- 疑似センサデータによる動作確認を行っており、実機による飛行試験は行っていません。

## テスト

以下のコマンドで全テストを実行できます。

```bash
$ source ~/ros2_ws/install/setup.bash
$ cd ~/ros2_ws/src/gnss_imu_fusion
$ python3 -m pytest test/ -v
```

### テスト内容

| テスト項目 | 内容 | 項目数 |
| --- | --- | ---: |
| 単体テスト | カルマンフィルタの初期状態、位置・速度の予測、GNSSによる補正 | 6 |
| ROS 2通信テスト | GNSS・IMUデータの受信と推定位置の出力 | 1 |
| 異常入力テスト | 不正な測位情報、加速度、測定時刻などの処理 | 10 |
| 著作権テスト | 著作権表示およびライセンスの確認 | 1 |
| コード規約テスト | flake8によるコードスタイルの確認 | 1 |
| ドキュメント規約テスト | PEP257によるdocstringの確認 | 1 |
| 合計 | | 20 |

### 異常入力テストの詳細

- GNSS未測位状態
- 緯度の範囲外の値
- 経度の範囲外の値
- 無効なタイムスタンプ
- GNSS初期化前のIMUデータ
- 加速度のNaN
- 加速度の無限大
- 測定時刻の逆転
- 不正な座標フレーム
- 長時間の測定間隔

### GitHub Actions

GitHub Actionsを使用し、pushおよびpull request時に
パッケージのビルドと全20項目のテストを自動実行します。

テストの実行結果は以下から確認できます。

- [GitHub Actions](https://github.com/s25c1126my-lang/gnss_imu_fusion/actions)

## 動作確認環境

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Python 3.12.3

## 必要なパッケージ

- rclpy
- sensor_msgs
- geometry_msgs

### テスト用

- python3-pytest
- ament_copyright
- ament_flake8
- ament_pep257

## 参考資料

- [ROS 2 Jazzy Documentation](https://docs.ros.org/en/jazzy/)
- [NavSatFix Message](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/NavSatFix.msg)
- [Imu Message](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg)
- [Welch and Bishop, An Introduction to the Kalman Filter](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)

## ライセンス

本パッケージの自作部分はBSD 3-Clause Licenseの下で
公開されています。

詳細は[LICENSE](./LICENSE)を参照してください。

Copyright (c) 2026 Takumi Yokoyama

以下のファイルはROS 2のパッケージ生成時に作成されたもので、
Apache License 2.0が適用されています。

- `test/test_copyright.py`
- `test/test_flake8.py`
- `test/test_pep257.py`

Copyright 2015, 2017 Open Source Robotics Foundation, Inc.

詳細は[Apache License 2.0](./LICENSES/Apache-2.0.txt)を
参照してください。
