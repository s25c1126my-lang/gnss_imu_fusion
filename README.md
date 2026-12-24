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

- R：地球の近似半径
- φ：現在の緯度
- λ：現在の経度
- φ₀：初期緯度
- λ₀：初期経度

緯度・経度はラジアンに変換して計算します。
経度差は±πの範囲に正規化します。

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

### ノードの起動

ROS 2ワークスペースでパッケージをビルドします。

```bash
$ cd ~/ros2_ws
$ colcon build --packages-select gnss_imu_fusion
$ source install/setup.bash
$ ros2 run gnss_imu_fusion fusion_node
```

### GNSS初期位置の設定

別のターミナルを開き、以下を実行します。

```bash
$ source ~/ros2_ws/install/setup.bash
$ ros2 topic pub --once /fix sensor_msgs/msg/NavSatFix "{header: {stamp: {sec: 1}}, status: {status: 0, service: 1}, latitude: 35.68539, longitude: 140.02613}"
```

出力例：

```text
Estimated position: x=0.000 m, y=0.000 m
```

### IMUによる位置予測

X方向に1.0 m/s²の加速度を設定します。

```bash
$ ros2 topic pub --once /imu/data sensor_msgs/msg/Imu "{header: {stamp: {sec: 1}, frame_id: gnss_local}, linear_acceleration: {x: 1.0, y: 0.0, z: 0.0}}"
```

1秒後の測定データを送信します。

```bash
$ ros2 topic pub --once /imu/data sensor_msgs/msg/Imu "{header: {stamp: {sec: 2}, frame_id: gnss_local}, linear_acceleration: {x: 1.0, y: 0.0, z: 0.0}}"
```

出力例：

```text
Estimated position: x=0.500 m, y=0.000 m
```

### GNSSによる位置補正

```bash
$ ros2 topic pub --once /fix sensor_msgs/msg/NavSatFix "{header: {stamp: {sec: 2}}, status: {status: 0, service: 1}, latitude: 35.68539, longitude: 140.02613}"
```

出力例：

```text
Estimated position: x=0.216 m, y=0.000 m
```

### 推定位置の確認

別のターミナルで以下を実行し、
センサデータを送信すると推定位置を確認できます。

```bash
$ source ~/ros2_ws/install/setup.bash
$ ros2 topic echo /estimated_position
```

## 注意事項

- 本パッケージは2次元の自己位置推定を対象としています。
- 高度および姿勢の推定には対応していません。
- GNSSの座標変換には地球の球体近似を使用しています。
- IMUの入力には、東・北方向への座標変換および重力成分の除去が済んだ加速度を使用してください。
- IMUの `frame_id` は `gnss_local` としてください。
- GNSSとIMUには共通の時刻基準を使用してください。
- 測定間隔が2秒を超えた場合、次の有効なGNSS測位情報を用いて推定を再初期化します。
- カルマンフィルタのノイズ分散には固定値を使用しています。
- 疑似センサデータによる動作確認を行っており、実機による飛行試験は行っていません。
- 測定時刻には0より大きいタイムスタンプを指定してください。
- 初回の有効なGNSS測位情報を受信するまで、IMUデータは処理されません。
- 直前に処理した測定時刻より古いデータは破棄されます。

## テスト

以下のコマンドで単体テストとROS 2通信テストを実行できます。

```bash
$ cd ~/ros2_ws/src/gnss_imu_fusion
$ python3 -m pytest test/test_kalman.py test/test_fusion.py -v
```

## 動作確認環境

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Python 3.12.3

## 必要なパッケージ

- rclpy
- sensor_msgs
- geometry_msgs
- python3-pytest（テスト用）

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
