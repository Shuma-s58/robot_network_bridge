# robot_network_bridge

Jetson向けROS 2（ament_python）パッケージ。計画書の
[mission.py](https://github.com/Shuma-s58/omni_return_sim/blob/16e7b888039764303e104ae01cab546625b6191c/omni_return_sim/mission.py)
に合わせた構成。カメラ画像はここを経由しない。ROS 2環境のPython標準ライブラリと
rclpy、std_msgs、geometry_msgsを使用する。YOLOやFlorenceの仮想環境は使用しない。

## Jetsonでのビルド

ROS 2とcolconを導入済みのJetsonに、このディレクトリを丸ごと配置する。
ROS 2ディストリビューションのsetup.bashを読み込んだシェルを使う。

```bash
cd ~/robot_network_bridge
colcon build --base-paths . --packages-select robot_network_bridge --symlink-install
source install/setup.bash
ros2 run robot_network_bridge bridge
```

3台共通の `~/.config/robot_network.json` に実際のIPv4アドレスを設定する。
例のアドレスは説明用。jetson_ip はJetson自身のLAN側IP、florence_ip は推論PC。

```json
{"jetson_ip": "192.0.2.10", "florence_ip": "192.0.2.20"}
```

設定がない場合は送受信とも127.0.0.1。ROS 2パラメータ capture_url、bind_host、port で上書き可能。
**目標配信は既定で有効。** 配信を止めて確認する場合は次のコマンドで起動する。

```bash
ros2 run robot_network_bridge bridge --ros-args -p publish_goals:=false
```

HTTPは認証・暗号化なし。信頼できるLANで送信PCのみにアクセスを制限する。
外部推論時はomni_return_simのreal_robot.launch.pyで `local_vision:=false` を指定し、
同一トピックにローカル推論を重複配信しない。

## 接続するPC

- Jetsonで `python3 ~/florence2_work/jetson_c1_server.py --camera 4` を起動。
- 推論PCで `python florence2_pillars_server.py --c1-url http://JETSON_LAN_IP:8000/video`。
- 落下推定PCでC1・C2を校正し、時刻を同期。ロボットが校正姿勢で静止している間に
  `python main.py`。
  C1が移動する前に推定を停止する。ブリッジはカメラ姿勢を補償しない。

## 撮影要求

/florence2/capture_request のString JSONをPOST /captureへ転送する。
同時に処理する要求は1件。待機中は新しい要求も含めてキューに積まず、missionの1秒周期の再送で受け付ける。
request_id、source_id、撮影時刻、フレーム番号、距離、横ずれ、推論時間を確認し、
正当な成功または失敗応答を /florence2/estimate にString JSONで転送する。
PC再起動時のsource_id変更はmissionで検知する。通信エラーや不正応答はログに残し、
送信元を捏造せずmissionの再送・期限管理に任せる。HTTPソケットのtimeout_sは既定18秒。
PC側の処理期限15秒より長く、missionの認識期限30秒より短くする。

## 落下予測と目標発行

GET /ready は待機可否 ready と移動条件 radius_m、speed_mps、delay_s を返す。
落下推定PCは送信前にこれを照会する。ROS 2側でも採用直前に再判定する。
旧形式の返球情報のない予測は目標に変換しない。

POST /landing は landing_estimation のJSONを最大16 KiBまで受信し最新1件を保持する。
202は受信を示す。目標採用の保証はない。必ず以下を実機条件と照合する。

- /mission/state のJSONが0.5秒以内、READYまたはDONE、基準あり、pending_goalなし。
- valid=true、frame_id=home、unit=m。観測は待機開始以降かつ過去250 ms以内。
  予測は観測後2秒以内。最初の有効なsource_idを固定する。推定PC再起動時はブリッジも再起動する。
- direction=inbound、vy_mps < −epsilon_mps（既定0.1 m/s）、inbound_frames が
  direction_frames（既定3）以上、samples が5以上。着地点の y_m は home_boundary_y_m
  （既定0.0 m）未満。+Yを相手側とし、これらのROSパラメータは落下推定側と合わせる。
- 同一return_id、同一track_idで異なるprediction_idの2観測が150 ms以内に続き、位置差3 cm以内、
  着地時刻差100 ms以内。半径radius_m以内（既定・上限0.5 m）。
- 残り時間が delay_s（既定1.0秒）＋原点からの距離 / speed_mps（既定0.15 m/s）以上。
  仮の見積もりであり到達保証はない。既定値では0.15 m超は予測期間内に到達できない。
  実測した撮影・推論・通信・制御遅延を反映し、速度はmissionと合わせる。

publish_goals=falseでは候補をログ表示する。撮影要求の中継は有効なので、
実機試験前は車体駆動を切り離す。既定のpublish_goals=trueでは/goal_pose にhome絶対座標のPoseStampedを1回配信し、
配信後はミッション進行を確認してからDONEに戻るまで次の目標を送らない。
同じreturn_idはブリッジのプロセス内で再採用しない。/cmd_velやタスク完了サービスを操作しない。
通信断・目標の失効後も既に開始した移動は取り消せない。停止は既存の制御系で管理する。

## オフライン試験

```bash
cd ~/robot_network_bridge
python3 -m unittest discover -s test -v
```

ROS 2不要。ループバックの模擬HTTP通信と判定ロジックをテストする。
package.xml の保守者とライセンスは未確定の仮値。
