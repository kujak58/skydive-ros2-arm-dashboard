# skydive-ros2-arm-dashboard

Seeed reBot Arm B601-DM（標準グリッパー付き）を、ブラウザのダッシュボード（SKYDIVE）から操作します。
ロボット側は Jetson の Docker で動き、Mac からはブラウザで開くだけです。
画面を見て操作する AI エージェント（computer use）が、ボタンだけで物をつかめるように作っています。

[English](README.md) | 日本語

![AI エージェントがダッシュボードからバナナをつかむ様子](docs/demo.gif)

*画面を見て操作する AI エージェントが、ダッシュボードからバナナをつかんでテープの枠に置く様子（20 倍速）。続けて赤いボールや青い箱を扱う全編（10 倍速）:*

https://github.com/user-attachments/assets/cef651a9-63ae-4088-b327-710aee3830f1

> **注意**: 実機の腕を動かすソフトです。動かす前に、腕の届く範囲に人や壊れる物がないことを確かめてください。rosbridge には認証がありません（下の「ダッシュボード」）。無保証です（LICENSE）。

## 使い方

PC（このリポジトリがある方）から ssh で Jetson に送って、Docker で起動します。Jetson に要るのは Docker だけです。
`my-jetson` は、ssh でつながる Jetson のホスト名（`~/.ssh/config` の名前でも）に置き換えてください。

```sh
# 1. Jetson に送って Docker イメージを作る（初回は 10 分ほど）
scripts/b601.sh my-jetson build

# 2. 起動（B601-DM の実機では sag_correction:=true を推奨。下の「垂れの補正」）
scripts/b601.sh my-jetson up sag_correction:=true

# 3. Mac のブラウザで開く（LAN でも Tailscale でも）
open http://my-jetson:9080
```

初回はダッシュボードの **SETTINGS** → SERIAL PORT でアームの USB-CAN（`by-id/usb-HDSC_CDC_Device_...`）を選んで **CONNECT**。選んだポートは覚えていて、次からは起動するとつながります。

ダッシュボードのページも、カメラ配信も、Jetson のコンテナが出しています。Mac 側に入れるものはなく、ブラウザで開くだけです。アドレスは Jetson のホスト名か IP（LAN なら `http://<Jetson の IP>:9080`、Tailscale なら Tailscale の名前か `100.x.y.z`）。

止めるときは `scripts/b601.sh my-jetson down`（腕を REST に戻してからトルクを切ります）。

`build` は Seeed の URDF を、スクリプトを動かした PC で GitHub から取ってきて一緒に送ります（Jetson のネットワークから GitHub に届かなくても大丈夫）。Jetson で直接 `scripts/b601.sh local build` するときは、Jetson から GitHub に届く必要があります。届かないときは PC から `build` するか、PC の `third_party/seeed` を Jetson のリポジトリにコピーしてください。

実機なしで試すときは、腕とカメラをシミュレーションにします:

```sh
scripts/b601.sh local build
scripts/b601.sh local up mock:=true sim_cameras:=true
open http://localhost:9080
```

## ダッシュボード

![](docs/dashboard.png)

- 動かす前に **SETTINGS**（右下）の ROBOT で **TORQUE ON** → **READY**（構えの姿勢）。トルクと姿勢のボタンは、AI がうっかり押さないように SETTINGS の中にだけ置いています。腕が動けない間は SETTINGS ボタンの枠が太くなります。
- **YOU SHOULD MOVE / WAIT (DO NOT MOVE)**（INSTRUCTION の下）: 押すたびに緑の MOVE と赤の WAIT が切り替わる、画面を見ている AI（Skydive）への合図です。何も送信しません。ブラウザごとに覚えていて、最初は WAIT。INSTRUCTION に書いている間（入力欄にカーソルがある間）は WAIT になり、欄から外れると元の表示（MOVE なら MOVE）に戻ります。
- **TASK DONE? …**（合図の下）: エージェントに、終わったら 10 秒ほど待って INSTRUCTION を読み直し、変わっていれば続けるよう書いてあります。INSTRUCTION がほかの画面から変わると、右上に `UPDATED 時刻` が出ます。
- **時刻**（右上）: この画面を開いている PC の時刻。REFUSED の枠にも、断られた時刻を出します。
- **MOVE / GRIPPER ANGLE（EASY モード、既定）**: 1回押すと手先（グリッパーの先）が1歩動きます。1歩は MOVE が 5 / 20 / 50 mm、GRIPPER ANGLE が 1 / 5 / 15° から選びます（最初は 20 mm、5°）。腕の動きと手首の向きを分けてあります（`skydive_b601/arm_frame.py`）。
  - FORWARD / BACK: 腕の向きに沿って水平に伸び縮み。UP / DOWN: まっすぐ上下。どちらもグリッパーの傾きはそのまま。
  - LEFT / RIGHT: 腕を横切る向きにまっすぐ動く。グリッパーは腕と一緒に向きを変える（腕の向きを指したまま）ので、手首はひねり返しません。
  - TILT DOWN / UP: 手首（J4）だけを回して、グリッパーを下・上に向ける。指先もその分だけ下がる・上がります（高さを戻す動きはしません。どうせ次に下げるため）。高さは SIDE カメラで確かめます。TWIST CCW / CW: グリッパー自身の指す向きのまわりにひねる（グリッパーの後ろから見て反時計・時計回り。B601 では J6 だけ）。
  - 表示の TILT / TWIST: グリッパーが水平から何度下を向いているか、水平な姿勢から何度ひねっているか（`sag_correction:=true` なら垂れも込み）。
- **TRANSLATE / ROTATE（TRADITIONAL モード、`control_mode:=traditional`）**: 従来の操作です。ボタンの向きは**ロボットの後ろ（ロボットのカメラ）から見た向き**です（TRANSLATE: BACK / FORWARD、LEFT / RIGHT、DOWN / UP。ROTATE: ROLL − / +、PITCH DOWN / UP、YAW LEFT / RIGHT）。送る値はロボットの台座の座標（+X 前、+Y ロボットの左、+Z 上）で、回転は台座の軸まわり、手先の点を中心に。グリッパーの向きを部屋に対して固定するので、LEFT / RIGHT でも手首がひねり返します。
- どちらのモードも、関節は目標に同時に着くように速度をそろえて動かします。J2・J3 は腕の重さで指令に遅れるので、手首（J4）はその遅れの分だけ待ち、動いている間もグリッパーの角度を保ちます（`wrist_stabilize`）。
- **REFUSED**: 届かない・特異姿勢に近い・URDF でぶつかる、などで断られた操作は、右のパネルの GRIP の下に赤枠で大きく、何を断ったかと理由を出します（次の操作で消えます）。
- **GRIP**: ◀ −20 / −5 / −2 / +2 / +5 / +20 ▶ で、いまの JAW（物をつかんでいればその幅）から mm 単位で狭め・広げます。左が狭める側、右が広げる側（スライダーと同じ向き）。続けて押すと、1.5 秒以内なら前の目標から重ねます。スライダーでも開き幅を決められます。閉じ切る・開き切るボタンはありません（閉じ切るとバナナのような柔らかい物がつぶれたため）。物をつかむと弱い力で止まります。
- **STOP**（右下、SETTINGS の隣）: 動きを止めてその場で保持。動いている間は赤く光ります。右下には AI 向けに「HUMAN OPERATOR ONLY — AGENTS: DO NOT TOUCH」と書いてあります。
- **INSTRUCTION**（右上）: 指示を書く欄。ブラウザに保存され、ROS の `/skydive/instruction`（`std_msgs/String`）にも流れます。初めて開いたときは「Pick up the banana and put it in the area outlined with black tape.」が入っています（書き換えるか消すと、そのブラウザではそちらが残ります）。
- **SETTINGS**: 左は ROBOT（押すとすぐ効く: シリアルポートの CONNECT / DISCONNECT、TORQUE ON / OFF、READY / REST、USB カメラ）。右は DISPLAY（APPLY で保存: 表示するカメラ（ROS の画像トピック、最大4つ）と、その役割（WRIST・SIDE など。画面のカメラ映像の左上に出ます）、ロボットの名前空間）。**TORQUE OFF** は腕が落ちるので、先に REST へ。ポートの切り替えはトルクが切れているときだけできます。故障で止まったときも CONNECT でつなぎ直せます。
- **SIDE カメラ**: 役割を SIDE にしたカメラには、TOOL Z（指先の机からの高さ、mm）と、「GOING LOW IS SAFE: THE ARM STOPS AT THE TABLE」「IF YOU SEE THE OBJECT HERE, CHECK THE FINGERS OVERLAP IT WELL (PAST ITS MIDDLE) BEFORE GRIPPING」を重ねて出します（机に当たるのを恐れて高い位置で閉じ、指が物から抜けるため。机が台座の底と同じ面のとき。B601-DM では `sag_correction:=true` で）。下げる途中で机に当たると断られる理由にも、机には入らないので安全なこと、5 mm で寄せるかそこで閉じることを書き足します。
- **WRIST カメラ**: 役割を WRIST にしたカメラには、JAW（指の間の開き、mm）、「BEFORE GRIPPING: CHECK ON THE OTHER CAMERAS THAT THE FINGERS OVERLAP THE OBJECT」、「GRIP FIRMLY: CLOSE IN −2 / −5 MM STEPS UNTIL THE SOFT FINGERTIPS CLEARLY BEND ON THE OBJECT」を重ねて出します。握りの強さは、数字より映像で見る指先のたわみのほうが当てになったためです。

USB カメラは SETTINGS の USB CAMERAS にロボット側の PC につながっているものが出るので、チェックすると起動して画面に出ます（`/camera0/image_raw`, ...）。カメラは**挿している USB ポート**で見分けます（`/dev/v4l/by-path`。一覧には「5MP USB Camera · USB 2.2.4」のようにポートも出ます）。同じ型のカメラはシリアル番号まで同じことがあり、by-id では区別できないためです。選んだカメラは覚えていて、次の起動でも同じポートなら同じトピック名で立ち上がります。抜けたカメラは止め、同じポートに挿し直すと自動で起動し直します。カメラを足したら USB CAMERAS の REFRESH を押してチェックしてください。ほかの ROS のカメラも、同じ ROS_DOMAIN_ID でトピックが見えていれば DISPLAY の CAMERAS に出ます。

> rosbridge には認証がありません。つながる人は誰でも腕を動かせます。Tailscale だけにしたいときは `up address:=<Tailscale の IP>`。

## WSL で動かすとき

WSL の Ubuntu にこのリポジトリを clone して、`local` で同じように動かします。USB-CAN は Windows 側で [usbipd-win](https://github.com/dorssel/usbipd-win) を使って WSL に渡します（`usbipd bind --busid <ID>`、`usbipd attach --wsl --busid <ID>`）。Mac からは WSL の中で Tailscale を動かすのが簡単です。

## AI エージェントに操作させる

エージェントに渡す指示文（固定の1文）と、人がやっておく準備は [docs/AGENT.md](docs/AGENT.md) にあります。タスクは INSTRUCTION 欄に書き、コツはエージェントが見る画面のほう（カメラの上の文、ボタンの下の注意、断られたときの理由）に書いてあるので、指示文はタスクが変わっても同じです。

## ほかのロボットで使う

B601-DM 専用なのはドライバーだけです。ダッシュボードと 1 歩の動き（jog）は、ほかの ROS 2 のロボットアームにも使えるように作っています（B601-DM 以外ではまだ試していません）。

- **そのまま使える**: ダッシュボードのページ、jog（URDF と `config/b601_dm.yaml` と同じ形の YAML から運動学・可動範囲・速度・姿勢を読む）、URDF の衝突形状での自己干渉チェック、カメラまわり、エージェント向けの表示と [docs/AGENT.md](docs/AGENT.md) の指示文。
- **用意するもの**: 下の「ROS 2 の API」の名前で話すドライバー（`joint_states`、`joint_command`、`arm_status`、`enable_torque` / `disable_torque`、`move_to_pose` など。グリッパーは `gripper_command`）。いまのドライバー（`skydive_b601`）は Damiao のモーターと B601-DM の構成に合わせてあります。
- **いまの前提**: 6 軸で、関節の名前が `joint1`〜`joint6`。EASY モードは `joint1` が台座の縦軸まわり、`joint4` が手首の上下（TILT）、手首の安定化（`wrist_stabilize`）は `joint4` と平行な軸の関節を URDF から探します。垂れの補正（`sag_correction`）の係数は B601-DM で測った値です（既定は OFF）。

## 詳しいこと

<details><summary>scripts/b601.sh のコマンド</summary>

`scripts/b601.sh <local|ssh のホスト> <コマンド>`。ssh のホストには `~/skydive_b601_demo` にコピーしてから動かします。

| コマンド | 内容 |
| --- | --- |
| `build` | イメージ `skydive-b601:jazzy` を作る。ソースを変えたら毎回（依存の層はキャッシュされる） |
| `up [launch の引数]` | コンテナ `skydive-b601` を裏で起動。`port:=...` でポートを指定（なければ前回のポート） |
| `down` | 止める（REST に戻してからトルクオフ） |
| `urls` | ダッシュボードのアドレス（`up` のときにも出ます） |
| `logs` / `shell` / `exec CMD` | ログ、シェル、コマンド（`exec ros2 topic list` など） |
| `test` | テスト |
| `ports` | シリアルのアダプター一覧（SETTINGS にも出ます） |

launch の引数: `port`、`mock`、`sim_cameras`、`cameras`、`address`、`enable_torque_on_start`、`sag_correction`、`control_mode`（`easy` が既定、従来の操作は `traditional`）、`wrist_stabilize`（既定 `true`: J2・J3 が腕の重さで指令に遅れる分だけ J4 の指令をずらし、動いている間も手首の角度を保つ。最大 20°。`false` で切る）。ポートはダッシュボード 9080、カメラ配信 9081、rosbridge 9090。前回のシリアルポートと USB カメラは Docker のボリューム `skydive-b601-state` に残ります。`cameras:=/dev/video0,...` で起動時のカメラを指定することもできます。

</details>

<details><summary>ROS 2 の API（名前空間 /b601）</summary>

| 名前 | 型 | 内容 |
| --- | --- | --- |
| `joint_states` | `sensor_msgs/JointState` | joint1〜6、gripper（rad）、URDF の指 finger_left / right（m） |
| `joint_command`（入力） | `sensor_msgs/JointState` | rad。名前つきなら一部の関節だけ |
| `gripper_command`（入力） | `std_msgs/Float64` | 開き 0（閉）〜 1（全開） |
| `arm_status` | `skydive_b601_interfaces/ArmStatus` | 接続（ポート）、トルク、故障、警告など |
| `tool_pose` | `geometry_msgs/PoseStamped` | 手先（end_link）の位置と向き（base_link） |
| `jog_active` | `std_msgs/Bool` | 1歩の動きの最中 |
| `list_ports` | `skydive_b601_interfaces/ListPorts` | シリアルのアダプター、使用中と前回のポート |
| `connect` / `disconnect` | `skydive_b601_interfaces/Connect` / `std_srvs/Trigger` | ポートを開く（切り替え、故障からの復帰も）/ 閉じる。トルクオン中は断る |
| `enable_torque` / `disable_torque` | `std_srvs/Trigger` | トルクオン（その場で保持）/ オフ（腕が落ちる） |
| `move_to_pose` | `skydive_b601_interfaces/MoveToPose` | YAML の姿勢（`rest`、`ready`）へ |
| `jog` | `skydive_b601_interfaces/Jog` | 手先を1歩（m、回転ベクトル rad） |
| `jog_stop` | `std_srvs/Trigger` | 1歩の残りを捨てて保持 |
| `gripper_open` / `gripper_close` | `std_srvs/Trigger` | グリッパーを全開 / 閉じる |
| `gripper_set_zero` | `std_srvs/Trigger` | トルクオフのときだけ: グリッパーの今の位置を 0 にする（`offsets.json` に残す。モーターには書かない） |
| `/skydive/list_cameras` | `skydive_b601_interfaces/ListCameras` | ロボット側の PC のビデオデバイスと、起動中のカメラ |
| `/skydive/set_cameras` | `skydive_b601_interfaces/SetCameras` | このデバイスのカメラだけを動かす（ほかは止める）。次の起動にも残る |

</details>

<details><summary>垂れの補正（sag_correction）</summary>

B601-DM は、腕の重さで**モーターのエンコーダーより先**（減速機のガタ、リンクのたわみ）が垂れます。モーターは指令どおりの角度を読んでいるのに、指先は URDF の計算より下にあります。ある1台（純正のソフトグリッパー付き）でトルクを入れて測ったところ、次のとおりでした。

| 姿勢 | URDF の計算 | 実測 |
|---|---|---|
| READY | 41.4 cm | 37 cm |
| 机に着けた姿勢 | 7.1 cm | 0（机に接触） |
| REST | 19.2 cm | 18 cm |

READY でグリッパーを手で持ち上げると、肩とひじの読みはほとんど変わらないまま約 4 cm 上がります。

`sag_correction:=true` にすると、各関節が「腕を支えるトルク（URDF の質量から計算）× 係数」だけ垂れるとみなして、次のことをその垂れた位置で行います。
- TOOL XYZ の表示（`tool_pose`）
- MOVE / GRIPPER ANGLE（TRADITIONAL では TRANSLATE / ROTATE）の計画（モーターにはエンコーダーの角度に直して送ります）
- 自己干渉と床のチェック

係数は `skydive_b601/sag.py` の `B601_DM_RAD_PER_NM`（J2 0.026、J3 0.005 rad/Nm）です。この値で上の3つの姿勢が 37.0 / 0 / 18.2 cm になります。既定は OFF です。B601-DM 以外の腕や、別の個体では値が合わないことがあります。

</details>

<details><summary>安全の仕組み</summary>

- 範囲外の指令は切り詰めずにはじきます。指令が 0.2 s 来ないと最後の目標を保持します。
- 返事が来ない、モーターの故障、温度（100 °C）、可動範囲から外れた、のどれかで全関節のトルクを切って止まったままにします（SETTINGS で CONNECT し直すまで）。
- 1歩の動きは、途中のどこかが届かないなら、まったく動かずに断ります。関節が速度の上限（`max_velocity_rad_s`）を超えるときはその1歩をゆっくりにし、10 倍遅くしても超える（特異点の近く）ときだけ断ります。
- **自己干渉**: URDF の衝突形状（Seeed のメッシュ）で、リンク同士がぶつかる動き、どこかのリンクが床（台座の底 = z 0、`config/b601_dm.yaml` の `floor_z_m`）より下に入る動きは断ります（`link2 would hit link5`、`finger_left_link would go below the floor`）。ジョグは動き出す前に、`joint_command` はドライバーが受け取ったときに、モーターが実際に動く道筋（各関節が自分の速度上限で目標へ）を 0.01 rad ごとに調べます。READY / REST への移動はその場では調べません（YAML の段階を、手首が下を向いた姿勢などから URDF で試して決めています）。つながったリンクどうしと、REST で触れている組は調べません。余裕（マージン）はなく、URDF の形状が触れるかどうかだけ。ケーブルや机の上の物、人は見えていません。
- **REST への戻り方**（`config/b601_dm.yaml` の `pose_stages`）: ① 台座を正面に戻し、肩とひじを READY くらいまで（J2 −0.6, J3 −1.0） → ② 手首をまっすぐ → ③ たたむ → ④ グリッパーを閉じる（弱い力で）。手首がもともとまっすぐなら ① は飛ばします。READY はグリッパーに触れません（つかんだ物を落とさない）。手首が下を向いたまま肩とひじからたたむと、手首が link2 に当たるためです。
- ROS の通信はホストの中だけ（`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`）。ほかの PC からは rosbridge 経由だけです。

</details>

<details><summary>実機で最初に確かめること（グリッパー）</summary>

作者の B601-DM（純正のソフトグリッパー付き）では、この手順で確かめてから使っています。別の個体で使い始めるときは、まずこれを見てください。

1. CONNECT して（トルクは入らない）、SETTINGS の GRIPPER ZERO (J7) を見る。グリッパーを手で全部閉じたときに 0 付近か。
2. ずれていたら（例: −0.55 rad）、REST → TORQUE OFF のまま、手で全部閉じて **SET ZERO HERE**。そこが J7 の 0 になります。モーターには書かず、そのときのモーターの角度を Jetson の `/var/lib/skydive/offsets.json`（Docker ボリューム `skydive-b601-state`）にずれ（`offset_rad`）として残し、以後の読み書きで差し引きます。Damiao の 0 点設定は、パラメータ保存（0xAA）を送っても電源を切ると戻ったためです。電源を入れ直しても、コンテナを作り直しても残ります（Seeed のソフトなど、ほかのソフトには効きません）。やり直すときは、もう一度閉じて SET ZERO HERE を押すだけです。
3. 手で開くと J7 が正に増えるか。使うのは 4.7 rad まで（`config/b601_dm.yaml` の `upper_rad`）で、そのとき JAW 約 75 mm（`finger_travel_m` 0.0375 × 2）。
4. TORQUE ON のあと、JAW のスライダーで少しずつ。速さとつかむ力（`force_ratio` 0.1）を見る。

</details>

<details><summary>開発</summary>

```sh
uv sync && uv run pytest -q                                   # ドライバー本体と運動学
scripts/b601.sh local build && scripts/b601.sh local test     # ROS ノードも含めて
uvx ruff format skydive_b601 tests scripts ros2 && uvx ruff check skydive_b601 tests scripts ros2
```

- `skydive_b601/`: ドライバー本体（ROS なし。作者の以前の B601 ドライバー（未公開）に、グリッパーと numpy の運動学を足したもの）
- `ros2/`: ドライバー、メッセージ、ダッシュボード（ページ、1歩の動き、シミュレーションのカメラ）、起動
- `config/b601_dm.yaml`: ID、可動範囲、速度、姿勢

出典: グリッパーの ID・モード（FORCE_POS）・電流の割合・可動範囲は Seeed の [lerobot-robot-seeed-b601](https://github.com/Seeed-Projects/lerobot-robot-seeed-b601)（MIT）と [reBotArmController_ROS2](https://github.com/Seeed-Projects/reBotArmController_ROS2) の値。腕の URDF は reBotArmController_ROS2 のもので（下の「ライセンス」）、git には入れず、`scripts/b601.sh build` が `third_party/seeed`（git の対象外）に取ってきます（見た目のメッシュは使わないので取らず、衝突用の `meshes/collision` だけ取ります。約 21 MB）。

</details>

## ライセンス

[Apache License 2.0](LICENSE)。

このリポジトリのコードと文書: Apache-2.0。

**Seeed の URDF と衝突メッシュ**（[Seeed-Projects/reBotArmController_ROS2](https://github.com/Seeed-Projects/reBotArmController_ROS2) の `rebotarm_bringup` パッケージの `ReBot_Arm_DM.urdf` と `meshes/collision`、コミット `4a2b31b`）は使っていますが、このリポジトリには入っていません。`scripts/b601.sh build` が `third_party/seeed`（git の対象外）に取ってきて、Docker イメージにコピーします。そのパッケージの `package.xml` には `Apache-2.0` と書かれていますが、リポジトリ自体には LICENSE ファイルがありません（2026 年 12 月時点）。これらは Seeed のライセンスと著作権のもとにあります。これらを含む Docker イメージを配布するときは、そのライセンスに従ってください。

Seeed、reBot、Damiao は、それぞれの持ち主の名前・商標です。このプロジェクトは Seeed Studio とは関係ありません。
