# ７千円のロボットアームをローカル LLM で動かそう！ サンプルコード

書籍『７千円のロボットアームをローカル LLM で動かそう！』（太田 義則 著）のサンプルコードです。

約7千円の 5 自由度ロボットアームを、ROS 2 / MoveIt 2 と、PC の中で動くローカル LLM（LM Studio + Hermes Agent）で動かします。「赤いブロックを右に置いて」のように話しかけると、アームが動きます。

<img width="480" height="768" alt="cover_small" src="https://github.com/user-attachments/assets/5357e2c3-69dc-4503-96fc-cea62712db4b" />


## 動作環境

| 項目 | バージョンなど |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| モーション計画 | MoveIt 2（moveit_py）、ros2_control |
| LLM | LM Studio + Gemma 4 E4B（`google/gemma-4-e4b`） |
| エージェント | Hermes Agent |
| マイコン | Raspberry Pi Pico 2 W（micro-ROS / Pico SDK、MicroPython） |
| 音声合成 | VOICEVOX |

環境の作り方は、書籍の第2章（PC シミュレーション開発環境）と第11章（ファームウェア開発環境）を見てください。

## フォルダの構成

フォルダは章ごとに分かれています。各章のフォルダには、**その章で新しく作るファイル・書き換えるファイル**が入っています。後の章のフォルダに同じ名前のファイルがあるときは、後の章のほうが新しい版です。

「コピー先」は、サンプルコードのファイルを置く場所です。

### 前半：自然言語でアームシミュレータを動かす

| フォルダ | 章 | 内容 | コピー先 |
|---|---|---|---|
| `chap03/` | 第3章 アームのモデリング | アームの URDF / xacro、RViz 2 で表示する launch | `~/ros2_ws/src/arm_description/urdf/`、`.../launch/` |
| `chap04/` | 第4章 MoveIt Setup Assistant | Setup Assistant で作った MoveIt 2 のコンフィグパッケージ | `~/ros2_ws/src/arm_moveit_config/` |
| `chap05/` | 第5章 ros2_control でアームを動かす | ros2_control の設定と launch | `~/ros2_ws/src/arm_moveit_config/config/`、`.../launch/` |
| `chap06/` | 第6章 MoveIt 2 を Python で動かす | `arm_commander` パッケージ（`ArmCommander` クラスと練習用のプログラム）、SRDF | `~/ros2_ws/src/arm_commander/`、`~/ros2_ws/src/arm_moveit_config/config/` |
| `chap07/` | 第7章 LM Studio と Hermes Agent のセットアップ | Hermes Agent の設定、VOICEVOX で読み上げるスクリプト | `~/.hermes/config.yaml`、`~/robot_agent/` |
| `chap08/` | 第8章 ロボットアーム操作用 MCP サーバーを作る | MCP サーバー（`api_server.py`）、MCP サーバーを登録した設定 | `~/ros2_ws/src/arm_commander/arm_commander/`、`~/.hermes/config.yaml` |
| `chap09/` | 第9章 自然言語でアームシミュレータを操作する | アームの操作ルール（システムプロンプト） | `~/robot_agent/AGENTS.md` |

### 後半：自然言語でロボットアームを動かす

| フォルダ | 章 | 内容 | コピー先 |
|---|---|---|---|
| `chap10/` | 第10章 ハードウェアの準備 | LED・サーボの動作確認（MicroPython） | Pico 2 W（MicroPython） |
| `chap11/` | 第11章 ファームウェア開発環境と micro-ROS | micro-ROS の通信を確かめるファームウェア | `~/micro_ros_raspberrypi_pico_sdk/` |
| `chap12/` | 第12章 ロボットアームのファームウェアを作る | サーボを動かすファームウェア（補間処理・フェイルセーフ） | `~/micro_ros_raspberrypi_pico_sdk/` |
| `chap13/` | 第13章 自然言語でロボットアームを操作する | ros2_control のハードウェアコンポーネント `arm_pico_hardware` | `~/ros2_ws/src/arm_pico_hardware/` |
| `chap14/` | 第14章 ロボットアームを調整する | 位置・沈み量・グリッパー開閉の補正、調整用のツール | `~/ros2_ws/src/...`、`~/micro_ros_raspberrypi_pico_sdk/`、`~/ros2_ws/utility/` |

### 応用編：自然言語とカメラでロボットアームを動かす

| フォルダ | 章 | 内容 | コピー先 |
|---|---|---|---|
| `chap15/` | 第15章 カメラで物体を掴む | カメラ・色検出（`camera.py`・`vision.py`）、較正用のツール、カメラ用の操作ルール | `~/ros2_ws/src/arm_commander/arm_commander/`、`~/ros2_ws/utility/`、`~/robot_agent/` |
| `chap16/` | 第16章 安全設計 | 実行前確認・非常停止（`estop_console.py`）・ウォッチドッグ | `~/ros2_ws/src/arm_commander/`、`~/ros2_ws/src/arm_moveit_config/config/`、`~/micro_ros_raspberrypi_pico_sdk/` |
| `chap17/` | 第17章 発展的なトピック | Gazebo のシミュレーションで moveit_py を動かす | `~/ros2_ws/src/arm_description/`、`~/ros2_ws/src/arm_moveit_config/`、`~/gz_moveitpy/` |

第1章・第2章と付録には、サンプルコードはありません。

## 使い方

1. 書籍の手順で、ワークスペース（`~/ros2_ws`）とパッケージを作ります。
2. 読んでいる章のフォルダから、表の「コピー先」にファイルをコピーします。
3. ワークスペースをビルドします。

   ```bash
   cd ~/ros2_ws
   colcon build --symlink-install
   source install/setup.bash
   ```

ファームウェア（第11・12・14・16章）は `~/micro_ros_raspberrypi_pico_sdk` でビルドし、Pico 2 W に書き込みます。手順は第11章を見てください。

## 注意

- 第11章のファームウェアは **Pico 2 W 用**です。Pico 2 とは LED の端子が違います。
- 実機のアームを動かすときは、第16章の安全対策（非常停止など）を必ず入れてください。アームの近くに手や物を置かないでください。
- 第7・8章の `config.yaml` は Hermes Agent の設定ファイル全体です。LM Studio（`http://127.0.0.1:1234/v1`）と MCP サーバー（`http://127.0.0.1:8000/mcp`）の場所は、自分の環境に合わせて変えてください。

## 書籍

『７千円のロボットアームをローカル LLM で動かそう！』 太田 義則 著（Kindle 版）
コードの説明・配線・調整の方法は、書籍を見てください。

## ライセンス

[MIT License](LICENSE) で公開しています。

自由に使用・改変・再配布できます。再配布するときは、著作権表示とライセンスの文面を残してください。コードは無保証です。実機のアームを動かすときは、自分の責任で安全に注意してください。
