"""非常停止コンソール（16.3）

起動しておき、キー 1 つで /estop を送る常駐ノード。
  e またはスペース : 非常停止（/estop true → コントローラ停止）
  r               : 解除（コントローラ有効化 → /estop false）
  q               : 終了（停止状態は変えない）

ros2 topic pub --once はコマンドの起動とノードの発見に約 1 秒かかる。
このノードは起動時に publisher を作り、Pico 2 との接続を済ませておくので、
キーを押してから送信までの遅れがほとんどない。
"""
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from controller_manager_msgs.srv import SwitchController

CONTROLLERS = ["arm_controller", "gripper_controller"]
REPUBLISH_SEC = 0.5      # 停止中は true を送り続ける（Pico 2 が再接続しても停止を保つ）
WAIT_SEC = 5.0           # 起動時の発見と、サービスの応答を待つ時間


class EstopConsole(Node):
    def __init__(self):
        super().__init__("estop_console")
        self.pub = self.create_publisher(Bool, "/estop", 10)
        self.switch = self.create_client(SwitchController,
                                         "/controller_manager/switch_controller")
        self.active = False           # 非常停止中か
        self.ctrl_stopped = False     # コントローラの停止を確認できたか
        self.pending = None           # 応答待ちの停止要求
        self.late = False             # 「応答なし」などを表示した後か
        self.lock = threading.RLock()
        self.create_timer(REPUBLISH_SEC, self._tick)

    def _send(self, value):
        self.pub.publish(Bool(data=value))

    def _tick(self):
        if self.active:
            self._send(True)
            self._request_stop()      # 止まるまで送り直す（サービスが後から見つかった場合も）

    def _request(self, activate, deactivate):
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.BEST_EFFORT
        return self.switch.call_async(req)

    def _request_stop(self):
        """コントローラの停止要求を送る。停止済み・応答待ち・サービス未発見なら何もしない。"""
        with self.lock:
            if (not self.active or self.ctrl_stopped or self.pending is not None
                    or not self.switch.service_is_ready()):
                return
            self.pending = self._request([], CONTROLLERS)
            self.pending.add_done_callback(self._on_stopped)

    def _on_stopped(self, future):
        with self.lock:
            self.pending = None
            ok = future.result() is not None and future.result().ok
            if ok and self.active:
                self.ctrl_stopped = True
        if ok:
            print("  コントローラ停止: 完了" + ("（遅れて完了）" if self.late else ""),
                  flush=True)
        else:
            print("  コントローラ停止: 失敗。送り直します", flush=True)

    def estop(self):
        with self.lock:
            self.active = True
            self.ctrl_stopped = False
            self.late = False
        self._send(True)                          # まず Pico 2 を止める
        print(f"[{time.strftime('%H:%M:%S')}] 非常停止を送信", flush=True)
        self._request_stop()                      # 続けて軌道の実行を中断させる
        end = time.monotonic() + WAIT_SEC
        while not self.ctrl_stopped and time.monotonic() < end:
            time.sleep(0.01)
        if self.ctrl_stopped:
            return
        self.late = True
        if self.pending is not None:
            print("  コントローラ停止: 応答なし。ros2_control が止まっている可能性があります。"
                  "要求は再開した後に処理されます", flush=True)
        else:
            print("  コントローラ停止: controller_manager が見つかりません。"
                  "見つかりしだい送ります", flush=True)

    def release(self):
        if not self.active:
            # 起動し直した後などは、コントローラが止まっているか分からない
            print("  先に e でコントローラを止めてから r を押してください", flush=True)
            return
        if not self.ctrl_stopped:                 # 動いたままのコントローラで解除すると跳ぶ
            print("  コントローラの停止を確認できていないので解除しません", flush=True)
            return
        future = self._request(CONTROLLERS, [])
        end = time.monotonic() + WAIT_SEC
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not future.done():
            print("  応答なし。解除しません（ros2_control が止まっている可能性があります。"
                  "再開した後にもう一度 r を押してください）", flush=True)
            return
        if future.result() is None or not future.result().ok:
            print("  コントローラを有効にできなかったため、解除しません", flush=True)
            return
        with self.lock:
            self.active = False
            self.ctrl_stopped = False
        self._send(False)                         # コントローラが動き出してから解く
        print(f"[{time.strftime('%H:%M:%S')}] 解除しました", flush=True)


def main():
    rclpy.init()
    node = EstopConsole()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    end = time.monotonic() + WAIT_SEC             # Pico 2 とサービスが見つかるまで最大 5 秒待つ
    while ((node.pub.get_subscription_count() == 0 or not node.switch.service_is_ready())
           and time.monotonic() < end):
        time.sleep(0.1)
    n = node.pub.get_subscription_count()
    print(f"/estop の購読者: {n}" + ("（Pico 2 が接続されていません）" if n == 0 else ""))
    print("controller_manager: " + ("接続" if node.switch.service_is_ready()
                                    else "見つかりません（見つかるまでコントローラは止められません）"))
    print("e / スペース: 非常停止   r: 解除   q: 終了", flush=True)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)                         # Enter なしで 1 文字ずつ読む
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue
            key = sys.stdin.read(1)
            if key in ("e", " "):
                node.estop()
            elif key == "r":
                node.release()
            elif key == "q":
                break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        if node.active:
            print("非常停止のまま終了します（解除は estop_console を起動し直して e → r）")
        executor.shutdown()                       # spin を止めてから破棄する
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
