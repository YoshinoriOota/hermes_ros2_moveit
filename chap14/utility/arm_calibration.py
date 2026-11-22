from machine import Pin, PWM
import time
import math

# ------------------------------------------------------------
# 設定
# ------------------------------------------------------------

CENTER_US = 1500
PWM_PERIOD_US = 20000

# サーボへ送信できる絶対的なソフトウェア上限です。
# この範囲の端まで動かしてよい、という意味ではありません。
ABS_MIN_US = 500
ABS_MAX_US = 2500

MOVE_STEP_US = 5
MOVE_DELAY_MS = 30

PINS = { "J1": 2, "J2": 3, "J3": 4, "J4": 5, "J5": 6, "GRIP": 7 }

# ------------------------------------------------------------
# 初期化
# ------------------------------------------------------------
def us_to_duty(us):
  return int(us * 65535 / PWM_PERIOD_US)

servos = {}
current_us = {}
upright_us = {}
measurements = {}

for name, pin in PINS.items():
  servo = PWM(Pin(pin))
  servo.freq(50)
  servos[name] = servo
  current_us[name] = CENTER_US
  upright_us[name] = CENTER_US
  measurements[name] = {
      "us_v": None,
      # +側・-側の基準位置を別々に持つ（サーボは左右で縮尺が違うことがある）
      "us_h_pos": None, "rad_pos": None,
      "us_h_neg": None, "rad_neg": None,
      "limit_1": None, "limit_2": None,
  }

# 全サーボを、10.7節で組み立てた中心姿勢へ移動
for name in PINS:
  servos[name].duty_u16(us_to_duty(CENTER_US))
time.sleep_ms(1000)

# ------------------------------------------------------------
# サーボ操作
# ------------------------------------------------------------
def move_to(name, target_us):
  """選択した軸を、現在位置からゆっくり移動する。"""
  target_us = int(target_us)
  if target_us < ABS_MIN_US or target_us > ABS_MAX_US:
      print("拒否: パルス幅は {}～{} us の範囲で指定してください"
            .format(ABS_MIN_US, ABS_MAX_US))
      print("この範囲で水平に届かない場合は、反対側 (h-) で測るか、"
            "a 60 のように届く角度で記録してください")
      return False

  us = current_us[name]
  while us != target_us:
      distance = target_us - us
      if abs(distance) <= MOVE_STEP_US:
          us = target_us
      elif distance > 0:
          us += MOVE_STEP_US
      else:
          us -= MOVE_STEP_US

      servos[name].duty_u16(us_to_duty(us))
      current_us[name] = us
      time.sleep_ms(MOVE_DELAY_MS)

  print("{} = {} us".format(name, current_us[name]))
  return True

def return_upright(name):
  """指定軸を、測定済みの直立位置へ戻す。"""
  print("{} を直立位置へ戻します".format(name))
  move_to(name, upright_us[name])
  time.sleep_ms(500)

# ------------------------------------------------------------
# 測定値の保存
# ------------------------------------------------------------
def record_vertical(name):
  us = current_us[name]
  measurements[name]["us_v"] = us
  # 以後、この軸を戻す位置として使用する
  upright_us[name] = us
  print("{} 垂直位置 us_v = {} us".format(name, us))

def record_horizontal(name, horizontal_rad):
  row = measurements[name]
  if row["us_v"] is None:
      print("先に垂直位置を v コマンドで記録してください")
      return

  if current_us[name] in (ABS_MIN_US, ABS_MAX_US):
      print("警告: パルス幅の上限・下限で記録しています。")
      print("      本当に基準角に達していなければ、a 60 などで記録し直してください。")

  if horizontal_rad > 0:
      row["us_h_pos"] = current_us[name]
      row["rad_pos"] = horizontal_rad
      key = "us_h_pos"
  else:
      row["us_h_neg"] = current_us[name]
      row["rad_neg"] = horizontal_rad
      key = "us_h_neg"

  direction = "{:+.0f}度".format(math.degrees(horizontal_rad))
  print("{} 基準位置 {}: {} = {} us"
        .format(name, direction, key, current_us[name]))

  # 最重要：水平測定後は、その場で必ず直立へ戻す
  return_upright(name)


def record_limit(name, number):
  key = "limit_1" if number == 1 else "limit_2"
  measurements[name][key] = current_us[name]

  print("{} 可動端{} = {} us"
        .format(name, number, current_us[name]))
  # 可動端から次の操作を始めない
  return_upright(name)

# ------------------------------------------------------------
# 計算結果
# ------------------------------------------------------------
def show_result(name):
  row = measurements[name]
  print("")
  print("[{}]".format(name))
  print("  us_v     =", row["us_v"])
  print("  us_h_pos =", row["us_h_pos"])
  print("  us_h_neg =", row["us_h_neg"])
  print("  limit_1  =", row["limit_1"])
  print("  limit_2  =", row["limit_2"])
  required = (row["us_v"], row["limit_1"], row["limit_2"])

  if None in required or (row["us_h_pos"] is None and row["us_h_neg"] is None):
      print("  未測定の項目があります")
      return

  us_v = row["us_v"]
  min_us = min(row["limit_1"], row["limit_2"])
  max_us = max(row["limit_1"], row["limit_2"])

  trim_us = us_v - CENTER_US

  # +側・-側それぞれの縮尺 [us/rad]
  us_per_rad_pos = None
  us_per_rad_neg = None
  if row["us_h_pos"] is not None:
      us_per_rad_pos = (row["us_h_pos"] - us_v) / row["rad_pos"]
  if row["us_h_neg"] is not None:
      us_per_rad_neg = (row["us_h_neg"] - us_v) / row["rad_neg"]

  for label, k in (("+側", us_per_rad_pos), ("-側", us_per_rad_neg)):
      if k is not None and abs(k) < 1.0:
          print("  エラー: {} の基準位置が us_v に近すぎます".format(label))
          return

  # 片側しか測れていない場合は、その縮尺を反対側にも使う
  if us_per_rad_pos is None:
      us_per_rad_pos = us_per_rad_neg
      print("  注意: +側の基準位置が未測定です。-側の縮尺を +側にも使います。")
  if us_per_rad_neg is None:
      us_per_rad_neg = us_per_rad_pos
      print("  注意: -側の基準位置が未測定です。+側の縮尺を -側にも使います。")

  if us_per_rad_pos * us_per_rad_neg < 0:
      print("  エラー: +側と-側でパルス幅の向きが逆です。h+/h- の記録を見直してください")
      return

  def us_to_rad(us):
      # us_v から見て +側の基準位置と同じ向きなら +側の縮尺、逆なら -側の縮尺
      d = us - CENTER_US - trim_us
      k = us_per_rad_pos if d * us_per_rad_pos >= 0 else us_per_rad_neg
      return d / k

  # パルス幅の増加方向と関節角の増加方向が逆の場合にも対応
  angle_1 = us_to_rad(min_us)
  angle_2 = us_to_rad(max_us)

  rad_min = min(angle_1, angle_2)
  rad_max = max(angle_1, angle_2)

  print("")
  print("  min_us         = {}".format(min_us))
  print("  max_us         = {}".format(max_us))
  print("  TRIM_US        = {:.1f}".format(trim_us))
  print("  US_PER_RAD_POS = {:.3f}".format(us_per_rad_pos))
  print("  US_PER_RAD_NEG = {:.3f}".format(us_per_rad_neg))
  print("  可動下限(rad)   = {:.4f}".format(rad_min))
  print("  可動上限(rad)   = {:.4f}".format(rad_max))

  if us_per_rad_pos < 0:
      print("  注意: US_PER_RAD が負です。")
      print("        ファームウェア側も負の縮尺へ対応させてください。")

  half_pi = math.pi / 2
  if rad_max < half_pi or rad_min > -half_pi:
      print("  注意: この軸は ±90度の一方に届きません。")
      print("        ファームウェアの rad_min/rad_max と URDF の lower/upper には、")
      print("        上の可動下限・上限（から少し内側の値）を使ってください。")

  print("")
  print("| {} | {} | {} | {} | {} | {} | {:.1f} | {:.3f} | {:.3f} | {:.4f} | {:.4f} |"
        .format(
            name, us_v, row["us_h_pos"], row["us_h_neg"],
            min_us, max_us,
            trim_us, us_per_rad_pos, us_per_rad_neg,
            rad_min, rad_max,
        ))

def show_all():
  for name in PINS:
      show_result(name)

def show_help():
  print("""
コマンド:
axis J2       測定する軸を選ぶ
+             パルス幅を 5 us 増やす
-             パルス幅を 5 us 減らす
+ 20          パルス幅を 20 us 増やす
- 20          パルス幅を 20 us 減らす
goto 1510     指定したパルス幅へゆっくり移動
v             現在位置を垂直位置 us_v として記録
h+            現在位置を +90度の水平位置として記録（+側の縮尺）
h-            現在位置を -90度の水平位置として記録（-側の縮尺）
a 60          水平に届かない時、現在位置を +60度として記録
a -45         水平に届かない時、現在位置を -45度として記録
l1            現在位置を一方の可動端として記録
l2            現在位置を反対側の可動端として記録
upright       選択中の軸を直立位置へ戻す
show          選択中の軸の結果を表示
showall       全軸の結果を表示
help          この説明を表示
quit          直立位置へ戻して終了

+側と-側は縮尺を別々に計算します。両側とも記録してください。
h+、h-、a、l1、l2 の記録後は、自動的に直立姿勢へ戻ります。
軸を切り替えた場合も、直前の軸を先に直立姿勢へ戻します。
""")

# ------------------------------------------------------------
# 対話ループ
# ------------------------------------------------------------
selected = None
print("サーボ較正プログラム")
print("アームを支えられる状態で実行してください。")
show_help()

try:
  while True:
      line = input("> ").strip()
      if not line:
          continue
      words = line.split()
      command = words[0].lower()

      try:
          if command == "axis":
              if len(words) != 2:
                  print("例: axis J2")
                  continue
              new_axis = words[1].upper()
              if new_axis not in PINS:
                  print("不明な軸:", new_axis)
                  continue
              # 軸を切り替える前に、直前の軸を必ず直立へ戻す
              if selected is not None:
                  return_upright(selected)
              selected = new_axis
              print("選択中:", selected)
              print("現在値:", current_us[selected], "us")
          elif command in ("+", "-"):
              if selected is None:
                  print("先に axis J2 のように軸を選択してください")
                  continue
              amount = 5
              if len(words) == 2:
                  amount = abs(int(words[1]))
              if command == "-":
                  amount = -amount
              move_to(selected, current_us[selected] + amount)
          elif command == "goto":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              if len(words) != 2:
                  print("例: goto 1500")
                  continue
              move_to(selected, int(words[1]))
          elif command == "v":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              record_vertical(selected)
          elif command == "h+":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              record_horizontal(selected, math.pi / 2)
          elif command == "h-":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              record_horizontal(selected, -math.pi / 2)
          elif command == "a":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              if len(words) != 2:
                  print("例: a 60  /  a -45")
                  continue
              deg = float(words[1])
              if abs(deg) < 30 or abs(deg) > 90:
                  print("基準角は 30～90 度で指定してください")
                  continue
              record_horizontal(selected, math.radians(deg))
          elif command == "l1":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              record_limit(selected, 1)
          elif command == "l2":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              record_limit(selected, 2)
          elif command == "upright":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              return_upright(selected)
          elif command == "show":
              if selected is None:
                  print("先に軸を選択してください")
                  continue
              show_result(selected)
          elif command == "showall":
              show_all()
          elif command == "help":
              show_help()
          elif command in ("quit", "q"):
              break
          else:
              print("不明なコマンドです。help で一覧を表示します。")
      except (ValueError, TypeError) as error:
          print("入力エラー:", error)

except KeyboardInterrupt:
  print("\n中断しました")

finally:
  # 終了時にも、最後に動かした軸を直立へ戻す
  if selected is not None:
      return_upright(selected)
  # PWMをdeinitすると自重でアームが落ちる可能性があるため、
  # あえて保持信号を出したままにする
  print("直立姿勢を保持しています。")