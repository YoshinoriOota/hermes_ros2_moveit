#include <math.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <rmw_microros/rmw_microros.h>
#include <uxr/client/util/time.h>  // EXECUTE_EVERY_N_MS が使う uxr_millis()

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/pwm.h"
#include "pico_uart_transports.h"
#include "pico/time.h"

// ---------- サーボまわりの定義 ----------
#define NUM_CH 6                       // J1〜J5 + グリッパー
static const uint SERVO_PINS[NUM_CH] = {2, 3, 4, 5, 6, 7};  

#define CENTER_US   1500.0f
// #define US_PER_RAD  636.62f            // 古い実装：全軸共通・左右共通の縮尺

// 測定した値を書く（arm_calibration.py の show の出力）
//   TRIM_US        = us_v - CENTER_US
//   US_PER_RAD_POS = (us_h_pos - us_v) / (+pi/2)   +側の縮尺
//   US_PER_RAD_NEG = (us_h_neg - us_v) / (-pi/2)   -側の縮尺
//                                         J1       J2       J3       J4       J5     GRIP
static const float TRIM_US[NUM_CH]        = {  50.0f,    0.0f,  -30.0f,    0.0f,   90.0f,  -80.0f};
static const float US_PER_RAD_POS[NUM_CH] = {649.352f, 572.958f, 572.958f, 604.789f, 582.507f, 649.352f};
static const float US_PER_RAD_NEG[NUM_CH] = {604.789f, 604.789f, 617.521f, 617.521f, 617.521f, 649.352f};


// 各チャンネルの許容パルス幅 各関節で調整できるように個別にもたせる
// Gripper は 1420〜2200 us（0.0〜約1.20 rad）に設定
// パルス幅のリミットを設定します。14.1 の表の min_us / max_us（l1、l2 の測定値）
static float servo_min_us[NUM_CH] = {  600,  550,  500,  530,  620, 1420 };
static float servo_max_us[NUM_CH] = { 2500, 2400, 2370, 2450, 2500, 2200 };

static float current_rad[NUM_CH];    // 最後に適用した実効角度を格納するバッファ
static float target_rad[NUM_CH];     // 目標角度を格納するバッファ

// 各関節の最大速度 [rad/s]。重い関節ほど遅く設定する
// joint_limits.yaml と同じ値にしておく
static float vmax_rad_s[NUM_CH] = {1.5f, 1.0f, 1.0f, 1.5f, 1.5f, 1.5f};

#define CTRL_PERIOD_MS 20            // 制御周期:50Hz

// URDF の <limit> より内側で刈るための角度の上下限 [rad]
//    J1       J2       J3       J4       J5    グリッパー
static const float rad_min[NUM_CH] = {
   -1.569f, -1.569f, -1.569f, -1.569f, -1.569f, 0.000f
};
static const float rad_max[NUM_CH] = { 
    1.463f,  1.569f,  1.569f,  1.569f,  1.562f, 1.201f
};

// フェイルセーフ
enum uros_state { WAITING_UROS_AGENT, UROS_AGENT_AVAILABLE, UROS_AGENT_CONNECTED, UROS_AGENT_DISCONNECTED };

static enum uros_state state = WAITING_UROS_AGENT;
static bool failsafe_active = false;
// micro-ROS Agent の通信が途切れたあとに一定時間経過した後にとる姿勢
static const float ready_rad[NUM_CH] = {0.0f, -0.52f, 1.56f, 1.56f, 0.0f, 0.0f};


// ---------- micro-ROS  ----------
static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rclc_executor_t executor;

static rcl_subscription_t joint_cmd_sub;
static std_msgs__msg__Float32MultiArray joint_cmd_msg;
static float joint_cmd_buf[NUM_CH];  // コマンド受信用データバッファ（サーボ６個分）

static rcl_publisher_t joint_state_pub;
static std_msgs__msg__Float32MultiArray joint_state_msg;
static float joint_state_buf[NUM_CH];

static rcl_timer_t state_timer;
static rcl_timer_t control_timer;


// ---------- 異常時:LED 100msec 点滅 ----------
static void error_loop(void)
{
    while (true) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
        sleep_ms(100);
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
        sleep_ms(100);
    }
}
#define RCCHECK(fn) { if ((fn) != RCL_RET_OK) error_loop(); }

// ---------- サーボ初期化：PWM 1500usec（CENTER_US）で 90° 位置 ----------
static void servo_init(void)
{
    for (int i = 0; i < NUM_CH; i++) {
        gpio_set_function(SERVO_PINS[i], GPIO_FUNC_PWM);
        // pwm_init は A/B 両方のレベルを 0 に戻すので、slice ごとに 1 回だけ呼ぶ
        // (GPIO4/GPIO5 のように同じ slice を共有するピンの設定が消えるのを防ぐ)
        if (pwm_gpio_to_channel(SERVO_PINS[i]) == PWM_CHAN_A) {
            pwm_config cfg = pwm_get_default_config();
            pwm_config_set_clkdiv(&cfg, 150.0f); // 150MHz÷150=1MHz→1カウント=1µs
            pwm_config_set_wrap(&cfg, 19999);    // 20000カウント=20ms 周期(50Hz)
            pwm_init(pwm_gpio_to_slice_num(SERVO_PINS[i]), &cfg, true);
        }
    }
    for (int i = 0; i < NUM_CH; i++) {
        pwm_set_gpio_level(SERVO_PINS[i], (uint16_t)CENTER_US);  // 起動時は中心
    }
}

// 関節角 [rad] → パルス幅 [us]。角度の正負で +側・-側の縮尺を切り替える
static float rad_to_us(int ch, float rad)
{
    float k = (rad >= 0.0f) ? US_PER_RAD_POS[ch] : US_PER_RAD_NEG[ch];
    return CENTER_US + TRIM_US[ch] + rad * k;
}

// パルス幅 [us] → 関節角 [rad]。rad_to_us() の逆変換
// 原点から +側の基準位置と同じ向きなら +側の縮尺、逆向きなら -側の縮尺を使う
static float us_to_rad(int ch, float us)
{
    float d = us - CENTER_US - TRIM_US[ch];
    float k = (d * US_PER_RAD_POS[ch] >= 0.0f) ? US_PER_RAD_POS[ch] : US_PER_RAD_NEG[ch];
    return d / k;
}

static void servo_write_rad(int ch, float rad)
{
    // float us = CENTER_US + rad * US_PER_RAD;  // 古い実装
    float us = rad_to_us(ch, rad);
    if (us < servo_min_us[ch]) us = servo_min_us[ch];   // 下限チェック
    if (us > servo_max_us[ch]) us = servo_max_us[ch];   // 上限チェック
    pwm_set_gpio_level(SERVO_PINS[ch], (uint16_t)us);
    // current_rad[ch] = (us - CENTER_US) / US_PER_RAD;  // 古い実装
    current_rad[ch] = us_to_rad(ch, us);   // 値を逆算して記録
}

// サーボを可動角度範囲内にクリップする関数
static float clamp_rad(int ch, float rad)
{
    // float lo = (servo_min_us[ch] - CENTER_US) / US_PER_RAD;  // 古い実装
    // float hi = (servo_max_us[ch] - CENTER_US) / US_PER_RAD;  // 古い実装
    float lo = us_to_rad(ch, servo_min_us[ch]);
    float hi = us_to_rad(ch, servo_max_us[ch]);
    if (lo > hi) { float t = lo; lo = hi; hi = t; }   // 縮尺が負の軸では大小が入れ替わる
    if (lo < rad_min[ch]) lo = rad_min[ch];   // パルス幅と URDF の、狭いほうを採る
    if (hi > rad_max[ch]) hi = rad_max[ch];
    if (rad < lo) return lo;
    if (rad > hi) return hi;
    return rad;
}

// ---------- /joint_command トピックが来たら呼ばれる関数 ----------
static void joint_cmd_callback(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *msg =
        (const std_msgs__msg__Float32MultiArray *)msgin;

    if (msg->data.size != NUM_CH) {
        return;  // データが６個（５軸+グリッパー）以外は受けつけない
    }
    for (int i = 0; i < NUM_CH; i++) {
          // servo_write_rad(i, msg->data.data[i]);  // コメントアウト
        target_rad[i] = clamp_rad(i, msg->data.data[i]);  // 目標角度に設定
    }
}

// ---------- パブリッシャー用タイマーから呼ばれる関数 ----------
static void state_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (timer == NULL) return;
    for (int i = 0; i < NUM_CH; i++) {
        joint_state_buf[i] = current_rad[i];
    }
    rcl_publish(&joint_state_pub, &joint_state_msg, NULL);
} 

//---- 制御用タイマーで 50Hz 間隔で呼ばれるサーボを制御する関数 ----
static void control_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (timer == NULL) return;

    const float dt = CTRL_PERIOD_MS / 1000.0f;
    for (int i = 0; i < NUM_CH; i++) {
        float delta = target_rad[i] - current_rad[i];
        float step  = vmax_rad_s[i] * dt;        // この20msで進んでよい距離

        if (fabsf(delta) <= step) {
            current_rad[i] = target_rad[i];      // もう届く:到着
        } else {
            current_rad[i] += (delta > 0) ? step : -step;  // 一歩だけ進む
        }
        servo_write_rad(i, current_rad[i]);
    }
}

//--- micro-ROS から独立した制御関数 ---
static bool control_tick(struct repeating_timer *t)
{
    (void)t;
    const float dt = CTRL_PERIOD_MS / 1000.0f;
    for (int i = 0; i < NUM_CH; i++) {
        float scale = failsafe_active ? 0.5f : 1.0f;   // 帰投中は半速
        float delta = target_rad[i] - current_rad[i];
        float step  = vmax_rad_s[i] * dt * scale;
        if (fabsf(delta) <= step) current_rad[i] = target_rad[i];
        else                      current_rad[i] += (delta > 0) ? step : -step;
        servo_write_rad(i, current_rad[i]);
    }
    return true;   // true = 繰り返しを続ける
}

// ---------- micro-ROS の組み立て ----------
static void create_entities(void)
{
    allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    RCCHECK(rclc_node_init_default(&node, "pico_arm", "", &support));

    RCCHECK(rclc_subscription_init_default(
        &joint_cmd_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "joint_command"));
    joint_cmd_msg.data.data     = joint_cmd_buf;
    joint_cmd_msg.data.capacity = NUM_CH;
    joint_cmd_msg.data.size     = 0;

    RCCHECK(rclc_publisher_init_default(
        &joint_state_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "pico_joint_states"));
    joint_state_msg.data.data     = joint_state_buf;
    joint_state_msg.data.capacity = NUM_CH;
    joint_state_msg.data.size     = NUM_CH;   // 送信側は常に6個入りなので固定

    RCCHECK(rclc_timer_init_default2(&state_timer, &support,
                                     RCL_MS_TO_NS(50),   // 50ms = 20Hz
                                     state_timer_callback, true));

    // 制御タイマーはハードウェアタイマーへ移したので、executor の登録は２つ
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &joint_cmd_sub,
                                           &joint_cmd_msg,
                                           &joint_cmd_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &state_timer));
}

// ---------- micro-ROS の後片付け ----------
static void destroy_entities(void)
{
    rcl_subscription_fini(&joint_cmd_sub, &node);
    rcl_publisher_fini(&joint_state_pub, &node);
    rcl_timer_fini(&state_timer);
    rclc_executor_fini(&executor);
    rcl_node_fini(&node);
    rclc_support_fini(&support);
}

// X を MS ミリ秒に 1 回だけ実行する(呼び出し元のループは止めない)
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
    static volatile int64_t init = -1; \
    if (init == -1) { init = uxr_millis(); } \
    if (uxr_millis() - init > (MS)) { X; init = uxr_millis(); } \
} while (0)

int main()
{
    rmw_uros_set_custom_transport(
        true, NULL,
        pico_serial_transport_open, pico_serial_transport_close,
        pico_serial_transport_write, pico_serial_transport_read);

    if (cyw43_arch_init() != 0) return 1;

    servo_init(); // micro-ROS Agent 接続より先に初期化。起動時は中心（90°）を保持

    // main の冒頭(servo_init の直後)で起動:
    static struct repeating_timer ctrl_timer;
    // Pico 2 のハードウェアタイマで制御関数を起動
    add_repeating_timer_ms(-CTRL_PERIOD_MS, control_tick, NULL, &ctrl_timer);
    
    // Pico 2 のハードウェアタイマーのあとに追加
    while (true) {
        switch (state) {
        case WAITING_UROS_AGENT:
            // 0.5秒おきに呼びかけ(返事待ちは最大100ms)
            EXECUTE_EVERY_N_MS(500,
                state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
                        ? UROS_AGENT_AVAILABLE : WAITING_UROS_AGENT);
            break;

        case UROS_AGENT_AVAILABLE:
            create_entities();                 // micro-ros 5点セットの組み立て
            for (int i = 0; i < NUM_CH; i++)
                target_rad[i] = current_rad[i];   // 目標角度を現在の角度で初期化
            failsafe_active = false;
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
            state = UROS_AGENT_CONNECTED;
            break;

        case UROS_AGENT_CONNECTED:
            // 1秒おきに生存確認、平常時は executor を回す
            EXECUTE_EVERY_N_MS(1000,
                state = (rmw_uros_ping_agent(100, 3) == RMW_RET_OK)
                        ? UROS_AGENT_CONNECTED : UROS_AGENT_DISCONNECTED);
            if (state == UROS_AGENT_CONNECTED) {
                rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
            }
            break;
         case UROS_AGENT_DISCONNECTED:
            destroy_entities();                  // 後片付けをして次の接続に備える
            for (int i = 0; i < NUM_CH - 1; i++) // GRIPPERはそのまま保持
                target_rad[i] = ready_rad[i];    // J1〜J5 は「ready」へ
            failsafe_active = true;              // 半速モード
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
            state = WAITING_UROS_AGENT;
            break;
        }
    }

    /*　状態遷移を導入したのでコメントアウト create_entities()/destroy_entities へ移行
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) { }

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "pico_arm", "", &support));

    RCCHECK(rclc_subscription_init_default(
        &joint_cmd_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "joint_command"));

    // micro-ROS サブスクライブ用データの初期化
    joint_cmd_msg.data.data     = joint_cmd_buf;
    joint_cmd_msg.data.capacity = NUM_CH;
    joint_cmd_msg.data.size     = 0;


    RCCHECK(rclc_publisher_init_default(
        &joint_state_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "pico_joint_states"));

    // micro-ROS パブリッシュデータの初期化
    joint_state_msg.data.data     = joint_state_buf;
    joint_state_msg.data.capacity = NUM_CH;
    joint_state_msg.data.size     = NUM_CH;   // 送信側は常に6個入りなので固定

    // ---------- パブリッシャ用タイマーの初期化 ----------
    RCCHECK(rclc_timer_init_default2(&state_timer, &support,
                                     RCL_MS_TO_NS(50),          // 50ms = 20Hz
                                     state_timer_callback, true));
    // ---------- 制御用タイマーの初期化 ----------
    RCCHECK(rclc_timer_init_default2(&control_timer, &support,
                                     RCL_MS_TO_NS(CTRL_PERIOD_MS),
                                     control_timer_callback, true));

    rclc_executor_t executor;
    // 1→2!、2→3!
    RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator)); 
    RCCHECK(rclc_executor_add_subscription(&executor, &joint_cmd_sub,
                                           &joint_cmd_msg,
                                           &joint_cmd_callback, ON_NEW_DATA));
    // パブリッシャ用タイマーを追加
    RCCHECK(rclc_executor_add_timer(&executor, &state_timer));
    // 制御用タイマーを追加
    RCCHECK(rclc_executor_add_timer(&executor, &control_timer)); 
    
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);   // 接続完了でLED点灯

    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));   // 100→10ms 
    }
    */
    return 0;
}
