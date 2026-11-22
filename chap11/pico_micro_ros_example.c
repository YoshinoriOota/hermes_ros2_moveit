#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>
#include <rmw_microros/rmw_microros.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico_uart_transports.h"

static rcl_subscription_t led_sub;
static std_msgs__msg__Bool led_msg;

// サブスクライブしたトピックが到着すると呼ばれるコールバック関数
static void led_callback(const void *msgin)
{
    const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, msg->data);
}

int main()
{
    // micro-ROS Agent との会話に USB シリアルを使う
    rmw_uros_set_custom_transport(
        true, NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read);

    // (1) LED の準備 — 無線チップの初期化（Pico 2 W 特有）
    if (cyw43_arch_init() != 0) {
        return 1;
    }

    // (2) micro-ROS Agent が起動するまで、1秒おきに呼びかけ続ける
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
        // 返事がない間は待つ
    }

    // (3) rclc ５点セットのセットアップ
    rcl_allocator_t allocator = rcl_get_default_allocator(); 

    rclc_support_t support;  
    rclc_support_init(&support, 0, NULL, &allocator);

    rcl_node_t node; 
    rclc_node_init_default(&node, "pico_arm", "", &support); // "pico_arm" ノード

    rclc_subscription_init_default( 
        &led_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "led_cmd"); // "led_cmd" トピック subscriber

    rclc_executor_t executor;
    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_subscription(&executor, &led_sub, &led_msg,
                                   &led_callback, ON_NEW_DATA);
                        // "led_cmd" トピックが届いたら led_callback 呼び出し

    // (4) イベントループ
    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
    }
    return 0;
}
