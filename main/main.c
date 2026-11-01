#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "math.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "driver/uart.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <micro_ros_utilities/string_utilities.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/imu.h>

#include "car_motion.h"
#include "battery.h"
#include "imu.h"
#include "servo.h"
#include "esp32_serial_transport.h"
#include <std_msgs/msg/int32.h>
#include "motion_ctrl.h"

#define RCCHECK(fn)                                                                      \
    {                                                                                    \
        rcl_ret_t temp_rc = fn;                                                          \
        if ((temp_rc != RCL_RET_OK))                                                     \
        {                                                                                \
            printf("Failed status on line %d: %d. Aborting.\n", __LINE__, (int)temp_rc); \
            vTaskDelete(NULL);                                                           \
        }                                                                                \
    }
#define RCSOFTCHECK(fn)                                                                    \
    {                                                                                      \
        rcl_ret_t temp_rc = fn;                                                            \
        if ((temp_rc != RCL_RET_OK))                                                       \
        {                                                                                  \
            printf("Failed status on line %d: %d. Continuing.\n", __LINE__, (int)temp_rc); \
        }                                                                                  \
    }


#define ROS_NAMESPACE      CONFIG_MICRO_ROS_NAMESPACE
#define ROS_DOMAIN_ID      CONFIG_MICRO_ROS_DOMAIN_ID
#define ROS_AGENT_IP       CONFIG_MICRO_ROS_AGENT_IP
#define ROS_AGENT_PORT     CONFIG_MICRO_ROS_AGENT_PORT



static const char *TAG = "MAIN";


rcl_publisher_t publisher_odom;
nav_msgs__msg__Odometry msg_odom;
rcl_timer_t timer_odom;
rcl_publisher_t publisher_battery;
sensor_msgs__msg__BatteryState msg_battery;
rcl_publisher_t publisher_imu;
sensor_msgs__msg__Imu msg_imu;
static bool imu_ready = false;

rcl_subscription_t twist_subscriber;
geometry_msgs__msg__Twist twist_msg;

rcl_subscription_t subscriber_s1;
std_msgs__msg__Int32 msg_s1;

rcl_subscription_t subscriber_s2;
std_msgs__msg__Int32 msg_s2;

unsigned long long time_offset = 0;
unsigned long prev_odom_update = 0;

float x_pos_ = 0.0;
float y_pos_ = 0.0;
float heading_ = 0.0;

car_motion_t car_motion;


// 订阅者舵机S1回调函数
// Subscriber servo s1 callback function
void servo_s1_callback(const void * msgin)
{
    /*
	const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
    int8_t angle = (msg->data) & 0xFF;
	printf("Servo S1: %d\n",  angle);
    Servo_Set_Angle(SERVO_ID_S1, angle);
    */
    const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
    // 收到90度自动刹停底盘、升起货架并切入阶段5(去终点区)；收到50度放下货架
    Robot_Cruise_On_Servo_S1_Msg(msg->data);
}

// 订阅者舵机S2回调函数
// Subscriber servo s2 callback function
void servo_s2_callback(const void * msgin)
{
    /*
	const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
    int8_t angle = (msg->data) & 0xFF;
	printf("Servo S2: %d\n",  angle);
    Servo_Set_Angle(SERVO_ID_S2, angle);
    */
    const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
    // 控制S2舵机角度，或接收101~106直接切换作业阶段
    Robot_Cruise_On_Servo_S2_Msg(msg->data);
}

// 初始化odom的ROS话题信息
// Initializes the ROS topic information for odom
void odom_ros_init(void)
{
    char* content_frame_id = "odom_frame";
    char* content_child_frame_id = "base_footprint";
    int len_namespace = strlen(ROS_NAMESPACE);
    int len_frame_id_max = len_namespace + strlen(content_frame_id) + 2;
    int len_child_frame_id_max = len_namespace + strlen(content_child_frame_id) + 2;
    char* frame_id = malloc(len_frame_id_max);
    char* child_frame_id = malloc(len_child_frame_id_max);
    if (len_namespace == 0)
    {
        // ROS命名空间为空字符
        // The ROS namespace is empty characters
        sprintf(frame_id, "%s", content_frame_id);
        sprintf(child_frame_id, "%s", content_child_frame_id);
    }
    else
    {
        // 拼接命名空间和frame id
        // Concatenate the namespace and frame id
        sprintf(frame_id, "%s/%s", ROS_NAMESPACE, content_frame_id);
        sprintf(child_frame_id, "%s/%s", ROS_NAMESPACE, content_child_frame_id);
    }
    msg_odom.header.frame_id = micro_ros_string_utilities_set(msg_odom.header.frame_id, frame_id);
    msg_odom.child_frame_id = micro_ros_string_utilities_set(msg_odom.child_frame_id, child_frame_id);
    free(frame_id);
    free(child_frame_id);
}

// 欧拉角转四元数
// Euler's angular revolution quaternion
void odom_euler_to_quat(float roll, float pitch, float yaw, float *q)
{
    float cy = cos(yaw * 0.5);
    float sy = sin(yaw * 0.5);
    float cp = cos(pitch * 0.5);
    float sp = sin(pitch * 0.5);
    float cr = cos(roll * 0.5);
    float sr = sin(roll * 0.5);

    q[0] = cy * cp * cr + sy * sp * sr;
    q[1] = cy * cp * sr - sy * sp * cr;
    q[2] = sy * cp * sr + cy * sp * cr;
    q[3] = sy * cp * cr - cy * sp * sr;
}

// 更新odom的数据
// Update odom data
void odom_update(float vel_dt, float linear_vel_x, float linear_vel_y, float angular_vel_z)
{
    float delta_heading = angular_vel_z * vel_dt; // radians
    float cos_h = cos(heading_);
    float sin_h = sin(heading_);
    float delta_x = (linear_vel_x * cos_h - linear_vel_y * sin_h) * vel_dt; // m
    float delta_y = (linear_vel_x * sin_h + linear_vel_y * cos_h) * vel_dt; // m

    // calculate current position of the robot
    x_pos_ += delta_x;
    y_pos_ += delta_y;
    heading_ += delta_heading;

    // calculate robot's heading in quaternion angle
    // ROS has a function to calculate yaw in quaternion angle
    float q[4];
    odom_euler_to_quat(0, 0, heading_, q);

    // robot's position in x,y, and z
    msg_odom.pose.pose.position.x = x_pos_;
    msg_odom.pose.pose.position.y = y_pos_;
    msg_odom.pose.pose.position.z = 0.0;

    // robot's heading in quaternion
    msg_odom.pose.pose.orientation.x = (double)q[1];
    msg_odom.pose.pose.orientation.y = (double)q[2];
    msg_odom.pose.pose.orientation.z = (double)q[3];
    msg_odom.pose.pose.orientation.w = (double)q[0];

    msg_odom.pose.covariance[0] = 0.001;
    msg_odom.pose.covariance[7] = 0.001;
    msg_odom.pose.covariance[35] = 0.001;

    // linear speed from encoders
    msg_odom.twist.twist.linear.x = linear_vel_x;
    msg_odom.twist.twist.linear.y = linear_vel_y;
    msg_odom.twist.twist.linear.z = 0.0;

    // angular speed from encoders
    msg_odom.twist.twist.angular.x = 0.0;
    msg_odom.twist.twist.angular.y = 0.0;
    msg_odom.twist.twist.angular.z = angular_vel_z;

    msg_odom.twist.covariance[0] = 0.0001;
    msg_odom.twist.covariance[7] = 0.0001;
    msg_odom.twist.covariance[35] = 0.0001;
}


// 获取从开机到现在的秒数
// Gets the number of seconds since boot
unsigned long get_millisecond(void)
{
    return (unsigned long) (esp_timer_get_time() / 1000ULL);
}

// 计算microROS代理与MCU的时间差
// Calculate the time difference between the microROS agent and the MCU
static void sync_time(void)
{
    unsigned long now = get_millisecond();
    unsigned long long ros_time_ms = rmw_uros_epoch_millis();
    time_offset = ros_time_ms - now;
}

// 获取时间戳
// Get timestamp
struct timespec get_timespec(void)
{
    struct timespec tp = {0};
    // 同步时间 deviation of synchronous time
    unsigned long long now = get_millisecond() + time_offset;
    tp.tv_sec = now / 1000;
    tp.tv_nsec = (now % 1000) * 1000000;
    return tp;
}


// 初始化imu_raw的ROS话题信息
// Initializes the ROS topic information for imu_raw
static bool imu_ros_init(void)
{
    if (!sensor_msgs__msg__Imu__init(&msg_imu))
    {
        return false;
    }
    const char *content_frame_id = "imu_frame";
    char frame_id[64];
    if (strlen(ROS_NAMESPACE) == 0)
    {
        snprintf(frame_id, sizeof(frame_id), "%s", content_frame_id);
    }
    else
    {
        snprintf(frame_id, sizeof(frame_id), "%s/%s", ROS_NAMESPACE, content_frame_id);
    }
    msg_imu.header.frame_id = micro_ros_string_utilities_set(msg_imu.header.frame_id, frame_id);
    // 未估计姿态：orientation_covariance[0] = -1
    // Orientation is not estimated, per sensor_msgs/Imu convention
    msg_imu.orientation_covariance[0] = -1.0;
    return true;
}

// 读取IMU并发布原始数据（m/s^2, rad/s）
// Read the IMU and publish raw data (m/s^2, rad/s)
static void imu_publish(struct timespec time_stamp)
{
    if (!imu_ready)
    {
        return;
    }
    imu_data_t imu;
    esp_err_t ret = Imu_Read(&imu);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(ret));
        return;
    }
    const double g = 9.80665;
    const double deg_to_rad = M_PI / 180.0;
    msg_imu.header.stamp.sec = time_stamp.tv_sec;
    msg_imu.header.stamp.nanosec = time_stamp.tv_nsec;
    msg_imu.linear_acceleration.x = imu.accel_g[0] * g;
    msg_imu.linear_acceleration.y = imu.accel_g[1] * g;
    msg_imu.linear_acceleration.z = imu.accel_g[2] * g;
    msg_imu.angular_velocity.x = imu.gyro_dps[0] * deg_to_rad;
    msg_imu.angular_velocity.y = imu.gyro_dps[1] * deg_to_rad;
    msg_imu.angular_velocity.z = imu.gyro_dps[2] * deg_to_rad;
    RCSOFTCHECK(rcl_publish(&publisher_imu, &msg_imu, NULL));
}

// 定时器回调函数
// Timer callback function
void timer_odom_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL)
    {
        struct timespec time_stamp = get_timespec();
        unsigned long now = get_millisecond();
        float vel_dt = (now - prev_odom_update) / 1000.0f;
        prev_odom_update = now;

        // 【核心调用】执行20Hz周期性状态机、二维码摆头扫描、速度平滑与传感器读取
        Robot_Cruise_Periodic_Update(vel_dt);
        const robot_cruise_ctrl_t *ctx = Robot_Cruise_Get_Context();

        // 使用经65mm麦轮周长校准后的真实速度更新并发布里程计
        odom_update(
            vel_dt,
            ctx->measured_vel.Vx,
            ctx->measured_vel.Vy,
            ctx->measured_vel.Wz);
        msg_odom.header.stamp.sec = time_stamp.tv_sec;
        msg_odom.header.stamp.nanosec = time_stamp.tv_nsec;
        RCSOFTCHECK(rcl_publish(&publisher_odom, &msg_odom, NULL));

        msg_battery.header.stamp.sec = time_stamp.tv_sec;
        msg_battery.header.stamp.nanosec = time_stamp.tv_nsec;
        msg_battery.voltage = ctx->battery_voltage_v;
        RCSOFTCHECK(rcl_publish(&publisher_battery, &msg_battery, NULL));

        imu_publish(time_stamp);
    }
}

void twist_Callback(const void *msgin)
{
    /*
    ESP_LOGI(TAG, "cmd_vel:%.2f, %.2f, %.2f", twist_msg.linear.x, twist_msg.linear.y, twist_msg.angular.z);
    Motion_Ctrl(twist_msg.linear.x, twist_msg.linear.y, twist_msg.angular.z);
    */
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
    ESP_LOGI(TAG, "cmd_vel: vx=%.2f, vy=%.2f, wz=%.2f, mode=%.0f",
             msg->linear.x, msg->linear.y, msg->angular.z, msg->linear.z);
    // 调用五阶段控制入口：执行PID定速巡航、到货架点停车、或配合摄像头调整角度找二维码
    Robot_Cruise_On_Twist_Msg(msg);
}

// micro_ros处理任务 
// micro ros processes tasks
void micro_ros_task(void *arg)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;

    // 创建rcl初始化选项
    // Create init_options.
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    // 修改ROS域ID
    // change ros domain id
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

    // 初始化rmw选项
    // Initialize the rmw options
#if !defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    // 设置静态代理IP和端口
    // Setup static agent IP and port
    RCCHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, ROS_AGENT_PORT, rmw_options));
#endif

    // 尝试连接代理，连接成功才进入下一步。
    // Try to connect to the agent. If the connection succeeds, go to the next step.
    int state_agent = 0;
    while (1)
    {
#if defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
        state_agent = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
#else
        ESP_LOGI(TAG, "Connecting agent: %s:%s", CONFIG_MICRO_ROS_AGENT_IP, ROS_AGENT_PORT);
        state_agent = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
#endif
        if (state_agent == RCL_RET_OK)
        {
#if defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
            break;
#else
            ESP_LOGI(TAG, "Connected agent: %s:%s", CONFIG_MICRO_ROS_AGENT_IP, ROS_AGENT_PORT);
            break;
#endif
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    
    // 创建ROS2节点
    // create ROS2 node
    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "car_node", ROS_NAMESPACE, &support));

    // 创建发布者
    // create publisher_odom
    RCCHECK(rclc_publisher_init_default(
        &publisher_odom,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "odom_raw"));

    if (!sensor_msgs__msg__BatteryState__init(&msg_battery))
    {
        printf("Failed to initialize battery state message. Aborting.\n");
        vTaskDelete(NULL);
    }
    msg_battery.temperature = NAN;
    msg_battery.current = NAN;
    msg_battery.charge = NAN;
    msg_battery.capacity = NAN;
    msg_battery.design_capacity = NAN;
    msg_battery.percentage = NAN;
    msg_battery.present = true;

    RCCHECK(rclc_publisher_init_default(
        &publisher_battery,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
        "battery_state"));

    if (!imu_ros_init())
    {
        printf("Failed to initialize imu message. Aborting.\n");
        vTaskDelete(NULL);
    }

    RCCHECK(rclc_publisher_init_default(
        &publisher_imu,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu_raw"));

    // 创建订阅者 cmd_vel
    // Create subscriber cmd_vel
    RCCHECK(rclc_subscription_init_default(
        &twist_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));

    // Create subscriber_s1.
	RCCHECK(rclc_subscription_init_default(
		&subscriber_s1,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
		"servo_s1"));

    // Create subscriber_s2.
	RCCHECK(rclc_subscription_init_default(
		&subscriber_s2,
		&node,
		ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
		"servo_s2"));

    // 创建定时器，设置发布频率为20HZ
    // create timer. Set the publish frequency to 20HZ
    vTaskDelay(pdMS_TO_TICKS(1000));
    const unsigned int timer_timeout = 50;
    RCCHECK(rclc_timer_init_default2(
        &timer_odom,
        &support,
        RCL_MS_TO_NS(timer_timeout),
        timer_odom_callback,
        true));

    // 创建执行者，其中三个参数为执行者控制的数量，要大于或等于添加到执行者的订阅者和发布者数量。
    // create executor. Three of the parameters are the number of actuators controlled that is greater than or equal to the number of subscribers and publishers added to the executor.
    rclc_executor_t executor;
    int handle_num = 10;
    RCCHECK(rclc_executor_init(&executor, &support.context, handle_num, &allocator));
    
    // 添加发布者的定时器到执行者
    // Adds the publisher_odom's timer to the executor
    RCCHECK(rclc_executor_add_timer(&executor, &timer_odom));

    // 添加订阅者到执行者
    // Add subscriber to executor.
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_s1, &msg_s1, &servo_s1_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_s2, &msg_s2, &servo_s2_callback, ON_NEW_DATA));

    // 向执行器添加订阅者twist
    // Add a subscriber twist to the executor
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &twist_subscriber,
        &twist_msg,
        &twist_Callback,
        ON_NEW_DATA));
    
    sync_time();

    // 循环执行microROS任务
    // Loop the microROS task
    while (1)
    {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(1000);
    }

    // 释放资源
    // free resources
    RCCHECK(rcl_publisher_fini(&publisher_odom, &node));
    RCCHECK(rcl_publisher_fini(&publisher_battery, &node));
    sensor_msgs__msg__BatteryState__fini(&msg_battery);
    RCCHECK(rcl_publisher_fini(&publisher_imu, &node));
    sensor_msgs__msg__Imu__fini(&msg_imu);
    RCCHECK(rcl_subscription_fini(&twist_subscriber, &node));
    RCCHECK(rcl_subscription_fini(&subscriber_s1, &node));
    RCCHECK(rcl_subscription_fini(&subscriber_s2, &node));
    RCCHECK(rcl_node_fini(&node));

    vTaskDelete(NULL);
}


void app_main(void)
{
#if defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
    static size_t uart_port = UART_NUM_0;
    rmw_uros_set_custom_transport(
        true,
        (void *)&uart_port,
        esp32_serial_open,
        esp32_serial_close,
        esp32_serial_write,
        esp32_serial_read);
#endif
    /*
    Motor_Init();
    Servo_Init();
    ESP_ERROR_CHECK(Battery_Init());
    // IMU故障不阻止底盘运行，只是不发布imu_raw
    // An IMU fault does not stop the chassis; imu_raw is just not published
    imu_ready = (Imu_Init() == ESP_OK);
    */

    // 一键初始化电机、编码器、PID、MG996舵机、电池ADC与IMU，并进入阶段1待命
    ESP_ERROR_CHECK(Robot_Cruise_Ctrl_Init());
    imu_ready = Robot_Cruise_Get_Context()->imu_ready;

#if !defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
    // 初始化网络，连接WiFi信号
    // Initialize the network and connect the WiFi signal
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif

    odom_ros_init();

    // 开启microROS任务
    // Start microROS tasks
    xTaskCreate(micro_ros_task,
                "micro_ros_task",
                CONFIG_MICRO_ROS_APP_STACK,
                NULL,
                CONFIG_MICRO_ROS_APP_TASK_PRIO,
                NULL);

}
