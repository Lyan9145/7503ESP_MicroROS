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
#include <rosidl_runtime_c/string_functions.h>
#include <car_interfaces/msg/ekf_state.h>
#include <car_interfaces/msg/wheel_odom.h>
#include <car_interfaces/msg/motor_state.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int32.h>

#include "car_motion.h"
#include "battery.h"
#include "estimator.h"
#include "imu.h"
#include "motor.h"
#include "params.h"
#include "param_server.h"
#include "servo.h"
#include "esp32_serial_transport.h"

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


// 发布周期 Publish periods
#define PUBLISH_PERIOD_MS          ESTIMATOR_PERIOD_MS
#define BATTERY_PERIOD_MS          1000
// 每次定时器回调最多发布的样本数，避免积压时长时间占用执行器
// Samples published per timer callback at most, so a backlog cannot starve the executor
#define PUBLISH_MAX_SAMPLES        4
// 与 Agent 重新同步时间的间隔（电池周期数）Agent time resync interval (battery periods)
#define TIME_SYNC_EVERY            10
#define TIME_SYNC_TIMEOUT_MS       50
// 首次同步后只缓慢修正偏差：每次最多5 ms，保证时间戳单调且不跟随主机时钟抖动
// After the first sync the offset is only slewed, at most 5 ms per sync, so stamps stay
// monotonic and do not follow host clock jitter (WSL2 wall clock wobbles by ~1 %)
#define TIME_SYNC_GAIN             0.2
#define TIME_SYNC_MAX_SLEW_NS      5000000LL

rcl_timer_t timer_publish;
rcl_timer_t timer_battery;
rcl_publisher_t publisher_wheel_odom;
car_interfaces__msg__WheelOdom msg_wheel_odom;
rcl_publisher_t publisher_ekf;
car_interfaces__msg__EkfState msg_ekf;
rcl_publisher_t publisher_battery;
sensor_msgs__msg__BatteryState msg_battery;
rcl_publisher_t publisher_imu;
sensor_msgs__msg__Imu msg_imu;
rcl_publisher_t publisher_motor;
car_interfaces__msg__MotorState msg_motor;
static bool params_from_nvs = false;
static bool imu_ready = false;

rcl_subscription_t twist_subscriber;
geometry_msgs__msg__Twist twist_msg;

rcl_subscription_t subscriber_s1;
std_msgs__msg__Int32 msg_s1;

rcl_subscription_t subscriber_s2;
std_msgs__msg__Int32 msg_s2;

rcl_subscription_t subscriber_slam;
geometry_msgs__msg__PoseWithCovarianceStamped msg_slam;

rcl_subscription_t subscriber_heading_hold;
std_msgs__msg__Bool msg_heading_hold;

// Agent 纪元时间与 esp_timer 的差值（ns）
// Agent epoch time minus esp_timer time (ns)
static int64_t time_offset_ns = 0;


// 订阅者舵机S1回调函数
// Subscriber servo s1 callback function
void servo_s1_callback(const void * msgin)
{
	const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
    int8_t angle = (msg->data) & 0xFF;
	printf("Servo S1: %d\n",  angle);
    Servo_Set_Angle(SERVO_ID_S1, angle);
}

// 订阅者舵机S2回调函数
// Subscriber servo s2 callback function
void servo_s2_callback(const void * msgin)
{
	const std_msgs__msg__Int32 * msg = (const std_msgs__msg__Int32 *)msgin;
    int8_t angle = (msg->data) & 0xFF;
	printf("Servo S2: %d\n",  angle);
    Servo_Set_Angle(SERVO_ID_S2, angle);
}

// 拼接命名空间与frame id
// Prefix the frame id with the ROS namespace
static void make_frame_id(char *buf, size_t size, const char *name)
{
    if (strlen(ROS_NAMESPACE) == 0)
    {
        snprintf(buf, size, "%s", name);
    }
    else
    {
        snprintf(buf, size, "%s/%s", ROS_NAMESPACE, name);
    }
}

// 初始化发布消息的静态内容
// Initialize the static content of the published messages
static bool msgs_ros_init(void)
{
    if (!sensor_msgs__msg__Imu__init(&msg_imu) ||
        !car_interfaces__msg__WheelOdom__init(&msg_wheel_odom) ||
        !car_interfaces__msg__EkfState__init(&msg_ekf) ||
        !sensor_msgs__msg__BatteryState__init(&msg_battery) ||
        !car_interfaces__msg__MotorState__init(&msg_motor))
    {
        return false;
    }
    char frame_id[64];
    make_frame_id(frame_id, sizeof(frame_id), "imu_frame");
    msg_imu.header.frame_id = micro_ros_string_utilities_set(msg_imu.header.frame_id, frame_id);
    // 未估计姿态：orientation_covariance[0] = -1
    // Orientation is not estimated, per sensor_msgs/Imu convention
    msg_imu.orientation_covariance[0] = -1.0;

    make_frame_id(frame_id, sizeof(frame_id), "odom_frame");
    msg_wheel_odom.header.frame_id = micro_ros_string_utilities_set(msg_wheel_odom.header.frame_id, frame_id);
    msg_ekf.header.frame_id = micro_ros_string_utilities_set(msg_ekf.header.frame_id, frame_id);

    make_frame_id(frame_id, sizeof(frame_id), "base_footprint");
    msg_motor.header.frame_id = micro_ros_string_utilities_set(msg_motor.header.frame_id, frame_id);

    msg_battery.temperature = NAN;
    msg_battery.current = NAN;
    msg_battery.charge = NAN;
    msg_battery.capacity = NAN;
    msg_battery.design_capacity = NAN;
    msg_battery.percentage = NAN;
    msg_battery.present = true;
    return true;
}

// 与Agent同步时间，失败时保留上一次的偏差
// Synchronise with the agent clock; keep the previous offset on failure
static void sync_time(void)
{
    static bool synced = false;
    if (rmw_uros_sync_session(TIME_SYNC_TIMEOUT_MS) != RMW_RET_OK)
    {
        return;
    }
    const int64_t offset = rmw_uros_epoch_nanos() - esp_timer_get_time() * 1000LL;
    if (!synced)
    {
        time_offset_ns = offset;
        synced = true;
        return;
    }
    int64_t step = (int64_t)((offset - time_offset_ns) * TIME_SYNC_GAIN);
    if (step > TIME_SYNC_MAX_SLEW_NS) step = TIME_SYNC_MAX_SLEW_NS;
    if (step < -TIME_SYNC_MAX_SLEW_NS) step = -TIME_SYNC_MAX_SLEW_NS;
    time_offset_ns += step;
}

static void set_stamp(builtin_interfaces__msg__Time *stamp, int64_t t_us)
{
    int64_t ns = t_us * 1000LL + time_offset_ns;
    stamp->sec = (int32_t)(ns / 1000000000LL);
    stamp->nanosec = (uint32_t)(ns % 1000000000LL);
}

// 发布一个100 Hz样本：IMU原始数据、纯编码器里程计、EKF状态
// Publish one 100 Hz sample: raw IMU, encoder-only odometry and EKF state
static void sample_publish(const estimator_sample_t *s)
{
    if (s->imu_ok)
    {
        const double g = 9.80665;
        const double deg_to_rad = M_PI / 180.0;
        set_stamp(&msg_imu.header.stamp, s->t_us);
        msg_imu.linear_acceleration.x = s->accel_g[0] * g;
        msg_imu.linear_acceleration.y = s->accel_g[1] * g;
        msg_imu.linear_acceleration.z = s->accel_g[2] * g;
        msg_imu.angular_velocity.x = s->gyro_dps[0] * deg_to_rad;
        msg_imu.angular_velocity.y = s->gyro_dps[1] * deg_to_rad;
        msg_imu.angular_velocity.z = s->gyro_dps[2] * deg_to_rad;
        RCSOFTCHECK(rcl_publish(&publisher_imu, &msg_imu, NULL));
    }

    set_stamp(&msg_wheel_odom.header.stamp, s->t_us);
    msg_wheel_odom.x = s->wheel[0];
    msg_wheel_odom.y = s->wheel[1];
    msg_wheel_odom.yaw = s->wheel[2];
    msg_wheel_odom.vx = s->wheel[3];
    msg_wheel_odom.vy = s->wheel[4];
    msg_wheel_odom.wz = s->wheel[5];
    RCSOFTCHECK(rcl_publish(&publisher_wheel_odom, &msg_wheel_odom, NULL));

    set_stamp(&msg_ekf.header.stamp, s->t_us);
    msg_ekf.x = s->ekf_x[EKF_PX];
    msg_ekf.y = s->ekf_x[EKF_PY];
    msg_ekf.yaw = s->ekf_x[EKF_YAW];
    msg_ekf.vx = s->ekf_x[EKF_VX];
    msg_ekf.vy = s->ekf_x[EKF_VY];
    msg_ekf.wz = s->ekf_wz;
    msg_ekf.gyro_bias = s->ekf_x[EKF_BG];
    msg_ekf.accel_bias_x = s->ekf_x[EKF_BAX];
    msg_ekf.accel_bias_y = s->ekf_x[EKF_BAY];
    memcpy(msg_ekf.variance, s->ekf_var, sizeof(msg_ekf.variance));
    msg_ekf.stationary = s->stationary;
    msg_ekf.heading_hold_active = s->heading_hold_active;
    msg_ekf.heading_ref = s->heading_ref;
    msg_ekf.wz_correction = s->wz_correction;
    msg_ekf.slam_accepted = s->slam_accepted;
    msg_ekf.slam_rejected = s->slam_rejected;
    RCSOFTCHECK(rcl_publish(&publisher_ekf, &msg_ekf, NULL));
}

// 按 debug.motor_hz 降频发布速度环状态
// Publish the speed loop state, decimated to debug.motor_hz
static void motor_state_publish(void)
{
    static int count = 0;
    const int hz = g_params.debug_motor_hz;
    if (hz <= 0) {
        count = 0;
        return;
    }
    int every = (1000 / PUBLISH_PERIOD_MS) / hz;
    if (every < 1) every = 1;
    if (++count < every) {
        return;
    }
    count = 0;
    motor_state_t st;
    Motor_Get_State(&st);
    set_stamp(&msg_motor.header.stamp, esp_timer_get_time());
    memcpy(msg_motor.target, st.target, sizeof(msg_motor.target));
    memcpy(msg_motor.speed, st.speed, sizeof(msg_motor.speed));
    memcpy(msg_motor.output, st.output, sizeof(msg_motor.output));
    memcpy(msg_motor.feedforward, st.feedforward, sizeof(msg_motor.feedforward));
    msg_motor.battery_voltage = st.battery_voltage;
    msg_motor.speed_scale = st.speed_scale;
    RCSOFTCHECK(rcl_publish(&publisher_motor, &msg_motor, NULL));
}

// 100 Hz定时器：取出估计器队列中的样本并发布
// 100 Hz timer: drain the estimator queue and publish
void timer_publish_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer == NULL)
    {
        return;
    }
    estimator_sample_t sample;
    for (int i = 0; i < PUBLISH_MAX_SAMPLES && Estimator_Receive(&sample, 0); i++)
    {
        sample_publish(&sample);
    }
    motor_state_publish();
}

// 1 Hz定时器：发布电池电压，并定期与Agent同步时间
// 1 Hz timer: publish the battery voltage and periodically resync time with the agent
void timer_battery_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    static int count = 0;
    if (timer == NULL)
    {
        return;
    }
    set_stamp(&msg_battery.header.stamp, esp_timer_get_time());
    msg_battery.voltage = Battery_Get_Filtered_Voltage();
    RCSOFTCHECK(rcl_publish(&publisher_battery, &msg_battery, NULL));
    if (++count >= TIME_SYNC_EVERY)
    {
        count = 0;
        sync_time();
    }
}

void twist_Callback(const void *msgin)
{
    ESP_LOGI(TAG, "cmd_vel:%.2f, %.2f, %.2f", twist_msg.linear.x, twist_msg.linear.y, twist_msg.angular.z);
    // 由估计器任务叠加航向修正后下发电机
    // The estimator task adds the heading correction and drives the motors
    Estimator_Set_Cmd(twist_msg.linear.x, twist_msg.linear.y, twist_msg.angular.z);
}

// SLAM位姿回调：转换时间戳与航向后交给估计器
// SLAM pose callback: convert stamp and heading, then hand over to the estimator
void slam_pose_callback(const void *msgin)
{
    const geometry_msgs__msg__PoseWithCovarianceStamped *msg =
        (const geometry_msgs__msg__PoseWithCovarianceStamped *)msgin;
    const geometry_msgs__msg__Quaternion *q = &msg->pose.pose.orientation;
    const float yaw = atan2f(2.0f * (q->w * q->z + q->x * q->y),
                             1.0f - 2.0f * (q->y * q->y + q->z * q->z));
    int64_t t_us = esp_timer_get_time();
    const int64_t stamp_ns = (int64_t)msg->header.stamp.sec * 1000000000LL + msg->header.stamp.nanosec;
    if (stamp_ns != 0)
    {
        t_us = (stamp_ns - time_offset_ns) / 1000LL;
    }
    const double *cov = msg->pose.covariance;
    Estimator_Slam_Pose(t_us, msg->pose.pose.position.x, msg->pose.pose.position.y, yaw,
                        cov[0], cov[7], cov[35]);
}

void heading_hold_callback(const void *msgin)
{
    const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;
    Estimator_Set_Heading_Hold(msg->data);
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

    // 创建发布者。100 Hz传感器数据使用best effort，避免可靠流在串口上等待确认。
    // Create publishers. Best effort for the 100 Hz streams so the serial link never
    // blocks waiting for acknowledgements.
    if (!msgs_ros_init())
    {
        printf("Failed to initialize messages. Aborting.\n");
        vTaskDelete(NULL);
    }
    RCCHECK(rclc_publisher_init_best_effort(
        &publisher_imu,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu_raw"));
    RCCHECK(rclc_publisher_init_best_effort(
        &publisher_wheel_odom,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(car_interfaces, msg, WheelOdom),
        "wheel_odom"));
    RCCHECK(rclc_publisher_init_best_effort(
        &publisher_ekf,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(car_interfaces, msg, EkfState),
        "ekf_state"));
    RCCHECK(rclc_publisher_init_best_effort(
        &publisher_battery,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
        "battery_state"));
    RCCHECK(rclc_publisher_init_best_effort(
        &publisher_motor,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(car_interfaces, msg, MotorState),
        "motor_state"));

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

    // 可选的SLAM位姿输入和航向保持开关
    // Optional SLAM pose input and heading-hold switch
    if (!geometry_msgs__msg__PoseWithCovarianceStamped__init(&msg_slam))
    {
        printf("Failed to initialize slam message. Aborting.\n");
        vTaskDelete(NULL);
    }
    // 预分配接收frame_id的缓冲区
    // Preallocate the buffer that receives frame_id
    rosidl_runtime_c__String__fini(&msg_slam.header.frame_id);
    msg_slam.header.frame_id = micro_ros_string_utilities_init_with_size(32);
    RCCHECK(rclc_subscription_init_default(
        &subscriber_slam,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, PoseWithCovarianceStamped),
        "slam_pose"));
    RCCHECK(rclc_subscription_init_default(
        &subscriber_heading_hold,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "heading_hold"));

    // 创建定时器：100 Hz数据发布，1 Hz电池
    // Create timers: 100 Hz data publishing, 1 Hz battery
    RCCHECK(rclc_timer_init_default2(
        &timer_publish,
        &support,
        RCL_MS_TO_NS(PUBLISH_PERIOD_MS),
        timer_publish_callback,
        true));
    RCCHECK(rclc_timer_init_default2(
        &timer_battery,
        &support,
        RCL_MS_TO_NS(BATTERY_PERIOD_MS),
        timer_battery_callback,
        true));

    // 创建执行者，handle数量要大于或等于定时器、订阅者和参数服务的数量（2 + 5 + 6）。
    // Create the executor; handle_num must cover the timers, subscriptions and the
    // parameter server services (2 + 5 + 6).
    rclc_executor_t executor;
    int handle_num = 2 + 5 + PARAM_SERVER_HANDLES;
    RCCHECK(rclc_executor_init(&executor, &support.context, handle_num, &allocator));

    RCCHECK(rclc_executor_add_timer(&executor, &timer_publish));
    RCCHECK(rclc_executor_add_timer(&executor, &timer_battery));

    // 添加订阅者到执行者
    // Add subscriber to executor.
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_s1, &msg_s1, &servo_s1_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_s2, &msg_s2, &servo_s2_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_slam, &msg_slam, &slam_pose_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_heading_hold, &msg_heading_hold, &heading_hold_callback, ON_NEW_DATA));

    // 向执行器添加订阅者twist
    // Add a subscriber twist to the executor
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &twist_subscriber,
        &twist_msg,
        &twist_Callback,
        ON_NEW_DATA));

    // ROS 2参数服务（ros2 param list/get/set /car_node），修改保存在NVS
    // ROS 2 parameter server (ros2 param list/get/set /car_node); changes persist in NVS
    if (!Param_Server_Init(&node, &executor, params_from_nvs))
    {
        printf("Failed to start the parameter server. Continuing without it.\n");
    }

    sync_time();

    // 循环执行microROS任务
    // Loop the microROS task
    while (1)
    {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(PUBLISH_PERIOD_MS));
        Param_Server_Spin();
        usleep(1000);
    }

    // 释放资源
    // free resources
    RCCHECK(rcl_publisher_fini(&publisher_imu, &node));
    RCCHECK(rcl_publisher_fini(&publisher_wheel_odom, &node));
    RCCHECK(rcl_publisher_fini(&publisher_ekf, &node));
    RCCHECK(rcl_publisher_fini(&publisher_battery, &node));
    RCCHECK(rcl_publisher_fini(&publisher_motor, &node));
    car_interfaces__msg__MotorState__fini(&msg_motor);
    sensor_msgs__msg__Imu__fini(&msg_imu);
    car_interfaces__msg__WheelOdom__fini(&msg_wheel_odom);
    car_interfaces__msg__EkfState__fini(&msg_ekf);
    sensor_msgs__msg__BatteryState__fini(&msg_battery);
    RCCHECK(rcl_subscription_fini(&twist_subscriber, &node));
    RCCHECK(rcl_subscription_fini(&subscriber_s1, &node));
    RCCHECK(rcl_subscription_fini(&subscriber_s2, &node));
    RCCHECK(rcl_subscription_fini(&subscriber_slam, &node));
    RCCHECK(rcl_subscription_fini(&subscriber_heading_hold, &node));
    geometry_msgs__msg__PoseWithCovarianceStamped__fini(&msg_slam);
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
    // 先从NVS载入参数（标定值），电机与估计器启动时即使用
    // Load the stored parameters (calibration) first; the motor and estimator use them at start
    if (Params_Init(&params_from_nvs) != ESP_OK)
    {
        ESP_LOGW(TAG, "NVS unavailable, using default parameters");
    }
    ESP_ERROR_CHECK(Battery_Init());
    Motor_Init();
    Servo_Init();
    // IMU故障不阻止底盘运行：估计器退化为纯轮速里程计，不发布imu_raw
    // An IMU fault does not stop the chassis: the estimator falls back to wheel odometry
    // and imu_raw is not published
    imu_ready = (Imu_Init() == ESP_OK);
    // 上电后约1 s标定陀螺零偏，此时小车需静止
    // Calibrates the gyro bias for about 1 s after power-up; keep the car still
    ESP_ERROR_CHECK(Estimator_Init(imu_ready));
#if !defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
    // 初始化网络，连接WiFi信号
    // Initialize the network and connect the WiFi signal
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif

    // 开启microROS任务
    // Start microROS tasks
    xTaskCreate(micro_ros_task,
                "micro_ros_task",
                CONFIG_MICRO_ROS_APP_STACK,
                NULL,
                CONFIG_MICRO_ROS_APP_TASK_PRIO,
                NULL);

}
