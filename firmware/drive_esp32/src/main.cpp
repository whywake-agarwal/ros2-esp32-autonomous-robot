#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <rmw_microros/rmw_microros.h>

// ─────────────────────────────────────────────
//  Robot Parameters
// ─────────────────────────────────────────────
#define WHEEL_RADIUS  0.0809f
#define WHEEL_BASE    0.2286f
#define LEFT_ENC_CPR  550
#define RIGHT_ENC_CPR 700

// ─────────────────────────────────────────────
//  Motor Pins
// ─────────────────────────────────────────────
#define LEFT_ENA   32
#define LEFT_IN1   25
#define LEFT_IN2   26
#define RIGHT_ENB  33
#define RIGHT_IN3  27
#define RIGHT_IN4  14

// ─────────────────────────────────────────────
//  Encoder Pins
// ─────────────────────────────────────────────
#define ENC_LA 34
#define ENC_LB 35
#define ENC_RA 36
#define ENC_RB 39

// ─────────────────────────────────────────────
//  Motor deadband
// ─────────────────────────────────────────────
#define LEFT_PWM_MIN  128
#define RIGHT_PWM_MIN 128

// ─────────────────────────────────────────────
//  IMU calibration offsets
// ─────────────────────────────────────────────
const float DEG2RAD = M_PI / 180.0f;
const float ACCEL_OFFSET_X = -0.1307f;
const float ACCEL_OFFSET_Y = -0.0135f;
const float ACCEL_OFFSET_Z = -0.1095f;
const float GYRO_OFFSET_X  = -2.6348f * DEG2RAD;
const float GYRO_OFFSET_Y  =  1.7584f * DEG2RAD;
const float GYRO_OFFSET_Z  = -0.9381f * DEG2RAD;

Adafruit_MPU6050 mpu;

// ─────────────────────────────────────────────
//  Encoder counters
// ─────────────────────────────────────────────
volatile long enc_left  = 0;
volatile long enc_right = 0;

void IRAM_ATTR isr_left()  { enc_left  += (digitalRead(ENC_LB) == HIGH) ?  1 : -1; }
void IRAM_ATTR isr_right() { enc_right += (digitalRead(ENC_RB) == HIGH) ?  1 : -1; }

// ─────────────────────────────────────────────
//  micro-ROS objects
// ─────────────────────────────────────────────
rcl_publisher_t    odom_pub;
rcl_publisher_t    imu_pub;
rcl_subscription_t cmd_sub;

nav_msgs__msg__Odometry    odom_msg;
sensor_msgs__msg__Imu      imu_msg;
geometry_msgs__msg__Twist  cmd_msg;

rclc_executor_t executor;
rclc_support_t  support;
rcl_allocator_t allocator;
rcl_node_t      node;
rcl_timer_t     odom_timer;
rcl_timer_t     imu_timer;
rcl_timer_t     sync_timer;

// ─────────────────────────────────────────────
//  Robot state
// ─────────────────────────────────────────────
double pos_x = 0, pos_y = 0, heading = 0;
long   prev_left = 0, prev_right = 0;
unsigned long prev_time = 0;

// ─────────────────────────────────────────────
//  Watchdog — stops motors if no cmd_vel arrives
// ─────────────────────────────────────────────
unsigned long last_cmd_time   = 0;
const unsigned long CMD_TIMEOUT_MS = 300;  // brake if silent for 300 ms

// ─────────────────────────────────────────────
//  Error helpers
// ─────────────────────────────────────────────
#define RCLC_CHECK(fn)      if ((fn) != RCL_RET_OK) { while (1) delay(100); }
#define RCLC_SOFT_CHECK(fn) (fn)

// ─────────────────────────────────────────────
//  Motor Control
//  FIX: speed == 0 now SHORT-BRAKES (both IN HIGH)
//       instead of coasting (both IN LOW).
//       On L298N: both IN LOW  = coast  (motor freewheels) ← old behaviour
//                 both IN HIGH = brake  (windings shorted) ← fixed
// ─────────────────────────────────────────────
void setMotor(int ena, int in1, int in2, int pwm_ch, float speed, int pwm_min) {
    if (fabs(speed) < 0.001f) {
        digitalWrite(in1, HIGH);   // FIX: was LOW — coast → now HIGH = short brake
        digitalWrite(in2, HIGH);   // FIX: was LOW — coast → now HIGH = short brake
        ledcWrite(pwm_ch, 0);
        return;
    }
    int pwm = pwm_min + (int)((255 - pwm_min) * fabs(speed));
    pwm = constrain(pwm, 0, 255);
    ledcWrite(pwm_ch, pwm);
    if (speed > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
    else           { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
}

// ─────────────────────────────────────────────
//  cmd_vel Callback
//  FIX: resets watchdog timer on every received message
// ─────────────────────────────────────────────
void cmd_callback(const void* msgin) {
    last_cmd_time = millis();  // FIX: reset watchdog

    const geometry_msgs__msg__Twist* cmd = (const geometry_msgs__msg__Twist*)msgin;
    float linear  = cmd->linear.x;
    float angular = cmd->angular.z;

    float left_vel  = linear - angular * (WHEEL_BASE / 2.0f);
    float right_vel = linear + angular * (WHEEL_BASE / 2.0f);

    const float MAX_RAD_S = 10.0f;
    float left_pwm  = (left_vel  / WHEEL_RADIUS) / MAX_RAD_S;
    float right_pwm = (right_vel / WHEEL_RADIUS) / MAX_RAD_S;

    float max_abs = max(fabs(left_pwm), fabs(right_pwm));
    if (max_abs > 1.0f) {
        left_pwm  /= max_abs;
        right_pwm /= max_abs;
    }

    setMotor(LEFT_ENA,  LEFT_IN1,  LEFT_IN2,  0, left_pwm,  LEFT_PWM_MIN);
    setMotor(RIGHT_ENB, RIGHT_IN3, RIGHT_IN4, 1, right_pwm, RIGHT_PWM_MIN);
}

// ─────────────────────────────────────────────
//  Periodic time resync (every 30s)
// ─────────────────────────────────────────────
void sync_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
    rmw_uros_sync_session(1000);
}

// ─────────────────────────────────────────────
//  Odometry Timer Callback  (20 Hz)
// ─────────────────────────────────────────────
void odom_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
    unsigned long now = millis();
    float dt = (now - prev_time) / 1000.0f;
    prev_time = now;

    long dl = enc_left  - prev_left;
    long dr = enc_right - prev_right;
    prev_left  = enc_left;
    prev_right = enc_right;

    float dist_l = 2.0f * M_PI * WHEEL_RADIUS * dl / LEFT_ENC_CPR;
    float dist_r = 2.0f * M_PI * WHEEL_RADIUS * dr / RIGHT_ENC_CPR;
    float dist   = (dist_l + dist_r) / 2.0f;
    float dtheta = (dist_r - dist_l) / WHEEL_BASE;

    pos_x   += dist * cos(heading + dtheta / 2.0f);
    pos_y   += dist * sin(heading + dtheta / 2.0f);
    heading += dtheta;

    int64_t stamp_ns = rmw_uros_epoch_nanos();
    odom_msg.header.stamp.sec     = (int32_t)(stamp_ns / 1000000000LL);
    odom_msg.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000LL);

    odom_msg.pose.pose.position.x    = pos_x;
    odom_msg.pose.pose.position.y    = pos_y;
    odom_msg.pose.pose.orientation.z = sin(heading / 2.0f);
    odom_msg.pose.pose.orientation.w = cos(heading / 2.0f);

    odom_msg.twist.twist.linear.x  = (dt > 0) ? dist   / dt : 0;
    odom_msg.twist.twist.angular.z = (dt > 0) ? dtheta / dt : 0;

    rcl_publish(&odom_pub, &odom_msg, NULL);
}

// ─────────────────────────────────────────────
//  IMU Timer Callback  (50 Hz)
// ─────────────────────────────────────────────
void imu_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    int64_t stamp_ns = rmw_uros_epoch_nanos();
    imu_msg.header.stamp.sec     = (int32_t)(stamp_ns / 1000000000LL);
    imu_msg.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000LL);

    imu_msg.linear_acceleration.x = a.acceleration.x - ACCEL_OFFSET_X;
    imu_msg.linear_acceleration.y = a.acceleration.y - ACCEL_OFFSET_Y;
    imu_msg.linear_acceleration.z = a.acceleration.z - ACCEL_OFFSET_Z;
    imu_msg.angular_velocity.x    = g.gyro.x - GYRO_OFFSET_X;
    imu_msg.angular_velocity.y    = g.gyro.y - GYRO_OFFSET_Y;
    imu_msg.angular_velocity.z    = g.gyro.z - GYRO_OFFSET_Z;

    imu_msg.orientation_covariance[0]         = -1.0f;
    imu_msg.angular_velocity_covariance[0]    = 0.01f;
    imu_msg.angular_velocity_covariance[4]    = 0.01f;
    imu_msg.angular_velocity_covariance[8]    = 0.01f;
    imu_msg.linear_acceleration_covariance[0] = 0.04f;
    imu_msg.linear_acceleration_covariance[4] = 0.04f;
    imu_msg.linear_acceleration_covariance[8] = 0.04f;

    rcl_publish(&imu_pub, &imu_msg, NULL);
}

// ─────────────────────────────────────────────
//  setup()
// ─────────────────────────────────────────────
void setup() {
    // ── Motor PWM ──────────────────────────────
    ledcSetup(0, 20000, 8); ledcAttachPin(LEFT_ENA,  0);
    ledcSetup(1, 20000, 8); ledcAttachPin(RIGHT_ENB, 1);
    pinMode(LEFT_IN1,  OUTPUT); pinMode(LEFT_IN2,  OUTPUT);
    pinMode(RIGHT_IN3, OUTPUT); pinMode(RIGHT_IN4, OUTPUT);

    // ── Encoder interrupts ─────────────────────
    pinMode(ENC_LA, INPUT); pinMode(ENC_LB, INPUT);
    pinMode(ENC_RA, INPUT); pinMode(ENC_RB, INPUT);
    attachInterrupt(digitalPinToInterrupt(ENC_LA), isr_left,  RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_RA), isr_right, RISING);

    // ── IMU ────────────────────────────────────
    Wire.begin(21, 22);
    if (!mpu.begin()) { while (1) delay(10); }
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    // ── micro-ROS transport ────────────────────
    Serial.begin(115200);
    set_microros_transports();
    delay(2000);

    allocator = rcl_get_default_allocator();
    RCLC_CHECK(rclc_support_init(&support, 0, NULL, &allocator));

    RCLC_CHECK(rmw_uros_sync_session(5000));

    RCLC_CHECK(rclc_node_init_default(&node, "esp32_robot", "", &support));

    // ── Publishers ─────────────────────────────
    RCLC_CHECK(rclc_publisher_init_default(
        &odom_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));

    RCLC_CHECK(rclc_publisher_init_default(
        &imu_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data_raw"));

    // ── Subscriber ─────────────────────────────
    RCLC_CHECK(rclc_subscription_init_default(
        &cmd_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

    // ── Timers ─────────────────────────────────
    RCLC_CHECK(rclc_timer_init_default(
        &odom_timer, &support, RCL_MS_TO_NS(50),    odom_timer_callback));  // 20 Hz
    RCLC_CHECK(rclc_timer_init_default(
        &imu_timer,  &support, RCL_MS_TO_NS(20),    imu_timer_callback));   // 50 Hz
    RCLC_CHECK(rclc_timer_init_default(
        &sync_timer, &support, RCL_MS_TO_NS(30000), sync_timer_callback));  // 0.033 Hz

    // ── Executor (4 handles: 3 timers + 1 subscriber) ──
    RCLC_CHECK(rclc_executor_init(&executor, &support.context, 4, &allocator));
    RCLC_CHECK(rclc_executor_add_timer(&executor, &odom_timer));
    RCLC_CHECK(rclc_executor_add_timer(&executor, &imu_timer));
    RCLC_CHECK(rclc_executor_add_timer(&executor, &sync_timer));
    RCLC_CHECK(rclc_executor_add_subscription(
        &executor, &cmd_sub, &cmd_msg, &cmd_callback, ON_NEW_DATA));

    // ── Frame IDs ──────────────────────────────
    static char odom_frame[] = "odom";
    static char base_frame[] = "base_link";
    static char imu_frame[]  = "imu_link";

    odom_msg.header.frame_id.data = odom_frame;
    odom_msg.header.frame_id.size = strlen(odom_frame);
    odom_msg.child_frame_id.data  = base_frame;
    odom_msg.child_frame_id.size  = strlen(base_frame);

    imu_msg.header.frame_id.data  = imu_frame;
    imu_msg.header.frame_id.size  = strlen(imu_frame);

    prev_time    = millis();
    last_cmd_time = millis();  // init watchdog so it doesn't fire immediately
}

// ─────────────────────────────────────────────
//  loop()
//  FIX: watchdog brakes both motors if no cmd_vel
//       received within CMD_TIMEOUT_MS (300 ms).
//       Protects against Nav2 crash / USB disconnect.
// ─────────────────────────────────────────────
void loop() {
    if (millis() - last_cmd_time > CMD_TIMEOUT_MS) {
        setMotor(LEFT_ENA,  LEFT_IN1,  LEFT_IN2,  0, 0.0f, LEFT_PWM_MIN);
        setMotor(RIGHT_ENB, RIGHT_IN3, RIGHT_IN4, 1, 0.0f, RIGHT_PWM_MIN);
    }

    RCLC_SOFT_CHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
    delay(10);
}
