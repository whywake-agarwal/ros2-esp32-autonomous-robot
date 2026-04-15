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

// ─────────────────────────────────────────────
//  Robot Parameters  (edit these)
// ─────────────────────────────────────────────
#define WHEEL_RADIUS  0.0809   // metres — XR25-370 wheel
#define WHEEL_BASE    0.2286   // metres — left‑to‑right wheel distance
#define LEFT_ENC_CPR  550      // measured counts per revolution (left)
#define RIGHT_ENC_CPR 700      // measured counts per revolution (right)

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
//  Encoder Pins  (input-only GPIOs — safe for interrupts)
// ─────────────────────────────────────────────
#define ENC_LA 34
#define ENC_LB 35
#define ENC_RA 36
#define ENC_RB 39

// ─────────────────────────────────────────────
//  IMU  (I2C on default ESP32 pins)
//  SDA → GPIO 21 | SCL → GPIO 22 | AD0 → GND (addr 0x68)
const float ACCEL_OFFSET_X = 0.1162f;
const float ACCEL_OFFSET_Y = -0.0109f;
const float ACCEL_OFFSET_Z = -0.1082f;
const float GYRO_OFFSET_X  = -2.7294f;
const float GYRO_OFFSET_Y  = 1.6976f;
const float GYRO_OFFSET_Z  = -0.8675f;
// ─────────────────────────────────────────────
Adafruit_MPU6050 mpu;

// ─────────────────────────────────────────────
//  Encoder Counters  (volatile — modified in ISRs)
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

// ─────────────────────────────────────────────
//  Robot State
// ─────────────────────────────────────────────
double pos_x = 0, pos_y = 0, heading = 0;
long   prev_left = 0, prev_right = 0;
unsigned long prev_time = 0;

// ─────────────────────────────────────────────
//  Error helpers
// ─────────────────────────────────────────────
#define RCLC_CHECK(fn)      if ((fn) != RCL_RET_OK) { while (1) delay(100); }
#define RCLC_SOFT_CHECK(fn) (fn)

// ─────────────────────────────────────────────
//  Motor Control
// ─────────────────────────────────────────────
void setMotor(int ena, int in1, int in2, int pwm_ch, float speed) {
  int pwm = constrain((int)(fabs(speed) * 255), 0, 255);
  ledcWrite(pwm_ch, pwm);
  if (speed > 0)       { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (speed < 0)  { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                 { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
}

// ─────────────────────────────────────────────
//  cmd_vel Callback
// ─────────────────────────────────────────────
void cmd_callback(const void* msgin) {
  const geometry_msgs__msg__Twist* cmd = (const geometry_msgs__msg__Twist*)msgin;
  float linear  = cmd->linear.x;
  float angular = cmd->angular.z;
  float left_speed  = (linear - angular * WHEEL_BASE / 2.0f) / WHEEL_RADIUS;
  float right_speed = (linear + angular * WHEEL_BASE / 2.0f) / WHEEL_RADIUS;

  float max_speed = max(fabs(left_speed), fabs(right_speed));
  if (max_speed > 1.0f) { left_speed /= max_speed; right_speed /= max_speed; }

  setMotor(LEFT_ENA,  LEFT_IN1,  LEFT_IN2,  0, left_speed);
  setMotor(RIGHT_ENB, RIGHT_IN3, RIGHT_IN4, 1, right_speed);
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

  int64_t stamp_ns = (int64_t)now * 1000000LL;
  odom_msg.header.stamp.sec     = stamp_ns / 1000000000LL;
  odom_msg.header.stamp.nanosec = stamp_ns % 1000000000LL;

  odom_msg.pose.pose.position.x    = pos_x;
  odom_msg.pose.pose.position.y    = pos_y;
  odom_msg.pose.pose.orientation.z = sin(heading / 2.0f);
  odom_msg.pose.pose.orientation.w = cos(heading / 2.0f);

  odom_msg.twist.twist.linear.x  = (dt > 0) ? dist   / dt : 0;
  odom_msg.twist.twist.angular.z = (dt > 0) ? dtheta / dt : 0;

  rcl_publish(&odom_pub, &odom_msg, NULL);
}

// ─────────────────────────────────────────────
//  IMU Timer Callback  (100 Hz)
// ─────────────────────────────────────────────
void imu_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  int64_t stamp_ns = (int64_t)millis() * 1000000LL;
  imu_msg.header.stamp.sec     = stamp_ns / 1000000000LL;
  imu_msg.header.stamp.nanosec = stamp_ns % 1000000000LL;

  // Apply calibration offsets before publishing
  imu_msg.linear_acceleration.x = a.acceleration.x - ACCEL_OFFSET_X;
  imu_msg.linear_acceleration.y = a.acceleration.y - ACCEL_OFFSET_Y;
  imu_msg.linear_acceleration.z = a.acceleration.z - ACCEL_OFFSET_Z;
  imu_msg.angular_velocity.x    = g.gyro.x - GYRO_OFFSET_X;
  imu_msg.angular_velocity.y    = g.gyro.y - GYRO_OFFSET_Y;
  imu_msg.angular_velocity.z    = g.gyro.z - GYRO_OFFSET_Z;   // ← fixes yaw drift

  imu_msg.orientation_covariance[0]      = -1.0f;
  imu_msg.angular_velocity_covariance[0] = 0.01f;
  imu_msg.angular_velocity_covariance[4] = 0.01f;
  imu_msg.angular_velocity_covariance[8] = 0.01f;
  imu_msg.linear_acceleration_covariance[0] = 0.04f;
  imu_msg.linear_acceleration_covariance[4] = 0.04f;
  imu_msg.linear_acceleration_covariance[8] = 0.04f;

  rcl_publish(&imu_pub, &imu_msg, NULL);
}

// ─────────────────────────────────────────────
//  setup()
// ─────────────────────────────────────────────
void setup() {
  // ── Motor PWM ────────────────────────────────
  ledcSetup(0, 20000, 8); ledcAttachPin(LEFT_ENA,  0);
  ledcSetup(1, 20000, 8); ledcAttachPin(RIGHT_ENB, 1);
  pinMode(LEFT_IN1,  OUTPUT); pinMode(LEFT_IN2,  OUTPUT);
  pinMode(RIGHT_IN3, OUTPUT); pinMode(RIGHT_IN4, OUTPUT);

  // ── Encoder interrupts ───────────────────────
  pinMode(ENC_LA, INPUT); pinMode(ENC_LB, INPUT);
  pinMode(ENC_RA, INPUT); pinMode(ENC_RB, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_LA), isr_left,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), isr_right, RISING);

  // ── IMU (I2C) ─────────────────────────────────
  Wire.begin(21, 22);   // SDA=21, SCL=22
  if (!mpu.begin()) {
    // Halt — check wiring if stuck here
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // ── micro-ROS transport ───────────────────────
  Serial.begin(115200);
  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();
  RCLC_CHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCLC_CHECK(rclc_node_init_default(&node, "esp32_robot", "", &support));

  // ── Publishers ───────────────────────────────
  RCLC_CHECK(rclc_publisher_init_default(
    &odom_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "odom"));

  RCLC_CHECK(rclc_publisher_init_default(
    &imu_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "imu/data_raw"));

  // ── Subscriber ───────────────────────────────
  RCLC_CHECK(rclc_subscription_init_default(
    &cmd_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel"));

  // ── Timers ───────────────────────────────────
  RCLC_CHECK(rclc_timer_init_default(&odom_timer, &support, RCL_MS_TO_NS(50),  odom_timer_callback)); // 20 Hz
  RCLC_CHECK(rclc_timer_init_default(&imu_timer,  &support, RCL_MS_TO_NS(10),  imu_timer_callback));  // 100 Hz

  // ── Executor  (3 handles: 2 timers + 1 subscriber) ──
  RCLC_CHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCLC_CHECK(rclc_executor_add_timer(&executor, &odom_timer));
  RCLC_CHECK(rclc_executor_add_timer(&executor, &imu_timer));
  RCLC_CHECK(rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &cmd_callback, ON_NEW_DATA));

  // ── Static frame ID strings ──────────────────
  static char odom_frame[]     = "odom";
  static char base_frame[]     = "base_link";
  static char imu_frame[]      = "imu_link";

  odom_msg.header.frame_id.data  = odom_frame;
  odom_msg.header.frame_id.size  = strlen(odom_frame);
  odom_msg.child_frame_id.data   = base_frame;
  odom_msg.child_frame_id.size   = strlen(base_frame);

  imu_msg.header.frame_id.data   = imu_frame;
  imu_msg.header.frame_id.size   = strlen(imu_frame);

  prev_time = millis();
}

// ─────────────────────────────────────────────
//  loop()
// ─────────────────────────────────────────────
void loop() {
  RCLC_SOFT_CHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
  delay(10);
}
