#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>
#include <tf2_msgs/msg/tf_message.h>

#define WHEEL_RADIUS      0.0809  
#define WHEEL_BASE        0.2286    
#define ENCODER_CPR       330     
                                  
#define LEFT_ENCODER_CPR   550   
#define RIGHT_ENCODER_CPR  700   

// Motor Pins
#define LEFT_ENA  32
#define LEFT_IN1  25
#define LEFT_IN2  26
#define RIGHT_ENB 33
#define RIGHT_IN3 27
#define RIGHT_IN4 14

// Encoder Pins
#define ENC_L_A 34
#define ENC_L_B 35
#define ENC_R_A 36
#define ENC_R_B 39


volatile long enc_left = 0;
volatile long enc_right = 0;

void IRAM_ATTR isr_left()  { enc_left  += (digitalRead(ENC_L_B) == HIGH) ? 1 : -1; }
void IRAM_ATTR isr_right() { enc_right += (digitalRead(ENC_R_B) == HIGH) ? 1 : -1; }


rcl_publisher_t odom_pub;
rcl_subscription_t cmd_sub;
nav_msgs__msg__Odometry odom_msg;
geometry_msgs__msg__Twist cmd_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;


double pos_x = 0, pos_y = 0, heading = 0;
long prev_left = 0, prev_right = 0;
unsigned long prev_time = 0;

#define RCCHECK(fn) { if(fn != RCL_RET_OK) { while(1) { delay(100); } } }
#define RCSOFTCHECK(fn) { fn; }

void setMotor(int ena, int in1, int in2, int pwm_ch, float speed) {
  int pwm = constrain((int)(fabs(speed) * 255), 0, 255);
  ledcWrite(pwm_ch, pwm);
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
}

void cmd_callback(const void* msg_in) {
  const geometry_msgs__msg__Twist* cmd = (const geometry_msgs__msg__Twist*)msg_in;
  float linear  = cmd->linear.x;
  float angular = cmd->angular.z;
  float left_speed  = (linear - angular * WHEEL_BASE / 2.0) / WHEEL_RADIUS;
  float right_speed = (linear + angular * WHEEL_BASE / 2.0) / WHEEL_RADIUS;
  // Normalize to [-1, 1]
  float max_speed = max(fabs(left_speed), fabs(right_speed));
  if (max_speed > 1.0) { left_speed /= max_speed; right_speed /= max_speed; }
  setMotor(LEFT_ENA,  LEFT_IN1,  LEFT_IN2,  0, left_speed);
  setMotor(RIGHT_ENB, RIGHT_IN3, RIGHT_IN4, 1, right_speed);
}


void odom_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
  unsigned long now = millis();
  float dt = (now - prev_time) / 1000.0;
  prev_time = now;

  long dl = enc_left  - prev_left;
  long dr = enc_right - prev_right;
  prev_left  = enc_left;
  prev_right = enc_right;

  float dist_l = (2.0 * M_PI * WHEEL_RADIUS * dl) / LEFT_ENCODER_CPR;
  float dist_r = (2.0 * M_PI * WHEEL_RADIUS * dr) / RIGHT_ENCODER_CPR;
  float dist   = (dist_l + dist_r) / 2.0;
  float dtheta = (dist_r - dist_l) / WHEEL_BASE;

  pos_x   += dist * cos(heading + dtheta / 2.0);
  pos_y   += dist * sin(heading + dtheta / 2.0);
  heading += dtheta;


  int64_t stamp_ns = (int64_t)now * 1000000LL;
  odom_msg.header.stamp.sec     = stamp_ns / 1000000000LL;
  odom_msg.header.stamp.nanosec = stamp_ns % 1000000000LL;
  odom_msg.pose.pose.position.x = pos_x;
  odom_msg.pose.pose.position.y = pos_y;
  
  odom_msg.pose.pose.orientation.z = sin(heading / 2.0);
  odom_msg.pose.pose.orientation.w = cos(heading / 2.0);
  odom_msg.twist.twist.linear.x    = (dt > 0) ? dist / dt : 0;
  odom_msg.twist.twist.angular.z   = (dt > 0) ? dtheta / dt : 0;

  (void) rcl_publish(&odom_pub, &odom_msg, NULL);
}

void setup() {
  
  ledcSetup(0, 20000, 8); ledcAttachPin(LEFT_ENA,  0);
  ledcSetup(1, 20000, 8); ledcAttachPin(RIGHT_ENB, 1);
  pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN3, OUTPUT); pinMode(RIGHT_IN4, OUTPUT);

  
  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT); pinMode(ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isr_left,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isr_right, RISING);


  Serial.begin(115200);
  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_robot", "", &support));


  RCCHECK(rclc_publisher_init_default(&odom_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));

 
  RCCHECK(rclc_subscription_init_default(&cmd_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));


  RCCHECK(rclc_timer_init_default(&timer, &support,
    RCL_MS_TO_NS(50), odom_timer_callback));

  
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_sub,
    &cmd_msg, &cmd_callback, ON_NEW_DATA));

 
  odom_msg.header.frame_id.data     = (char*)"odom";
  odom_msg.child_frame_id.data      = (char*)"base_link";
  odom_msg.header.frame_id.size     = strlen("odom");
  odom_msg.child_frame_id.size      = strlen("base_link");

  prev_time = millis();
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
  delay(10);
}