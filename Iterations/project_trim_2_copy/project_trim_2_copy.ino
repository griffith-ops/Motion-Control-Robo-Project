const int left_motor_speed = 9;   // PWML
const int right_motor_speed = 10; // PWMR
const int left_motor_dir = 8;     // DIRL
const int right_motor_dir = 7;    // DIRR
const int left_motor_sleep = 4;  // SLPL
const int right_motor_sleep = 5; // SLPR
const int echo_pin = 12; // Echo [Front side sensor]
const int trigger_pin = 13; // Trigger [Front side sensor]
const int elb = 2;
const int erb = 3;
volatile unsigned long left_count = 0;
volatile unsigned long right_count = 0;
unsigned long previous_left = 0;
unsigned long previous_right = 0;
unsigned long previous_time = 0;
const int base_speed = 120;
const int slow_speed = 60;
const int turn_speed = 70;
const int starting_speed = 60;
const float Kp = 2.0;
const int motor_trim = -1; // Trim Value
int current_speed = 0;


void count_left()
{
  left_count++;
}
void count_right()
{
  right_count++;
}
void setup()
{
  pinMode(left_motor_speed, OUTPUT);
  pinMode(right_motor_speed, OUTPUT);
  pinMode(left_motor_dir, OUTPUT);
  pinMode(right_motor_dir, OUTPUT);
  pinMode(left_motor_sleep, OUTPUT);
  pinMode(right_motor_sleep, OUTPUT);
  digitalWrite(left_motor_sleep, LOW);
  digitalWrite(right_motor_sleep, LOW);
  analogWrite(left_motor_speed, 0);
  analogWrite(right_motor_speed, 0);
  pinMode(elb, INPUT);
  pinMode(erb, INPUT);
  attachInterrupt(digitalPinToInterrupt(elb), count_left, RISING);
  attachInterrupt(digitalPinToInterrupt(erb), count_right, RISING);
  Serial.begin(115200);
  digitalWrite(left_motor_dir, LOW);
  digitalWrite(right_motor_dir, LOW);
  delay(3000); // Time to prepare for the test
  noInterrupts();
  previous_left = left_count;
  previous_right = right_count;
  interrupts();
  digitalWrite(left_motor_sleep, HIGH);
  digitalWrite(right_motor_sleep, HIGH);
  delay(2);
  previous_time = millis();
  analogWrite(left_motor_speed, base_speed);
  analogWrite(right_motor_speed, base_speed);
}
void loop()
{
  unsigned long now = millis();
  if (now - previous_time >= 50)
  {
    previous_time = now;
    noInterrupts();
    unsigned long left_now = left_count;
    unsigned long right_now = right_count;
    interrupts();
    unsigned long left_pulses = left_now - previous_left;
    unsigned long right_pulses = right_now - previous_right;
    previous_left = left_now;
    previous_right = right_now;
    long error = (long)left_pulses - (long)right_pulses;
    int correction = (int)(Kp * error);
    correction = constrain(correction, -20, 20);
    int left_pwm = base_speed - motor_trim - correction;
    int right_pwm = base_speed + motor_trim + correction;
    analogWrite(left_motor_speed, left_pwm);
    analogWrite(right_motor_speed, right_pwm);
    Serial.print("Left pulses: ");
    Serial.print(left_pulses);
    Serial.print(" | Right pulses: ");
    Serial.print(right_pulses);
    Serial.print(" | Left PWM: ");
    Serial.print(left_pwm);
    Serial.print(" | Right PWM: ");
    Serial.println(right_pwm);
  }
}