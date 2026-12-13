// Straight-line drive with encoder sync (PID on cumulative count error)

const int left_motor_speed = 9;   // PWML
const int right_motor_speed = 10; // PWMR
const int left_motor_dir = 8;     // DIRL
const int right_motor_dir = 7;    // DIRR
const int left_motor_sleep = 4;   // SLPL
const int right_motor_sleep = 5;  // SLPR
const int elb = 2;                // left encoder
const int erb = 3;                // right encoder

volatile unsigned long left_count = 0;
volatile unsigned long right_count = 0;

// Speed / ramp
const int target_speed = 120;
const int start_pwm = 50;            // PWM where both motors reliably move
const unsigned long ramp_ms = 600;   // startup ramp duration
const int motor_trim = 4;            // raised from 2 based on your log (~116/124 steady state)

// Controller (acts on cumulative count error: positive = left ahead)
const float Kp = 2.0;
const float Ki = 0.05;
const float Kd = 1.0;
const int max_correction = 30;
const float max_integral = 200.0;

float integral = 0;
long last_error = 0;

// Control loop timing
const unsigned long loop_ms = 20;
unsigned long previous_time = 0;
unsigned long start_time = 0;

// Startup log: first ~1.5 s stored in RAM, printed once afterwards
struct Sample
{
  unsigned int t;
  int l;
  int r;
  uint8_t pl;
  uint8_t pr;
};
const int LOG_SIZE = 75;
Sample log_buf[LOG_SIZE];
int log_i = 0;
bool log_dumped = false;
unsigned long last_status = 0;

void count_left()  { left_count++; }
void count_right() { right_count++; }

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
  delay(3000); // time to prepare

  // Reset everything right before motion
  noInterrupts();
  left_count = 0;
  right_count = 0;
  interrupts();
  integral = 0;
  last_error = 0;

  digitalWrite(left_motor_sleep, HIGH);
  digitalWrite(right_motor_sleep, HIGH);
  delay(2);

  start_time = millis();
  previous_time = start_time;
}

void loop()
{
  unsigned long now = millis();
  if (now - previous_time >= loop_ms)
  {
    previous_time = now;

    noInterrupts();
    long l = left_count;
    long r = right_count;
    interrupts();

    // Cumulative position error: positive = left is ahead
    long error = l - r;
    long d_error = error - last_error;
    last_error = error;

    integral += error;
    integral = constrain(integral, -max_integral, max_integral);

    int correction = (int)(Kp * error + Ki * integral + Kd * d_error);
    correction = constrain(correction, -max_correction, max_correction);

    // Ramp the base speed
    unsigned long elapsed = now - start_time;
    int base;
    if (elapsed < ramp_ms)
      base = start_pwm + (long)(target_speed - start_pwm) * (long)elapsed / (long)ramp_ms;
    else
      base = target_speed;

    int left_pwm  = constrain(base - motor_trim - correction, 0, 255);
    int right_pwm = constrain(base + motor_trim + correction, 0, 255);

    analogWrite(left_motor_speed, left_pwm);
    analogWrite(right_motor_speed, right_pwm);

    // Log the startup phase silently
    if (log_i < LOG_SIZE)
    {
      log_buf[log_i].t = (unsigned int)elapsed;
      log_buf[log_i].l = (int)l;
      log_buf[log_i].r = (int)r;
      log_buf[log_i].pl = (uint8_t)left_pwm;
      log_buf[log_i].pr = (uint8_t)right_pwm;
      log_i++;
    }
    else if (!log_dumped)
    {
      Serial.println("t_ms,L,R,err,PWM_L,PWM_R");
      for (int i = 0; i < LOG_SIZE; i++)
      {
        Serial.print(log_buf[i].t);   Serial.print(',');
        Serial.print(log_buf[i].l);   Serial.print(',');
        Serial.print(log_buf[i].r);   Serial.print(',');
        Serial.print(log_buf[i].l - log_buf[i].r); Serial.print(',');
        Serial.print(log_buf[i].pl);  Serial.print(',');
        Serial.println(log_buf[i].pr);
      }
      log_dumped = true;
      last_status = now;
    }
    else if (now - last_status >= 250)
    {
      // Slow status prints after the dump so serial doesn't disturb timing
      last_status = now;
      Serial.print("L: "); Serial.print(l);
      Serial.print(" R: "); Serial.print(r);
      Serial.print(" err: "); Serial.print(error);
      Serial.print(" | PWM L/R: ");
      Serial.print(left_pwm); Serial.print("/"); Serial.println(right_pwm);
    }
  }
}
