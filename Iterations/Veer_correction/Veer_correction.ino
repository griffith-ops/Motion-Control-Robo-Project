int left_pwm_pin = 9;
int right_pwm_pin = 10;
int left_dir_pin = 8;
int right_dir_pin = 7;
int left_sleep_pin = 4;
int right_sleep_pin = 5;
int left_encoder_pin = 2;
int right_encoder_pin = 3;
volatile long left_count = 0;
volatile long right_count = 0;
int full_speed = 120;      // normal driving speed (0-255)
int start_speed = 50;      // speed we begin the ramp at
int ramp_time = 600;       // how many ms to take going from start_speed to full_speed
int trim = 4;              // permanent boost for the right motor / cut for the left
                           // (the motors are not identical, so this evens them out)

// ---------- CORRECTION SETTINGS ----------
float Kp = 2.0;            // reacts to how far apart the wheels are RIGHT NOW
float Ki = 0.05;           // reacts to a small gap that has been there for a long time
float Kd = 1.0;            // reacts to how fast the gap is changing (calms wobbling)
int max_fix = 30;          // never correct by more than this much PWM

float total_error = 0;     // running sum of past errors (for Ki)
long old_error = 0;        // error from the last check (for Kd)

// ---------- TIMING ----------
int check_every = 20;      // check the wheels every 20 ms
unsigned long last_check = 0;
unsigned long start_time = 0;

// ---------- STARTUP LOG (first 1.5 seconds) ----------
// We save numbers into these lists while driving, then print them
// afterwards, because printing while driving would slow things down.
int log_size = 75;
int log_time[75];
int log_left[75];
int log_right[75];
int log_left_pwm[75];
int log_right_pwm[75];
int log_position = 0;      // how many entries we have saved so far
bool log_printed = false;
unsigned long last_print = 0;

void count_left()
{
  left_count++;
}

void count_right()
{
  right_count++;
}

void print_log()
{
  Serial.println("time,L,R,error,left_pwm,right_pwm");
  for (int i = 0; i < log_size; i++)
  {
    Serial.print(log_time[i]);
    Serial.print(",");
    Serial.print(log_left[i]);
    Serial.print(",");
    Serial.print(log_right[i]);
    Serial.print(",");
    Serial.print(log_left[i] - log_right[i]);
    Serial.print(",");
    Serial.print(log_left_pwm[i]);
    Serial.print(",");
    Serial.println(log_right_pwm[i]);
  }
}
void setup()
{
  pinMode(left_pwm_pin, OUTPUT);
  pinMode(right_pwm_pin, OUTPUT);
  pinMode(left_dir_pin, OUTPUT);
  pinMode(right_dir_pin, OUTPUT);
  pinMode(left_sleep_pin, OUTPUT);
  pinMode(right_sleep_pin, OUTPUT);
  pinMode(left_encoder_pin, INPUT);
  pinMode(right_encoder_pin, INPUT);
  digitalWrite(left_sleep_pin, LOW);
  digitalWrite(right_sleep_pin, LOW);
  analogWrite(left_pwm_pin, 0);
  analogWrite(right_pwm_pin, 0);
  digitalWrite(left_dir_pin, LOW);
  digitalWrite(right_dir_pin, LOW);
  attachInterrupt(digitalPinToInterrupt(left_encoder_pin), count_left, RISING);
  attachInterrupt(digitalPinToInterrupt(right_encoder_pin), count_right, RISING);
  Serial.begin(115200);
  delay(3000);
  noInterrupts();
  left_count = 0;
  right_count = 0;
  interrupts();
  total_error = 0;
  old_error = 0;
  digitalWrite(left_sleep_pin, HIGH);
  digitalWrite(right_sleep_pin, HIGH);
  delay(2);
  start_time = millis();
  last_check = start_time;
}
void loop()
{
  unsigned long now = millis();
  if (now - last_check < check_every)
  {
    return;
  }
  last_check = now;
  noInterrupts();
  long left = left_count;
  long right = right_count;
  interrupts();
  long error = left - right;
  long change = error - old_error;
  old_error = error;
  total_error = total_error + error;
  total_error = constrain(total_error, -200, 200);
  int fix = Kp * error + Ki * total_error + Kd * change;
  fix = constrain(fix, -max_fix, max_fix);

  // 4. Work out the base speed (slowly speeds up at the start)
  unsigned long time_running = now - start_time;
  int speed;
  if (time_running < ramp_time)
  {
    // fraction of the ramp completed, from 0.0 to 1.0
    float progress = (float)time_running / ramp_time;
    speed = start_speed + (full_speed - start_speed) * progress;
  }
  else
  {
    speed = full_speed;
  }
  int left_pwm = speed - trim - fix;
  int right_pwm = speed + trim + fix;
  left_pwm = constrain(left_pwm, 0, 255);
  right_pwm = constrain(right_pwm, 0, 255);
  analogWrite(left_pwm_pin, left_pwm);
  analogWrite(right_pwm_pin, right_pwm);
  if (log_position < log_size)
  {
    log_time[log_position] = time_running;
    log_left[log_position] = left;
    log_right[log_position] = right;
    log_left_pwm[log_position] = left_pwm;
    log_right_pwm[log_position] = right_pwm;
    log_position++;
  }
  else if (log_printed == false)
  {
    print_log();
    log_printed = true;
    last_print = now;
  }
  else if (now - last_print >= 250)
  {
    // after that, only print a status line 4 times a second
    last_print = now;
    Serial.print("L: ");
    Serial.print(left);
    Serial.print("  R: ");
    Serial.print(right);
    Serial.print("  error: ");
    Serial.print(error);
    Serial.print("  PWM L/R: ");
    Serial.print(left_pwm);
    Serial.print("/");
    Serial.println(right_pwm);
  }
}
