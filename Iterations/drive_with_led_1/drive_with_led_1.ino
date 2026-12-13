// Robot drives straight by keeping both wheels' encoder counts equal.
// Every 3 seconds of driving it stops for 1 second (3 times in total).
// If the front ultrasonic sensor sees an object it slows down, and when it gets close:
//   stop -> turn right -> drive forward a bit -> turn left -> carry on straight
//   (then it speeds back up to normal speed)
//
// RGB LED shows the current mode:
//   GREEN           = normal straight driving
//   BLUE            = slowing down / slow driving (object ahead)
//   RED             = stopped (planned stop, or waiting at the start)
//   RED/YELLOW blink = dodging the obstacle

// ---------- PIN NUMBERS ----------
int left_pwm_pin = 9;
int right_pwm_pin = 10;
int left_dir_pin = 8;
int right_dir_pin = 7;
int left_sleep_pin = 4;
int right_sleep_pin = 5;
int left_encoder_pin = 2;
int right_encoder_pin = 3;
int echo_pin = 12;
int trigger_pin = 13;

int red_led_pin = 11;
int green_led_pin = 6;
int blue_led_pin = A0;     // an analog pin, used here as a normal on/off output

// ---------- ENCODER COUNTS ----------
volatile long left_count = 0;
volatile long right_count = 0;

// ---------- SPEED SETTINGS ----------
int full_speed = 200;      // normal driving speed (0-255)
int start_speed = 50;      // speed we begin the ramp at
int ramp_time = 600;       // how many ms to take going from start_speed to full_speed
int trim = 5;              // permanent boost for the right motor / cut for the left

// ---------- CORRECTION SETTINGS ----------
float Kp = 2.0;
float Ki = 0.05;
float Kd = 1.0;
int max_fix = 30;

float total_error = 0;
long old_error = 0;

// ---------- PLANNED STOP SETTINGS ----------
int stop_every = 3000;        // ms of driving between stops
int stop_length = 1000;       // ms to wait at each stop
int max_stops = 3;            // how many stops in total

int stop_count = 0;           // how many stops we have done so far
unsigned long drive_ms = 0;   // time spent actually driving since the last stop
                              // (time spent stopped or dodging an obstacle is NOT counted)

// ---------- OBSTACLE AVOIDANCE SETTINGS ----------
int obstacle_distance = 20;   // cm. Object closer than this = obstacle. Raise it if the
                              // robot stops too close (it needs room to stop at high speed)
int slow_distance = 60;       // cm. Object closer than this = slow down (but keep driving)
int slow_speed = 100;         // PWM speed used while an object is in the slow-down zone

bool slow_mode = false;       // true while the robot is slowing down for an object
int slow_count = 0;           // how many readings in a row said "object is in the slow zone"
int turn_right_pulses = 180;
int turn_left_pulses = 180;   // encoder pulses per wheel for a 90 degree turn  <-- CALIBRATE
int side_pulses = 350;        // how far to drive sideways after turning right  <-- CALIBRATE
int turn_speed = 120;         // PWM used while turning
int side_speed = 120;         // PWM used while driving sideways
int max_avoidances = 1;       // how many obstacles to dodge (1 = only the first one)

int avoid_count = 0;          // how many obstacles we have dodged so far
int close_count = 0;          // how many readings in a row said "object is close"
unsigned long last_sensor_time = 0;

// ---------- LED SETTINGS ----------
// Common-anode LED: the shared leg goes to 5V, so a pin set LOW turns that colour ON.
// If your colours come out reversed (on when they should be off), swap these two.
int led_on = LOW;
int led_off = HIGH;

int blink_time = 250;         // ms between red and yellow while dodging
unsigned long last_blink = 0;
bool blink_is_red = true;

// ---------- TIMING ----------
int check_every = 20;
unsigned long last_check = 0;
unsigned long start_time = 0;

// ---------- STARTUP LOG (first 1.5 seconds) ----------
int log_size = 75;
int log_time[75];
int log_left[75];
int log_right[75];
int log_left_pwm[75];
int log_right_pwm[75];
int log_position = 0;
bool log_printed = false;
unsigned long last_print = 0;


// ---------- INTERRUPT FUNCTIONS ----------
void count_left()
{
  left_count++;
}

void count_right()
{
  right_count++;
}


// ---------- SMALL HELPER FUNCTIONS ----------

// Safe way to read the counts (pauses interrupts for a moment)
long get_left()
{
  noInterrupts();
  long c = left_count;
  interrupts();
  return c;
}

long get_right()
{
  noInterrupts();
  long c = right_count;
  interrupts();
  return c;
}

void reset_counts()
{
  noInterrupts();
  left_count = 0;
  right_count = 0;
  interrupts();
}

void stop_robot()
{
  analogWrite(left_pwm_pin, 0);
  analogWrite(right_pwm_pin, 0);
}

// Returns the distance in cm, or 999 if nothing was seen
long read_distance()
{
  digitalWrite(trigger_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigger_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger_pin, LOW);

  // Wait max 6000 microseconds for the echo (about 1 metre).
  // A short wait keeps the main loop fast when nothing is in front.
  long duration = pulseIn(echo_pin, HIGH, 6000);
  if (duration == 0)
  {
    return 999;
  }
  return duration * 0.034 / 2;
}


// ---------- RGB LED ----------

// Turns each colour on (true) or off (false)
void set_led(bool red, bool green, bool blue)
{
  if (red)
  {
    digitalWrite(red_led_pin, led_on);
  }
  else
  {
    digitalWrite(red_led_pin, led_off);
  }

  if (green)
  {
    digitalWrite(green_led_pin, led_on);
  }
  else
  {
    digitalWrite(green_led_pin, led_off);
  }

  if (blue)
  {
    digitalWrite(blue_led_pin, led_on);
  }
  else
  {
    digitalWrite(blue_led_pin, led_off);
  }
}

void led_green()
{
  set_led(false, true, false);
}

void led_blue()
{
  set_led(false, false, true);
}

void led_red()
{
  set_led(true, false, false);
}

void led_yellow()
{
  set_led(true, true, false);   // red + green mixed = yellow
}

// Flips between red and yellow every 'blink_time' ms.
// Call it as often as you like, it only changes the colour when it is time.
void blink_red_yellow()
{
  if (millis() - last_blink >= blink_time)
  {
    last_blink = millis();
    blink_is_red = !blink_is_red;

    if (blink_is_red)
    {
      led_red();
    }
    else
    {
      led_yellow();
    }
  }
}

// Like delay(), but keeps the LED blinking while waiting
void wait_and_blink(unsigned long ms)
{
  unsigned long begin = millis();
  while (millis() - begin < ms)
  {
    blink_red_yellow();
  }
}


// ---------- GETTING READY TO DRIVE STRAIGHT AGAIN ----------
// Used after a stop and after dodging an obstacle. It clears the old
// error and restarts the speed ramp, so the robot pulls away smoothly.
void restart_straight_driving()
{
  reset_counts();
  total_error = 0;
  old_error = 0;
  start_time = millis();   // restarts the speed ramp
  last_check = start_time;
}


// ---------- PLANNED STOP ----------
void do_stop()
{
  stop_count++;
  Serial.print("Stop number ");
  Serial.println(stop_count);

  led_red();               // RED = stopped
  stop_robot();
  delay(stop_length);      // wait 1 second

  restart_straight_driving();
  drive_ms = 0;            // start counting the next 3 seconds
}


// ---------- OBSTACLE AVOIDANCE MOVES ----------

// Spins the wheels (directions must already be set) until each
// wheel has counted 'pulses'. Gives up after 3 seconds just in case.
void spin_wheels(long pulses)
{
  reset_counts();
  unsigned long begin = millis();
  bool left_done = false;
  bool right_done = false;

  analogWrite(left_pwm_pin, turn_speed);
  analogWrite(right_pwm_pin, turn_speed);

  while ((left_done == false || right_done == false) && millis() - begin < 3000)
  {
    blink_red_yellow();

    if (left_done == false && get_left() >= pulses)
    {
      analogWrite(left_pwm_pin, 0);
      left_done = true;
    }
    if (right_done == false && get_right() >= pulses)
    {
      analogWrite(right_pwm_pin, 0);
      right_done = true;
    }
  }
  stop_robot();
}

void turn_right()
{
  digitalWrite(left_dir_pin, LOW);    // left wheel forward
  digitalWrite(right_dir_pin, HIGH);  // right wheel backward
  spin_wheels(turn_right_pulses);
  digitalWrite(right_dir_pin, LOW);   // back to normal (both forward)
}

void turn_left()
{
  digitalWrite(left_dir_pin, HIGH);   // left wheel backward
  digitalWrite(right_dir_pin, LOW);   // right wheel forward
  spin_wheels(turn_left_pulses);
  digitalWrite(left_dir_pin, LOW);    // back to normal (both forward)
}

// Drives forward (keeping both wheels in sync) until the wheels
// have travelled 'pulses'. Gives up after 5 seconds just in case.
void drive_forward(long pulses)
{
  reset_counts();
  unsigned long begin = millis();

  while ((get_left() + get_right()) / 2 < pulses && millis() - begin < 5000)
  {
    blink_red_yellow();

    long error = get_left() - get_right();
    int fix = Kp * error;
    fix = constrain(fix, -max_fix, max_fix);

    analogWrite(left_pwm_pin, constrain(side_speed - trim - fix, 0, 255));
    analogWrite(right_pwm_pin, constrain(side_speed + trim + fix, 0, 255));
    delay(20);
  }
  stop_robot();
}

// The whole dodge: stop, right, forward, left (LED blinks red/yellow throughout)
void avoid_obstacle()
{
  Serial.println("Obstacle! Avoiding...");

  last_blink = 0;          // makes the blinking start straight away
  stop_robot();
  wait_and_blink(300);

  turn_right();
  wait_and_blink(200);

  drive_forward(side_pulses);
  wait_and_blink(200);

  turn_left();
  wait_and_blink(200);

  restart_straight_driving();
  close_count = 0;
  slow_count = 0;
  slow_mode = false;       // object is behind us now, so back to normal speed
  avoid_count++;

  led_green();             // back to normal driving

  Serial.println("Back to driving straight");
}


// Prints everything we saved during the first 1.5 seconds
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
  pinMode(trigger_pin, OUTPUT);
  pinMode(echo_pin, INPUT);

  pinMode(red_led_pin, OUTPUT);
  pinMode(green_led_pin, OUTPUT);
  pinMode(blue_led_pin, OUTPUT);
  led_red();                 // red while the robot is waiting to start

  digitalWrite(trigger_pin, LOW);
  digitalWrite(left_sleep_pin, LOW);
  digitalWrite(right_sleep_pin, LOW);
  analogWrite(left_pwm_pin, 0);
  analogWrite(right_pwm_pin, 0);
  digitalWrite(left_dir_pin, LOW);
  digitalWrite(right_dir_pin, LOW);

  attachInterrupt(digitalPinToInterrupt(left_encoder_pin), count_left, RISING);
  attachInterrupt(digitalPinToInterrupt(right_encoder_pin), count_right, RISING);

  Serial.begin(115200);

  delay(3000);   // time to put the robot down

  reset_counts();
  total_error = 0;
  old_error = 0;

  digitalWrite(left_sleep_pin, HIGH);
  digitalWrite(right_sleep_pin, HIGH);
  delay(2);

  led_green();               // we are about to drive

  start_time = millis();
  last_check = start_time;
}


void loop()
{
  unsigned long now = millis();
  unsigned long elapsed = now - last_check;   // time since the last check

  if (elapsed < check_every)
  {
    return;
  }
  last_check = now;

  // Add to the "time spent driving" clock for the 3 second stops
  drive_ms = drive_ms + elapsed;

  // ----- Keep the robot straight -----
  long left = get_left();
  long right = get_right();

  long error = left - right;
  long change = error - old_error;
  old_error = error;
  total_error = total_error + error;
  total_error = constrain(total_error, -200, 200);

  int fix = Kp * error + Ki * total_error + Kd * change;
  fix = constrain(fix, -max_fix, max_fix);

  unsigned long time_running = now - start_time;
  int speed;
  if (time_running < ramp_time)
  {
    float progress = (float)time_running / ramp_time;
    speed = start_speed + (full_speed - start_speed) * progress;
  }
  else
  {
    speed = full_speed;
  }

  // If an object is ahead, never go faster than the slow speed
  if (slow_mode == true && speed > slow_speed)
  {
    speed = slow_speed;
  }

  // ----- LED shows the current driving mode -----
  if (slow_mode == true)
  {
    led_blue();              // BLUE = slowing down
  }
  else
  {
    led_green();             // GREEN = normal driving
  }

  int left_pwm = speed - trim - fix;
  int right_pwm = speed + trim + fix;
  left_pwm = constrain(left_pwm, 0, 255);
  right_pwm = constrain(right_pwm, 0, 255);

  analogWrite(left_pwm_pin, left_pwm);
  analogWrite(right_pwm_pin, right_pwm);

  // ----- Startup log, then slow status prints -----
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

  // ----- Look for an obstacle (about every 30 ms) -----
  // This comes before the planned stop, so an obstacle always wins
  if (avoid_count < max_avoidances && now - last_sensor_time >= 30)
  {
    last_sensor_time = now;
    long distance = read_distance();

    // Slow-down zone: also needs 2 readings in a row, so the speed doesn't flicker
    if (distance < slow_distance)
    {
      slow_count++;
    }
    else
    {
      slow_count = 0;
    }
    slow_mode = (slow_count >= 2);

    // Needs 2 close readings in a row, so one bad reading doesn't trigger it
    if (distance < obstacle_distance)
    {
      close_count++;
    }
    else
    {
      close_count = 0;
    }

    if (close_count >= 2)
    {
      avoid_obstacle();
      return;   // skip the stop check this time, start fresh next loop
    }
  }

  // ----- Time for a planned stop? -----
  if (stop_count < max_stops && drive_ms >= stop_every)
  {
    do_stop();
  }
}
