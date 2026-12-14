// Robot drives straight by keeping both wheels' encoder counts equal.
// Every 3 seconds it stops for 1 second wherever it is, even in the middle of an
// obstacle dodge (3 stops in total).
// If the front ultrasonic sensor sees an object it slows down, then stops when close,
// then changes lane and merges back onto the line it was following:
//   stop -> turn right on the spot -> drive diagonally away from the line
//   -> curve left (facing forward again) -> drive past the object
//   -> curve left -> drive diagonally back to the line
//   -> curve right (facing forward again) -> speed back up to normal speed
// After the first turn the robot never stops: straight legs and curves flow together.
//
// RGB LED shows the current mode:
//   GREEN           = normal straight driving
//   BLUE            = slowing down / slow driving (object ahead)
//   RED             = stopped (planned stop, or waiting at the start)
//   RED/YELLOW blink = dodging the obstacle
//
// A 1602 LCD (with I2C backpack) also shows a message for each mode.
//
// Buzzer (TMB12A05, active type):
//   one beep when the robot is switched on
//   beeps on and off like a reversing vehicle during the obstacle dodge

// ---------- LCD (1602 with I2C backpack) ----------
// Wiring: GND -> GND, VCC -> 5V, SDA -> A4, SCL -> A5
// Needs the "LiquidCrystal I2C" library (Arduino IDE: Sketch > Include Library > Manage Libraries)
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);   // I2C address 0x27 (try 0x3F if the screen stays blank)

char last_line1[17] = "";   // what is on the screen right now, so we only rewrite
char last_line2[17] = "";   // a row when its text actually changes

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
int buzzer_pin = A1;       // analog pin A1, also used as a normal on/off output

// ---------- ENCODER COUNTS ----------
volatile long left_count = 0;
volatile long right_count = 0;

// ---------- SPEED SETTINGS ----------
int full_speed = 140;      // normal driving speed (0-255)
int start_speed = 50;      // speed we begin the ramp at after a planned stop
int ramp_time = 600;       // how many ms to take going from the ramp's start speed to full_speed
int trim = 5;              // permanent boost for the right motor / cut for the left

int ramp_start_speed = 50; // the speed the current ramp starts from (set when we restart)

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

// SMOOTH STOP: the robot slows down gradually during the last part of each 3 second
// period, so it is almost stopped when the stop happens (the stop times do not change).
//   bigger number  = starts slowing earlier, stops more gently
//   smaller number = starts slowing later, stops more sharply
//   0              = no slowing down, stops abruptly like before
int stop_slowdown_time = 500;   // ms of slowing down before each stop  <-- ADJUST

// ---------- FINISH LINE SETTINGS ----------
// The robot stops for good at the end of the track. The run clock starts when the
// robot starts moving and keeps counting through the 3 stops and the obstacle dodge.
//   bigger number  = the robot drives longer, so it stops further along the track
//   smaller number = the robot stops sooner, so it stops earlier on the track
//   0              = no finish stop (the robot keeps driving)
unsigned long finish_time = 16250;   // ms from the start until the robot has stopped  <-- ADJUST
                                     // (17250 = about 17 s run + half of the slowdown below)
int finish_slowdown_time = 500;      // ms of slowing down before the finish (bigger = gentler)
unsigned long run_start_time = 0;    // when the run began (set in setup)

int stop_count = 0;           // how many stops we have done so far
unsigned long stop_timer_start = 0;   // when the current 3 second period began
                              // (counts all the time on the route, including the dodge,
                              // but not the 1 second waits)

// ---------- OBSTACLE DETECTION SETTINGS ----------
int obstacle_distance = 20;   // cm. Object closer than this = obstacle. Raise it if the
                              // robot stops too close (it needs room to stop at high speed)
int slow_distance = 60;       // cm. Object closer than this = slow down (but keep driving)
int slow_speed = 70;         // PWM speed used while an object is in the slow-down zone

bool slow_mode = false;       // true while the robot is slowing down for an object
int slow_count = 0;           // how many readings in a row said "object is in the slow zone"
int max_avoidances = 1;       // how many obstacles to dodge (1 = only the first one)

int avoid_count = 0;          // how many obstacles we have dodged so far
int close_count = 0;          // how many readings in a row said "object is close"
unsigned long last_sensor_time = 0;

// ---------- DODGE SETTINGS (the smooth lane change) ----------
int avoid_angle = 45;         // degrees to turn away from the line (and back again)
int final_arc_angle = 45;     // angle of the last right curve (lower = less sharp turn to the right)
int settle_time = 500;       // ms to wait after stopping for the obstacle
                              // (the LCD shows "Obstacle Detected" during this time)
int pivot_pause = 100;        // ms to wait after the first turn on the spot

// The first turn is on the spot. 180 pulses = 90 degrees, so 2.0 pulses per degree
float pivot_pulses_per_degree = 2.0;
int turn_speed = 60;         // PWM used for that turn on the spot

int dodge_speed = 60;        // PWM for the straight legs, and for the faster wheel in curves

// Lengths of the straight legs, in encoder pulses  <-- CALIBRATE
int diagonal_out_pulses = 350;    // leg away from the line
int pass_pulses = 200;            // leg beside the object (at least the object's length)
int diagonal_back_pulses = 370;   // leg back toward the line. Tune this so the robot lands on the line:
                                  // longer = ends further left, shorter = ends further right

// Curves (both wheels keep moving, the inner wheel just goes slower)  <-- CALIBRATE
float arc_ratio = 0.10;            // inner wheel travels this fraction of the outer wheel
                                  // (smaller = tighter curve, 1.0 would be a straight line)
float arc_pulses_per_degree = 4.0;  // how much further the outer wheel goes per degree turned
                                    // (twice the pivot value above)

// ---------- LED SETTINGS ----------
// Common-anode LED: the shared leg goes to 5V, so a pin set LOW turns that colour ON.
// If your colours come out reversed (on when they should be off), swap these two.
int led_on = LOW;
int led_off = HIGH;

int blink_time = 250;         // ms between red and yellow while dodging
unsigned long last_blink = 0;
bool blink_is_red = true;

// ---------- BUZZER SETTINGS ----------
// TMB12A05 is an ACTIVE buzzer: it makes its own tone when the pin is HIGH.
// If yours is silent when it should sound (and sounds when it should be quiet),
// swap these two values.
int buzzer_on = HIGH;
int buzzer_off = LOW;

int startup_beep_ms = 200;    // length of the one beep at power on
int beep_on_ms = 400;         // reversing alarm: how long each beep lasts
int beep_off_ms = 400;        // reversing alarm: silence between beeps
unsigned long last_beep = 0;
bool beep_is_on = false;

// Forward declarations, so the order of the functions below doesn't matter
void do_stop(bool in_dodge);
void check_stop_during_dodge();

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


// ---------- LCD ----------

// Writes one row of the screen, padded with spaces so any old text is wiped
void print_line(int row, const char* text)
{
  lcd.setCursor(0, row);
  lcd.print(text);
  for (int i = strlen(text); i < 16; i++)
  {
    lcd.print(' ');
  }
}

// Shows two lines of text (16 characters max per line).
// A row is only rewritten if its text changed, so it is fine to call this every loop.
void show(const char* line1, const char* line2)
{
  if (strcmp(line1, last_line1) != 0)
  {
    print_line(0, line1);
    strncpy(last_line1, line1, 16);
    last_line1[16] = 0;
  }

  if (strcmp(line2, last_line2) != 0)
  {
    print_line(1, line2);
    strncpy(last_line2, line2, 16);
    last_line2[16] = 0;
  }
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

// ---------- BUZZER ----------

// Beeps on and off like a reversing vehicle. Call it as often as you like,
// it only changes the buzzer when it is time (same idea as the LED blink).
void backup_beep()
{
  unsigned long wait_time;
  if (beep_is_on)
  {
    wait_time = beep_on_ms;
  }
  else
  {
    wait_time = beep_off_ms;
  }

  if (millis() - last_beep >= wait_time)
  {
    last_beep = millis();
    beep_is_on = !beep_is_on;

    if (beep_is_on)
    {
      digitalWrite(buzzer_pin, buzzer_on);
    }
    else
    {
      digitalWrite(buzzer_pin, buzzer_off);
    }
  }
}


// Flips between red and yellow every 'blink_time' ms.
// Call it as often as you like, it only changes the colour when it is time.
void blink_red_yellow()
{
  check_stop_during_dodge();   // the dodge calls this all the time, so it also watches the 3 second timer
  backup_beep();               // and keeps the buzzer beeping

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
// error and starts a speed ramp from 'from_speed', so the robot
// speeds up smoothly instead of jumping.
void restart_straight_driving(int from_speed)
{
  reset_counts();
  total_error = 0;
  old_error = 0;
  ramp_start_speed = from_speed;
  start_time = millis();   // restarts the speed ramp
  last_check = start_time;
}


// ---------- FINISH ----------
// Stops the robot for good once the run has lasted 'finish_time' ms.
// It can be called from anywhere, so the robot also finishes if the time runs out
// in the middle of the dodge.
void check_finish()
{
  if (finish_time == 0)
  {
    return;                  // finish stop is switched off
  }

  if (millis() - run_start_time >= finish_time)
  {
    stop_robot();
    digitalWrite(buzzer_pin, buzzer_off);
    led_red();                              // RED = stopped
    show("Finished", "");
    Serial.println("Finished");
    digitalWrite(left_sleep_pin, LOW);      // motor drivers off
    digitalWrite(right_sleep_pin, LOW);

    while (true)
    {
      // stay here: the robot has finished
    }
  }
}


// ---------- PLANNED STOP ----------
// Stops the robot for stop_length ms.
//   in_dodge = false: the robot was driving normally, so it restarts with a speed ramp.
//   in_dodge = true:  the robot was in the middle of the obstacle dodge, so it just
//                     carries on with that move afterwards (the counts are NOT reset).
void do_stop(bool in_dodge)
{
  stop_count++;
  Serial.print("Stop number ");
  Serial.println(stop_count);

  // remember what the screen shows, so we can put it back after the stop
  char saved1[17];
  char saved2[17];
  strcpy(saved1, last_line1);
  strcpy(saved2, last_line2);

  stop_robot();
  digitalWrite(buzzer_pin, buzzer_off);   // no reversing beeps while stopped
  led_red();                              // RED = stopped

  char text[17];
  snprintf(text, 17, "Stop %d of %d", stop_count, max_stops);
  show("Stopped", text);
  delay(stop_length);      // wait 1 second

  if (in_dodge)
  {
    show(saved1, saved2);  // back to the dodge message
    beep_is_on = false;    // beeping and blinking start again straight away
    last_beep = 0;
    last_blink = 0;
  }
  else
  {
    restart_straight_driving(start_speed);
  }

  stop_timer_start = millis();   // start counting the next 3 seconds
}


// Called all the time during the dodge: if the 3 seconds are up, stop right here
void check_stop_during_dodge()
{
  check_finish();   // the finish time can also arrive in the middle of the dodge
  if (stop_count < max_stops && millis() - stop_timer_start >= stop_every)
  {
    do_stop(true);
  }
}

// Gives a number from 1.0 down to 0.0 that the speed is multiplied by.
//   1.0 = far from the next stop, full speed
//   0.0 = the stop is due now, speed is zero
// It falls evenly during the last 'stop_slowdown_time' ms before the stop.
float planned_stop_factor()
{
  if (stop_count >= max_stops)
  {
    return 1.0;               // no more stops to come
  }

  long time_left = stop_every - (long)(millis() - stop_timer_start);
  if (time_left >= stop_slowdown_time)
  {
    return 1.0;
  }
  if (time_left <= 0)
  {
    return 0.0;
  }
  return (float)time_left / stop_slowdown_time;
}

// Same idea for the finish line: 1.0 until the last 'finish_slowdown_time' ms of the
// run, then it falls evenly to 0.0 at 'finish_time'.
float finish_slowdown_factor()
{
  if (finish_time == 0)
  {
    return 1.0;
  }

  long time_left = (long)finish_time - (long)(millis() - run_start_time);
  if (time_left >= finish_slowdown_time)
  {
    return 1.0;
  }
  if (time_left <= 0)
  {
    return 0.0;
  }
  return (float)time_left / finish_slowdown_time;
}

// The number the speed is multiplied by: whichever is smaller, the slowdown for the
// next planned stop or the slowdown for the finish line.
float stop_slowdown_factor()
{
  float a = planned_stop_factor();
  float b = finish_slowdown_factor();
  if (a < b)
  {
    return a;
  }
  return b;
}


// ---------- DODGE MOVES ----------

// Turns right on the spot by 'degrees'. Only used once, right after the
// robot has stopped for the obstacle.
void turn_right(int degrees)
{
  long pulses = degrees * pivot_pulses_per_degree;
  if (pulses <= 0)
  {
    return;
  }

  reset_counts();
  unsigned long begin = millis();
  bool left_done = false;
  bool right_done = false;

  digitalWrite(left_dir_pin, LOW);    // left wheel forward
  digitalWrite(right_dir_pin, HIGH);  // right wheel backward
  analogWrite(left_pwm_pin, turn_speed);
  analogWrite(right_pwm_pin, turn_speed);

  // Stop each wheel when it has counted enough. Gives up after 3 seconds just in case.
  while ((left_done == false || right_done == false) && millis() - begin < 3000)
  {
    blink_red_yellow();   // (this may pause the robot for a planned stop)

    // set the speed every time round, so the turn carries on after a planned stop
    int slowed_turn_speed = turn_speed * stop_slowdown_factor();   // eases off before a planned stop
    if (left_done == false)
    {
      analogWrite(left_pwm_pin, slowed_turn_speed);
    }
    if (right_done == false)
    {
      analogWrite(right_pwm_pin, slowed_turn_speed);
    }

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
  digitalWrite(right_dir_pin, LOW);   // back to normal (both forward)
}

// Drives straight (keeping both wheels in sync) for 'pulses'.
// It does NOT stop at the end, so the next move continues straight away.
void dodge_straight(long pulses)
{
  if (pulses <= 0)
  {
    return;
  }

  reset_counts();
  unsigned long begin = millis();

  while ((get_left() + get_right()) / 2 < pulses && millis() - begin < 5000)
  {
    blink_red_yellow();

    long error = get_left() - get_right();
    int fix = Kp * error;
    fix = constrain(fix, -max_fix, max_fix);

    int slowed_speed = dodge_speed * stop_slowdown_factor();   // eases off before a planned stop
    analogWrite(left_pwm_pin, constrain(slowed_speed - trim - fix, 0, 255));
    analogWrite(right_pwm_pin, constrain(slowed_speed + trim + fix, 0, 255));
    delay(10);
  }
}

// Drives in a curve by 'degrees' without stopping. Both wheels go forward;
// the outer wheel runs at dodge_speed and the inner wheel is kept at
// 'arc_ratio' of the outer wheel's distance. The curve ends when the outer
// wheel has gone far enough ahead of the inner wheel.
void dodge_arc(bool curve_left, int degrees)
{
  long target = degrees * arc_pulses_per_degree;
  reset_counts();
  unsigned long begin = millis();

  while (millis() - begin < 3000)
  {
    blink_red_yellow();

    long outer;
    long inner;
    if (curve_left)
    {
      outer = get_right();     // curving left: the right wheel is on the outside
      inner = get_left();
    }
    else
    {
      outer = get_left();      // curving right: the left wheel is on the outside
      inner = get_right();
    }

    if (outer - inner >= target)
    {
      break;                   // curved enough
    }

    // The inner wheel should have travelled arc_ratio x the outer wheel's distance.
    // If it is behind, speed it up. If it is ahead, slow it down.
    float wanted_inner = outer * arc_ratio;
    int fix = Kp * (wanted_inner - inner);
    fix = constrain(fix, -max_fix, max_fix);

    int inner_pwm = dodge_speed * arc_ratio + fix;
    int outer_pwm = dodge_speed;

    int left_pwm;
    int right_pwm;
    if (curve_left)
    {
      left_pwm = inner_pwm - trim;
      right_pwm = outer_pwm + trim;
    }
    else
    {
      left_pwm = outer_pwm - trim;
      right_pwm = inner_pwm + trim;
    }

    float slow_factor = stop_slowdown_factor();   // eases off before a planned stop
    analogWrite(left_pwm_pin, constrain(left_pwm * slow_factor, 0, 255));
    analogWrite(right_pwm_pin, constrain(right_pwm * slow_factor, 0, 255));
    delay(10);
  }
}

// The whole dodge. The robot leaves the line at a small angle, passes the
// object, then comes back to the line, so it ends up on the same line it
// started on, facing the same way.
void avoid_obstacle()
{
  Serial.println("Obstacle! Avoiding...");

  last_blink = 0;          // makes the blinking start straight away
  last_beep = 0;           // makes the beeping start straight away
  beep_is_on = false;
  stop_robot();
  show("Obstacle", "Detected");
  wait_and_blink(settle_time);

  // 1. Turn right on the spot (the robot has stopped, as before)
  show("Turning right", "");
  turn_right(avoid_angle);
  wait_and_blink(pivot_pause);

  // 2. From here the robot never stops. Legs and curves flow into each other.
  show("Moving away", "from the line");
  dodge_straight(diagonal_out_pulses);   // away from the line
  show("Curving left", "");
  dodge_arc(true, avoid_angle);          // curve left: facing forward again
  show("Passing object", "");
  dodge_straight(pass_pulses);           // drive past the object
  show("Curving left", "");
  dodge_arc(true, avoid_angle);          // curve left: heading back toward the line
  show("Returning to", "the line");
  dodge_straight(diagonal_back_pulses);  // back toward the line
  show("Curving right", "");
  dodge_arc(false, final_arc_angle);     // curve right: facing forward on the line

  // 3. Keep moving at the same speed and ramp up to normal speed
  analogWrite(left_pwm_pin, dodge_speed - trim);
  analogWrite(right_pwm_pin, dodge_speed + trim);
  restart_straight_driving(dodge_speed);

  close_count = 0;
  slow_count = 0;
  slow_mode = false;       // object is behind us now, so back to normal speed
  avoid_count++;

  led_green();             // back to normal driving
  digitalWrite(buzzer_pin, buzzer_off);   // alarm off
  beep_is_on = false;

  Serial.println("Back on the line, driving straight");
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
  pinMode(buzzer_pin, OUTPUT);
  digitalWrite(buzzer_pin, buzzer_off);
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

  // Start the LCD and show the welcome messages (1.5 s each, 3 s in total)
  lcd.init();
  lcd.backlight();
  Wire.setClock(400000);     // faster I2C = shorter pauses whenever the text changes
  show("Hello MDX", "PDE4446 CW 1");
  digitalWrite(buzzer_pin, buzzer_on);    // one beep at power on
  delay(startup_beep_ms);
  digitalWrite(buzzer_pin, buzzer_off);
  delay(1500 - startup_beep_ms);
  show("Lets go yeah!!!", "");
  delay(1500);               // time to put the robot down

  reset_counts();
  total_error = 0;
  old_error = 0;
  ramp_start_speed = start_speed;

  digitalWrite(left_sleep_pin, HIGH);
  digitalWrite(right_sleep_pin, HIGH);
  delay(2);

  led_green();               // we are about to drive

  start_time = millis();
  last_check = start_time;
  stop_timer_start = start_time;   // the first 3 seconds start now
  run_start_time = start_time;     // the finish clock starts now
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

  // ----- Reached the finish time? Then stop for good -----
  check_finish();

  // ----- Time for a planned stop? -----
  // Checked first, so it wins over everything else (even an obstacle that was just seen)
  if (stop_count < max_stops && millis() - stop_timer_start >= stop_every)
  {
    do_stop(false);
    return;
  }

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
    speed = ramp_start_speed + (full_speed - ramp_start_speed) * progress;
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

  // Slow down smoothly as the next planned stop gets close
  speed = speed * stop_slowdown_factor();

  // ----- LED shows the current driving mode -----
  if (slow_mode == true)
  {
    led_blue();              // BLUE = slowing down
    show("Slowing Down", "Object ahead");
  }
  else
  {
    led_green();             // GREEN = normal driving
    show("Driving Straight", "");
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
}
