#include<Wire.h>
#include<LiquidCrystal_I2C.h>
LiquidCrystal_I2C lcd(0x27, 16, 2);
const int left_motor_speed = 9; // PWML
const int right_motor_speed = 10; // PWMR
const int left_motor_dir = 8; // DIRL
const int right_motor_dir = 7; // DIRR
const int left_motor_sleep = 4; // SLPL
const int right_motor_sleep = 5; // SLPR
const int echo_pin = 12; // Echo
const int trigger_pin = 13; // Trigger
const int trigger_pin_right = 6; // Trigger Right
const int echo_pin_right = 11; // Echo Right
int duration;
int distance;
int duration_right;
int distance_right;

void stop_motors()
{
  digitalWrite(left_motor_sleep, LOW);
  digitalWrite(right_motor_sleep, LOW);
  analogWrite(left_motor_speed, LOW);
  analogWrite(right_motor_speed, LOW);
}
void start_motors_turn_left()
{
  digitalWrite(left_motor_dir, HIGH);
  digitalWrite(right_motor_dir, LOW);
  digitalWrite(left_motor_sleep, HIGH);
  digitalWrite(right_motor_sleep, HIGH);
  analogWrite(left_motor_speed, 100);
  analogWrite(right_motor_speed, 100);
}
void start_motors_turn_right()
{
  digitalWrite(left_motor_dir, LOW);
  digitalWrite(right_motor_dir, HIGH);
  digitalWrite(left_motor_sleep, HIGH);
  digitalWrite(right_motor_sleep, HIGH);
  analogWrite(left_motor_speed, 100);
  analogWrite(right_motor_speed, 100);
}
void setup()
{
  pinMode(left_motor_speed, OUTPUT);
  pinMode(right_motor_speed, OUTPUT);
  pinMode(left_motor_dir, OUTPUT);
  pinMode(right_motor_dir, OUTPUT);
  pinMode(left_motor_sleep, OUTPUT);
  pinMode(right_motor_sleep, OUTPUT);
  pinMode(echo_pin, INPUT);
  pinMode(trigger_pin, OUTPUT);
  pinMode(trigger_pin_right, OUTPUT);
  pinMode(echo_pin_right, INPUT);
  stop_motors();
  Serial.begin(9600);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0,0);
  lcd.print("Hello Bro");
  delay(1000);
}
void loop()
{
  digitalWrite(trigger_pin, LOW); // Left Sensor
  delayMicroseconds(2);
  digitalWrite(trigger_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger_pin, LOW);
  duration = pulseIn(echo_pin, HIGH);
  distance = duration/58.3;

  digitalWrite(trigger_pin_right, LOW); // Right Sensor
  delayMicroseconds(2);
  digitalWrite(trigger_pin_right, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger_pin_right, LOW);
  duration_right = pulseIn(echo_pin_right, HIGH);
  distance_right = duration_right/58.3;
  
  Serial.println(distance);
  digitalWrite(left_motor_sleep, HIGH);
  digitalWrite(right_motor_sleep, HIGH);
  if(distance >= 10 && distance_right >= 10)
  {
    digitalWrite(left_motor_dir, LOW);
    digitalWrite(right_motor_dir, LOW);
    analogWrite(left_motor_speed, 120);
    analogWrite(right_motor_speed, 120);
    lcd.setCursor(0,0);
    lcd.print("             ");
    lcd.setCursor(0,0);
    lcd.print("Lets go yeah!");
    delay(1000);
  }
  if(distance <= 9 && distance_right >= 10) // Turning Left
  {
    stop_motors();
    delay(500);
    start_motors_turn_right();
    delay(500);
    stop_motors();
    lcd.setCursor(0,0);
    lcd.print("               ");
    lcd.setCursor(0,0);
    lcd.print("<--Turning Right");
  }
  delay(50);
  if(distance >= 10 && distance_right <= 9) // Turning Right
  {
    stop_motors();
    delay(500);
    start_motors_turn_left();
    delay(500);
    stop_motors();
    lcd.setCursor(0,0);
    lcd.print("               ");
    lcd.setCursor(0,0);
    lcd.print("Turning Left-->");
  }
  delay(50);
}



