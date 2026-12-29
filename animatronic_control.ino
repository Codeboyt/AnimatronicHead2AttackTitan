/*
  Animatronic Face Controller
  ---------------------------
  Board:   Arduino Uno
  Driver:  Adafruit 16-Channel PWM/Servo Driver (PCA9685), I2C address 0x40
  Serial:  115200 baud (bumped up from 9600 to keep up with continuous
           gamepad input from control.html - if you ever talk to this
           over the Arduino Serial Monitor by hand, set it to 115200 too)

  Channel map (matches your build):
    0  - Eyes Up/Down
    1  - Eyes Left/Right
    2  - Left Bottom Eyelid
    3  - Left Top Eyelid
    4  - Right Bottom Eyelid
    5  - Right Top Eyelid
    6  - Left Eyebrow
    7  - Right Eyebrow
    8  - Left Jaw
    9  - Right Jaw
    10 - Tongue Extension
    11 - Tongue Up/Down
    12 - Tongue Left/Right
    99 - Eye LEDs (not a servo - see note below)

  Note on the eye LEDs (channel 99): this isn't a real servo channel - it's
  a sentinel number reserved for two bare 3V LEDs wired to Arduino pins 2
  and 3 (each through its own ~220ohm resistor to ground), toggled together
  as one on/off pair. It's sent over serial the exact same way as a servo
  command ("99,1" to turn on, "99,0" to turn off) so it automatically works
  with the recorder in control.html without any special-casing there.

  Note on the jaw (channels 8/9): the two jaw servos are almost certainly
  mounted as mirror images of each other, so "open" on one is the opposite
  PWM direction of "open" on the other. Rather than handle that in the
  Arduino firmware, the control.html page treats channels 8 and 9 as one
  linked "Jaw" slider with a per-channel "Invert" checkbox, so you can
  calibrate which physical servo needs to run backwards from the UI.

  This sketch does NOT have its own GUI (an Arduino Uno can't run one).
  Instead it listens on Serial (9600 baud) for simple text commands, and
  is meant to be driven by the control.html page (open it in Chrome/Edge
  and connect over Web Serial), or by typing commands directly into the
  Arduino Serial Monitor.

  Serial commands (send each line ending in newline):
    0,90        -> move channel 0 to 90 degrees
    CENTER      -> move all 6 servos to 90 degrees
    STATUS      -> print current angle of every channel
    HELP        -> print this command list

  Wiring notes:
    - PCA9685 VCC -> Arduino 5V, GND -> GND, SDA -> A4, SCL -> A5 (Uno)
    - Servos plug into the PCA9685 channel headers (V+ from an EXTERNAL
      5-6V supply, not the Arduino's 5V pin - 6 servos can pull more
      current than the Arduino can safely provide)
    - Tie the external servo supply GND to the Arduino GND as well
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVO_FREQ 50

// Pulse length range in PCA9685 "ticks" (0-4095).
// If a servo doesn't reach the full 0-180 sweep, or strains/buzzes at the
// ends, narrow this range for that channel below in minPulse/maxPulse.
#define SERVOMIN 150
#define SERVOMAX 600

const int NUM_SERVOS = 13;

const char *servoNames[NUM_SERVOS] = {
    "Eyes Up/Down",        // 0
    "Eyes Left/Right",     // 1
    "Left Bottom Eyelid",  // 2
    "Left Top Eyelid",     // 3
    "Right Bottom Eyelid", // 4
    "Right Top Eyelid",    // 5
    "Left Eyebrow",        // 6
    "Right Eyebrow",       // 7
    "Left Jaw",            // 8
    "Right Jaw",           // 9
    "Tongue Extension",    // 10
    "Tongue Up/Down",      // 11
    "Tongue Left/Right"};  // 12

// Per-channel safe angle limits in degrees. Tighten these once you know
// the physical range of motion for each mechanism, so a bad command can
// never over-drive a linkage or eyelid into itself.
int minAngle[NUM_SERVOS] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
int maxAngle[NUM_SERVOS] = {180, 180, 180, 180, 180, 180, 180, 180, 180, 180, 180, 180, 180};

// Per-channel pulse width limits. Defaults use the general range above;
// override individual entries if a specific servo needs a tighter range.
int minPulse[NUM_SERVOS] = {SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN,
                             SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN, SERVOMIN};
int maxPulse[NUM_SERVOS] = {SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX,
                             SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX, SERVOMAX};

// Maps each LOGICAL channel (the numbers used in serial commands, the
// control.html page, minAngle/maxAngle, etc.) to the PHYSICAL PCA9685
// output pin it's actually wired to. Normally this is just 0,1,2,3...
// (identity), but here:
//   - logical 5 (Right Top Eyelid) and logical 6 (Left Eyebrow) are
//     rerouted to physical pins 13 and 14, because pins 5 and 6 on this
//     board turned out to be faulty.
//   - logical 12 (Tongue Left/Right) is rerouted to physical pin 12.
// These three were adjusted from an earlier version of this mapping to
// match how the servos actually ended up wired on the board (13/14/12
// rather than 12/13/14) - if you ever rewire these three again, this is
// the array to update, not control.html.
int pwmChannel[NUM_SERVOS] = {
    0,  // 0  Eyes Up/Down
    1,  // 1  Eyes Left/Right
    2,  // 2  Left Bottom Eyelid
    3,  // 3  Left Top Eyelid
    4,  // 4  Right Bottom Eyelid
    13, // 5  Right Top Eyelid   <- moved from faulty pin 5
    14, // 6  Left Eyebrow       <- moved from faulty pin 6
    7,  // 7  Right Eyebrow
    8,  // 8  Left Jaw
    9,  // 9  Right Jaw
    10, // 10 Tongue Extension
    11, // 11 Tongue Up/Down
    12, // 12 Tongue Left/Right
};

int currentAngle[NUM_SERVOS];

// Eye LEDs - two bare 3V LEDs, each with its own series resistor (use
// ~220ohm) running to its own Arduino pin, both toggled together as a
// single "eyes on/off" pair. Wired separately rather than sharing one
// pin so neither pin has to source both LEDs' current at once.
#define LED_PIN_LEFT 2
#define LED_PIN_RIGHT 3
// Sentinel "channel" number used over serial for the LED toggle, chosen
// well outside the real servo channel range (0-12) so it can never
// collide with an actual servo. control.html uses this same number.
#define LED_CHANNEL 99
bool eyeLedsOn = false;

void setEyeLeds(bool on)
{
  eyeLedsOn = on;
  digitalWrite(LED_PIN_LEFT, on ? HIGH : LOW);
  digitalWrite(LED_PIN_RIGHT, on ? HIGH : LOW);
}

String inputBuffer = "";

void setup()
{
  Serial.begin(115200);
  Wire.begin();
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);

  pinMode(LED_PIN_LEFT, OUTPUT);
  pinMode(LED_PIN_RIGHT, OUTPUT);
  setEyeLeds(false);

  for (int i = 0; i < NUM_SERVOS; i++)
  {
    currentAngle[i] = 90;
    setServoAngle(i, 90);
  }

  Serial.println("READY");
  printHelp();
}

void loop()
{
  while (Serial.available() > 0)
  {
    char c = Serial.read();
    if (c == '\n')
    {
      handleCommand(inputBuffer);
      inputBuffer = "";
    }
    else if (c != '\r')
    {
      inputBuffer += c;
    }
  }
}

void handleCommand(String cmd)
{
  cmd.trim();
  if (cmd.length() == 0)
    return;

  if (cmd.equalsIgnoreCase("STATUS"))
  {
    printStatus();
    return;
  }
  if (cmd.equalsIgnoreCase("CENTER"))
  {
    for (int i = 0; i < NUM_SERVOS; i++)
      setServoAngle(i, 90);
    printStatus();
    return;
  }
  if (cmd.equalsIgnoreCase("HELP"))
  {
    printHelp();
    return;
  }

  int commaIndex = cmd.indexOf(',');
  if (commaIndex == -1)
  {
    Serial.println("ERR bad format, use CHANNEL,ANGLE");
    return;
  }

  int channel = cmd.substring(0, commaIndex).toInt();
  int angle = cmd.substring(commaIndex + 1).toInt();

  if (channel == LED_CHANNEL)
  {
    // Not a servo - this is the eye LED toggle. control.html sends
    // "99,1" / "99,0" the exact same way it sends any servo command,
    // which is what lets the recorder capture LED on/off for free.
    setEyeLeds(angle != 0);
    Serial.print("OK ");
    Serial.print(LED_CHANNEL);
    Serial.print(",");
    Serial.println(eyeLedsOn ? 1 : 0);
    return;
  }

  if (channel < 0 || channel >= NUM_SERVOS)
  {
    Serial.println("ERR channel out of range 0-5");
    return;
  }

  angle = constrain(angle, minAngle[channel], maxAngle[channel]);
  setServoAngle(channel, angle);

  Serial.print("OK ");
  Serial.print(channel);
  Serial.print(",");
  Serial.println(angle);
}

void setServoAngle(int channel, int angle)
{
  angle = constrain(angle, 0, 180);
  int pulse = map(angle, 0, 180, minPulse[channel], maxPulse[channel]);
  pwm.setPWM(pwmChannel[channel], 0, pulse);
  currentAngle[channel] = angle;
}

void printStatus()
{
  for (int i = 0; i < NUM_SERVOS; i++)
  {
    Serial.print("STATUS ");
    Serial.print(i);
    Serial.print(",");
    Serial.println(currentAngle[i]);
  }
  Serial.print("STATUS ");
  Serial.print(LED_CHANNEL);
  Serial.print(",");
  Serial.println(eyeLedsOn ? 1 : 0);
}

void printHelp()
{
  Serial.println("Commands:");
  Serial.println("  CHANNEL,ANGLE   e.g. 0,90");
  Serial.println("  99,1 / 99,0     - eye LEDs on / off");
  Serial.println("  CENTER          - all servos to 90");
  Serial.println("  STATUS          - print current angles");
  Serial.println("  HELP            - show this list");
  for (int i = 0; i < NUM_SERVOS; i++)
  {
    Serial.print("  Channel ");
    Serial.print(i);
    Serial.print(": ");
    Serial.println(servoNames[i]);
  }
  Serial.println("  Channel 99: Eye LEDs (1 = on, 0 = off)");
}
