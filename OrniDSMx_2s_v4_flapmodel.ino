#include <DSMRX.h>
#include <SoftwareSerial.h>

#define DOPRINTS // if you print on PC screen Data, delete”//”
#define LEDPIN (13)
#define CHANNEL_DEFAULT_VALUE 1500 // set the default servo value
const uint8_t CHANNELS = 8;        // 或其他適當的整數類型

DSM2048 rx;
#ifdef DOPRINTS
SoftwareSerial Serial1(11, 12); // RX, TX (Moved from 8,9)
#endif
int servo_left_pin = 9;   // Hardware PWM OC1A (Moved from 11)
int servo_right_pin = 10; // Hardware PWM OC1B (Moved from 12)

volatile int elevator = 0;
volatile int flapamp = 0;
static int servo_comm1 = 0; // Left or Right Servo high point and low point
static int servo_comm2 = 0; // Left or Right Servo high point and low point

volatile int rudder = 0;
float glide_deg = 0; // Gliding angle 0=0 degree 500=90degree

static float servo_zero1 = 0; // flap angle adjust
static float servo_zero2 = 0; // flap angle adjust

int flap_step = 0;
bool safe_start = false;
bool inFlight = false;
bool flappingenable = true;
unsigned long previousMillis1 = 0;
unsigned long previousMillis2 = 0;
// Servo servo_left, servo_right; // create servo object to control a servo
//  Servo servo_pin_11, servo_pin_12;
volatile int ch3value = 1000; // Ch3
volatile int ch1value = 1500; // Ch1
volatile int ch2value = 1500; // Ch2
volatile int ch4value = 1500; // Ch4: Set Scale of 4ch of TX to 70%, set
                              // left/right flapping deviation
volatile int ch5value = 1500; // Ch5  setflap frequency
volatile int ch6value = 1100; // Ch6 set flap to safe mode, vertical angle
volatile int ch7value = 1100; // Ch7 set flap/glide times
volatile int ch8value = 1000; // Ch8 set glide delay time
uint16_t values[CHANNELS];
volatile float delaytime = 100; // Servo speed low-increase Servo speed
                                // high-decrease this. unit: micro second
float elapsed_time = 0;
float dt;
unsigned long current_time, prev_time;
int flaptimes = 0;

// === Flapping Dynamics Variables ===
float theta = 0.0;
float omega = 0.0;
float omegadot = 0.0;
float flapdeg = 0.0;
float flapmag = 20.0; // Max flapping angle in degrees
float k0 = 0.05;      // Acceleration gain
float k2 = 1.5;       // Damping coefficient
unsigned long lastMicros = 0;

void setup() {

  pinMode(LEDPIN, OUTPUT);
  Serial.begin(115200);

#ifdef DOPRINTS
  Serial1.begin(115200);
#endif
  pinMode(servo_left_pin, OUTPUT);
  pinMode(servo_right_pin, OUTPUT);
  pinMode(0, INPUT_PULLUP); // DSM2 RX Port

  // TCCR1A = 0; TCCR1B = 0;
  // TCCR1B |= (1 << WGM13) | (1 << WGM12); // Mode 14: Fast PWM-ICR1
  // TCCR1A |= (1 << WGM11);
  // ICR1 = 6000; // 3000us / 0.5us = 6000 ticks (333Hz)
  // TCCR1B |= (1 << CS11); // Prescaler 8 (0.5us per tick)
  // TIMSK1 |= (1 << TOIE1) | (1 << OCIE1A) | (1 << OCIE1B); // Enable
  // Interrupts

  // Configure Timer1 for 333Hz
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  // Set Compare Match Registers (start with 1500us default)
  OCR1A = 3000; // 1500us * 2
  OCR1B = 3000;
  ICR1 = 6000; // 333Hz (3000us)

  // Mode 14: Fast PWM, TOP=ICR1
  TCCR1A |= (1 << WGM11);
  TCCR1B |= (1 << WGM13) | (1 << WGM12);

  // Set Prescaler 8
  TCCR1B |= (1 << CS11);

  // Enable Hardware PWM Output (COM1A1, COM1B1)
  // Clear OC1A/OC1B on Compare Match, Set at BOTTOM (Non-inverting mode)
  TCCR1A |= (1 << COM1A1) | (1 << COM1B1);

  // Disable Timer Interrupts (Use Hardware Output)
  TIMSK1 = 0;
  // TIMSK1 |= (1 << OCIE1A) | (1 << OCIE1B) | (1 << TOIE1);
  interrupts();

  // servo_left.attach(servo_left_pin);//output pin No
  // servo_right.attach(servo_right_pin); //output pin No

  safe_start = false;
  inFlight = false;
  flappingenable = true;
  flaptimes = 0;
  delay(2000); // Avoid abnormal positions at startup-wait 2 second until RX
               // starts220306
}

void loop() {
  if (rx.timedOut(micros())) {
#ifdef DOPRINTS
    Serial1.print("time out........... ");
#endif
  }
  if (rx.gotNewFrame()) {
    rx.getChannelValues(values, CHANNELS);
    if (values[0] > 1050) {
      ch3value = values[0]; // Ch3
      ch1value = values[1]; // Ch1
      ch2value = values[2]; // Ch2
      ch4value = values[3]; // Ch4
      ch5value = values[4]; // Ch5
      ch6value = values[5]; // Ch6
      ch7value = values[6]; // Ch7 set flap/glide times
      ch8value = values[7]; // ch8 set glide delay time
    }
  }

  if (ch7value > 1500) // flapping 3 times and pause 1 time
  {
    ch5value = 1500;
  }
  prev_time = current_time;
  current_time = micros();
  dt = (current_time - prev_time) / 1000000.0;
  elapsed_time = elapsed_time + dt;  // total time spent in the main loop since
                                     // beginning one upstroke/downstroke
  rudder = (int)(ch1value - 1500);   // Ch1  Flap angle incline-- AileronStick
  elevator = (int)(ch2value - 1500); // Ch2 Flap Angle bilateral UP&Down
  flapamp = (int)(ch4value -
                  1500); // Ch4 Right and left Flap angle difference from3to2
  delaytime = (int)((ch5value - 950) /
                    5); // Ch5 Flapping frequency
                        //  you can change UP or Down direction by your
                        //  transmitter Reverse setting of each Channel

  if (ch6value > 1600) // Safe switch
  {
    //------------------------------------------------------------------
    if (ch3value > 1080) // if throttle arm
    {
      //--------------------------------------------

      if (elapsed_time < delaytime / 1000) {
        wing_up();
      }

      // delay(delaytime); //Wait 1second=1000mseconds

      if ((elapsed_time > delaytime / 1000) &&
          (elapsed_time < (delaytime + delaytime) / 1000)) {
        wing_down();
      }
      if (ch7value > 1500 &&
          elapsed_time > (delaytime + delaytime) /
                             1000) // flapping 3 times and pause 1 time
      {
        flaptimes++;
        if (flaptimes > 3) {
          wing_glide();
          delay(350);
          flaptimes = 0;
        }
      } // one full flap is finished
    }

    else {
      wing_glide();
    }
    if (elapsed_time > (delaytime + delaytime) / 1000) {
      elapsed_time = 0; // start next flapping cycle
    }
  }

  //----------------------------------------------------------------------------

  else {
    wing_safe();
  }
}

void serialEvent(void) {
  while (Serial.available()) {
    rx.handleSerialEvent(Serial.read(), micros());
  }
}

void wing_glide(void) {

  // === Calculate dt in seconds ===
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) * 1e-6;
  lastMicros = nowMicros;

  // === Flapping dynamics model ===
  float tcommand = ((float)ch3value - 1000.0f) / 1000.0f; // throttle normalized
  omegadot = k0 * tcommand - k2 * omega;
  omega += omegadot * dt;
  theta += omega * dt;

  flapdeg = flapmag * sin(theta);     // Flap angle in degrees
  int flap_us = (int)(flapdeg * 5.0); // Convert degrees to microseconds
  servo_comm1 = (int)(1500 + rudder - elevator + glide_deg + flap_us);
  servo_comm2 = (int)(1500 + rudder + elevator - glide_deg - flap_us);
  OCR1A = servo_comm1 * 2; // Timer1 ticks (0.5us)
  OCR1B = servo_comm2 * 2;
  // servo_left.writeMicroseconds(servo_comm1); // servo position in variable
  // 'pos' servo_right.writeMicroseconds(servo_comm2); // servo position in
  // variable 'pos'
}

void wing_up(void) {
  digitalWrite(LEDPIN, LOW);
  servo_comm1 = (int)((ch3value - 1000) / 2 + 1500 + rudder - elevator +
                      servo_zero1 + flapamp);
  servo_comm2 = (int)(1000 + (2000 - ((ch3value - 1000) / 2 + 1500)) + rudder +
                      elevator - servo_zero2 + flapamp);
  OCR1A = servo_comm1 * 2;
  OCR1B = servo_comm2 * 2;
  // servo_left.writeMicroseconds(servo_comm1); // servo position in variable
  // 'pos' servo_right.writeMicroseconds(servo_comm2); // servo position in
  // variable 'pos'
}

void wing_down(void) {
  digitalWrite(LEDPIN, HIGH);
  servo_comm1 = (int)((ch3value - 1000) / 2 + 1500 + rudder + elevator +
                      servo_zero1 - flapamp);
  servo_comm2 = (int)(1000 + (2000 - ((ch3value - 1000) / 2 + 1500)) + rudder -
                      elevator - servo_zero2 - flapamp);
  OCR1B = servo_comm2 * 2;
  OCR1A = servo_comm1 * 2;
  // servo_left.writeMicroseconds(servo_comm2); // servo position in variable
  // 'pos' servo_right.writeMicroseconds(servo_comm1); // servo position in
  // variable 'pos'
}

void wing_safe(void) {
  OCR1A = 2000 * 2; // safe mode both wings are verticaled
  OCR1B = 1000 * 2; // safe mode both wings are verticaled
  // servo_left.writeMicroseconds(2000); // safe mode both wings are verticaled
  // servo_right.writeMicroseconds(1000); // safe mode both wings are verticaled
}
