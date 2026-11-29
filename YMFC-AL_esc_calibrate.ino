///////////////////////////////////////////////////////////////////////////////////////
// YMFC-AL_esc_calibrate.ino - Refatorado para Sistemas Embarcados (ATmega328P)
// Melhorias [MOD]:
//   1. Leitura atomica (cli()/SREG) de receiver_input[] (volatile) contra torn reads.
//   2. Watchdog de perda de sinal RC: corta aceleracao dos motores para 1000 us se o
//      sinal do receptor desaparecer por > 100 ms durante testes de balanceamento.
///////////////////////////////////////////////////////////////////////////////////////

#include <Wire.h>
#include <EEPROM.h>

byte last_channel_1, last_channel_2, last_channel_3, last_channel_4;
byte eeprom_data[36], start, data;
// [MOD] Variaveis alteradas na ISR declaradas como volatile
volatile int receiver_input[5];
volatile uint8_t rc_wd_cycles = 0;
int esc_1, esc_2, esc_3, esc_4;
int counter_channel_1, counter_channel_2, counter_channel_3, counter_channel_4;
int receiver_input_channel_1, receiver_input_channel_2, receiver_input_channel_3, receiver_input_channel_4;
int loop_counter, gyro_address, vibration_counter;
int acc_axis[4], gyro_axis[4];
long acc_x, acc_y, acc_z, acc_total_vector[20], acc_av_vector, vibration_total_result;
unsigned long timer_channel_1, timer_channel_2, timer_channel_3, timer_channel_4, esc_timer, esc_loop_timer;
unsigned long timer_1, timer_2, timer_3, timer_4, current_time;
unsigned long loop_timer;

void setup() {
  Serial.begin(57600);
  Wire.begin();
  TWBR = 12;

  DDRD |= B11110000;
  DDRB |= B00110000;

  for (start = 0; start <= 35; start++) eeprom_data[start] = EEPROM.read(start);
  start = 0;
  gyro_address = eeprom_data[32];

  Wire.beginTransmission(gyro_address);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(gyro_address);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();

  Wire.beginTransmission(gyro_address);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();

  Wire.beginTransmission(gyro_address);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();

  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0);
  PCMSK0 |= (1 << PCINT1);
  PCMSK0 |= (1 << PCINT2);
  PCMSK0 |= (1 << PCINT3);

  loop_timer = micros();
}

void loop() {
  if (Serial.available() > 0) {
    data = Serial.read();
    delay(100);
    while (Serial.available() > 0) loop_counter = Serial.read();
    start = 1;
  }

  // [MOD] Watchdog de link RC: corta motores para 1000 us se sinal sumir por > 100 ms
  uint8_t oldSREG_wd = SREG;
  cli();
  if (rc_wd_cycles < 255) rc_wd_cycles++;
  uint8_t wd_now = rc_wd_cycles;
  SREG = oldSREG_wd;

  if (wd_now > 25) {
    receiver_input_channel_1 = 1500;
    receiver_input_channel_2 = 1500;
    receiver_input_channel_3 = 1000;
    receiver_input_channel_4 = 1500;
  } else {
    receiver_input_channel_1 = convert_receiver_channel(1);
    receiver_input_channel_2 = convert_receiver_channel(2);
    receiver_input_channel_3 = convert_receiver_channel(3);
    receiver_input_channel_4 = convert_receiver_channel(4);
  }

  if (start == 0) {
    esc_1 = 1000;
    esc_2 = 1000;
    esc_3 = 1000;
    esc_4 = 1000;
    print_intro();
  }

  if (data == 'r') {
    esc_1 = receiver_input_channel_3;
    esc_2 = receiver_input_channel_3;
    esc_3 = receiver_input_channel_3;
    esc_4 = receiver_input_channel_3;
  }

  if (data == 'a') {
    gyro_signalen();
    acc_total_vector[0] = sqrt((acc_x * acc_x) + (acc_y * acc_y) + (acc_z * acc_z));

    acc_av_vector = acc_total_vector[0];
    for (start = 16; start > 0; start--) {
      acc_total_vector[start] = acc_total_vector[start - 1];
      acc_av_vector += acc_total_vector[start];
    }
    acc_av_vector /= 17;

    if (vibration_counter < 20) {
      vibration_counter++;
      vibration_total_result += abs(acc_total_vector[0] - acc_av_vector);
    } else {
      vibration_counter = 0;
      Serial.println(vibration_total_result / 50);
      vibration_total_result = 0;
    }

    esc_1 = 1000;
    esc_2 = 1000;
    esc_3 = 1000;
    esc_4 = 1000;
    if (receiver_input_channel_1 > 1550 && receiver_input_channel_2 > 1550) esc_1 = receiver_input_channel_3;
    if (receiver_input_channel_1 > 1550 && receiver_input_channel_2 < 1450) esc_2 = receiver_input_channel_3;
    if (receiver_input_channel_1 < 1450 && receiver_input_channel_2 < 1450) esc_3 = receiver_input_channel_3;
    if (receiver_input_channel_1 < 1450 && receiver_input_channel_2 > 1550) esc_4 = receiver_input_channel_3;
  }

  if (data == '1') {
    esc_1 = receiver_input_channel_3;
    esc_2 = 1000;
    esc_3 = 1000;
    esc_4 = 1000;
  }

  if (data == '2') {
    esc_1 = 1000;
    esc_2 = receiver_input_channel_3;
    esc_3 = 1000;
    esc_4 = 1000;
  }

  if (data == '3') {
    esc_1 = 1000;
    esc_2 = 1000;
    esc_3 = receiver_input_channel_3;
    esc_4 = 1000;
  }

  if (data == '4') {
    esc_1 = 1000;
    esc_2 = 1000;
    esc_3 = 1000;
    esc_4 = receiver_input_channel_3;
  }

  if (data == '5') {
    esc_1 = receiver_input_channel_3;
    esc_2 = receiver_input_channel_3;
    esc_3 = receiver_input_channel_3;
    esc_4 = receiver_input_channel_3;
  }

  while (micros() - loop_timer < 4000);
  loop_timer = micros();

  PORTD |= B11110000;
  timer_channel_1 = esc_1 + loop_timer;
  timer_channel_2 = esc_2 + loop_timer;
  timer_channel_3 = esc_3 + loop_timer;
  timer_channel_4 = esc_4 + loop_timer;

  while (PORTD >= 16) {
    esc_loop_timer = micros();
    if (timer_channel_1 <= esc_loop_timer) PORTD &= B11101111;
    if (timer_channel_2 <= esc_loop_timer) PORTD &= B11011111;
    if (timer_channel_3 <= esc_loop_timer) PORTD &= B10111111;
    if (timer_channel_4 <= esc_loop_timer) PORTD &= B01111111;
  }
}

ISR(PCINT0_vect) {
  current_time = micros();
  if (PINB & B00000001) {
    if (last_channel_1 == 0) { last_channel_1 = 1; timer_1 = current_time; }
  } else if (last_channel_1 == 1) {
    last_channel_1 = 0;
    receiver_input[1] = current_time - timer_1;
  }
  if (PINB & B00000010) {
    if (last_channel_2 == 0) { last_channel_2 = 1; timer_2 = current_time; }
  } else if (last_channel_2 == 1) {
    last_channel_2 = 0;
    receiver_input[2] = current_time - timer_2;
  }
  if (PINB & B00000100) {
    if (last_channel_3 == 0) { last_channel_3 = 1; timer_3 = current_time; }
  } else if (last_channel_3 == 1) {
    last_channel_3 = 0;
    receiver_input[3] = current_time - timer_3;
    if (receiver_input[3] >= 900 && receiver_input[3] <= 2150) {
      rc_wd_cycles = 0;
    }
  }
  if (PINB & B00001000) {
    if (last_channel_4 == 0) { last_channel_4 = 1; timer_4 = current_time; }
  } else if (last_channel_4 == 1) {
    last_channel_4 = 0;
    receiver_input[4] = current_time - timer_4;
  }
}

int convert_receiver_channel(byte function) {
  byte channel, reverse;
  int low, center, high, actual;
  int difference;

  channel = eeprom_data[function + 23] & 0b00000111;
  if (eeprom_data[function + 23] & 0b10000000) reverse = 1;
  else reverse = 0;

  // [MOD] Leitura atomica de int de 16 bits no AVR de 8 bits
  uint8_t oldSREG = SREG;
  cli();
  actual = receiver_input[channel];
  SREG = oldSREG;

  low = (eeprom_data[channel * 2 + 15] << 8) | eeprom_data[channel * 2 + 14];
  center = (eeprom_data[channel * 2 - 1] << 8) | eeprom_data[channel * 2 - 2];
  high = (eeprom_data[channel * 2 + 7] << 8) | eeprom_data[channel * 2 + 6];

  if (actual < center) {
    if (actual < low) actual = low;
    difference = ((long)(center - actual) * (long)500) / (center - low);
    if (reverse == 1) return 1500 + difference;
    else return 1500 - difference;
  } else if (actual > center) {
    if (actual > high) actual = high;
    difference = ((long)(actual - center) * (long)500) / (high - center);
    if (reverse == 1) return 1500 - difference;
    else return 1500 + difference;
  } else return 1500;
}

void gyro_signalen() {
  Wire.beginTransmission(gyro_address);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(gyro_address, 14);
  while (Wire.available() < 14);
  acc_axis[1] = Wire.read() << 8 | Wire.read();
  acc_axis[2] = Wire.read() << 8 | Wire.read();
  acc_axis[3] = Wire.read() << 8 | Wire.read();
  gyro_axis[1] = Wire.read() << 8 | Wire.read();
  gyro_axis[1] = Wire.read() << 8 | Wire.read();
  gyro_axis[2] = Wire.read() << 8 | Wire.read();
  gyro_axis[3] = Wire.read() << 8 | Wire.read();

  acc_x = acc_axis[eeprom_data[29] & 0b00000011];
  if (eeprom_data[29] & 0b10000000) acc_x *= -1;
  acc_y = acc_axis[eeprom_data[28] & 0b00000011];
  if (eeprom_data[28] & 0b10000000) acc_y *= -1;
  acc_z = acc_axis[eeprom_data[30] & 0b00000011];
  if (eeprom_data[30] & 0b10000000) acc_z *= -1;
}

void print_intro() {
  if (loop_counter == 0) Serial.println(F(""));
  if (loop_counter == 1) Serial.println(F("==================================================="));
  if (loop_counter == 2) Serial.println(F("Send 'r' to calibrate the ESC's"));
  if (loop_counter == 3) Serial.println(F("Send 'a' for accelerometer vibration test"));
  if (loop_counter == 4) Serial.println(F("Send '1' - '4' to test individual motors, '5' for all"));
  if (loop_counter == 5) Serial.println(F("==================================================="));
  loop_counter++;
}
