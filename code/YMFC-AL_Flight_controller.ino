///////////////////////////////////////////////////////////////////////////////////////
// YMFC-AL_Flight_controller.ino - Refatorado para Sistemas Embarcados (ATmega328P)
// Todas as alteracoes estao marcadas com [MOD] e controladas por #define (com #else original).
///////////////////////////////////////////////////////////////////////////////////////

#include <Wire.h>
#include <EEPROM.h>

// ====================================================================================
// [MOD] CHAVES DE COMPILACAO CONDICIONAL (Sobrescreviveis via -D no compilador)
// ====================================================================================
#ifndef USE_QUATERNION_ATTITUDE
#define USE_QUATERNION_ATTITUDE 1   // 1 = Quaternio + Mahony | 0 = Euler original
#endif

#ifndef ENABLE_RC_FAILSAFE
#define ENABLE_RC_FAILSAFE      1   // 1 = Failsafe RC ativo | 0 = Comportamento original
#endif

#ifndef OPTIMIZE_DIVISIONS
#define OPTIMIZE_DIVISIONS      1   // 1 = Multiplica pelo inverso | 0 = Divisao float
#endif

#ifndef ENABLE_LOOP_PROFILER
#define ENABLE_LOOP_PROFILER    0   // 1 = Mede busy_max_us e imprime ao desarmar
#endif

#if USE_QUATERNION_ATTITUDE
#include "quat_ahrs.h"
QuatAHRS ahrs = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
#endif

#if ENABLE_RC_FAILSAFE
#include "rc_failsafe.h"
FailsafeContext fs_ctx = {FS_STATE_NORMAL, 0, 1000};
volatile uint16_t rc_cycles_since_pulse = 0;
#endif

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// PID gain and limit settings
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
float pid_p_gain_roll = 1.3;
float pid_i_gain_roll = 0.04;
float pid_d_gain_roll = 18.0;
int pid_max_roll = 400;

float pid_p_gain_pitch = pid_p_gain_roll;
float pid_i_gain_pitch = pid_i_gain_roll;
float pid_d_gain_pitch = pid_d_gain_roll;
int pid_max_pitch = pid_max_roll;

float pid_p_gain_yaw = 4.0;
float pid_i_gain_yaw = 0.02;
float pid_d_gain_yaw = 0.0;
int pid_max_yaw = 400;

boolean auto_level = true;

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Declaring global variables
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
byte last_channel_1, last_channel_2, last_channel_3, last_channel_4;
byte highByte, lowByte;
// [MOD] Variaveis compartilhadas com ISR marcadas como volatile (evita cache em registrador AVR)
volatile int receiver_input_channel_1, receiver_input_channel_2, receiver_input_channel_3, receiver_input_channel_4;
int counter_channel_1, counter_channel_2, counter_channel_3, counter_channel_4, loop_counter;
int esc_1, esc_2, esc_3, esc_4;
int throttle, battery_voltage;
int cal_int, start, gyro_address;
// [MOD] Buffer bruto da ISR marcado como volatile para leitura atomica (cli()/SREG)
volatile int receiver_input[5];
int temperature;
int acc_axis[4], gyro_axis[4];
float roll_level_adjust, pitch_level_adjust;

long acc_x, acc_y, acc_z, acc_total_vector;
unsigned long timer_channel_1, timer_channel_2, timer_channel_3, timer_channel_4, esc_timer, esc_loop_timer;
unsigned long timer_1, timer_2, timer_3, timer_4, current_time;
unsigned long loop_timer;
double gyro_pitch, gyro_roll, gyro_yaw;
double gyro_axis_cal[4];
float pid_error_temp;
float pid_i_mem_roll, pid_roll_setpoint, gyro_roll_input, pid_output_roll, pid_last_roll_d_error;
float pid_i_mem_pitch, pid_pitch_setpoint, gyro_pitch_input, pid_output_pitch, pid_last_pitch_d_error;
float pid_i_mem_yaw, pid_yaw_setpoint, gyro_yaw_input, pid_output_yaw, pid_last_yaw_d_error;
float angle_roll_acc, angle_pitch_acc, angle_pitch, angle_roll;
boolean gyro_angles_set;
byte eeprom_data[36];

#if ENABLE_LOOP_PROFILER
// [MOD] Rastreador de Worst-Case Execution Time (WCET) da parte ativa do ciclo
unsigned long busy_max_us = 0;
#endif

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Setup routine
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void setup() {
  for (start = 0; start <= 35; start++) eeprom_data[start] = EEPROM.read(start);
  start = 0;
  gyro_address = eeprom_data[32];

  Wire.begin();
  TWBR = 12; // Set the I2C clock speed to 400kHz.

  DDRD |= B11110000; // Configure digital port 4, 5, 6 and 7 as output.
  DDRB |= B00110000; // Configure digital port 12 and 13 as output.

  digitalWrite(12, HIGH);

  while (eeprom_data[33] != 'J' || eeprom_data[34] != 'M' || eeprom_data[35] != 'B') delay(10);

  set_gyro_registers();

  // [MOD] Verificacao bloqueante de identidade do MPU-6050 (WHO_AM_I = 0x68).
  // No original era um 'if' que nao bloqueava caso o sensor estivesse desconectado.
  Wire.beginTransmission(gyro_address);
  Wire.write(0x75);
  Wire.endTransmission();
  Wire.requestFrom(gyro_address, 1);
  while (Wire.available() < 1);
  if (Wire.read() != 0x68) {
    while (1) {
      digitalWrite(12, !digitalRead(12));
      delay(100);
    }
  }

  for (cal_int = 0; cal_int < 1250; cal_int++) {
    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delayMicroseconds(3000);
  }

  for (cal_int = 0; cal_int < 2000; cal_int++) {
    if (cal_int % 15 == 0) digitalWrite(12, !digitalRead(12));
    gyro_signalen();
    gyro_axis_cal[1] += gyro_axis[1];
    gyro_axis_cal[2] += gyro_axis[2];
    gyro_axis_cal[3] += gyro_axis[3];
    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delay(3);
  }
  gyro_axis_cal[1] /= 2000;
  gyro_axis_cal[2] /= 2000;
  gyro_axis_cal[3] /= 2000;

  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0);
  PCMSK0 |= (1 << PCINT1);
  PCMSK0 |= (1 << PCINT2);
  PCMSK0 |= (1 << PCINT3);

  while (receiver_input_channel_3 < 990 || receiver_input_channel_3 > 1020 || receiver_input_channel_4 < 1400) {
    receiver_input_channel_3 = convert_receiver_channel(3);
    receiver_input_channel_4 = convert_receiver_channel(4);
    start++;
    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delay(3);
    if (start == 125) {
      digitalWrite(12, !digitalRead(12));
      start = 0;
    }
  }
  start = 0;

  battery_voltage = (analogRead(0) + 65) * 1.2317;

#if ENABLE_LOOP_PROFILER
  // [MOD] Inicializa UART apenas quando o perfilador de bancada estiver habilitado
  Serial.begin(57600);
#endif

  loop_timer = micros();
  digitalWrite(12, LOW);
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Main program loop (250 Hz / 4000 us)
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void loop() {
#if ENABLE_LOOP_PROFILER
  // [MOD] Inicio da medicao de tempo ativo do ciclo
  unsigned long prof_start = micros();
#endif

  // 65.5 = 1 deg/sec (check the datasheet of the MPU-6050 for more information).
#if OPTIMIZE_DIVISIONS
  // [MOD] Substitui divisao float (~29 us no AVR) por multiplicacao pelo inverso (~10 us)
  gyro_roll_input  = (gyro_roll_input  * 0.7f) + ((gyro_roll  * 0.0152671756f) * 0.3f);
  gyro_pitch_input = (gyro_pitch_input * 0.7f) + ((gyro_pitch * 0.0152671756f) * 0.3f);
  gyro_yaw_input   = (gyro_yaw_input   * 0.7f) + ((gyro_yaw   * 0.0152671756f) * 0.3f);
#else
  gyro_roll_input  = (gyro_roll_input * 0.7) + ((gyro_roll / 65.5) * 0.3);
  gyro_pitch_input = (gyro_pitch_input * 0.7) + ((gyro_pitch / 65.5) * 0.3);
  gyro_yaw_input   = (gyro_yaw_input * 0.7) + ((gyro_yaw / 65.5) * 0.3);
#endif

  // ==================================================================================
  // [MOD] ESTIMACAO DE ATITUDE: QUATERNIO + MAHONY (MALHA FECHADA) VS EULER ORIGINAL
  // ==================================================================================
#if USE_QUATERNION_ATTITUDE
  if (!gyro_angles_set) {
    acc_total_vector = sqrt((acc_x * acc_x) + (acc_y * acc_y) + (acc_z * acc_z));
    if (abs(acc_y) < acc_total_vector) {
      angle_pitch_acc = asin((float)acc_y / acc_total_vector) * 57.296f;
    }
    if (abs(acc_x) < acc_total_vector) {
      angle_roll_acc = asin((float)acc_x / acc_total_vector) * -57.296f;
    }
    ahrs_init_from_angles(&ahrs, angle_roll_acc, angle_pitch_acc);
    gyro_angles_set = true;
  } else {
    ahrs_update(&ahrs, gyro_roll_input, gyro_pitch_input, gyro_yaw_input,
                (float)acc_x, (float)acc_y, (float)acc_z);
  }
  ahrs_get_level_angles(&ahrs, &angle_roll, &angle_pitch);

#else
  // Codigo original YMFC-AL preservado
  angle_pitch += gyro_pitch * 0.0000611;
  angle_roll  += gyro_roll  * 0.0000611;

  angle_pitch -= angle_roll  * sin(gyro_yaw * 0.000001066);
  angle_roll  += angle_pitch * sin(gyro_yaw * 0.000001066);

  acc_total_vector = sqrt((acc_x * acc_x) + (acc_y * acc_y) + (acc_z * acc_z));
  if (abs(acc_y) < acc_total_vector) {
    angle_pitch_acc = asin((float)acc_y / acc_total_vector) * 57.296;
  }
  if (abs(acc_x) < acc_total_vector) {
    angle_roll_acc = asin((float)acc_x / acc_total_vector) * -57.296;
  }

  angle_pitch_acc -= 0.0;
  angle_roll_acc  -= 0.0;

  if (gyro_angles_set) {
    angle_pitch = angle_pitch * 0.9996 + angle_pitch_acc * 0.0004;
    angle_roll  = angle_roll  * 0.9996 + angle_roll_acc  * 0.0004;
  } else {
    angle_pitch = angle_pitch_acc;
    angle_roll  = angle_roll_acc;
    gyro_angles_set = true;
  }
#endif

  // ==================================================================================
  // [MOD] FAILSAFE DE RADIO RC (RAMPA DE THROTTLE, DESARME E BLOQUEIO DE ARMAMENTO)
  // ==================================================================================
#if ENABLE_RC_FAILSAFE
  uint8_t oldSREG_fs = SREG;
  cli();
  if (rc_cycles_since_pulse < 65535) rc_cycles_since_pulse++;
  uint16_t cycles_no_rx = rc_cycles_since_pulse;
  SREG = oldSREG_fs;

  int ch1_tmp = receiver_input_channel_1;
  int ch2_tmp = receiver_input_channel_2;
  int ch3_tmp = receiver_input_channel_3;
  int ch4_tmp = receiver_input_channel_4;

  fs_step(&fs_ctx, cycles_no_rx, &ch1_tmp, &ch2_tmp, &ch3_tmp, &ch4_tmp, &start);

  receiver_input_channel_1 = ch1_tmp;
  receiver_input_channel_2 = ch2_tmp;
  receiver_input_channel_3 = ch3_tmp;
  receiver_input_channel_4 = ch4_tmp;

  if (fs_ctx.state != FS_STATE_NORMAL) {
    digitalWrite(12, HIGH);
  }
#endif

  // For starting the motors: throttle low and yaw left (step 1).
  if (receiver_input_channel_3 < 1050 && receiver_input_channel_4 < 1050) start = 1;
  // When yaw stick is back in the center position start the motors (step 2).
  if (start == 1 && receiver_input_channel_3 < 1050 && receiver_input_channel_4 > 1450) {
    start = 2;

#if USE_QUATERNION_ATTITUDE
    // [MOD] Realinha o quaternio com a gravidade estatica no momento do armamento
    acc_total_vector = sqrt((acc_x * acc_x) + (acc_y * acc_y) + (acc_z * acc_z));
    if (abs(acc_y) < acc_total_vector) {
      angle_pitch_acc = asin((float)acc_y / acc_total_vector) * 57.296f;
    }
    if (abs(acc_x) < acc_total_vector) {
      angle_roll_acc = asin((float)acc_x / acc_total_vector) * -57.296f;
    }
    ahrs_init_from_angles(&ahrs, angle_roll_acc, angle_pitch_acc);
#else
    angle_pitch = angle_pitch_acc;
    angle_roll = angle_roll_acc;
#endif
    gyro_angles_set = true;

    pid_i_mem_roll = 0;
    pid_last_roll_d_error = 0;
    pid_i_mem_pitch = 0;
    pid_last_pitch_d_error = 0;
    pid_i_mem_yaw = 0;
    pid_last_yaw_d_error = 0;
  }
  // Stopping the motors: throttle low and yaw right.
  if (start == 2 && receiver_input_channel_3 < 1050 && receiver_input_channel_4 > 1950) {
    start = 0;
#if ENABLE_LOOP_PROFILER
    // [MOD] Imprime o pior tempo de execucao ativa medido durante o voo/bancada
    Serial.print(F("busy_max_us = "));
    Serial.println(busy_max_us);
    busy_max_us = 0;
#endif
  }

  pitch_level_adjust = angle_pitch * 15;
  roll_level_adjust = angle_roll * 15;
  if (!auto_level) {
    pitch_level_adjust = 0;
    roll_level_adjust = 0;
  }

  // The PID set point in degrees per second is determined by the roll receiver input.
  pid_roll_setpoint = 0;
  if (receiver_input_channel_1 > 1508) pid_roll_setpoint = receiver_input_channel_1 - 1508;
  else if (receiver_input_channel_1 < 1492) pid_roll_setpoint = receiver_input_channel_1 - 1492;
  pid_roll_setpoint -= roll_level_adjust;
#if OPTIMIZE_DIVISIONS
  // [MOD] Multiplicacao pelo inverso de 3.0
  pid_roll_setpoint *= 0.33333333f;
#else
  pid_roll_setpoint /= 3.0;
#endif

  // The PID set point in degrees per second is determined by the pitch receiver input.
  pid_pitch_setpoint = 0;
  if (receiver_input_channel_2 > 1508) pid_pitch_setpoint = receiver_input_channel_2 - 1508;
  else if (receiver_input_channel_2 < 1492) pid_pitch_setpoint = receiver_input_channel_2 - 1492;
  pid_pitch_setpoint -= pitch_level_adjust;
#if OPTIMIZE_DIVISIONS
  // [MOD] Multiplicacao pelo inverso de 3.0
  pid_pitch_setpoint *= 0.33333333f;
#else
  pid_pitch_setpoint /= 3.0;
#endif

  // The PID set point in degrees per second is determined by the yaw receiver input.
  pid_yaw_setpoint = 0;
  if (receiver_input_channel_3 > 1050) {
    if (receiver_input_channel_4 > 1508) {
#if OPTIMIZE_DIVISIONS
      pid_yaw_setpoint = (receiver_input_channel_4 - 1508) * 0.33333333f;
#else
      pid_yaw_setpoint = (receiver_input_channel_4 - 1508) / 3.0;
#endif
    } else if (receiver_input_channel_4 < 1492) {
#if OPTIMIZE_DIVISIONS
      pid_yaw_setpoint = (receiver_input_channel_4 - 1492) * 0.33333333f;
#else
      pid_yaw_setpoint = (receiver_input_channel_4 - 1492) / 3.0;
#endif
    }
  }

  calculate_pid();

  // The battery voltage is needed for compensation.
  battery_voltage = battery_voltage * 0.92 + (analogRead(0) + 65) * 0.09853;
  if (battery_voltage < 1000 && battery_voltage > 600) digitalWrite(12, HIGH);

  throttle = receiver_input_channel_3;

  if (start == 2) {
    if (throttle > 1800) throttle = 1800;
    esc_1 = throttle - pid_output_pitch + pid_output_roll - pid_output_yaw;
    esc_2 = throttle + pid_output_pitch + pid_output_roll + pid_output_yaw;
    esc_3 = throttle + pid_output_pitch - pid_output_roll - pid_output_yaw;
    esc_4 = throttle - pid_output_pitch - pid_output_roll + pid_output_yaw;

    if (battery_voltage < 1240 && battery_voltage > 800) {
#if OPTIMIZE_DIVISIONS
      // [MOD] Substitui 4 divisoes float por 3500 por multiplicacao pelo inverso (1/3500)
      float batt_comp = (1240 - battery_voltage) * 0.0002857143f;
      esc_1 += esc_1 * batt_comp;
      esc_2 += esc_2 * batt_comp;
      esc_3 += esc_3 * batt_comp;
      esc_4 += esc_4 * batt_comp;
#else
      esc_1 += esc_1 * ((1240 - battery_voltage) / (float)3500);
      esc_2 += esc_2 * ((1240 - battery_voltage) / (float)3500);
      esc_3 += esc_3 * ((1240 - battery_voltage) / (float)3500);
      esc_4 += esc_4 * ((1240 - battery_voltage) / (float)3500);
#endif
    }

    if (esc_1 < 1100) esc_1 = 1100;
    if (esc_2 < 1100) esc_2 = 1100;
    if (esc_3 < 1100) esc_3 = 1100;
    if (esc_4 < 1100) esc_4 = 1100;

    if (esc_1 > 2000) esc_1 = 2000;
    if (esc_2 > 2000) esc_2 = 2000;
    if (esc_3 > 2000) esc_3 = 2000;
    if (esc_4 > 2000) esc_4 = 2000;
  } else {
    esc_1 = 1000;
    esc_2 = 1000;
    esc_3 = 1000;
    esc_4 = 1000;
  }

#if ENABLE_LOOP_PROFILER
  // [MOD] Registra o pico de tempo ocupado antes da espera de 4000 us
  unsigned long busy_now = micros() - prof_start;
  if (busy_now > busy_max_us) busy_max_us = busy_now;
#endif

  if (micros() - loop_timer > 4050) digitalWrite(12, HIGH);
  while (micros() - loop_timer < 4000);
  loop_timer = micros();

  PORTD |= B11110000;
  timer_channel_1 = esc_1 + loop_timer;
  timer_channel_2 = esc_2 + loop_timer;
  timer_channel_3 = esc_3 + loop_timer;
  timer_channel_4 = esc_4 + loop_timer;

  gyro_signalen();

  while (PORTD >= 16) {
    esc_loop_timer = micros();
    if (timer_channel_1 <= esc_loop_timer) PORTD &= B11101111;
    if (timer_channel_2 <= esc_loop_timer) PORTD &= B11011111;
    if (timer_channel_3 <= esc_loop_timer) PORTD &= B10111111;
    if (timer_channel_4 <= esc_loop_timer) PORTD &= B01111111;
  }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// This routine is called every time input 8, 9, 10 or 11 changed state.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
ISR(PCINT0_vect) {
  current_time = micros();
  // Channel 1=========================================
  if (PINB & B00000001) {
    if (last_channel_1 == 0) {
      last_channel_1 = 1;
      timer_1 = current_time;
    }
  } else if (last_channel_1 == 1) {
    last_channel_1 = 0;
    receiver_input[1] = current_time - timer_1;
  }
  // Channel 2=========================================
  if (PINB & B00000010) {
    if (last_channel_2 == 0) {
      last_channel_2 = 1;
      timer_2 = current_time;
    }
  } else if (last_channel_2 == 1) {
    last_channel_2 = 0;
    receiver_input[2] = current_time - timer_2;
  }
  // Channel 3=========================================
  if (PINB & B00000100) {
    if (last_channel_3 == 0) {
      last_channel_3 = 1;
      timer_3 = current_time;
    }
  } else if (last_channel_3 == 1) {
    last_channel_3 = 0;
    receiver_input[3] = current_time - timer_3;
#if ENABLE_RC_FAILSAFE
    // [MOD] Reseta watchdog de sinal RC quando pulso valido de throttle e recebido
    if (receiver_input[3] >= 900 && receiver_input[3] <= 2150) {
      rc_cycles_since_pulse = 0;
    }
#endif
  }
  // Channel 4=========================================
  if (PINB & B00001000) {
    if (last_channel_4 == 0) {
      last_channel_4 = 1;
      timer_4 = current_time;
    }
  } else if (last_channel_4 == 1) {
    last_channel_4 = 0;
    receiver_input[4] = current_time - timer_4;
  }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Subroutine for reading the gyro
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void gyro_signalen() {
  Wire.beginTransmission(gyro_address);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(gyro_address, 14);

  receiver_input_channel_1 = convert_receiver_channel(1);
  receiver_input_channel_2 = convert_receiver_channel(2);
  receiver_input_channel_3 = convert_receiver_channel(3);
  receiver_input_channel_4 = convert_receiver_channel(4);

  while (Wire.available() < 14);

  acc_axis[1] = Wire.read() << 8 | Wire.read();
  acc_axis[2] = Wire.read() << 8 | Wire.read();
  acc_axis[3] = Wire.read() << 8 | Wire.read();
  temperature = Wire.read() << 8 | Wire.read();
  gyro_axis[1] = Wire.read() << 8 | Wire.read();
  gyro_axis[2] = Wire.read() << 8 | Wire.read();
  gyro_axis[3] = Wire.read() << 8 | Wire.read();

  if (cal_int == 2000) {
    gyro_axis[1] -= gyro_axis_cal[1];
    gyro_axis[2] -= gyro_axis_cal[2];
    gyro_axis[3] -= gyro_axis_cal[3];
  }

  gyro_roll = gyro_axis[eeprom_data[28] & 0b00000011];
  if (eeprom_data[28] & 0b10000000) gyro_roll *= -1;
  gyro_pitch = gyro_axis[eeprom_data[29] & 0b00000011];
  if (eeprom_data[29] & 0b10000000) gyro_pitch *= -1;
  gyro_yaw = gyro_axis[eeprom_data[30] & 0b00000011];
  if (eeprom_data[30] & 0b10000000) gyro_yaw *= -1;

  acc_x = acc_axis[eeprom_data[29] & 0b00000011];
  if (eeprom_data[29] & 0b10000000) acc_x *= -1;
  acc_y = acc_axis[eeprom_data[28] & 0b00000011];
  if (eeprom_data[28] & 0b10000000) acc_y *= -1;
  acc_z = acc_axis[eeprom_data[30] & 0b00000011];
  if (eeprom_data[30] & 0b10000000) acc_z *= -1;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Subroutine for calculating pid outputs
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void calculate_pid() {
  // Roll calculations
  pid_error_temp = gyro_roll_input - pid_roll_setpoint;
  pid_i_mem_roll += pid_i_gain_roll * pid_error_temp;
  if (pid_i_mem_roll > pid_max_roll) pid_i_mem_roll = pid_max_roll;
  else if (pid_i_mem_roll < pid_max_roll * -1) pid_i_mem_roll = pid_max_roll * -1;

  pid_output_roll = pid_p_gain_roll * pid_error_temp + pid_i_mem_roll + pid_d_gain_roll * (pid_error_temp - pid_last_roll_d_error);
  if (pid_output_roll > pid_max_roll) pid_output_roll = pid_max_roll;
  else if (pid_output_roll < pid_max_roll * -1) pid_output_roll = pid_max_roll * -1;

  pid_last_roll_d_error = pid_error_temp;

  // Pitch calculations
  pid_error_temp = gyro_pitch_input - pid_pitch_setpoint;
  pid_i_mem_pitch += pid_i_gain_pitch * pid_error_temp;
  if (pid_i_mem_pitch > pid_max_pitch) pid_i_mem_pitch = pid_max_pitch;
  else if (pid_i_mem_pitch < pid_max_pitch * -1) pid_i_mem_pitch = pid_max_pitch * -1;

  pid_output_pitch = pid_p_gain_pitch * pid_error_temp + pid_i_mem_pitch + pid_d_gain_pitch * (pid_error_temp - pid_last_pitch_d_error);
  if (pid_output_pitch > pid_max_pitch) pid_output_pitch = pid_max_pitch;
  else if (pid_output_pitch < pid_max_pitch * -1) pid_output_pitch = pid_max_pitch * -1;

  pid_last_pitch_d_error = pid_error_temp;

  // Yaw calculations
  pid_error_temp = gyro_yaw_input - pid_yaw_setpoint;
  pid_i_mem_yaw += pid_i_gain_yaw * pid_error_temp;
  if (pid_i_mem_yaw > pid_max_yaw) pid_i_mem_yaw = pid_max_yaw;
  else if (pid_i_mem_yaw < pid_max_yaw * -1) pid_i_mem_yaw = pid_max_yaw * -1;

  pid_output_yaw = pid_p_gain_yaw * pid_error_temp + pid_i_mem_yaw + pid_d_gain_yaw * (pid_error_temp - pid_last_yaw_d_error);
  if (pid_output_yaw > pid_max_yaw) pid_output_yaw = pid_max_yaw;
  else if (pid_output_yaw < pid_max_yaw * -1) pid_output_yaw = pid_max_yaw * -1;

  pid_last_yaw_d_error = pid_error_temp;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// This part converts the actual receiver signals to a standardized 1000 - 1500 - 2000 microsecond value.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int convert_receiver_channel(byte function) {
  byte channel, reverse;
  int low, center, high, actual;
  int difference;

  channel = eeprom_data[function + 23] & 0b00000111;
  if (eeprom_data[function + 23] & 0b10000000) reverse = 1;
  else reverse = 0;

  // [MOD] Leitura atomica de int de 16 bits no AVR de 8 bits (previne torn reads entre low/high byte)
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

void set_gyro_registers() {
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
}
