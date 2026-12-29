#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <avr/interrupt.h>

// RWIP - Arduino UNO, AS5600, BTS7960.
// MATLAB: RWIP_Simple.m, 115200 baudios.
// LGR: comportamiento original de la prueba de 42.72 s (sin anti-windup PWM).
// BODE (modo 2): PI + un adelanto, disenado por tanteo desde 5 grados.
// Arduino UNO: Timer2 genera interrupciones de 1 ms; control cada 10 ms.

const byte RPWM = 9, LPWM = 10, REN = 7, LEN = 8;
const byte AS5600 = 0x36;
const unsigned long TS = 10;       // 10 ms
const int SENTIDO_MOTOR = 1;       // Conservar el sentido de la prueba anterior
// Compensacion de zona muerta diferente para cada sentido del motor.
// Offset direccional acordado: +20 y -24, antes del limite PWM final.
// Ajustar en pasos pequenos (por ejemplo, de 5 en 5) con pruebas cortas.
const int PWM_EXTRA_POS = 20;      // Se suma cuando el PWM calculado es positivo
const int PWM_EXTRA_NEG = 24;      // Se suma en magnitud cuando es negativo
const float V_FUENTE = 12.0f;

// Se conservan los mismos coeficientes de LGR y del PI+adelanto del informe.
// El Bode nuevo proviene de C(w)=(-250)*(1+0.33*w)/w *
// (1+0.1674770862*w)/(1+0.003936156*w), Tustin Ts=0.01.
// E(k) en radianes y salida u(k) en voltios equivalentes.
const float K_LGR = -1700.0f, A_LGR = 0.94f,   B_LGR = 0.97f;
// C_BODE_NUEVO(z) = (B0*z^2+B1*z+B2)/(z^2+D1*z+D2)
// Coeficientes obtenidos numericamente del PI+adelanto mediante Tustin.
const float B0_NUEVO = -1616.4619331f;
const float B1_NUEVO =  3090.9508838f;
const float B2_NUEVO = -1477.2865742f;
const float D1_NUEVO = -0.8809505985f;
const float D2_NUEVO = -0.1190494015f;

const int PWM_LIM_LGR = 150;
const int PWM_LIM_BODE = 150;
const float ANG_LIM_LGR = 3.0f;
const float ANG_LIM_BODE = 3.0f;

int modo = 0;        // 0=ninguno,1=LGR,2=BODE PI+adelanto
int cero = -1, pwmActual = 0, pwmSolicitado = 60;
float angulo = 0, referencia = 0, uAnt = 0, uAnt2 = 0;
float eAnt1 = 0, eAnt2 = 0;
bool activo = false;
unsigned long tTele = 0, tPing = 0;
volatile uint16_t tics1ms = 0;
char comando[32];
byte n = 0;

// Guardamos SOLO el cero superior del AS5600, no la posicion instantanea.
// EEPROM conserva el valor al apagar/reiniciar el Arduino.
struct Calibracion {
  uint16_t firma;
  uint16_t posicionCero;
  uint16_t verificacion;
};

void guardarCero() {
  Calibracion dato;
  dato.firma = 0xA560;
  dato.posicionCero = (uint16_t)cero;
  dato.verificacion = (uint16_t)~dato.posicionCero;
  EEPROM.put(0, dato);  // Solo escribe bytes que cambiaron.
}

void cargarCero() {
  Calibracion dato;
  EEPROM.get(0, dato);
  if (dato.firma == 0xA560 && dato.posicionCero < 4096 &&
      dato.verificacion == (uint16_t)~dato.posicionCero) {
    cero = (int)dato.posicionCero;
  }
}

int leerAngulo() {
  Wire.beginTransmission(AS5600);
  Wire.write(0x0E);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(AS5600, (byte)2) != 2) return -1;
  return ((Wire.read() & 15) << 8) | Wire.read();
}

int limitePWM() {
  int tope = (modo == 1) ? PWM_LIM_LGR : PWM_LIM_BODE;
  return constrain(pwmSolicitado, 0, tope);
}

void motor(int pwm) {
  pwm = constrain(pwm, -limitePWM(), limitePWM());
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
  if (pwm == 0) {
    digitalWrite(REN, LOW);
    digitalWrite(LEN, LOW);
  } else {
    digitalWrite(REN, HIGH);
    digitalWrite(LEN, HIGH);
    if (pwm > 0) analogWrite(RPWM, pwm);
    else analogWrite(LPWM, -pwm);
  }
  pwmActual = pwm;
}

void detener() {
  activo = false;
  motor(0);
  uAnt = uAnt2 = eAnt1 = eAnt2 = 0;
}

void fallo(const __FlashStringHelper *msg) {
  detener();
  Serial.print(F("ERR,"));
  Serial.println(msg);
}

bool anguloInicioSeguro() {
  if (cero < 0) return false;
  int a = leerAngulo();
  if (a < 0) return false;
  int delta = a - cero;
  if (delta > 2047) delta -= 4096;
  if (delta < -2048) delta += 4096;
  angulo = delta * (360.0f/4096.0f);
  return fabs(angulo) <= 1.0f;
}

void ejecutar(char *s) {
  if (!strcmp(s, "HELLO")) Serial.println(F("READY"));
  else if (!strcmp(s, "PING")) {
    tPing = millis();
    Serial.println(F("PONG"));
  } else if (!strcmp(s, "STOP")) {
    detener();
    Serial.println(F("OK,STOP"));
  } else if (!strcmp(s, "MODE,LGR") && !activo) {
    detener(); modo = 1;
    Serial.println(F("OK,MODE,LGR"));
  } else if (!strcmp(s, "MODE,BODE") && !activo) {
    detener(); modo = 2;
    Serial.println(F("OK,MODE,BODE"));
  } else if (!strcmp(s, "ZERO") && !activo) {
    int a = leerAngulo();
    if (a < 0) fallo(F("AS5600"));
    else {
      cero = a; angulo = 0;
      guardarCero();
      Serial.println(F("OK,ZERO"));
    }
  } else if (!strncmp(s, "REF,", 4)) {
    char *fin;
    double r = strtod(s + 4, &fin);
    if (fin == s + 4 || *fin != '\0' || isnan(r) || isinf(r) || r < -1.0 || r > 1.0) {
      Serial.println(F("ERR,REF_FUERA_DE_RANGO"));
    } else {
      referencia = (float)r;
      Serial.print(F("OK,REF,"));
      Serial.println(referencia, 3);
    }
  } else if (!strncmp(s, "LIMIT,", 6)) {
    pwmSolicitado = constrain(atoi(s + 6), 0, 255);
    Serial.println(F("OK,LIMIT"));
  } else if (!strcmp(s, "START")) {
    if (modo == 0) fallo(F("ELEGIR_CONTROLADOR"));
    else if (cero < 0) fallo(F("CALIBRAR_CERO"));
    else if (!anguloInicioSeguro()) fallo(F("BRAZO_FUERA_VERTICAL"));
    else if (millis() - tPing > 900) fallo(F("SIN_COMUNICACION"));
    else {
      detener();
      activo = true;
      Serial.println(F("OK,START"));
    }
  } else Serial.println(F("ERR,COMANDO"));
}

void recibir() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) {
        comando[n] = '\0';
        ejecutar(comando);
        n = 0;
      }
    } else if (n < sizeof(comando) - 1) comando[n++] = c;
    else n = 0;
  }
}

void control() {
  int a = leerAngulo();
  if (a < 0) { fallo(F("AS5600")); return; }
  if (cero < 0) return;

  int delta = a - cero;
  if (delta > 2047) delta -= 4096;
  if (delta < -2048) delta += 4096;
  angulo = delta * (360.0f / 4096.0f);
  if (!activo) return;

  if (millis() - tPing > 900) { fallo(F("WATCHDOG")); return; }
  float limite = (modo == 1) ? ANG_LIM_LGR : ANG_LIM_BODE;
  if (fabs(angulo) > limite) { fallo(F("ANGULO_EXCESIVO")); return; }

  // Error en RADIANES, salida en voltios equivalentes.
  float e = (referencia - angulo) * (PI / 180.0f);
  float u = 0.0f;
  if (modo == 2) {
    // PI + adelanto: u[k] = -D1*u[k-1]-D2*u[k-2]
    //                         +B0*e[k]+B1*e[k-1]+B2*e[k-2].
    u = -D1_NUEVO*uAnt - D2_NUEVO*uAnt2 +
        B0_NUEVO*e + B1_NUEVO*eAnt1 + B2_NUEVO*eAnt2;
  } else {
    // LGR en forma directa discreta.
    float K = K_LGR;
    float A = A_LGR;
    float B = B_LGR;
    u = uAnt + K*(e-(A+B)*eAnt1+A*B*eAnt2);
  }

  // Ambos modos: misma saturacion interna a 12 V equivalentes.
  // El puente H sigue limitando el PWM segun el modo seleccionado.
  u = constrain(u, -V_FUENTE, V_FUENTE);
  uAnt2 = uAnt;
  uAnt = u;
  eAnt2 = eAnt1;
  eAnt1 = e;

  int pwm = (int)(u * 255.0f / V_FUENTE);
  if (pwm > 0) pwm += PWM_EXTRA_POS;
  else if (pwm < 0) pwm -= PWM_EXTRA_NEG;
  // Cuando pwm == 0, no sumar nada: motor apagado.
  motor(SENTIDO_MOTOR * pwm);
}

// Timer2 libre: Timer1 conserva el PWM de D9 y D10.
ISR(TIMER2_COMPA_vect) {
  if (tics1ms < 1000) tics1ms++;
}

void iniciarTimer2() {
  noInterrupts();
  TCCR2A = 0; TCCR2B = 0; TCNT2 = 0;
  OCR2A = 249;                      // 16 MHz / 64 / (249+1) = 1 kHz
  TCCR2A |= (1 << WGM21);           // Modo CTC
  TCCR2B |= (1 << CS22);            // Prescaler 64 en Timer2
  TIMSK2 |= (1 << OCIE2A);          // Habilita interrupcion
  interrupts();
}

void setup() {
  pinMode(RPWM, OUTPUT); pinMode(LPWM, OUTPUT);
  pinMode(REN, OUTPUT); pinMode(LEN, OUTPUT);
  detener();
  Wire.begin();
  cargarCero(); // Recuperar el cero guardado al encender.
  Serial.begin(115200);
  tTele = tPing = millis();
  iniciarTimer2();
  Serial.println(F("READY"));
  if (cero >= 0) Serial.println(F("OK,ZERO_EEPROM"));
  Serial.println(F("INFO,MODOS,LGR,BODE"));
}

void loop() {
  recibir();
  unsigned long ahora = millis();
  bool ticControl = false;
  noInterrupts();
  if (tics1ms >= TS) { tics1ms = 0; ticControl = true; }
  interrupts();
  if (ticControl) control();
  if (ahora - tTele >= 50) {
    tTele = ahora;
    // T,tiempo_ms,angulo_deg,referencia_deg,pwm,modo,activo
    Serial.print(F("T,")); Serial.print(ahora);
    Serial.print(','); Serial.print(angulo, 3);
    Serial.print(','); Serial.print(referencia, 3);
    Serial.print(','); Serial.print(pwmActual);
    Serial.print(','); Serial.print(modo);
    Serial.print(','); Serial.println(activo ? 1 : 0);
  }
}
