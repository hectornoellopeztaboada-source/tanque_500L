/*
 * ============================================================================
 *  tanque_500L.ino  —  Control automático de llenado de un tinaco de 500 L
 * ----------------------------------------------------------------------------
 *  MCU      : ATmega328P a 16 MHz (Arduino UNO / Nano)
 *  Sensor   : transductor de presión 0–5 psi, salida 0.5–4.5 V  -> A0 (ADC0)
 *  Actuador : relé 5 V (D9) que energiza un contactor de la bomba de 1 HP
 *  Interfaz : LCD 16x2 (4 bits), LED de nivel PWM (D11), LED de falla (D12),
 *             UART 9600 8N1 hacia la PC
 *  Seguridad: paro de emergencia NC en INT0 (D2), rearme NA en INT1 (D3)
 *  Lógica   : arranca la bomba con nivel <= 20 %, la para con nivel >= 95 %
 *  Versión  : 1.0.0
 * ============================================================================
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdlib.h>
#include <LiquidCrystal.h>

/* ============================================================================
 * 1. CONFIGURACIÓN
 *    Todo lo fijo es 'const': el compilador lo guarda como constante y no
 *    ocupa RAM (el ATmega328P solo tiene 2 KB).
 * ==========================================================================*/

// 1 = simulación (Tinkercad/SimulIDE con potenciómetro 0–5 V en A0)
// 0 = hardware real con el transductor de presión calibrado
#define MODO_SIMULACION 1

#if MODO_SIMULACION
static const uint16_t ADC_VACIO      = 0;     // potenciómetro al mínimo
static const uint16_t ADC_LLENO      = 1023;  // potenciómetro al máximo
static const uint16_t ADC_MIN_VALIDO = 0;     // sin detección de falla
static const uint16_t ADC_MAX_VALIDO = 1023;
#else
static const uint16_t ADC_VACIO      = 102;   // 0.50 V con el tinaco vacío
static const uint16_t ADC_LLENO      = 336;   // 1.64 V con el tinaco lleno (1.0 m)
static const uint16_t ADC_MIN_VALIDO = 60;    // < 0.30 V: sensor desconectado
static const uint16_t ADC_MAX_VALIDO = 950;   // > 4.64 V: sensor en corto
#endif

static const uint8_t  NIVEL_ARRANQUE    = 20;    // % para encender la bomba
static const uint8_t  NIVEL_PARO        = 95;    // % para apagar la bomba
static const uint16_t BOMBA_MAX_SEG     = 1800;  // 30 min: protección de marcha en seco
static const uint8_t  TICKS_POR_SEGUNDO = 100;   // Timer1 genera un tick cada 10 ms
static const uint8_t  N_PROMEDIO        = 16;    // muestras del filtro promedio móvil

// Pines (registros AVR) — equivalencia Arduino entre paréntesis
#define PIN_ESTOP      PD2   // (D2)  INT0, contacto NC a GND
#define PIN_REARME     PD3   // (D3)  INT1, contacto NA a GND
#define PIN_RELE       PB1   // (D9)  base del 2N2222 que mueve el relé
#define PIN_LED_NIVEL  PB3   // (D11) OC2A, salida PWM del Timer2
#define PIN_LED_FALLA  PB4   // (D12) LED rojo

/* ============================================================================
 * 2. TIPOS Y VARIABLES GLOBALES
 *    Solo son globales las banderas que comparten las ISR con el lazo
 *    principal (por eso 'volatile') y el objeto del LCD que pide la librería.
 * ==========================================================================*/

typedef enum {
  EST_ESPERA = 0,     // bomba apagada, vigilando el nivel
  EST_LLENANDO,       // bomba encendida
  EST_PARO,           // paro de emergencia activado
  EST_FALLA_SENSOR,   // lectura fuera de rango
  EST_FALLA_TIEMPO    // la bomba excedió el tiempo máximo (¿sin agua?)
} Estado;

static volatile uint8_t g_tick       = 0;  // lo pone en 1 la ISR del Timer1
static volatile uint8_t g_paro       = 0;  // lo pone en 1 la ISR de INT0
static volatile uint8_t g_rearme     = 0;  // lo pone en 1 la ISR de INT1

// LCD en modo 4 bits: RS, E, D4, D5, D6, D7
static LiquidCrystal lcd(7, 8, 4, 5, 6, 10);

// Textos fijos de cada estado (const: no se modifican)
static const char *const TEXTO_ESTADO[] = {
  "ESPERA", "LLENANDO", "PARO EMERG.", "FALLA SENSOR", "FALLA TIEMPO"
};

/* ============================================================================
 * 3. INICIALIZACIÓN DE PERIFÉRICOS
 * ==========================================================================*/

// Reloj: fija el preescalador del sistema en 1 -> 16 MHz del cristal
static void reloj_init(void) {
  uint8_t sreg = SREG;
  cli();
  CLKPR = (1 << CLKPCE);   // habilita el cambio (ventana de 4 ciclos)
  CLKPR = 0;               // divisor = 1
  SREG = sreg;
}

// GPIO: salidas para relé y LEDs; entradas con pull-up para los botones
static void gpio_init(void) {
  DDRB  |=  (1 << PIN_RELE) | (1 << PIN_LED_NIVEL) | (1 << PIN_LED_FALLA);
  PORTB &= ~((1 << PIN_RELE) | (1 << PIN_LED_NIVEL) | (1 << PIN_LED_FALLA));
  DDRD  &= ~((1 << PIN_ESTOP) | (1 << PIN_REARME));
  PORTD |=  (1 << PIN_ESTOP) | (1 << PIN_REARME);   // pull-up internos
}

// ADC: referencia AVcc (5 V), canal 0, reloj 16 MHz / 128 = 125 kHz
static void adc_init(void) {
  ADMUX  = (1 << REFS0);                                  // AVcc, ADC0
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  DIDR0  = (1 << ADC0D);                                  // apaga buffer digital de A0
}

// Timer1 en modo CTC: interrupción cada 10 ms (base de tiempo del control)
// f = 16 MHz / (64 * (2499 + 1)) = 100 Hz
static void timer1_init(void) {
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);     // CTC, prescaler 64
  OCR1A  = 2499;
  TIMSK1 = (1 << OCIE1A);
}

// Timer2 en Fast PWM, salida no invertida en OC2A (D11), ≈ 976 Hz
static void pwm_init(void) {
  TCCR2A = (1 << COM2A1) | (1 << WGM21) | (1 << WGM20);
  TCCR2B = (1 << CS22);                                   // prescaler 64
  OCR2A  = 0;
}

// Interrupciones externas:
//  INT0 (paro)  -> flanco de subida: el contacto NC se abre y el pin sube
//  INT1 (rearme)-> flanco de bajada: el pulsador NA cierra a GND
static void interrupciones_init(void) {
  EICRA = (1 << ISC01) | (1 << ISC00) | (1 << ISC11);
  EIFR  = (1 << INTF0) | (1 << INTF1);                    // limpia banderas viejas
  EIMSK = (1 << INT0) | (1 << INT1);
}

// UART0: 9600 baudios, 8 bits, sin paridad, 1 bit de paro
static void uart_init(void) {
  const uint16_t ubrr = (F_CPU / 16UL / 9600UL) - 1;      // = 103
  UBRR0H = (uint8_t)(ubrr >> 8);
  UBRR0L = (uint8_t)ubrr;
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

/* ============================================================================
 * 4. RUTINAS DE SERVICIO DE INTERRUPCIÓN (cortas: solo banderas)
 * ==========================================================================*/

ISR(TIMER1_COMPA_vect) {
  g_tick = 1;
}

ISR(INT0_vect) {
  PORTB &= ~(1 << PIN_RELE);   // seguridad: apaga la bomba en el mismo instante
  g_paro = 1;
}

ISR(INT1_vect) {
  g_rearme = 1;
}

/* ============================================================================
 * 5. FUNCIONES DE E/S
 * ==========================================================================*/

static void uart_enviarCaracter(char c) {
  while (!(UCSR0A & (1 << UDRE0))) { }   // espera a que el buffer esté libre
  UDR0 = c;
}

static void uart_enviarTexto(const char *s) {
  while (*s) uart_enviarCaracter(*s++);
}

static void uart_enviarNumero(uint16_t n) {
  char buf[6];
  utoa(n, buf, 10);
  uart_enviarTexto(buf);
}

// Lectura de una conversión del ADC por sondeo (~104 µs)
static uint16_t adc_leer(void) {
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
  return ADC;
}

// Filtro promedio móvil de N_PROMEDIO muestras.
// El búfer es 'static' local: persiste entre llamadas pero nadie más lo ve.
static uint16_t sensor_leerFiltrado(void) {
  static uint16_t muestras[N_PROMEDIO];
  static uint8_t  indice = 0;
  static uint16_t suma   = 0;
  static uint8_t  lleno  = 0;

  uint16_t nueva = adc_leer();
  suma -= muestras[indice];
  muestras[indice] = nueva;
  suma += nueva;
  indice = (indice + 1) % N_PROMEDIO;
  if (indice == 0) lleno = 1;

  return lleno ? (suma / N_PROMEDIO) : nueva;
}

// Calibración de dos puntos: cuentas del ADC -> porcentaje 0–100
static uint8_t sensor_aPorcentaje(uint16_t adc) {
  if (adc <= ADC_VACIO) return 0;
  if (adc >= ADC_LLENO) return 100;
  return (uint8_t)(((uint32_t)(adc - ADC_VACIO) * 100UL) / (ADC_LLENO - ADC_VACIO));
}

static uint8_t sensor_valido(uint16_t adc) {
  return (adc >= ADC_MIN_VALIDO) && (adc <= ADC_MAX_VALIDO);
}

static void bomba_set(uint8_t encender) {
  if (encender) PORTB |=  (1 << PIN_RELE);
  else          PORTB &= ~(1 << PIN_RELE);
}

static void ledFalla_set(uint8_t encender) {
  if (encender) PORTB |=  (1 << PIN_LED_FALLA);
  else          PORTB &= ~(1 << PIN_LED_FALLA);
}

// Brillo del LED verde proporcional al nivel (0–100 % -> 0–255)
static void ledNivel_set(uint8_t nivel) {
  OCR2A = (uint8_t)(((uint16_t)nivel * 255U) / 100U);
}

static uint8_t estop_activo(void) {
  return (PIND & (1 << PIN_ESTOP)) != 0;   // NC abierto (o cable cortado) = paro
}

/* ============================================================================
 * 6. ALGORITMO DE CONTROL (on-off con histéresis + máquina de estados)
 * ==========================================================================*/

static Estado control_actualizar(Estado e, uint8_t nivel, uint8_t sensorOk,
                                 uint16_t segBomba) {
  // El paro de emergencia tiene prioridad sobre cualquier estado
  if (g_paro || estop_activo()) {
    g_paro = 0;
    g_rearme = 0;              // un rearme con el paro presionado no cuenta
    return EST_PARO;
  }

  switch (e) {
    case EST_ESPERA:
      g_rearme = 0;            // en operación normal el rearme no hace nada
      if (!sensorOk)                 return EST_FALLA_SENSOR;
      if (nivel <= NIVEL_ARRANQUE)   return EST_LLENANDO;
      return EST_ESPERA;

    case EST_LLENANDO:
      g_rearme = 0;
      if (!sensorOk)                 return EST_FALLA_SENSOR;
      if (nivel >= NIVEL_PARO)       return EST_ESPERA;
      if (segBomba >= BOMBA_MAX_SEG) return EST_FALLA_TIEMPO;
      return EST_LLENANDO;

    case EST_PARO:
    case EST_FALLA_SENSOR:
    case EST_FALLA_TIEMPO:
    default:
      // Solo se sale con el botón de rearme y con el paro liberado
      if (g_rearme) {
        g_rearme = 0;
        return EST_ESPERA;
      }
      return e;
  }
}

/* ============================================================================
 * 7. PRESENTACIÓN (LCD y UART, una vez por segundo)
 * ==========================================================================*/

static void lcd_mostrar(uint8_t nivel, Estado e) {
  char buf[4];
  lcd.setCursor(0, 0);
  lcd.print("Nivel: ");
  utoa(nivel, buf, 10);
  lcd.print(buf);
  lcd.print("%   ");
  lcd.setCursor(13, 0);
  lcd.print(e == EST_LLENANDO ? " ON" : "OFF");
  lcd.setCursor(0, 1);
  lcd.print(TEXTO_ESTADO[e]);
  lcd.print("                ");   // borra restos del texto anterior
}

static void uart_reportar(uint8_t nivel, uint16_t adc, Estado e, uint16_t segBomba) {
  uart_enviarTexto("NIVEL=");  uart_enviarNumero(nivel);
  uart_enviarTexto("%,ADC=");  uart_enviarNumero(adc);
  uart_enviarTexto(",BOMBA="); uart_enviarNumero(e == EST_LLENANDO);
  uart_enviarTexto(",T=");     uart_enviarNumero(segBomba);
  uart_enviarTexto("s,EST=");  uart_enviarTexto(TEXTO_ESTADO[e]);
  uart_enviarTexto("\r\n");
}

/* ============================================================================
 * 8. PROGRAMA PRINCIPAL
 * ==========================================================================*/

void setup(void) {
  cli();                       // sin interrupciones mientras se configura
  reloj_init();
  gpio_init();
  adc_init();
  timer1_init();
  pwm_init();
  interrupciones_init();
  uart_init();
  sei();                       // habilita interrupciones globales

  lcd.begin(16, 2);
  lcd.print("Tanque 500 L");
  lcd.setCursor(0, 1);
  lcd.print("v1.0.0");
  uart_enviarTexto("Control tanque 500 L v1.0.0 listo\r\n");
}

void loop(void) {
  static Estado   estado   = EST_ESPERA;
  static uint8_t  ticks    = 0;
  static uint16_t segBomba = 0;
  static uint8_t  nivel    = 0;
  static uint16_t adc      = 0;

  if (!g_tick) return;         // trabaja solo cada 10 ms
  g_tick = 0;

  // 1) Lectura y acondicionamiento del sensor
  adc   = sensor_leerFiltrado();
  nivel = sensor_aPorcentaje(adc);

  // 2) Control
  estado = control_actualizar(estado, nivel, sensor_valido(adc), segBomba);

  // 3) Actualización de actuadores
  bomba_set(estado == EST_LLENANDO);
  ledNivel_set(nivel);
  if (estado == EST_PARO) {
    ledFalla_set(ticks < 50);              // parpadeo a 1 Hz
  } else {
    ledFalla_set(estado >= EST_FALLA_SENSOR);
  }

  // 4) Tareas de 1 segundo: tiempo de bomba, pantalla y reporte serie
  if (++ticks >= TICKS_POR_SEGUNDO) {
    ticks = 0;
    segBomba = (estado == EST_LLENANDO) ? segBomba + 1 : 0;
    lcd_mostrar(nivel, estado);
    uart_reportar(nivel, adc, estado, segBomba);
  }
}
