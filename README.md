# Control de llenado de tinaco 500 L (ATmega328P)

Mantiene el tinaco entre 20 % y 95 % encendiendo una bomba de 1 HP mediante relé y contactor.

## Hardware
- Arduino Uno/Nano (ATmega328P, 16 MHz)
- A0: transductor 0–5 psi (0.5–4.5 V) — en simulación, potenciómetro
- D2: paro de emergencia NC a GND (INT0) · D3: rearme NA a GND (INT1)
- D9: relé (vía 2N2222) · D11: LED de nivel PWM · D12: LED de falla
- LCD 16x2: RS D7, E D8, D4–D7 → D4, D5, D6, D10
- UART 9600 8N1

## Configuración (sección 1 de `tanque_500L.ino`)
| Constante | Valor | Uso |
|---|---|---|
| `MODO_SIMULACION` | 1 / 0 | 1 = potenciómetro, 0 = sensor real |
| `ADC_VACIO`, `ADC_LLENO` | 102 / 336 | Calibración de dos puntos |
| `NIVEL_ARRANQUE`, `NIVEL_PARO` | 20 / 95 | Histéresis en % |
| `BOMBA_MAX_SEG` | 1800 | Tiempo máximo de bombeo |

## Compilar y cargar
Arduino IDE 2.x → placa Arduino Uno/Nano → Verificar → Subir.
Con USBasp: `avrdude -c usbasp -p m328p -U flash:w:tanque_500L.hex`

## Reporte serie
`NIVEL=45%,ADC=460,BOMBA=1,T=12s,EST=LLENANDO`
