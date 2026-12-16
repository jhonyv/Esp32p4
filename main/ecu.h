#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "sensors.h"

/* Lectura de la ECU. Tres formas:
 *  - OBD-II (ISO 15765-4): autos de fabrica. Se le pregunta dato por dato.
 *  - MegaSquirt (MS2/Extra 3.4+, MS3 1.4+, MicroSquirt): la ECU transmite sola
 *    ("CAN realtime data broadcasting"), solo hay que escuchar.
 *  - MegaSquirt por puerto serie (el mismo que usa TunerStudio): para las MS1 y las
 *    MS2 sin transceptor CAN. Hace falta un adaptador RS232 a TTL (MAX3232) entre el
 *    DB9 de la MS y la ficha UART de la pantalla.
 *
 * Se usa el transceptor que ya trae la pantalla: CAN-H / CAN-L van a su ficha CAN
 * (en OBD: pines 6 y 14 del conector). Tambien se puede usar un transceptor externo
 * de 3,3 V (SN65HVD230) en dos pines libres.
 *
 * OBD-II: detecta sola la velocidad del bus (500 o 250 kbit/s) y si usa IDs de 11 o
 * 29 bits, pregunta que datos informa la ECU y despues los pide en ronda, con las RPM
 * en uno de cada dos pedidos para que la aguja se mueva fluida.
 * MegaSquirt: 500 kbit/s; el formato (dash simplificado o avanzado) y el ID base
 * se detectan solos.
 * Los valores van a los sensores que tienen fuente "ECU" (sensors_set_ecu). */

/* La pantalla (Waveshare ESP32-P4 7B) ya trae un transceptor CAN, un TJA1051, en
 * GPIO22 (TX) y GPIO21 (RX), con su ficha CANH / CANL. Asi lo usa Waveshare en sus
 * ejemplos (14_twai_transmit y el firmware de fabrica). */
#define ECU_CAN_TX_DEFAULT  22
#define ECU_CAN_RX_DEFAULT  21

/* Ficha "UART" de la pantalla (TXD / RXD). Se usa el UART2 del P4 por la matriz de
 * GPIO, asi los mensajes de la consola (UART0) no le llegan a la MegaSquirt.
 * SIN CONFIRMAR en el esquema: en las placas ESP32-P4 de Waveshare esa ficha es la
 * del UART0 (GPIO37 TX / GPIO38 RX). Si no anda, se pueden elegir otros pines. */
#define ECU_UART_TX_DEFAULT 37
#define ECU_UART_RX_DEFAULT 38

/* true si esos pines sirven para el puerto serie */
bool ecu_uart_pins_ok(int tx, int rx);

/* true si esos pines sirven para el CAN: los de la pantalla, o dos pines libres de
 * las fichas para un transceptor externo */
bool ecu_pins_ok(int tx, int rx);

typedef enum {
    ECU_MODE_OFF = 0,
    ECU_MODE_OBD_CAN,
    ECU_MODE_MEGASQUIRT,
    ECU_MODE_MS_SERIAL,     /* MegaSquirt por puerto serie (MS1, MS2 sin CAN) */
} ecu_mode_t;

/* Puerto serie: que MegaSquirt es */
typedef enum {
    MS_SER_AUTO = 0,
    MS_SER_MS1,          /* MS1 B&G o MS1/Extra (MSnS-extra): 9600 baudios */
    MS_SER_MS2,          /* MS2 B&G, MS2/Extra, MS3: 115200 baudios */
} ms_ser_proto_t;

/* MS1: sensor de MAP de la placa (la MS1 manda la lectura cruda del ADC) */
typedef enum {
    MS1_MAP_4250 = 0,    /* MPX4250 (2,5 bar), el de fabrica */
    MS1_MAP_4115,        /* MPX4115 (1 bar, atmosferico) */
    MS1_MAP_6300,        /* MPXH6300A (3 bar) */
    MS1_MAP_6400,        /* MPXH6400A (4 bar) */
} ms1_map_t;

/* MS1: que hay en la entrada de la sonda */
typedef enum {
    MS1_AFR_NONE = 0,    /* sonda de banda angosta: no se muestra AFR */
    MS1_AFR_10_20,       /* banda ancha 0-5 V = 10-20 AFR (Innovate LC-1/LC-2, 14Point7...) */
    MS1_AFR_AEM,         /* AEM UEGO (0-5 V = 8,4-19 AFR aprox.) */
} ms1_afr_t;

/* Los dos formatos que transmite la MegaSquirt (TunerStudio > CAN-bus/Testmodes) */
typedef enum {
    MS_FORMAT_AUTO = 0,
    MS_FORMAT_DASH,      /* "Dash broadcasting" simplificado: 5 mensajes, base 1512 */
    MS_FORMAT_ADVANCED,  /* "Realtime data broadcasting": grupos elegidos, base 1520 */
} ms_format_t;

typedef struct {
    uint8_t mode;       /* ecu_mode_t */
    int8_t tx_gpio;     /* -1 = sin elegir */
    int8_t rx_gpio;
    uint8_t ms_format;  /* MegaSquirt: ms_format_t */
    uint16_t ms_base;   /* MegaSquirt: ID base del broadcast, 0 = detectarlo solo */
    /* Desde aca, puerto serie (se agregaron despues: las configuraciones viejas no
     * los tienen y toman los valores de fabrica) */
    int8_t ser_tx;      /* -1 = la ficha UART de la pantalla */
    int8_t ser_rx;
    uint8_t ser_proto;  /* ms_ser_proto_t */
    uint8_t ms1_map;    /* ms1_map_t */
    uint8_t ms1_afr;    /* ms1_afr_t */
    uint8_t ms1_cyl;    /* cilindros (para las RPM finas de la MS1/Extra) */
} ecu_config_t;

typedef enum {
    ECU_STATE_OFF = 0,      /* desactivada o sin pines */
    ECU_STATE_SEARCHING,    /* buscando la velocidad del bus / esperando respuesta */
    ECU_STATE_CONNECTED,    /* la ECU contesta */
    ECU_STATE_ERROR,        /* no se pudo iniciar el CAN */
} ecu_state_t;

typedef struct {
    ecu_state_t state;
    uint32_t bitrate;       /* 500000 / 250000, 0 si no se sabe */
    bool ext_id;            /* true = IDs de 29 bits */
    uint16_t responses_per_s;
    uint8_t pid_count;      /* OBD: cuantos PIDs dice que soporta */
    uint16_t ms_base;       /* MegaSquirt: ID base en uso (0 = todavia no se sabe) */
    uint8_t ms_format;      /* MegaSquirt: formato detectado */
    uint8_t ms_serial;      /* puerto serie: ms_ser_found_t */
} ecu_status_t;

/* Puerto serie: lo que contesto */
typedef enum {
    MS_FOUND_NONE = 0,
    MS_FOUND_MS1,           /* MS1 B&G: 22 bytes */
    MS_FOUND_MS1_EXTRA,     /* MS1/Extra: 39 bytes (RPM finas) */
    MS_FOUND_MS2,           /* MS2 / MS3 (comando "A") */
    MS_FOUND_MS2_FRAMED,    /* MS2/Extra / MS3 con el protocolo nuevo (con CRC) */
} ms_ser_found_t;

void ecu_get_config(ecu_config_t *out);
esp_err_t ecu_save_config(const ecu_config_t *cfg);

/* Arranca con la configuracion guardada (no hace nada si esta apagada) */
void ecu_start(void);

void ecu_get_status(ecu_status_t *out);

/* true si la ECU conectada informa ese valor */
bool ecu_supports(sensor_id_t id);

/* Ultimo valor que mando la ECU para ese sensor (aunque el sensor no use la ECU).
 * false si nunca llego. */
bool ecu_get_value(sensor_id_t id, float *out);

/* Decodifica una respuesta de modo 01 (datos A, B... despues del PID).
 * Publica para poder probarla en la compu. baro_kpa: presion atmosferica. */
bool ecu_decode_pid(uint8_t pid, const uint8_t *d, int len, float baro_kpa, sensor_id_t *id, float *value);

/* Decodifica un grupo del broadcast de MegaSquirt (8 bytes, big-endian).
 * Llama a out(id, valor) por cada valor que sirve. Publica para probarla en la compu. */
void ecu_decode_megasquirt(int group, const uint8_t *d, void (*out)(sensor_id_t id, float value));
/* Decodifica los datos en tiempo real de una MS1 por serie (22 o 39 bytes).
 * Publica para probarla en la compu. */
void ecu_decode_ms1(const uint8_t *d, int len, const ecu_config_t *cfg, void (*out)(sensor_id_t id, float value));
/* Igual, para una MS2 / MS3 (los primeros 32 bytes de outpc, iguales a los grupos 0-3
 * del broadcast CAN) */
void ecu_decode_ms2_serial(const uint8_t *d, int len, void (*out)(sensor_id_t id, float value));
/* CRC32 (el de zlib) que usa el protocolo serie nuevo de la MegaSquirt */
uint32_t ecu_crc32(const uint8_t *d, int len);
/* Igual, para el "dash broadcasting" simplificado (msg = 0..4 desde la base) */
void ecu_decode_megasquirt_dash(int msg, const uint8_t *d, void (*out)(sensor_id_t id, float value));
