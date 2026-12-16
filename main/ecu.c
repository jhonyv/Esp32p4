#include "ecu.h"

#include <stddef.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "driver/uart.h"
#include "driver/gpio.h"

static const char *TAG = "ecu";

#define NVS_NS              "ecu"
#define NVS_KEY             "cfg"
#define REQ_TIMEOUT_MS      100     /* espera de cada respuesta */
#define LOST_AFTER          25      /* sin respuesta tantas veces seguidas = se perdio */
#define RETRY_MS            3000    /* entre intentos de conexion (contacto apagado, etc.) */
#define BARO_EVERY_US       (30 * 1000000LL)

/* Que PID se pide para cada valor. Si el primero no esta, se usa el alternativo. */
static const struct {
    sensor_id_t id;
    uint8_t pid;
    uint8_t alt;
} s_map[] = {
    { SENSOR_SPEED,      0x0D, 0 },
    { SENSOR_WATER_TEMP, 0x05, 0 },
    { SENSOR_BOOST,      0x0B, 0 },     /* MAP absoluto -> turbo */
    { SENSOR_TPS,        0x11, 0 },
    { SENSOR_IAT,        0x0F, 0 },
    { SENSOR_BATTERY,    0x42, 0 },
    { SENSOR_OIL_TEMP,   0x5C, 0 },
    { SENSOR_AFR,        0x24, 0x34 },  /* lambda de la sonda 1 (banda ancha) */
    { SENSOR_FUEL_PRESS, 0x23, 0x0A },  /* presion de riel / de nafta */
};
#define MAP_COUNT ((int)(sizeof(s_map) / sizeof(s_map[0])))
#define PID_RPM   0x0C
#define PID_BARO  0x33

typedef struct {
    uint32_t id;
    bool ext;
    uint8_t len;
    uint8_t data[8];
} rx_msg_t;

static ecu_config_t s_cfg;
static twai_node_handle_t s_node;
static QueueHandle_t s_rxq;
static volatile bool s_bus_off;
static volatile ecu_status_t s_status;
static bool s_supported[256];
static float s_last[SENSOR_COUNT];
static bool s_have[SENSOR_COUNT];
static float s_baro = 101.3f;

/* ------------------------------------------------------------------------- */
/* Configuracion                                                              */
/* ------------------------------------------------------------------------- */

void ecu_get_config(ecu_config_t *out)
{
    ecu_config_t c = { .mode = ECU_MODE_OFF, .tx_gpio = -1, .rx_gpio = -1, .ms_base = 0,
                       .ser_tx = -1, .ser_rx = -1, .ms1_cyl = 4 };
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        ecu_config_t saved;
        size_t size = sizeof(saved);
        if (nvs_get_blob(h, NVS_KEY, &saved, &size) == ESP_OK) {
            if (size == sizeof(saved)) {
                c = saved;
            } else if (size == 3 || size == offsetof(ecu_config_t, ser_tx)) {
                memcpy(&c, &saved, size);   /* versiones anteriores: sin lo del puerto serie */
            }
        }
        nvs_close(h);
    }
    if (c.mode > ECU_MODE_MS_SERIAL) {
        c.mode = ECU_MODE_OFF;
    }
    if (c.ser_tx < 0 && c.ser_rx < 0) {
        c.ser_tx = ECU_UART_TX_DEFAULT;
        c.ser_rx = ECU_UART_RX_DEFAULT;
    }
    if (c.ser_proto > MS_SER_MS2) {
        c.ser_proto = MS_SER_AUTO;
    }
    if (c.ms1_map > MS1_MAP_6400) {
        c.ms1_map = MS1_MAP_4250;
    }
    if (c.ms1_afr > MS1_AFR_AEM) {
        c.ms1_afr = MS1_AFR_NONE;
    }
    if (c.ms1_cyl < 1 || c.ms1_cyl > 12) {
        c.ms1_cyl = 4;
    }
    /* Sin elegir: el transceptor CAN de la pantalla */
    if (c.tx_gpio < 0 && c.rx_gpio < 0) {
        c.tx_gpio = ECU_CAN_TX_DEFAULT;
        c.rx_gpio = ECU_CAN_RX_DEFAULT;
    }
    *out = c;
}

esp_err_t ecu_save_config(const ecu_config_t *cfg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY, cfg, sizeof(*cfg));
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    return err;
}

/* ------------------------------------------------------------------------- */
/* Decodificacion (SAE J1979, modo 01)                                        */
/* ------------------------------------------------------------------------- */

bool ecu_decode_pid(uint8_t pid, const uint8_t *d, int len, float baro_kpa, sensor_id_t *id, float *value)
{
    if (len < 1) {
        return false;
    }
    float a = d[0], ab = len >= 2 ? d[0] * 256.0f + d[1] : 0;
    switch (pid) {
    case 0x0C: if (len < 2) return false; *id = SENSOR_RPM;        *value = ab / 4.0f; return true;
    case 0x0D:                             *id = SENSOR_SPEED;      *value = a; return true;
    case 0x05:                             *id = SENSOR_WATER_TEMP; *value = a - 40; return true;
    case 0x0F:                             *id = SENSOR_IAT;        *value = a - 40; return true;
    case 0x5C:                             *id = SENSOR_OIL_TEMP;   *value = a - 40; return true;
    case 0x11:                             *id = SENSOR_TPS;        *value = a * 100.0f / 255.0f; return true;
    case 0x0B:                             /* MAP absoluto en kPa -> turbo en psi */
        *id = SENSOR_BOOST;
        *value = (a - baro_kpa) * 0.145038f;
        return true;
    case 0x42: if (len < 2) return false; *id = SENSOR_BATTERY;    *value = ab / 1000.0f; return true;
    case 0x24: case 0x34:                  /* lambda = 2/65536 * (256A+B) */
        if (len < 2) return false;
        *id = SENSOR_AFR;
        *value = ab * 2.0f / 65536.0f * 14.7f;
        return true;
    case 0x23: if (len < 2) return false; /* presion de riel, 10 kPa por unidad -> bar */
        *id = SENSOR_FUEL_PRESS;
        *value = ab * 10.0f / 100.0f;
        return true;
    case 0x0A:                             /* presion de nafta, 3 kPa por unidad -> bar */
        *id = SENSOR_FUEL_PRESS;
        *value = a * 3.0f / 100.0f;
        return true;
    default:
        return false;
    }
}

/* ------------------------------------------------------------------------- */
/* CAN                                                                        */
/* ------------------------------------------------------------------------- */

static bool rx_done_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx)
{
    (void)edata;
    (void)user_ctx;
    uint8_t buf[8] = { 0 };
    twai_frame_t f = { .buffer = buf, .buffer_len = sizeof(buf) };
    if (twai_node_receive_from_isr(handle, &f) != ESP_OK) {
        return false;
    }
    rx_msg_t m = { .id = f.header.id, .ext = f.header.ide, .len = f.header.dlc > 8 ? 8 : f.header.dlc };
    memcpy(m.data, buf, sizeof(m.data));
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(s_rxq, &m, &woken);
    return woken == pdTRUE;
}

static bool state_cb(twai_node_handle_t handle, const twai_state_change_event_data_t *edata, void *user_ctx)
{
    (void)handle;
    (void)user_ctx;
    if (edata->new_sta == TWAI_ERROR_BUS_OFF) {
        s_bus_off = true;
    }
    return false;
}

static void node_close(void)
{
    if (s_node) {
        twai_node_disable(s_node);
        twai_node_delete(s_node);
        s_node = NULL;
    }
    xQueueReset(s_rxq);
}

static bool node_open(uint32_t bitrate, bool listen_only)
{
    node_close();
    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = s_cfg.tx_gpio,
            .rx = s_cfg.rx_gpio,
            .quanta_clk_out = -1,
            .bus_off_indicator = -1,
        },
        .bit_timing = { .bitrate = bitrate },
        .fail_retry_cnt = 3,
        .tx_queue_depth = 4,
        .flags = { .enable_listen_only = listen_only },
    };
    if (twai_new_node_onchip(&cfg, &s_node) != ESP_OK) {
        s_node = NULL;
        return false;
    }
    twai_event_callbacks_t cbs = { .on_rx_done = rx_done_cb, .on_state_change = state_cb };
    s_bus_off = false;
    if (twai_node_register_event_callbacks(s_node, &cbs, NULL) != ESP_OK || twai_node_enable(s_node) != ESP_OK) {
        twai_node_delete(s_node);
        s_node = NULL;
        return false;
    }
    return true;
}

static bool send_request(uint8_t pid)
{
    static uint8_t data[8];
    static twai_frame_t f;
    memset(data, 0, sizeof(data));
    data[0] = 0x02;     /* largo */
    data[1] = 0x01;     /* modo 01: datos actuales */
    data[2] = pid;
    memset(&f, 0, sizeof(f));
    f.header.id = s_status.ext_id ? 0x18DB33F1 : 0x7DF;   /* pedido a todas las ECU */
    f.header.ide = s_status.ext_id;
    f.header.dlc = 8;
    f.buffer = data;
    f.buffer_len = 8;
    if (twai_node_transmit(s_node, &f, 20) != ESP_OK) {
        return false;
    }
    return twai_node_transmit_wait_all_done(s_node, 30) == ESP_OK;
}

static bool is_obd_reply(const rx_msg_t *m, bool ext)
{
    if (ext) {
        return m->ext && (m->id & 0x1FFFFF00u) == 0x18DAF100u;
    }
    return !m->ext && m->id >= 0x7E8 && m->id <= 0x7EF;
}

/* Espera la respuesta a un PID. Devuelve el largo de los datos (A, B...) o -1. */
static int wait_reply(uint8_t pid, uint8_t *out, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + timeout_ms * 1000LL;
    rx_msg_t m;
    while (1) {
        int64_t left = deadline - esp_timer_get_time();
        if (left <= 0) {
            return -1;
        }
        TickType_t ticks = pdMS_TO_TICKS(left / 1000);
        if (xQueueReceive(s_rxq, &m, ticks ? ticks : 1) != pdTRUE) {
            continue;
        }
        if (!is_obd_reply(&m, s_status.ext_id)) {
            continue;
        }
        int len = m.data[0] & 0x0F;
        if ((m.data[0] >> 4) != 0 || len < 2 || len > 7 || m.data[1] != 0x41 || m.data[2] != pid) {
            continue;   /* no es una respuesta corta a este PID */
        }
        memcpy(out, &m.data[3], len - 2);
        return len - 2;
    }
}

/* Pide un mapa de PIDs soportados (0x00, 0x20, 0x40...) y junta lo que contesten
 * todas las ECU (motor, caja...). */
static bool query_bitmap(uint8_t base)
{
    if (!send_request(base)) {
        return false;
    }
    uint8_t d[5];
    bool any = false;
    int timeout = REQ_TIMEOUT_MS;
    int n;
    while ((n = wait_reply(base, d, timeout)) >= 0) {
        if (n < 4) {
            continue;
        }
        any = true;
        for (int i = 0; i < 32; i++) {
            if (d[i / 8] & (0x80 >> (i % 8))) {
                s_supported[base + 1 + i] = true;
            }
        }
        timeout = 30;   /* ya contesto una: un ratito mas por si contesta otra */
    }
    return any;
}

/* Hay trafico en el bus a esta velocidad? (escuchando sin transmitir) */
static bool bus_has_traffic(uint32_t bitrate)
{
    if (!node_open(bitrate, true)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    int frames = uxQueueMessagesWaiting(s_rxq);
    node_close();
    return frames >= 2;
}

/* Busca la velocidad del bus y el tipo de ID. true = la ECU contesto. */
static bool detect(void)
{
    static const uint32_t rates[] = { 500000, 250000 };
    uint32_t candidates[2];
    int count = 0;
    for (int i = 0; i < 2; i++) {
        if (bus_has_traffic(rates[i])) {
            candidates[count++] = rates[i];
            break;
        }
    }
    if (count == 0) {
        /* Bus callado (muchos autos no hablan por el conector hasta que se les pregunta) */
        candidates[0] = rates[0];
        candidates[1] = rates[1];
        count = 2;
    }
    for (int i = 0; i < count; i++) {
        if (!node_open(candidates[i], false)) {
            s_status.state = ECU_STATE_ERROR;
            return false;
        }
        for (int ext = 0; ext < 2; ext++) {
            s_status.ext_id = ext;
            memset(s_supported, 0, sizeof(s_supported));
            if (query_bitmap(0x00)) {
                s_status.bitrate = candidates[i];
                ESP_LOGI(TAG, "ECU encontrada: %lu kbit/s, IDs de %d bits",
                         (unsigned long)(candidates[i] / 1000), ext ? 29 : 11);
                return true;
            }
        }
        node_close();
    }
    return false;
}

static void read_supported(void)
{
    for (int base = 0x20; base <= 0xA0; base += 0x20) {
        if (!s_supported[base] || !query_bitmap(base)) {
            break;
        }
    }
    int n = 0;
    for (int i = 1; i < 256; i++) {
        if (s_supported[i] && i % 0x20 != 0) {
            n++;
        }
    }
    s_status.pid_count = n;
}

static uint8_t pid_for(int map_idx)
{
    if (s_supported[s_map[map_idx].pid]) {
        return s_map[map_idx].pid;
    }
    if (s_map[map_idx].alt && s_supported[s_map[map_idx].alt]) {
        return s_map[map_idx].alt;
    }
    return 0;
}

bool ecu_supports(sensor_id_t id)
{
    if (s_status.state != ECU_STATE_CONNECTED) {
        return false;
    }
    if (s_cfg.mode == ECU_MODE_MEGASQUIRT || s_cfg.mode == ECU_MODE_MS_SERIAL) {
        return id < SENSOR_COUNT && s_have[id];
    }
    if (id == SENSOR_RPM) {
        return s_supported[PID_RPM];
    }
    for (int i = 0; i < MAP_COUNT; i++) {
        if (s_map[i].id == id) {
            return pid_for(i) != 0;
        }
    }
    return false;
}

static void store_value(sensor_id_t id, float v)
{
    s_last[id] = v;
    s_have[id] = true;
    sensors_set_ecu(id, v);
}

static bool request(uint8_t pid)
{
    uint8_t d[5];
    if (!send_request(pid)) {
        return false;
    }
    int n = wait_reply(pid, d, REQ_TIMEOUT_MS);
    if (n < 0) {
        return false;
    }
    if (pid == PID_BARO) {
        s_baro = d[0];
        return true;
    }
    sensor_id_t id;
    float v;
    if (ecu_decode_pid(pid, d, n, s_baro, &id, &v)) {
        store_value(id, v);
    }
    return true;
}

/* Pide los datos en ronda hasta que la ECU deje de contestar */
static void poll(void)
{
    uint8_t others[MAP_COUNT];
    int n = 0;
    for (int i = 0; i < MAP_COUNT; i++) {
        uint8_t pid = pid_for(i);
        if (pid) {
            others[n++] = pid;
        }
    }
    bool rpm = s_supported[PID_RPM];
    int next = 0, misses = 0, answers = 0;
    int64_t window = esp_timer_get_time(), last_baro = 0;
    bool slot_rpm = true;
    while (misses < LOST_AFTER && !s_bus_off) {
        uint8_t pid;
        int64_t now = esp_timer_get_time();
        if (s_supported[PID_BARO] && (last_baro == 0 || now - last_baro > BARO_EVERY_US)) {
            pid = PID_BARO;
            last_baro = now;
        } else if ((rpm && slot_rpm) || n == 0) {
            pid = PID_RPM;          /* las RPM en uno de cada dos pedidos */
        } else {
            pid = others[next];
            next = (next + 1) % n;
        }
        slot_rpm = !slot_rpm;
        if (request(pid)) {
            misses = 0;
            answers++;
        } else {
            misses++;
        }
        if (now - window >= 1000000) {
            s_status.responses_per_s = answers;
            answers = 0;
            window = now;
        }
    }
    ESP_LOGW(TAG, "La ECU dejo de contestar");
}


/* ------------------------------------------------------------------------- */
/* MegaSquirt: "CAN realtime data broadcasting" (500 kbit/s, IDs de 11 bits)  */
/* Cada grupo de 8 bytes sale en base + grupo. Todo big-endian.               */
/* ------------------------------------------------------------------------- */

#define MS_BITRATE        500000
#define MS_LOST_US        1000000   /* un segundo sin datos = desconectada */

static float ms_s16(const uint8_t *d, int off, float div)
{
    return (int16_t)((d[off] << 8) | d[off + 1]) / div;
}

static float ms_u16(const uint8_t *d, int off, float div)
{
    return (uint16_t)((d[off] << 8) | d[off + 1]) / div;
}

static float f_to_c(float f)
{
    return (f - 32.0f) * 5.0f / 9.0f;
}

static bool s_ms_afr_new;   /* llego el grupo 31 (AFR nuevo): se ignora el viejo del grupo 3 */

void ecu_decode_megasquirt(int group, const uint8_t *d, void (*out)(sensor_id_t id, float value))
{
    switch (group) {
    case 0:     /* seconds, pw1, pw2, rpm */
        out(SENSOR_RPM, ms_u16(d, 6, 1));
        break;
    case 2: {   /* baro, map (kPa x10), mat, clt (F x10) */
        float baro = ms_s16(d, 0, 10), map = ms_s16(d, 2, 10);
        if (baro < 50 || baro > 120) {
            baro = 101.3f;
        }
        out(SENSOR_BOOST, (map - baro) * 0.145038f);
        out(SENSOR_IAT, f_to_c(ms_s16(d, 4, 10)));
        out(SENSOR_WATER_TEMP, f_to_c(ms_s16(d, 6, 10)));
        break;
    }
    case 3:     /* tps (% x10), batt (V x10), afr1_old (x10, MS2) */
        out(SENSOR_TPS, ms_s16(d, 0, 10));
        out(SENSOR_BATTERY, ms_s16(d, 2, 10));
        if (!s_ms_afr_new) {
            float afr = ms_s16(d, 4, 10);
            if (afr > 5) {
                out(SENSOR_AFR, afr);
            }
        }
        break;
    case 22:    /* egt1 (F x10) */
        out(SENSOR_EGT, f_to_c(ms_s16(d, 0, 10)));
        break;
    case 31:    /* AFR1 (x10, un byte) */
        s_ms_afr_new = true;
        out(SENSOR_AFR, d[0] / 10.0f);
        break;
    case 42:    /* VSS1 (m/s x10) -> km/h */
        out(SENSOR_SPEED, ms_u16(d, 0, 10) * 3.6f);
        break;
    case 53:    /* fuel_press1 (kPa x10) -> bar */
        out(SENSOR_FUEL_PRESS, ms_s16(d, 0, 10) / 100.0f);
        break;
    default:
        break;
    }
}

/* "Dash broadcasting" simplificado (MS2/Extra 3.4+, MS3): 5 mensajes fijos desde la base
 * (1512 de fabrica), 4 valores de 16 bits por mensaje salvo el AFR (un byte).
 * Revisar en Configuracion > ECU que los valores coincidan con TunerStudio. */
void ecu_decode_megasquirt_dash(int msg, const uint8_t *d, void (*out)(sensor_id_t id, float value))
{
    switch (msg) {
    case 0:     /* MAP (kPa x10), RPM, CLT (F x10), TPS (% x10) */
        out(SENSOR_BOOST, (ms_s16(d, 0, 10) - 101.3f) * 0.145038f);
        out(SENSOR_RPM, ms_u16(d, 2, 1));
        out(SENSOR_WATER_TEMP, f_to_c(ms_s16(d, 4, 10)));
        out(SENSOR_TPS, ms_s16(d, 6, 10));
        break;
    case 1:     /* PW1, PW2, MAT (F x10), avance */
        out(SENSOR_IAT, f_to_c(ms_s16(d, 4, 10)));
        break;
    case 2:     /* AFR objetivo (x10, byte), AFR (x10, byte), ... */
        if (d[1] > 50) {
            out(SENSOR_AFR, d[1] / 10.0f);
        }
        break;
    case 3:     /* bateria (V x10), sensores genericos 1 y 2, retardo por detonacion */
        out(SENSOR_BATTERY, ms_s16(d, 0, 10));
        break;
    case 4:     /* VSS1 (m/s x10) -> km/h */
        out(SENSOR_SPEED, ms_u16(d, 0, 10) * 3.6f);
        break;
    default:
        break;
    }
}

/* Busca el ID base: el grupo 2 empieza con la presion atmosferica (~800-1100 = 80-110 kPa)
 * y el grupo 0 (base) tiene que aparecer tambien. */
static uint16_t ms_guess_base(const uint32_t *ids, const uint16_t *first2, int n)
{
    for (int i = 0; i < n; i++) {
        if (first2[i] < 800 || first2[i] > 1100 || ids[i] < 2) {
            continue;
        }
        uint32_t base = ids[i] - 2;
        for (int j = 0; j < n; j++) {
            if (ids[j] == base) {
                return (uint16_t)base;
            }
        }
    }
    return 0;
}

static void megasquirt_loop(void)
{
    /* Modo normal (no "solo escuchar"): asi la pantalla le da el ACK a los mensajes.
     * Si la MegaSquirt esta sola en el bus y nadie confirma, repite y marca error. */
    if (!node_open(MS_BITRATE, false)) {
        s_status.state = ECU_STATE_ERROR;
        return;
    }
    s_status.bitrate = MS_BITRATE;
    s_status.ext_id = false;
    s_ms_afr_new = false;
    uint16_t base = s_cfg.ms_base;
    uint8_t format = s_cfg.ms_format;
    if (base && format == MS_FORMAT_AUTO) {
        format = base == 1512 ? MS_FORMAT_DASH : MS_FORMAT_ADVANCED;
    }
    if (!base && format == MS_FORMAT_DASH) {
        base = 1512;
    }
    if (!base) {
        format = MS_FORMAT_AUTO;   /* sin base: se detectan los dos */
    }
    s_status.ms_base = base;
    s_status.ms_format = format;
    uint32_t seen_ids[24];
    uint16_t seen_first[24];
    int seen = 0, frames = 0;
    int64_t window = esp_timer_get_time(), last_rx = 0;
    rx_msg_t m;
    while (!s_bus_off) {
        int64_t now = esp_timer_get_time();
        if (xQueueReceive(s_rxq, &m, pdMS_TO_TICKS(100)) == pdTRUE && !m.ext && m.len == 8) {
            now = esp_timer_get_time();
            if (!base) {
                /* Junta IDs distintos para adivinar la base */
                bool known = false;
                for (int i = 0; i < seen; i++) {
                    if (seen_ids[i] == m.id) {
                        seen_first[i] = (m.data[0] << 8) | m.data[1];
                        known = true;
                    }
                }
                if (!known && seen < 24) {
                    seen_ids[seen] = m.id;
                    seen_first[seen++] = (m.data[0] << 8) | m.data[1];
                }
                /* Primero el avanzado (firma de la presion atmosferica en el grupo 2);
                 * si no, el dash simplificado si aparecen 1512, 1513 y 1514 */
                base = ms_guess_base(seen_ids, seen_first, seen);
                format = MS_FORMAT_ADVANCED;
                if (!base && seen >= 3) {
                    int dash = 0;
                    for (int i = 0; i < seen; i++) {
                        dash += seen_ids[i] >= 1512 && seen_ids[i] <= 1514;
                    }
                    if (dash == 3) {
                        base = 1512;
                        format = MS_FORMAT_DASH;
                    }
                }
                if (base) {
                    ESP_LOGI(TAG, "MegaSquirt: %s, ID base %u",
                             format == MS_FORMAT_DASH ? "dash simplificado" : "broadcast avanzado", base);
                    s_status.ms_base = base;
                    s_status.ms_format = format;
                }
            }
            if (base && format == MS_FORMAT_DASH && m.id >= base && m.id < base + 5u) {
                ecu_decode_megasquirt_dash(m.id - base, m.data, store_value);
                last_rx = now;
                frames++;
                s_status.state = ECU_STATE_CONNECTED;
            } else if (base && format == MS_FORMAT_ADVANCED && m.id >= base && m.id < base + 64u) {
                ecu_decode_megasquirt(m.id - base, m.data, store_value);
                last_rx = now;
                frames++;
                s_status.state = ECU_STATE_CONNECTED;
            }
        }
        if (s_status.state == ECU_STATE_CONNECTED && now - last_rx > MS_LOST_US) {
            ESP_LOGW(TAG, "La MegaSquirt dejo de transmitir");
            s_status.state = ECU_STATE_SEARCHING;
        }
        if (now - window >= 1000000) {
            s_status.responses_per_s = frames;
            frames = 0;
            window = now;
        }
    }
}

/* ------------------------------------------------------------------------- */
/* MegaSquirt por puerto serie (el de TunerStudio), con un MAX3232            */
/* ------------------------------------------------------------------------- */

#define MS_UART           UART_NUM_2
#define MS_SER_BUF        512
#define MS_SER_LOST       10        /* pedidos seguidos sin respuesta = se perdio */
#define MS_SER_PERIOD_MS  40        /* un pedido cada 40 ms como mucho (25 por segundo) */

uint32_t ecu_crc32(const uint8_t *d, int len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (int i = 0; i < len; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

/* Resistencia del sensor de temperatura de la MS1: 2490 ohm de polarizacion a 5 V */
static float ms1_temp_c(uint8_t adc)
{
    if (adc == 0 || adc >= 255) {
        return NAN;
    }
    float r = 2490.0f * adc / (255.0f - adc);
    /* Steinhart-Hart del sensor GM (el de fabrica de la MS): -40 C 100700, 30 C 2238,
     * 99 C 177 ohm */
    const float a = 1.50289e-3f, b = 2.25472e-4f, c = 1.23485e-7f;
    float l = logf(r);
    return 1.0f / (a + b * l + c * l * l * l) - 273.15f;
}

static float ms1_kpa(uint8_t adc, uint8_t sensor)
{
    switch (sensor) {
    case MS1_MAP_4115: return adc * 0.43573f + 10.556f;       /* (V/5 + 0.095) / 0.009 */
    case MS1_MAP_6300: return (adc + 1.53f) * 1.213675f;
    case MS1_MAP_6400: return (adc + 2.147f) * 1.6197783f;
    default:           return adc * 0.98039f + 10.0f;         /* MPX4250: (V/5 + 0.04) / 0.004 */
    }
}

/* MS1 B&G (22 bytes) y MS1/Extra (39 bytes):
 *  0 secl, 3 baroADC, 4 mapADC, 5 matADC, 6 cltADC, 7 tpsADC, 8 batADC, 9 egoADC,
 *  13 rpm100; MS1/Extra: 22-23 iTime (us entre chispas), 37 iTimeX (byte alto). */
void ecu_decode_ms1(const uint8_t *d, int len, const ecu_config_t *cfg, void (*out)(sensor_id_t id, float value))
{
    if (len < 22) {
        return;
    }
    float rpm = d[13] * 100.0f;
    if (len >= 39 && d[13] > 0) {
        uint32_t itime = ((uint32_t)d[37] << 16) | (d[22] << 8) | d[23];
        int cyl = cfg->ms1_cyl ? cfg->ms1_cyl : 4;
        if (itime > 0) {
            float fine = 120000000.0f / ((float)itime * cyl);
            if (fine > 20 && fabsf(fine - rpm) < 300) {   /* la fina si coincide con la gruesa */
                rpm = fine;
            }
        }
    }
    out(SENSOR_RPM, rpm);
    float baro = ms1_kpa(d[3], cfg->ms1_map);
    if (baro < 70 || baro > 110) {
        baro = 101.3f;
    }
    out(SENSOR_BOOST, (ms1_kpa(d[4], cfg->ms1_map) - baro) * 0.145038f);
    float t = ms1_temp_c(d[6]);
    if (!isnan(t)) {
        out(SENSOR_WATER_TEMP, t);
    }
    t = ms1_temp_c(d[5]);
    if (!isnan(t)) {
        out(SENSOR_IAT, t);
    }
    out(SENSOR_BATTERY, d[8] / 255.0f * 30.0f);
    /* El TPS no: la MS1 manda el ADC crudo y la calibracion queda en TunerStudio */
    if (cfg->ms1_afr == MS1_AFR_10_20) {
        out(SENSOR_AFR, 10.0f + d[9] * 0.039216f);
    } else if (cfg->ms1_afr == MS1_AFR_AEM) {
        out(SENSOR_AFR, d[9] <= 25 ? 8.43f : 7.3125f + d[9] * 0.0465686f);
    }
}

/* MS2 / MS3: outpc empieza igual que los grupos 0-3 del broadcast CAN
 * (seconds, pw1, pw2, rpm / adv... / baro, map, mat, clt / tps, batt, afr1) */
void ecu_decode_ms2_serial(const uint8_t *d, int len, void (*out)(sensor_id_t id, float value))
{
    for (int g = 0; g < 4 && (g + 1) * 8 <= len; g++) {
        if (g != 1) {
            ecu_decode_megasquirt(g, d + g * 8, out);
        }
    }
}

static bool uart_open(int baud)
{
    if (uart_is_driver_installed(MS_UART)) {
        uart_driver_delete(MS_UART);
    }
    const uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(MS_UART, 1024, 0, 0, NULL, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(MS_UART, &cfg) != ESP_OK ||
        uart_set_pin(MS_UART, s_cfg.ser_tx, s_cfg.ser_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(MS_UART);
        return false;
    }
    /* Sin el cable puesto la entrada queda al aire: pull-up para que no lea basura */
    gpio_set_pull_mode(s_cfg.ser_rx, GPIO_PULLUP_ONLY);
    s_status.bitrate = baud;
    return true;
}

/* Manda un comando y junta la respuesta hasta que la MS se calla.
 * want > 0: se sabe el largo exacto. Devuelve los bytes recibidos. */
static int ser_xfer(const uint8_t *cmd, int cmd_len, uint8_t *buf, int want)
{
    int baud = s_status.bitrate;
    int gap_ms = baud >= 57600 ? 8 : 25;
    uart_flush_input(MS_UART);
    uart_write_bytes(MS_UART, cmd, cmd_len);
    int max = want > 0 ? want : MS_SER_BUF;
    int n = uart_read_bytes(MS_UART, buf, 1, pdMS_TO_TICKS(baud >= 57600 ? 60 : 120));
    if (n <= 0) {
        return 0;
    }
    while (n < max) {
        int r = uart_read_bytes(MS_UART, buf + n, max - n, pdMS_TO_TICKS(gap_ms));
        if (r <= 0) {
            break;
        }
        n += r;
    }
    return n;
}

/* Protocolo nuevo (MS2/Extra 3.x, MS3): [largo 2][datos][CRC32 4], respuesta igual con
 * un byte de estado adelante. Devuelve los datos sin el estado, o -1. */
static int ser_framed(const uint8_t *payload, int plen, uint8_t *buf, uint8_t *data_out)
{
    uint8_t pkt[16];
    pkt[0] = plen >> 8;
    pkt[1] = plen & 0xFF;
    memcpy(pkt + 2, payload, plen);
    uint32_t crc = ecu_crc32(payload, plen);
    pkt[2 + plen] = crc >> 24;
    pkt[3 + plen] = crc >> 16;
    pkt[4 + plen] = crc >> 8;
    pkt[5 + plen] = crc;
    int n = ser_xfer(pkt, plen + 6, buf, 0);
    if (n < 7) {
        return -1;
    }
    int size = (buf[0] << 8) | buf[1];
    if (size < 1 || size + 6 > n) {
        return -1;
    }
    uint32_t got = ((uint32_t)buf[2 + size] << 24) | (buf[3 + size] << 16) | (buf[4 + size] << 8) | buf[5 + size];
    if (got != ecu_crc32(buf + 2, size)) {
        return -1;
    }
    if (buf[2] != 0x00 && buf[2] != 0x01) {   /* 0 = ok, 1 = datos en tiempo real ok */
        return -1;
    }
    memmove(data_out, buf + 3, size - 1);
    return size - 1;
}

/* Un pedido de datos con la forma que ya se sabe que contesta. Devuelve el largo o -1 */
static int ser_poll(uint8_t kind, uint8_t *buf)
{
    static uint8_t raw[MS_SER_BUF];
    int n;
    switch (kind) {
    case MS_FOUND_MS1:
        n = ser_xfer((const uint8_t *)"A", 1, buf, 22);
        return n == 22 ? n : -1;
    case MS_FOUND_MS1_EXTRA:
        n = ser_xfer((const uint8_t *)"R", 1, buf, 39);
        return n == 39 ? n : -1;
    case MS_FOUND_MS2:
        n = ser_xfer((const uint8_t *)"A", 1, buf, 0);
        if (n < 32) {
            /* MS2 B&G viejas: "a", CAN id 0, tabla 6 */
            n = ser_xfer((const uint8_t *)"a\x00\x06", 3, buf, 0);
        }
        return n >= 32 ? n : -1;
    case MS_FOUND_MS2_FRAMED: {
        /* "A" (todo outpc) o, si no, "r": CAN id 0, tabla 7 (outpc), desde 0, 32 bytes */
        static const uint8_t read_r[] = { 'r', 0x00, 0x07, 0x00, 0x00, 0x00, 0x20 };
        static bool use_r;
        n = use_r ? -1 : ser_framed((const uint8_t *)"A", 1, raw, buf);
        if (n < 32) {
            n = ser_framed(read_r, sizeof(read_r), raw, buf);
            use_r = n >= 32;
        }
        return n >= 32 ? n : -1;
    }
    default:
        return -1;
    }
}

static bool ms2_plausible(const uint8_t *d)
{
    int rpm = (d[6] << 8) | d[7];
    int baro = (int16_t)((d[16] << 8) | d[17]);
    return rpm < 20000 && baro > 500 && baro < 1200;
}

/* Prueba velocidades y comandos hasta que la MS contesta */
static uint8_t ser_detect(uint8_t *buf)
{
    if (s_cfg.ser_proto != MS_SER_MS1 && uart_open(115200)) {
        static const uint8_t tries[] = { MS_FOUND_MS2, MS_FOUND_MS2_FRAMED };
        for (int i = 0; i < 2; i++) {
            int n = ser_poll(tries[i], buf);
            if (n >= 32 && ms2_plausible(buf)) {
                return tries[i];
            }
            vTaskDelay(pdMS_TO_TICKS(150));   /* que la MS descarte lo que haya quedado a medias */
        }
    }
    if (s_cfg.ser_proto != MS_SER_MS2 && uart_open(9600)) {
        if (ser_poll(MS_FOUND_MS1_EXTRA, buf) == 39) {
            return MS_FOUND_MS1_EXTRA;
        }
        vTaskDelay(pdMS_TO_TICKS(300));
        if (ser_poll(MS_FOUND_MS1, buf) == 22) {
            return MS_FOUND_MS1;
        }
    }
    return MS_FOUND_NONE;
}

static void ms_serial_loop(void)
{
    static uint8_t buf[MS_SER_BUF];
    s_status.ext_id = false;
    s_status.ms_serial = MS_FOUND_NONE;
    uint8_t kind = ser_detect(buf);
    if (kind == MS_FOUND_NONE) {
        return;
    }
    static const char *names[] = { "", "MS1 B&G", "MS1/Extra", "MS2 / MS3", "MS2/Extra / MS3 (protocolo nuevo)" };
    ESP_LOGI(TAG, "MegaSquirt por serie: %s a %lu baudios", names[kind], (unsigned long)s_status.bitrate);
    s_status.ms_serial = kind;
    s_status.state = ECU_STATE_CONNECTED;
    int misses = 0, answers = 0;
    int64_t window = esp_timer_get_time();
    while (misses < MS_SER_LOST) {
        int64_t t0 = esp_timer_get_time();
        int n = ser_poll(kind, buf);
        if (n > 0) {
            if (kind == MS_FOUND_MS1 || kind == MS_FOUND_MS1_EXTRA) {
                ecu_decode_ms1(buf, n, &s_cfg, store_value);
            } else {
                ecu_decode_ms2_serial(buf, n, store_value);
            }
            misses = 0;
            answers++;
        } else {
            misses++;
            vTaskDelay(pdMS_TO_TICKS(150));
        }
        int64_t now = esp_timer_get_time();
        if (now - window >= 1000000) {
            s_status.responses_per_s = answers;
            answers = 0;
            window = now;
        }
        int spent_ms = (int)((now - t0) / 1000);
        if (spent_ms < MS_SER_PERIOD_MS) {
            vTaskDelay(pdMS_TO_TICKS(MS_SER_PERIOD_MS - spent_ms));
        }
    }
    ESP_LOGW(TAG, "La MegaSquirt dejo de contestar por serie");
    s_status.ms_serial = MS_FOUND_NONE;
}

bool ecu_uart_pins_ok(int tx, int rx)
{
    if (tx == ECU_UART_TX_DEFAULT && rx == ECU_UART_RX_DEFAULT) {
        return true;           /* la ficha UART de la pantalla */
    }
    return tx >= 0 && rx >= 0 && tx != rx && sensors_gpio_ok(tx, false) && sensors_gpio_ok(rx, false);
}

static void ecu_task(void *arg)
{
    (void)arg;
    if (s_cfg.mode == ECU_MODE_MS_SERIAL) {
        while (1) {
            s_status.state = ECU_STATE_SEARCHING;
            s_status.responses_per_s = 0;
            ms_serial_loop();           /* vuelve si no contesta o se perdio */
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    if (s_cfg.mode == ECU_MODE_MEGASQUIRT) {
        while (1) {
            s_status.state = ECU_STATE_SEARCHING;
            megasquirt_loop();          /* vuelve solo si el bus quedo apagado (bus-off) o hubo error */
            node_close();
            vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
        }
    }
    while (1) {
        s_status.state = ECU_STATE_SEARCHING;
        s_status.responses_per_s = 0;
        s_status.pid_count = 0;
        if (detect()) {
            read_supported();
            s_status.state = ECU_STATE_CONNECTED;
            ESP_LOGI(TAG, "La ECU informa %d datos", s_status.pid_count);
            poll();
        }
        if (s_status.state == ECU_STATE_ERROR) {
            ESP_LOGE(TAG, "No se pudo iniciar el CAN en GPIO%d/GPIO%d", s_cfg.tx_gpio, s_cfg.rx_gpio);
        }
        node_close();
        s_status.state = s_status.state == ECU_STATE_ERROR ? ECU_STATE_ERROR : ECU_STATE_SEARCHING;
        vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
    }
}

bool ecu_pins_ok(int tx, int rx)
{
    if (tx == ECU_CAN_TX_DEFAULT && rx == ECU_CAN_RX_DEFAULT) {
        return true;           /* el TJA1051 de la pantalla */
    }
    return tx >= 0 && rx >= 0 && tx != rx && sensors_gpio_ok(tx, false) && sensors_gpio_ok(rx, false);
}

void ecu_start(void)
{
    ecu_get_config(&s_cfg);
    s_status.state = ECU_STATE_OFF;
    if (s_cfg.mode == ECU_MODE_MS_SERIAL) {
        if (!ecu_uart_pins_ok(s_cfg.ser_tx, s_cfg.ser_rx)) {
            ESP_LOGE(TAG, "Faltan los pines TX/RX del puerto serie (o no sirven)");
            return;
        }
        s_status.state = ECU_STATE_SEARCHING;
        xTaskCreate(ecu_task, "ecu", 4096, NULL, 5, NULL);
        ESP_LOGI(TAG, "MegaSquirt por puerto serie en TX GPIO%d / RX GPIO%d (desde aca la consola "
                 "UART deja de salir por esos pines)", s_cfg.ser_tx, s_cfg.ser_rx);
        return;
    }
    if (s_cfg.mode != ECU_MODE_OBD_CAN && s_cfg.mode != ECU_MODE_MEGASQUIRT) {
        return;
    }
    if (!ecu_pins_ok(s_cfg.tx_gpio, s_cfg.rx_gpio)) {
        ESP_LOGE(TAG, "Faltan los pines TX/RX del CAN (o no sirven)");
        return;
    }
    s_rxq = xQueueCreate(32, sizeof(rx_msg_t));
    s_status.state = ECU_STATE_SEARCHING;
    xTaskCreate(ecu_task, "ecu", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "%s por CAN en TX GPIO%d / RX GPIO%d",
             s_cfg.mode == ECU_MODE_MEGASQUIRT ? "MegaSquirt" : "OBD-II", s_cfg.tx_gpio, s_cfg.rx_gpio);
}

void ecu_get_status(ecu_status_t *out)
{
    out->state = s_status.state;
    out->bitrate = s_status.bitrate;
    out->ext_id = s_status.ext_id;
    out->responses_per_s = s_status.responses_per_s;
    out->pid_count = s_status.pid_count;
    out->ms_base = s_status.ms_base;
    out->ms_format = s_status.ms_format;
    out->ms_serial = s_status.ms_serial;
}

bool ecu_get_value(sensor_id_t id, float *out)
{
    if (id >= SENSOR_COUNT || !s_have[id]) {
        return false;
    }
    *out = s_last[id];
    return true;
}
