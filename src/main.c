/*
   Proyecto: BLE
   Descripción:
 El programa recapitula las pqueñas practicas hechas con los dos botones; A y B con la función notifiable y
 también la función readable para la temperatura. Así pues también cuenta con el indicador de la temperatura 
 mostrado en la matriz de Leds.

   Integrantes:
   - Jaime Garza Chavez
   - Juan Adrián Méndez Espinosa
   - Ángel Alejandro Cano Vergara
*/

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/display/mb_display.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>

LOG_MODULE_REGISTER(ble_temp_buttons, LOG_LEVEL_INF);

/* ---------- Botones (GPIO) ---------- */
#define BUTTON_A_NODE DT_ALIAS(sw0)
static const struct gpio_dt_spec bA = GPIO_DT_SPEC_GET(BUTTON_A_NODE, gpios);
static struct gpio_callback button_cb;

#define BUTTON_B_NODE DT_ALIAS(sw1)
static const struct gpio_dt_spec bB = GPIO_DT_SPEC_GET(BUTTON_B_NODE, gpios);
static struct gpio_callback button_cb_b;

/* ---------- Sensor / Display ---------- */
const struct device *temp_dev;
struct sensor_value temperature;
static char temp_str[16] = "0.00C";

/* ---------- BLE / GATT / Advertising ---------- */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12)
};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_le_adv_param adv_params = {
    .options = BT_LE_ADV_OPT_CONN,
    .interval_min = BT_GAP_ADV_FAST_INT_MIN_2,
    .interval_max = BT_GAP_ADV_FAST_INT_MAX_2,
};

/* Contadores y flags */
static uint8_t value_a = 0;   /* contador Botón A */
static uint8_t value_b = 0;   /* contador Botón B */
static struct bt_conn *current_conn = NULL;
static bool notify_a_enabled = false;
static bool notify_b_enabled = false;
static bool notify_temp_enabled = false;

/* ---------- GATT: read handler para temperatura ---------- */
static ssize_t read_temp(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                         void *buf, uint16_t len, uint16_t offset)
{
    const char *value_ptr = attr->user_data;
    return bt_gatt_attr_read(conn, attr, buf, len, offset, value_ptr, strlen(value_ptr));
}

/* CCC callbacks: actualizan flags según la característica que cambió */
static void ccc_cfg_changed_a(const struct bt_gatt_attr *attr, uint16_t cfg)
{
    notify_a_enabled = (cfg == BT_GATT_CCC_NOTIFY);
    LOG_INF("Notificaciones A %s", notify_a_enabled ? "habilitadas" : "deshabilitadas");
}
static void ccc_cfg_changed_b(const struct bt_gatt_attr *attr, uint16_t cfg)
{
    notify_b_enabled = (cfg == BT_GATT_CCC_NOTIFY);
    LOG_INF("Notificaciones B %s", notify_b_enabled ? "habilitadas" : "deshabilitadas");
}
static void ccc_cfg_changed_temp(const struct bt_gatt_attr *attr, uint16_t cfg)
{
    notify_temp_enabled = (cfg == BT_GATT_CCC_NOTIFY);
    LOG_INF("Notificaciones TEMP %s", notify_temp_enabled ? "habilitadas" : "deshabilitadas");
}

/* ---------- Servicio GATT (misma familia UUID F0..., características F1, F2, F3) ---------- */
BT_GATT_SERVICE_DEFINE(button_temp_svc,
    BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_128(
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12)),

    /* Característica A (notify) - UUID termina con f1 */
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        0xf1,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, &value_a),
    BT_GATT_CCC(ccc_cfg_changed_a,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

    /* Característica B (notify) - UUID termina con f2 */
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        0xf2,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, &value_b),
    BT_GATT_CCC(ccc_cfg_changed_b,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

    /* Característica TEMP (read + notify) - UUID termina con f3 */
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        0xf3,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_READ,
        read_temp, NULL, &temp_str),
    BT_GATT_CCC(ccc_cfg_changed_temp,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE)
);

/* ---------- Conexión BLE callbacks ---------- */
static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        LOG_ERR("Error en conexión (err %u)", err);
    } else {
        current_conn = bt_conn_ref(conn);
        LOG_INF("Conectado");
    }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    LOG_INF("Desconectado, razón %u", reason);
    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }
    /* Reiniciar advertising */
    int ret = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (ret) {
        LOG_ERR("No se pudo reiniciar advertising (err %d)", ret);
    } else {
        LOG_INF("Advertising reiniciado (%s)", CONFIG_BT_DEVICE_NAME);
    }
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
};

/* ---------- ISRs de botones ---------- */
/* Botón A: notifica contador A. El atributo value A está en attrs[2] */
static void button_pressed(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins)
{
    value_a++;
    LOG_INF("Boton A presionado %d veces.", value_a);

    if (current_conn && notify_a_enabled) {
        int rc = bt_gatt_notify(current_conn, &button_temp_svc.attrs[2], &value_a, sizeof(value_a));
        if (rc) LOG_ERR("bt_gatt_notify A err %d", rc);
    } else {
        LOG_INF("No hay cliente que reciba (A) o notifs deshabilitadas");
    }
}

/* Botón B: notifica contador B. El atributo value B está en attrs[5] */
static void button_pressed_b(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins)
{
    value_b++;
    LOG_INF("Boton B presionado %d veces.", value_b);

    if (current_conn && notify_b_enabled) {
        int rc = bt_gatt_notify(current_conn, &button_temp_svc.attrs[5], &value_b, sizeof(value_b));
        if (rc) LOG_ERR("bt_gatt_notify B err %d", rc);
    } else {
        LOG_INF("No hay cliente que reciba (B) o notifs deshabilitadas");
    }
}

/* ---------- Helper para formatear temperatura (sin floats) ---------- */
static void format_temperature_str(const struct sensor_value *sv, char *out, size_t out_sz)
{
    bool negative = (sv->val1 < 0) || (sv->val2 < 0);
    int whole = sv->val1;
    int frac_micro = sv->val2;

    if (whole < 0) whole = -whole;
    if (frac_micro < 0) frac_micro = -frac_micro;

    int centi = frac_micro / 10000; /* 1e6 / 100 = 10000 */

    if (negative) {
        snprintf(out, out_sz, "-%d.%02dC", whole, centi);
    } else {
        snprintf(out, out_sz, "%d.%02dC", whole, centi);
    }
}

/* ---------- Main ---------- */
int main(void)
{
    int ret;
    struct mb_display *disp;

    LOG_INF("Inicio: botones + sensor + BLE");

    /* Display */
    disp = mb_display_get();
    if (!disp) {
        LOG_ERR("No se pudo obtener el display");
        return 0;
    }

    /* Sensor temperatura */
    temp_dev = DEVICE_DT_GET_ANY(nordic_nrf_temp);
    if (!device_is_ready(temp_dev)) {
        LOG_ERR("Sensor de temperatura no está listo");
        return 0;
    }

    /* GPIO: botón A */
    if (!device_is_ready(bA.port)) {
        LOG_ERR("GPIO boton A no listo");
        return 0;
    }
    ret = gpio_pin_configure_dt(&bA, GPIO_INPUT | GPIO_PULL_UP);
    if (ret < 0) {
        LOG_ERR("Fallo configurando boton A (err %d)", ret);
        return 0;
    }
    gpio_init_callback(&button_cb, button_pressed, BIT(bA.pin));
    gpio_add_callback(bA.port, &button_cb);
    gpio_pin_interrupt_configure_dt(&bA, GPIO_INT_EDGE_TO_ACTIVE);

    /* GPIO: botón B */
    if (!device_is_ready(bB.port)) {
        LOG_ERR("GPIO boton B no listo");
        return 0;
    }
    ret = gpio_pin_configure_dt(&bB, GPIO_INPUT | GPIO_PULL_UP);
    if (ret < 0) {
        LOG_ERR("Fallo configurando boton B (err %d)", ret);
        return 0;
    }
    gpio_init_callback(&button_cb_b, button_pressed_b, BIT(bB.pin));
    gpio_add_callback(bB.port, &button_cb_b);
    gpio_pin_interrupt_configure_dt(&bB, GPIO_INT_EDGE_TO_ACTIVE);

    /* Habilitar el BLE */
    ret = bt_enable(NULL);
    if (ret) {
        LOG_ERR("bt_enable falló (err %d)", ret);
        return 0;
    }
    LOG_INF("Bluetooth inicializado");

    /* Start advertising */
    ret = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (ret) {
        LOG_ERR("Advertising falló (err %d)", ret);
        return 0;
    }
    LOG_INF("Advertising activo. Busca: %s", CONFIG_BT_DEVICE_NAME);

    /* Bucle principal: leer sensor, actualizar display y notificar temp (si aplica) */
    while (1) {
        ret = sensor_sample_fetch(temp_dev);
        if (ret) {
            LOG_ERR("Error (%d) leyendo sensor", ret);
            k_sleep(K_SECONDS(1));
            continue;
        }

        ret = sensor_channel_get(temp_dev, SENSOR_CHAN_DIE_TEMP, &temperature);
        if (ret) {
            LOG_ERR("sensor_channel_get error (%d)", ret);
            k_sleep(K_SECONDS(1));
            continue;
        }

        /* Formatear y mostrar en matrix */
        char buf[16];
        format_temperature_str(&temperature, buf, sizeof(buf));
        mb_display_stop(disp);
        mb_display_print(disp, MB_DISPLAY_MODE_SCROLL, 1200, "%s", buf);

        /* Actualizar buffer GATT (temp_str) */
        strncpy(temp_str, buf, sizeof(temp_str) - 1);
        temp_str[sizeof(temp_str) - 1] = '\0';

        /* Notificar (si el cliente habilitó notifications) -> attribute value TEMP = attrs[8] */
        if (current_conn && notify_temp_enabled) {
            int rc = bt_gatt_notify(current_conn, &button_temp_svc.attrs[8], temp_str, strlen(temp_str));
            if (rc) LOG_ERR("bt_gatt_notify TEMP err %d", rc);
            else LOG_INF("Notificado TEMP: %s", temp_str);
        }

        k_sleep(K_SECONDS(5));
    }

    return 0;
}
