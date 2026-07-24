/*
 * SPDX-FileCopyrightText: 2021-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_err.h"

#include "nvs_flash.h"
#include "esp_bt.h"

#include "driver/i2c.h"

#if CONFIG_BT_NIMBLE_ENABLED
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#else
#include "esp_bt_defs.h"
#if CONFIG_BT_BLE_ENABLED
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"
#endif
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#if CONFIG_BT_SDP_COMMON_ENABLED
#include "esp_sdp_api.h"
#endif /* CONFIG_BT_SDP_COMMON_ENABLED */
#endif

#include "esp_hidd.h"
#include "esp_hid_gap.h"

#ifndef CONFIG_EXAMPLE_HID_DEVICE_ROLE
#define CONFIG_EXAMPLE_HID_DEVICE_ROLE 3   // 3 = mouse
#endif

static const char *TAG = "HID_DEV_DEMO";

/* -------------------------------------------------------------------------- */
/*                             IMU / I2C (LAB 4.1)                            */
/* -------------------------------------------------------------------------- */

#define I2C_MASTER_SCL_IO   8
#define I2C_MASTER_SDA_IO   10
#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_MASTER_FREQ_HZ  100000

// ICM-42670-P Registers
#define REG_DEVICE_CONFIG    0x11
#define REG_WHO_AM_I         0x75
#define REG_PWR_MGMT0        0x1F
#define REG_ACCEL_CONFIG0    0x21
#define REG_ACCEL_X1         0x0B
#define REG_ACCEL_X0         0x0C
#define REG_ACCEL_Y1         0x0D
#define REG_ACCEL_Y0         0x0E
#define REG_ACCEL_Z1         0x0F
#define REG_ACCEL_Z0         0x10
#define WHOAMI_EXPECT        0x67

// Tilt tuning for mouse control
#define IMU_DEADZONE_LSB      1500   // small tilts ignored (center)
#define IMU_BIT_TILT_LSB      4000   // A_BIT_LEFT / RIGHT threshold
#define IMU_LOT_TILT_LSB      9000   // A_LOT_LEFT / RIGHT threshold

#define MOUSE_UPDATE_MS       20     // how often we send a mouse report

static uint8_t imu_address = 0x68;

static esp_err_t i2c_master_init(void)
{
    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags = 0,
    };

    esp_err_t ret_val = i2c_param_config(I2C_MASTER_NUM, &i2c_conf);
    if (ret_val != ESP_OK) return ret_val;

    ret_val = i2c_driver_install(I2C_MASTER_NUM, i2c_conf.mode, 0, 0, 0);
    if (ret_val != ESP_OK) return ret_val;

    i2c_set_timeout(I2C_MASTER_NUM, 0xFFFFF);
    return ESP_OK;
}

static esp_err_t i2c_cmd_begin_retry(i2c_cmd_handle_t cmd_handle)
{
    const int max_attempts = 5;
    for (int attempt = 1; attempt <= max_attempts; ++attempt) {
        esp_err_t ret_val = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd_handle, pdMS_TO_TICKS(1000));
        if (ret_val == ESP_OK) return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return ESP_FAIL;
}

static esp_err_t i2c_write_u8(uint8_t device_addr, uint8_t reg_addr, uint8_t data_byte)
{
    i2c_cmd_handle_t cmd_handle = i2c_cmd_link_create();
    i2c_master_start(cmd_handle);
    i2c_master_write_byte(cmd_handle, (device_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd_handle, reg_addr, true);
    i2c_master_write_byte(cmd_handle, data_byte, true);
    i2c_master_stop(cmd_handle);

    esp_err_t ret_val = i2c_cmd_begin_retry(cmd_handle);
    i2c_cmd_link_delete(cmd_handle);
    return ret_val;
}

static esp_err_t i2c_read_u8(uint8_t device_addr, uint8_t reg_addr, uint8_t *data_out)
{
    i2c_cmd_handle_t cmd_handle = i2c_cmd_link_create();
    i2c_master_start(cmd_handle);
    i2c_master_write_byte(cmd_handle, (device_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd_handle, reg_addr, true);
    i2c_master_start(cmd_handle);
    i2c_master_write_byte(cmd_handle, (device_addr << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd_handle, data_out, I2C_MASTER_NACK);
    i2c_master_stop(cmd_handle);

    esp_err_t ret_val = i2c_cmd_begin_retry(cmd_handle);
    i2c_cmd_link_delete(cmd_handle);
    return ret_val;
}

static esp_err_t read_axis_2b(uint8_t msb_reg, int16_t *axis_out)
{
    uint8_t high_byte = 0, low_byte = 0;
    esp_err_t ret_val = i2c_read_u8(imu_address, msb_reg, &high_byte);
    if (ret_val != ESP_OK) return ret_val;

    ret_val = i2c_read_u8(imu_address, msb_reg + 1, &low_byte);
    if (ret_val != ESP_OK) return ret_val;

    *axis_out = (int16_t)((high_byte << 8) | low_byte);
    return ESP_OK;
}

static esp_err_t read_accel(int16_t *accel_x, int16_t *accel_y, int16_t *accel_z)
{
    esp_err_t ret_val;
    ret_val = read_axis_2b(REG_ACCEL_X1, accel_x); if (ret_val != ESP_OK) return ret_val;
    ret_val = read_axis_2b(REG_ACCEL_Y1, accel_y); if (ret_val != ESP_OK) return ret_val;
    ret_val = read_axis_2b(REG_ACCEL_Z1, accel_z); if (ret_val != ESP_OK) return ret_val;
    return ESP_OK;
}

static bool probe_addr(uint8_t addr)
{
    uint8_t who_am_i_val = 0;
    if (i2c_read_u8(addr, REG_WHO_AM_I, &who_am_i_val) == ESP_OK && who_am_i_val == WHOAMI_EXPECT) {
        imu_address = addr;
        ESP_LOGI(TAG, "ICM-42670 detected at 0x%02X (WHO_AM_I=0x%02X)", addr, who_am_i_val);
        return true;
    }
    return false;
}

static esp_err_t icm_init(void)
{
    uint8_t who_am_i_val, power_mgmt_val, accel_cfg_val;

    ESP_LOGI(TAG, "Scanning for ICM-42670...");
    if (!probe_addr(0x68) && !probe_addr(0x69)) {
        ESP_LOGE(TAG, "ICM-42670 not found");
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "Soft reset...");
    i2c_write_u8(imu_address, REG_DEVICE_CONFIG, 0x01);
    vTaskDelay(pdMS_TO_TICKS(20));

    i2c_read_u8(imu_address, REG_WHO_AM_I, &who_am_i_val);
    if (who_am_i_val != WHOAMI_EXPECT) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: 0x%02X", who_am_i_val);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "WHO_AM_I OK (0x%02X)", who_am_i_val);

    ESP_LOGI(TAG, "Enabling accelerometer...");
    i2c_write_u8(imu_address, REG_PWR_MGMT0, 0x03);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 2g, ~1kHz
    i2c_write_u8(imu_address, REG_ACCEL_CONFIG0, 0x69);
    vTaskDelay(pdMS_TO_TICKS(10));

    if (i2c_read_u8(imu_address, REG_PWR_MGMT0, &power_mgmt_val) == ESP_OK)
        ESP_LOGI(TAG, "PWR_MGMT0 = 0x%02X", power_mgmt_val);
    if (i2c_read_u8(imu_address, REG_ACCEL_CONFIG0, &accel_cfg_val) == ESP_OK)
        ESP_LOGI(TAG, "ACCEL_CONFIG0 = 0x%02X", accel_cfg_val);

    ESP_LOGI(TAG, "Sensor ready");
    return ESP_OK;
}

/* Tilt levels for X axis */
typedef enum {
    X_CENTER = 0,
    X_A_BIT_LEFT,
    X_A_LOT_LEFT,
    X_A_BIT_RIGHT,
    X_A_LOT_RIGHT
} x_tilt_level_t;

/* Tilt levels for Y axis */
typedef enum {
    Y_CENTER = 0,
    Y_A_BIT_UP,
    Y_A_LOT_UP,
    Y_A_BIT_DOWN,
    Y_A_LOT_DOWN
} y_tilt_level_t;

static x_tilt_level_t classify_x_tilt(int16_t accel_x)
{
    // Deadzone
    if (accel_x > -IMU_DEADZONE_LSB && accel_x < IMU_DEADZONE_LSB) {
        return X_CENTER;
    }

    if (accel_x > 0) {
        // RIGHT
        if (accel_x < IMU_BIT_TILT_LSB) {
            return X_CENTER;
        } else if (accel_x < IMU_LOT_TILT_LSB) {
            return X_A_BIT_RIGHT;
        } else {
            return X_A_LOT_RIGHT;
        }
    } else {
        // LEFT
        if (accel_x > -IMU_BIT_TILT_LSB) {
            return X_CENTER;
        } else if (accel_x > -IMU_LOT_TILT_LSB) {
            return X_A_BIT_LEFT;
        } else {
            return X_A_LOT_LEFT;
        }
    }
}

static y_tilt_level_t classify_y_tilt(int16_t accel_y)
{
    // Deadzone
    if (accel_y > -IMU_DEADZONE_LSB && accel_y < IMU_DEADZONE_LSB) {
        return Y_CENTER;
    }

    if (accel_y > 0) {
        // "UP" tilt (we'll map to negative dy later)
        if (accel_y < IMU_BIT_TILT_LSB) {
            return Y_CENTER;
        } else if (accel_y < IMU_LOT_TILT_LSB) {
            return Y_A_BIT_UP;
        } else {
            return Y_A_LOT_UP;
        }
    } else {
        // "DOWN" tilt
        if (accel_y > -IMU_BIT_TILT_LSB) {
            return Y_CENTER;
        } else if (accel_y > -IMU_LOT_TILT_LSB) {
            return Y_A_BIT_DOWN;
        } else {
            return Y_A_LOT_DOWN;
        }
    }
}

/* -------------------------------------------------------------------------- */
/*                             HID / BLE / BT CODE                            */
/* -------------------------------------------------------------------------- */

typedef struct
{
    TaskHandle_t task_hdl;
    esp_hidd_dev_t *hid_dev;
    uint8_t protocol_mode;
    uint8_t *buffer;
} local_param_t;

#if CONFIG_BT_NIMBLE_ENABLED
/* ---- Force NimBLE “Just Works” pairing (no PIN) ---- */
extern struct ble_hs_cfg ble_hs_cfg;
static void force_just_works(void)
{
    /* Bond, no MITM, allow LE Secure Connections, no IO */
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm    = 0;
    ble_hs_cfg.sm_sc      = 1;
    ble_hs_cfg.sm_io_cap  = BLE_HS_IO_NO_INPUT_OUTPUT;
}
#endif

#if CONFIG_BT_BLE_ENABLED || CONFIG_BT_NIMBLE_ENABLED
static local_param_t s_ble_hid_param = {0};

const unsigned char mediaReportMap[] = {
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x03, 0x09, 0x02, 0xA1, 0x02,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x0A, 0x15, 0x01, 0x25, 0x0A, 0x75, 0x04,
    0x95, 0x01, 0x81, 0x00, 0xC0, 0x05, 0x0C, 0x09, 0x86, 0x15, 0xFF, 0x25,
    0x01, 0x75, 0x02, 0x95, 0x01, 0x81, 0x46, 0x09, 0xE9, 0x09, 0xEA, 0x15,
    0x00, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02, 0x09, 0xE2, 0x09, 0x30, 0x09,
    0x83, 0x09, 0xB0, 0x09, 0xB1, 0x09, 0xB2, 0x09, 0xB3, 0x09, 0xB4, 0x09,
    0xB5, 0x09, 0xB6, 0x09, 0xB7, 0x15, 0x01, 0x25, 0x0C, 0x75, 0x04, 0x95,
    0x01, 0x81, 0x00, 0x09, 0x80, 0xA1, 0x02, 0x05, 0x09, 0x19, 0x01, 0x29,
    0x03, 0x15, 0x01, 0x25, 0x03, 0x75, 0x02, 0x81, 0x00, 0xC0, 0x81, 0x03,
    0xC0,
};

#if CONFIG_EXAMPLE_HID_DEVICE_ROLE && CONFIG_EXAMPLE_HID_DEVICE_ROLE == 3
/* ---- BLE Mouse Report Map ---- */
const unsigned char mouseReportMap[] = {
    0x05, 0x01,              /* USAGE_PAGE (Generic Desktop)      */
    0x09, 0x02,              /* USAGE (Mouse)                     */
    0xA1, 0x01,              /* COLLECTION (Application)          */
    0x09, 0x01,              /*   USAGE (Pointer)                 */
    0xA1, 0x00,              /*   COLLECTION (Physical)           */
    0x05, 0x09,              /*     USAGE_PAGE (Button)           */
    0x19, 0x01,              /*     USAGE_MINIMUM (1)             */
    0x29, 0x03,              /*     USAGE_MAXIMUM (3)             */
    0x15, 0x00,              /*     LOGICAL_MINIMUM (0)           */
    0x25, 0x01,              /*     LOGICAL_MAXIMUM (1)           */
    0x95, 0x03,              /*     REPORT_COUNT (3)              */
    0x75, 0x01,              /*     REPORT_SIZE (1)               */
    0x81, 0x02,              /*     INPUT (Data,Var,Abs)          */
    0x95, 0x01,              /*     REPORT_COUNT (1)              */
    0x75, 0x05,              /*     REPORT_SIZE (5)               */
    0x81, 0x03,              /*     INPUT (Const,Var,Abs)         */
    0x05, 0x01,              /*     USAGE_PAGE (Generic Desktop)  */
    0x09, 0x30,              /*     USAGE (X)                     */
    0x09, 0x31,              /*     USAGE (Y)                     */
    0x09, 0x38,              /*     USAGE (Wheel)                 */
    0x15, 0x81,              /*     LOGICAL_MINIMUM (-127)        */
    0x25, 0x7F,              /*     LOGICAL_MAXIMUM (127)         */
    0x75, 0x08,              /*     REPORT_SIZE (8)               */
    0x95, 0x03,              /*     REPORT_COUNT (3)              */
    0x81, 0x06,              /*     INPUT (Data,Var,Rel)          */
    0xC0,                    /*   END_COLLECTION                  */
    0xC0                     /* END_COLLECTION                    */
};

/* send the buttons, change in x, and change in y */
static void send_mouse(uint8_t buttons, char dx, char dy, char wheel)
{
    static uint8_t buffer[4] = {0};
    buffer[0] = buttons;
    buffer[1] = dx;
    buffer[2] = dy;
    buffer[3] = wheel;
    /* report_id = 0 for this map, report_type = 0 (input) */
    esp_hidd_dev_input_set(s_ble_hid_param.hid_dev, 0, 0, buffer, 4);
}

/*
 * Lab 4.1 + 4.2 integration:
 * - Use IMU tilt on X axis to move mouse left/right.
 * - Use IMU tilt on Y axis to move mouse up/down.
 * - Two tilt levels: A_BIT and A_LOT (left/right/up/down).
 * - Time-based acceleration:
 *   a = 1 first time tilt is detected,
 *   a = 2 if ~10 ms later still tilted,
 *   a = 3 if ~50 ms later still tilted.
 */
void ble_hid_demo_task_mouse(void *pvParameters)
{
    ESP_LOGI(TAG, "Mouse task starting: init I2C + IMU");

    // Initialize I2C + IMU
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(icm_init());

    // Warm up sensor
    for (int i = 0; i < 10; i++) {
        int16_t ax, ay, az;
        (void)read_accel(&ax, &ay, &az);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    vTaskDelay(pdMS_TO_TICKS(300)); // Let BLE host settle

    x_tilt_level_t prev_x_level = X_CENTER;
    y_tilt_level_t prev_y_level = Y_CENTER;

    int hold_ms = 0;  // how long we've held the current tilt (any axis)

    while (1) {
        int16_t ax = 0, ay = 0, az = 0;
        if (read_accel(&ax, &ay, &az) != ESP_OK) {
            // On error, no movement
            send_mouse(0, 0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(MOUSE_UPDATE_MS));
            continue;
        }

        x_tilt_level_t x_level = classify_x_tilt(ax);
        y_tilt_level_t y_level = classify_y_tilt(ay);

        // Track how long we've held this tilt (any non-center)
        if (x_level == X_CENTER && y_level == Y_CENTER) {
            hold_ms = 0;
        } else if (x_level == prev_x_level && y_level == prev_y_level) {
            hold_ms += MOUSE_UPDATE_MS;
        } else {
            hold_ms = 0;
        }

        // Compute acceleration factor "a"
        int a = 1;
        if (hold_ms >= 50) {
            a = 3;
        } else if (hold_ms >= 10) {
            a = 2;
        } else {
            a = 1;
        }

        int dx = 0;
        int dy = 0;

        /* ----------------- X AXIS → dx (left/right) ----------------- */
        if (x_level != X_CENTER) {
            int base_x = 0;
            int sign_x = 1;

            switch (x_level) {
            case X_A_BIT_LEFT:
                base_x = 3;  // slower
                sign_x = -1;
                break;
            case X_A_LOT_LEFT:
                base_x = 6;  // faster
                sign_x = -1;
                break;
            case X_A_BIT_RIGHT:
                base_x = 3;
                sign_x = +1;
                break;
            case X_A_LOT_RIGHT:
                base_x = 6;
                sign_x = +1;
                break;
            default:
                base_x = 0;
                break;
            }

            int delta_x = sign_x * base_x * a;  // total_x_delta = a * x_delta
            if (delta_x > 127)  delta_x = 127;
            if (delta_x < -127) delta_x = -127;

            dx = delta_x;
        }

        /* ----------------- Y AXIS → dy (up/down) ----------------- */
        if (y_level != Y_CENTER) {
            int base_y = 0;
            int sign_y = 1;

            /*
             * NOTE: In HID, negative dy usually moves the cursor UP
             * and positive dy moves it DOWN. Adjust sign_y if needed
             * based on how your board is mounted.
             */

            switch (y_level) {
            case Y_A_BIT_UP:
                base_y = 3;   // slower
                sign_y = -1;  // negative dy = up
                break;
            case Y_A_LOT_UP:
                base_y = 6;   // faster
                sign_y = -1;
                break;
            case Y_A_BIT_DOWN:
                base_y = 3;
                sign_y = +1;  // positive dy = down
                break;
            case Y_A_LOT_DOWN:
                base_y = 6;
                sign_y = +1;
                break;
            default:
                base_y = 0;
                break;
            }

            int delta_y = sign_y * base_y * a;  // total_y_delta = a * y_delta
            if (delta_y > 127)  delta_y = 127;
            if (delta_y < -127) delta_y = -127;

            dy = delta_y;
        }

        // Send combined X/Y movement
        send_mouse(0, (char)dx, (char)dy, 0);

        prev_x_level = x_level;
        prev_y_level = y_level;
        vTaskDelay(pdMS_TO_TICKS(MOUSE_UPDATE_MS));
    }
}
#endif /* role == Mouse */

#if CONFIG_EXAMPLE_HID_DEVICE_ROLE && CONFIG_EXAMPLE_HID_DEVICE_ROLE == 2
#define CASE(a, b, c)  \
                case a: \
                buffer[0] = b;  \
                buffer[2] = c; \
                break;

/* USB keyboard codes (unchanged) */
#define USB_HID_MODIFIER_LEFT_CTRL      0x01
#define USB_HID_MODIFIER_LEFT_SHIFT     0x02
#define USB_HID_MODIFIER_LEFT_ALT       0x04
#define USB_HID_MODIFIER_RIGHT_CTRL     0x10
#define USB_HID_MODIFIER_RIGHT_SHIFT    0x20
#define USB_HID_MODIFIER_RIGHT_ALT      0x40

#define USB_HID_SPACE                   0x2C
#define USB_HID_DOT                     0x37
#define USB_HID_NEWLINE                 0x28
#define USB_HID_FSLASH                  0x38
#define USB_HID_BSLASH                  0x31
#define USB_HID_COMMA                   0x36
#define USB_HID_DOT                     0x37

const unsigned char keyboardReportMap[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01, 0x05, 0x07, 0x19, 0xE0,
    0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x03, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08,
    0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x03,
    0x95, 0x05, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00,
    0x29, 0x65, 0x81, 0x00, 0xC0,
};

static void char_to_code(uint8_t *buffer, char ch)
{
    if (ch >= 'a' && ch <= 'z') {
        buffer[0] = 0;
        buffer[2] = (uint8_t)(4 + (ch - 'a'));
    } else if (ch >= 'A' && ch <= 'Z') {
        buffer[0] = USB_HID_MODIFIER_LEFT_SHIFT;
        ch = ch - ('A' - 'a');
        buffer[2] = (uint8_t)(4 + (ch - 'a'));
    } else if (ch >= '0' && ch <= '9') {
        buffer[0] = 0;
        buffer[2] = (ch == '0') ? 39 : (uint8_t)(30 + (ch - '1'));
    } else {
        switch (ch) {
            CASE(' ', 0, USB_HID_SPACE);
            CASE('.', 0, USB_HID_DOT);
            CASE('\n', 0, USB_HID_NEWLINE);
            CASE('?', USB_HID_MODIFIER_LEFT_SHIFT, USB_HID_FSLASH);
            CASE('/', 0 ,USB_HID_FSLASH);
            CASE('\\', 0, USB_HID_BSLASH);
            CASE('|', USB_HID_MODIFIER_LEFT_SHIFT, USB_HID_BSLASH);
            CASE(',', 0, USB_HID_COMMA);
            CASE('<', USB_HID_MODIFIER_LEFT_SHIFT, USB_HID_COMMA);
            CASE('>', USB_HID_MODIFIER_LEFT_SHIFT, USB_HID_COMMA);
            CASE('@', USB_HID_MODIFIER_LEFT_SHIFT, 31);
            CASE('!', USB_HID_MODIFIER_LEFT_SHIFT, 30);
            CASE('#', USB_HID_MODIFIER_LEFT_SHIFT, 32);
            CASE('$', USB_HID_MODIFIER_LEFT_SHIFT, 33);
            CASE('%', USB_HID_MODIFIER_LEFT_SHIFT, 34);
            CASE('^', USB_HID_MODIFIER_LEFT_SHIFT,35);
            CASE('&', USB_HID_MODIFIER_LEFT_SHIFT, 36);
            CASE('*', USB_HID_MODIFIER_LEFT_SHIFT, 37);
            CASE('(', USB_HID_MODIFIER_LEFT_SHIFT, 38);
            CASE(')', USB_HID_MODIFIER_LEFT_SHIFT, 39);
            CASE('-', 0, 0x2D);
            CASE('_', USB_HID_MODIFIER_LEFT_SHIFT, 0x2D);
            CASE('=', 0, 0x2E);
            CASE('+', USB_HID_MODIFIER_LEFT_SHIFT, 39);
            CASE(8, 0, 0x2A);
            CASE('\t', 0, 0x2B);
            default:
                buffer[0] = 0;
                buffer[2] = 0;
        }
    }
}

void send_keyboard(char c)
{
    static uint8_t buffer[8] = {0};
    char_to_code(buffer, c);
    esp_hidd_dev_input_set(s_ble_hid_param.hid_dev, 0, 1, buffer, 8);
    vTaskDelay(50 / portTICK_PERIOD_MS);
    memset(buffer, 0, sizeof(uint8_t) * 8);
    esp_hidd_dev_input_set(s_ble_hid_param.hid_dev, 0, 1, buffer, 8);
}

void ble_hid_demo_task_kbd(void *pvParameters)
{
    static const char* help_string = "Keyboard demo\n";
    printf("%s\n", help_string);
    char c;
    while (1) {
        c = fgetc(stdin);
        if (c != 255) {
            send_keyboard(c);
        }
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}
#endif /* role == Keyboard */

static esp_hid_raw_report_map_t ble_report_maps[] = {
    { .data = mouseReportMap, .len = sizeof(mouseReportMap) },
};

static esp_hid_device_config_t ble_hid_config = {
    .vendor_id          = 0x16C0,
    .product_id         = 0x05DF,
    .version            = 0x0100,
#if CONFIG_EXAMPLE_HID_DEVICE_ROLE == 2
    .device_name        = "ESP Keyboard",
#elif CONFIG_EXAMPLE_HID_DEVICE_ROLE == 3
    .device_name        = "ESP Mouse",
#else
    .device_name        = "ESP BLE HID2",
#endif
    .manufacturer_name  = "Espressif",
    .serial_number      = "1234567890",
    .report_maps        = ble_report_maps,
    .report_maps_len    = 1
};

/* ---- Consumer control helpers & demo (unchanged) ---- */
#define HID_RPT_ID_CC_IN        3
#define HID_CC_IN_RPT_LEN       2
#define HID_CC_RPT_MUTE                 1
#define HID_CC_RPT_POWER                2
#define HID_CC_RPT_LAST                 3
#define HID_CC_RPT_ASSIGN_SEL           4
#define HID_CC_RPT_PLAY                 5
#define HID_CC_RPT_PAUSE                6
#define HID_CC_RPT_RECORD               7
#define HID_CC_RPT_FAST_FWD             8
#define HID_CC_RPT_REWIND               9
#define HID_CC_RPT_SCAN_NEXT_TRK        10
#define HID_CC_RPT_SCAN_PREV_TRK        11
#define HID_CC_RPT_STOP                 12

#define HID_CC_RPT_CHANNEL_UP           0x10
#define HID_CC_RPT_CHANNEL_DOWN         0x30
#define HID_CC_RPT_VOLUME_UP            0x40
#define HID_CC_RPT_VOLUME_DOWN          0x80

#define HID_CC_RPT_NUMERIC_BITS         0xF0
#define HID_CC_RPT_CHANNEL_BITS         0xCF
#define HID_CC_RPT_VOLUME_BITS          0x3F
#define HID_CC_RPT_BUTTON_BITS          0xF0
#define HID_CC_RPT_SELECTION_BITS       0xCF
#define HID_CC_RPT_SET_NUMERIC(s, x)    (s)[0] &= HID_CC_RPT_NUMERIC_BITS;   (s)[0] = (x)
#define HID_CC_RPT_SET_CHANNEL(s, x)    (s)[0] &= HID_CC_RPT_CHANNEL_BITS;   (s)[0] |= ((x) & 0x03) << 4
#define HID_CC_RPT_SET_VOLUME_UP(s)     (s)[0] &= HID_CC_RPT_VOLUME_BITS;    (s)[0] |= 0x40
#define HID_CC_RPT_SET_VOLUME_DOWN(s)   (s)[0] &= HID_CC_RPT_VOLUME_BITS;    (s)[0] |= 0x80
#define HID_CC_RPT_SET_BUTTON(s, x)     (s)[1] &= HID_CC_RPT_BUTTON_BITS;    (s)[1] |= (x)
#define HID_CC_RPT_SET_SELECTION(s, x)  (s)[1] &= HID_CC_RPT_SELECTION_BITS; (s)[1] |= ((x) & 0x03) << 4

#define HID_CONSUMER_VOLUME_UP      233
#define HID_CONSUMER_VOLUME_DOWN    234

void esp_hidd_send_consumer_value(uint8_t key_cmd, bool key_pressed)
{
    uint8_t buffer[HID_CC_IN_RPT_LEN] = {0, 0};
    if (key_pressed) {
        switch (key_cmd) {
        case HID_CONSUMER_VOLUME_UP:   HID_CC_RPT_SET_VOLUME_UP(buffer);   break;
        case HID_CONSUMER_VOLUME_DOWN: HID_CC_RPT_SET_VOLUME_DOWN(buffer); break;
        default: break;
        }
    }
    esp_hidd_dev_input_set(s_ble_hid_param.hid_dev, 0, HID_RPT_ID_CC_IN, buffer, HID_CC_IN_RPT_LEN);
    return;
}

/*#if !CONFIG_BT_NIMBLE_ENABLED || CONFIG_EXAMPLE_HID_DEVICE_ROLE == 1
void ble_hid_demo_task(void *pvParameters)
{
    static bool send_vol_up = false;
    while (1) {
        ESP_LOGI(TAG, "Send the volume");
        if (send_vol_up) {
            esp_hidd_send_consumer_value(HID_CONSUMER_VOLUME_UP, true);
            vTaskDelay(100 / portTICK_PERIOD_MS);
            esp_hidd_send_consumer_value(HID_CONSUMER_VOLUME_UP, false);
        } else {
            esp_hidd_send_consumer_value(HID_CONSUMER_VOLUME_DOWN, true);
            vTaskDelay(100 / portTICK_PERIOD_MS);
            esp_hidd_send_consumer_value(HID_CONSUMER_VOLUME_DOWN, false);
        }
        send_vol_up = !send_vol_up;
        vTaskDelay(2000 / portTICK_PERIOD_MS);
    }
}
#endif*/

/* Always run ONLY the mouse task */
void ble_hid_task_start_up(void)
{
    if (s_ble_hid_param.task_hdl) {
        return; /* already running */
    }

    xTaskCreate(
        ble_hid_demo_task_mouse,
        "ble_hid_demo_task_mouse",
        3 * 1024,
        NULL,
        configMAX_PRIORITIES - 3,
        &s_ble_hid_param.task_hdl
    );
}

void ble_hid_task_shut_down(void)
{
    if (s_ble_hid_param.task_hdl) {
        vTaskDelete(s_ble_hid_param.task_hdl);
        s_ble_hid_param.task_hdl = NULL;
    }
}

static void ble_hidd_event_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;
    static const char *TAG2 = "HID_DEV_BLE";

    switch (event) {
    case ESP_HIDD_START_EVENT: {
        ESP_LOGI(TAG2, "START");
        esp_hid_ble_gap_adv_start();
        break;
    }
    case ESP_HIDD_CONNECT_EVENT: {
        ESP_LOGI(TAG2, "CONNECT");
        /* ---- start demo task immediately on connect ---- */
        ble_hid_task_start_up();
        break;
    }
    case ESP_HIDD_PROTOCOL_MODE_EVENT: {
        ESP_LOGI(TAG2, "PROTOCOL MODE[%u]: %s", param->protocol_mode.map_index,
                 param->protocol_mode.protocol_mode ? "REPORT" : "BOOT");
        break;
    }
    case ESP_HIDD_CONTROL_EVENT: {
        ESP_LOGI(TAG2, "CONTROL[%u]: %sSUSPEND", param->control.map_index,
                 param->control.control ? "EXIT_" : "");
        if (param->control.control) {
            /* exit suspend */
            ble_hid_task_start_up();
        } else {
            /* suspend */
            ble_hid_task_shut_down();
        }
        break;
    }
    case ESP_HIDD_OUTPUT_EVENT: {
        ESP_LOGI(TAG2, "OUTPUT[%u]: %8s ID: %2u, Len: %d, Data:",
                 param->output.map_index, esp_hid_usage_str(param->output.usage),
                 param->output.report_id, param->output.length);
        ESP_LOG_BUFFER_HEX(TAG2, param->output.data, param->output.length);
        break;
    }
    case ESP_HIDD_FEATURE_EVENT: {
        ESP_LOGI(TAG2, "FEATURE[%u]: %8s ID: %2u, Len: %d, Data:",
                 param->feature.map_index, esp_hid_usage_str(param->feature.usage),
                 param->feature.report_id, param->feature.length);
        ESP_LOG_BUFFER_HEX(TAG2, param->feature.data, param->feature.length);
        break;
    }
    case ESP_HIDD_DISCONNECT_EVENT: {
        ESP_LOGI(TAG2, "DISCONNECT: %s",
                 esp_hid_disconnect_reason_str(esp_hidd_dev_transport_get(param->disconnect.dev),
                                               param->disconnect.reason));
        ble_hid_task_shut_down();
        esp_hid_ble_gap_adv_start();
        break;
    }
    case ESP_HIDD_STOP_EVENT: {
        ESP_LOGI(TAG2, "STOP");
        break;
    }
    default:
        break;
    }
    return;
}
#endif /* BLE paths */

/* ---- Classic BT section (ignored on ESP32-C3 since classic is not enabled) ---- */
#if CONFIG_BT_HID_DEVICE_ENABLED
static local_param_t s_bt_hid_param = {0};
const unsigned char mouseReportMap[] = {
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,
    0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05,
    0x81, 0x03, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
    0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    0xC0, 0xC0
};

static esp_hid_raw_report_map_t bt_report_maps[] = {
    { .data = mouseReportMap, .len = sizeof(mouseReportMap) },
};

static esp_hid_device_config_t bt_hid_config = {
    .vendor_id          = 0x16C0,
    .product_id         = 0x05DF,
    .version            = 0x0100,
    .device_name        = "ESP BT HID1",
    .manufacturer_name  = "Espressif",
    .serial_number      = "1234567890",
    .report_maps        = bt_report_maps,
    .report_maps_len    = 1
};

static void send_mouse(uint8_t buttons, char dx, char dy, char wheel)
{
    static uint8_t buffer[4] = {0};
    buffer[0] = buttons;
    buffer[1] = dx;
    buffer[2] = dy;
    buffer[3] = wheel;
    esp_hidd_dev_input_set(s_bt_hid_param.hid_dev, 0, 0, buffer, 4);
}

void bt_hid_demo_task(void *pvParameters)
{
    static const char* help_string = "BT hid mouse demo (classic)\n";
    printf("%s\n", help_string);
    for (;;) {
        for (int i = 0; i < 20; i++) { send_mouse(0, -10, 0, 0); vTaskDelay(pdMS_TO_TICKS(50)); }
        vTaskDelay(pdMS_TO_TICKS(5000));
        for (int i = 0; i < 20; i++) { send_mouse(0, +10, 0, 0); vTaskDelay(pdMS_TO_TICKS(50)); }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void bt_hid_task_start_up(void)
{
    xTaskCreate(bt_hid_demo_task, "bt_hid_demo_task", 2 * 1024, NULL, configMAX_PRIORITIES - 3, &s_bt_hid_param.task_hdl);
}

void bt_hid_task_shut_down(void)
{
    if (s_bt_hid_param.task_hdl) {
        vTaskDelete(s_bt_hid_param.task_hdl);
        s_bt_hid_param.task_hdl = NULL;
    }
}

static void bt_hidd_event_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;
    static const char *TAG3 = "HID_DEV_BT";

    switch (event) {
    case ESP_HIDD_START_EVENT: {
        if (param->start.status == ESP_OK) {
            ESP_LOGI(TAG3, "START OK");
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        } else {
            ESP_LOGE(TAG3, "START failed!");
        }
        break;
    }
    case ESP_HIDD_CONNECT_EVENT: {
        if (param->connect.status == ESP_OK) {
            ESP_LOGI(TAG3, "CONNECT OK");
            esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
            bt_hid_task_start_up();
        } else {
            ESP_LOGE(TAG3, "CONNECT failed!");
        }
        break;
    }
    case ESP_HIDD_PROTOCOL_MODE_EVENT: {
        ESP_LOGI(TAG3, "PROTOCOL MODE[%u]: %s", param->protocol_mode.map_index,
                 param->protocol_mode.protocol_mode ? "REPORT" : "BOOT");
        break;
    }
    case ESP_HIDD_OUTPUT_EVENT: {
        ESP_LOGI(TAG3, "OUTPUT[%u]: %8s ID: %2u, Len: %d, Data:",
                 param->output.map_index, esp_hid_usage_str(param->output.usage),
                 param->output.report_id, param->output.length);
        ESP_LOG_BUFFER_HEX(TAG3, param->output.data, param->output.length);
        break;
    }
    case ESP_HIDD_FEATURE_EVENT: {
        ESP_LOGI(TAG3, "FEATURE[%u]: %8s ID: %2u, Len: %d, Data:",
                 param->feature.map_index, esp_hid_usage_str(param->feature.usage),
                 param->feature.report_id, param->feature.length);
        ESP_LOG_BUFFER_HEX(TAG3, param->feature.data, param->feature.length);
        break;
    }
    case ESP_HIDD_DISCONNECT_EVENT: {
        if (param->disconnect.status == ESP_OK) {
            ESP_LOGI(TAG3, "DISCONNECT OK");
            bt_hid_task_shut_down();
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        } else {
            ESP_LOGE(TAG3, "DISCONNECT failed!");
        }
        break;
    }
    case ESP_HIDD_STOP_EVENT: {
        ESP_LOGI(TAG3, "STOP");
        break;
    }
    default:
        break;
    }
}
#endif /* Classic BT */

#if CONFIG_BT_NIMBLE_ENABLED
void ble_hid_device_host_task(void *param)
{
    ESP_LOGI(TAG, "BLE Host Task Started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}
void ble_store_config_init(void);
#endif

void app_main(void)
{
    esp_err_t ret;
#if HID_DEV_MODE == HIDD_IDLE_MODE
    ESP_LOGE(TAG, "Please turn on BT HID device or BLE!");
    return;
#endif

    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "setting hid gap, mode:%d", HID_DEV_MODE);
    ret = esp_hid_gap_init(HID_DEV_MODE);
    ESP_ERROR_CHECK(ret);

#if CONFIG_BT_BLE_ENABLED || CONFIG_BT_NIMBLE_ENABLED
#if CONFIG_EXAMPLE_HID_DEVICE_ROLE == 2
    ret = esp_hid_ble_gap_adv_init(ESP_HID_APPEARANCE_KEYBOARD, ble_hid_config.device_name);
#elif CONFIG_EXAMPLE_HID_DEVICE_ROLE == 3
    ret = esp_hid_ble_gap_adv_init(ESP_HID_APPEARANCE_MOUSE, ble_hid_config.device_name);
#else
    ret = esp_hid_ble_gap_adv_init(ESP_HID_APPEARANCE_MOUSE, ble_hid_config.device_name);
#endif
    ESP_ERROR_CHECK(ret);

#if CONFIG_BT_BLE_ENABLED
    if ((ret = esp_ble_gatts_register_callback(esp_hidd_gatts_event_handler)) != ESP_OK) {
        ESP_LOGE(TAG, "GATTS register callback failed: %d", ret);
        return;
    }
#endif

    ESP_LOGI(TAG, "setting ble device");
    ESP_ERROR_CHECK(esp_hidd_dev_init(&ble_hid_config, ESP_HID_TRANSPORT_BLE,
                                      ble_hidd_event_callback, &s_ble_hid_param.hid_dev));
#endif /* BLE enabled */

#if CONFIG_BT_HID_DEVICE_ENABLED
    ESP_LOGI(TAG, "setting device name");
    esp_bt_gap_set_device_name(bt_hid_config.device_name);
    ESP_LOGI(TAG, "setting cod major, peripheral");
    esp_bt_cod_t cod = {0};
    cod.major = ESP_BT_COD_MAJOR_DEV_PERIPHERAL;
    cod.minor = ESP_BT_COD_MINOR_PERIPHERAL_POINTING;
    esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_MAJOR_MINOR);
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    ESP_LOGI(TAG, "setting bt device");
    ESP_ERROR_CHECK(esp_hidd_dev_init(&bt_hid_config, ESP_HID_TRANSPORT_BT,
                                      bt_hidd_event_callback, &s_bt_hid_param.hid_dev));
#if CONFIG_BT_SDP_COMMON_ENABLED
    ESP_ERROR_CHECK(esp_sdp_register_callback(esp_sdp_cb));
    ESP_ERROR_CHECK(esp_sdp_init());
#endif
#endif /* Classic BT */

#if CONFIG_BT_NIMBLE_ENABLED
    /* NimBLE store and security config BEFORE enabling NimBLE task */
    ble_store_config_init();
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    force_just_works(); /* no-PIN pairing */

    ret = esp_nimble_enable(ble_hid_device_host_task);
    if (ret) {
        ESP_LOGE(TAG, "esp_nimble_enable failed: %d", ret);
    }
#endif
}
