#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_bt.h"
#include "nvs_flash.h"

#include "driver/i2c_master.h"

/* NimBLE */
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* ================= MPU6050 REGISTERS ================= */
#define I2C_MASTER_SDA_IO   8
#define I2C_MASTER_SCL_IO   9

#define MPU_SENSOR_ADDR     0x68
#define MPU_ACCEL_XOUT_H    0x3B  
#define MPU_TEMP_OUT_H      0x41  
#define MPU_GYRO_XOUT_H     0x43  
#define MPU_PWR_MGMT_1_REG  0x6B

static const char *TAG = "ESP32_BLE_MPU";
static i2c_master_dev_handle_t mpu_dev_handle;

/* BLE Attribute Handles */
static uint16_t mpu_accel_attr_handle;
static uint16_t mpu_gyro_attr_handle;
static uint16_t mpu_temp_attr_handle;

static uint16_t ble_conn_handle = BLE_HS_CONN_HANDLE_NONE;

/* ================= GATT UUIDs ================= */
static const ble_uuid128_t mpu_svc_uuid = BLE_UUID128_INIT(
    0x11,0x22,0x33,0x44, 0x55,0x66,0x77,0x88,
    0x99,0xaa,0xbb,0xcc, 0xdd,0xee,0xff,0x00
);

static const ble_uuid128_t mpu_accel_uuid = BLE_UUID128_INIT(
    0x01,0xff,0xee,0xdd, 0xcc,0xbb,0xaa,0x99,
    0x88,0x77,0x66,0x55, 0x44,0x33,0x22,0x11
);

static const ble_uuid128_t mpu_gyro_uuid = BLE_UUID128_INIT(
    0x02,0xff,0xee,0xdd, 0xcc,0xbb,0xaa,0x99,
    0x88,0x77,0x66,0x55, 0x44,0x33,0x22,0x11
);

static const ble_uuid128_t mpu_temp_uuid = BLE_UUID128_INIT(
    0x03,0xff,0xee,0xdd, 0xcc,0xbb,0xaa,0x99,
    0x88,0x77,0x66,0x55, 0x44,0x33,0x22,0x11
);

/* Forward declaration */
static int ble_app_gap_event(struct ble_gap_event *event, void *arg);

/* ================= MPU INITIALIZATION ================= */
void init_mpu6050(void)
{
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_SENSOR_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &mpu_dev_handle));

    uint8_t wake_cmd[] = { MPU_PWR_MGMT_1_REG, 0x00 };
    ESP_ERROR_CHECK(i2c_master_transmit(mpu_dev_handle, wake_cmd, 2, -1));

    ESP_LOGI(TAG, "MPU6050 initialized on SDA=%d SCL=%d", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
}

/* ================= MPU READ ROUTINES ================= */
void read_mpu_accel(int16_t *ax, int16_t *ay, int16_t *az) {
    uint8_t reg = MPU_ACCEL_XOUT_H;
    uint8_t data[6];
    if (i2c_master_transmit_receive(mpu_dev_handle, &reg, 1, data, 6, -1) == ESP_OK) {
        *ax = (int16_t)((data[0] << 8) | data[1]);
        *ay = (int16_t)((data[2] << 8) | data[3]);
        *az = (int16_t)((data[4] << 8) | data[5]);
    }
}

void read_mpu_gyro(int16_t *gx, int16_t *gy, int16_t *gz) {
    uint8_t reg = MPU_GYRO_XOUT_H;
    uint8_t data[6];
    if (i2c_master_transmit_receive(mpu_dev_handle, &reg, 1, data, 6, -1) == ESP_OK) {
        *gx = (int16_t)((data[0] << 8) | data[1]);
        *gy = (int16_t)((data[2] << 8) | data[3]);
        *gz = (int16_t)((data[4] << 8) | data[5]);
    }
}

float read_mpu_temp(void) {
    uint8_t reg = MPU_TEMP_OUT_H;
    uint8_t data[2];
    if (i2c_master_transmit_receive(mpu_dev_handle, &reg, 1, data, 2, -1) == ESP_OK) {
        int16_t raw_temp = (int16_t)((data[0] << 8) | data[1]);
        return ((float)raw_temp / 340.0) + 36.53;
    }
    return 0.0;
}

/* ================= BLE GATT ACCESS ROUTINE ================= */
static int ble_svc_mpu_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    char payload[40] = {0};

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (attr_handle == mpu_accel_attr_handle) {
            int16_t ax = 0, ay = 0, az = 0;
            read_mpu_accel(&ax, &ay, &az);
            snprintf(payload, sizeof(payload), "A_X:%d Y:%d Z:%d", ax, ay, az);
        } 
        else if (attr_handle == mpu_gyro_attr_handle) {
            int16_t gx = 0, gy = 0, gz = 0;
            read_mpu_gyro(&gx, &gy, &gz);
            snprintf(payload, sizeof(payload), "G_X:%d Y:%d Z:%d", gx, gy, gz);
        } 
        else if (attr_handle == mpu_temp_attr_handle) {
            float temp = read_mpu_temp();
            snprintf(payload, sizeof(payload), "Temp:%.2f C", temp);
        }

        os_mbuf_append(ctxt->om, payload, strlen(payload));
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

/* ================= BLE SERVICES DEFS ================= */
static const struct ble_gatt_svc_def ble_svc_defs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &mpu_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &mpu_accel_uuid.u,
                .access_cb = ble_svc_mpu_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &mpu_accel_attr_handle,
            },
            {
                .uuid = &mpu_gyro_uuid.u,
                .access_cb = ble_svc_mpu_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &mpu_gyro_attr_handle,
            },
            {
                .uuid = &mpu_temp_uuid.u,
                .access_cb = ble_svc_mpu_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &mpu_temp_attr_handle,
            },
            { 0 }
        }
    },
    { 0 }
};

/* ================= BLE ADVERTISING ENGINE ================= */
void ble_app_advertise(void)
{
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)"ESP32-S3_MPU";
    fields.name_len = strlen("ESP32-S3_MPU");
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &adv_params, ble_app_gap_event, NULL);
}

/* ================= GAP CONNECTION HANDLER ================= */
static int ble_app_gap_event(struct ble_gap_event *event, void *arg)
{
    switch(event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if(event->connect.status == 0) {
                ESP_LOGI(TAG, "BLE Connected");
                ble_conn_handle = event->connect.conn_handle;
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE Disconnected");
            ble_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            ble_app_advertise();
            break;

        default:
            break;
    }
    return 0;
}

void ble_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* ================= MAIN FUNCTION LOOP ================= */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if(ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_mpu6050();

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = ble_app_advertise;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    ble_gatts_count_cfg(ble_svc_defs);
    ble_gatts_add_svcs(ble_svc_defs);

    ble_svc_gap_device_name_set("ESP32-S3_MPU");
    nimble_port_freertos_init(ble_host_task);

    /* Main Multi-Channel Streaming Loop */
    while(1) {
        vTaskDelay(pdMS_TO_TICKS(500));

        // 1. Always Read Data from the Sensor
        int16_t ax = 0, ay = 0, az = 0;
        int16_t gx = 0, gy = 0, gz = 0;
        float temp = 0.0;

        read_mpu_accel(&ax, &ay, &az);
        read_mpu_gyro(&gx, &gy, &gz);
        temp = read_mpu_temp();

        // 2. LAPTOP DISPLAY: Print directly to VS Code Serial Monitor
        printf("[LAPTOP MONITOR] ACCEL -> X:%d Y:%d Z:%d | GYRO -> X:%d Y:%d Z:%d | TEMP -> %.2f C\n", 
               ax, ay, az, gx, gy, gz, temp);

        // 3. MOBILE APP DISPLAY: Send via Bluetooth if a client is connected
        if(ble_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            char notify_buf[40];
            struct os_mbuf *om;

            // Dispatch Accelerometer Bluetooth Notification
            snprintf(notify_buf, sizeof(notify_buf), "A_X:%d Y:%d Z:%d", ax, ay, az);
            om = ble_hs_mbuf_from_flat(notify_buf, strlen(notify_buf));
            if(om) ble_gatts_notify_custom(ble_conn_handle, mpu_accel_attr_handle, om);

            // Dispatch Gyroscope Bluetooth Notification
            snprintf(notify_buf, sizeof(notify_buf), "G_X:%d Y:%d Z:%d", gx, gy, gz);
            om = ble_hs_mbuf_from_flat(notify_buf, strlen(notify_buf));
            if(om) ble_gatts_notify_custom(ble_conn_handle, mpu_gyro_attr_handle, om);

            // Dispatch Temperature Bluetooth Notification
            snprintf(notify_buf, sizeof(notify_buf), "Temp:%.2f C", temp);
            om = ble_hs_mbuf_from_flat(notify_buf, strlen(notify_buf));
            if(om) ble_gatts_notify_custom(ble_conn_handle, mpu_temp_attr_handle, om);
        }
    }
}
