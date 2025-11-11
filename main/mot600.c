/**
 * @file mot600.c
 * @brief MOT600光学追踪传感器驱动实现
 *
 * 实现3线SPI接口通信协议
 */

#include "mot600.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include <string.h>
#include <stdlib.h>

static const char *TAG = "MOT600";

/**
 * @brief MOT600传感器设备结构体
 */
struct mot600_dev_t {
    spi_device_handle_t spi_dev;
    mot600_config_t config;
    bool use_12bit_format;
};

/**
 * @brief 3线SPI写入一个字节
 *
 * @param handle 传感器句柄
 * @param byte 要写入的字节
 * @return ESP_OK成功
 */
static esp_err_t mot600_spi_write_byte(mot600_handle_t handle, uint8_t byte) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    spi_transaction_t trans = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 8,                      // 传输8位
        .rxlength = 0,                    // 写操作不接收数据
    };
    trans.tx_data[0] = byte;

    esp_err_t ret = spi_device_polling_transmit(handle->spi_dev, &trans);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI写入失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 3线SPI读取一个字节
 *
 * @param handle 传感器句柄
 * @param byte 读取的字节
 * @return ESP_OK成功
 */
static esp_err_t mot600_spi_read_byte(mot600_handle_t handle, uint8_t *byte) {
    if (handle == NULL || byte == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    spi_transaction_t trans = {
        .flags = SPI_TRANS_USE_RXDATA,
        .length = 0,                      // 读操作不发送数据
        .rxlength = 8,                    // 接收8位
    };

    esp_err_t ret = spi_device_polling_transmit(handle->spi_dev, &trans);
    if (ret == ESP_OK) {
        *byte = trans.rx_data[0];
    } else {
        ESP_LOGE(TAG, "SPI读取失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

esp_err_t mot600_read_reg(mot600_handle_t handle, uint8_t reg_addr, uint8_t *data) {
    if (handle == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret;

    // 拉低NCS开始通信
    gpio_set_level(handle->config.pin_ncs, 0);
    esp_rom_delay_us(1);  // 1us建立时间

    // 发送读取命令(bit 7 = 0表示读操作)
    uint8_t cmd = (reg_addr & MOT600_SPI_ADDR_MASK) | MOT600_SPI_READ;
    ret = mot600_spi_write_byte(handle, cmd);
    if (ret != ESP_OK) {
        gpio_set_level(handle->config.pin_ncs, 1);
        return ret;
    }

    // 短暂延迟(等待传感器处理命令)
    esp_rom_delay_us(5);

    // 读取数据字节
    ret = mot600_spi_read_byte(handle, data);

    // 拉高NCS结束通信
    esp_rom_delay_us(1);  // 保持时间
    gpio_set_level(handle->config.pin_ncs, 1);
    esp_rom_delay_us(10);  // NCS高电平保持时间

    if (ret == ESP_OK) {
        ESP_LOGD(TAG, "读取寄存器 0x%02X: 0x%02X", reg_addr, *data);
    }

    return ret;
}

esp_err_t mot600_write_reg(mot600_handle_t handle, uint8_t reg_addr, uint8_t data) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret;

    // 拉低NCS开始通信
    gpio_set_level(handle->config.pin_ncs, 0);
    esp_rom_delay_us(1);  // 1us建立时间

    // 发送写入命令(bit 7 = 1表示写操作)
    uint8_t cmd = (reg_addr & MOT600_SPI_ADDR_MASK) | MOT600_SPI_WRITE;
    ret = mot600_spi_write_byte(handle, cmd);
    if (ret != ESP_OK) {
        gpio_set_level(handle->config.pin_ncs, 1);
        return ret;
    }

    // 短暂延迟
    esp_rom_delay_us(5);

    // 发送数据字节
    ret = mot600_spi_write_byte(handle, data);

    // 拉高NCS结束通信
    esp_rom_delay_us(1);  // 保持时间
    gpio_set_level(handle->config.pin_ncs, 1);
    esp_rom_delay_us(10);  // NCS高电平保持时间

    if (ret == ESP_OK) {
        ESP_LOGD(TAG, "写入寄存器 0x%02X: 0x%02X", reg_addr, data);
    }

    return ret;
}

esp_err_t mot600_init(const mot600_config_t *config, mot600_handle_t *out_handle) {
    if (config == NULL || out_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret;

    // 分配设备句柄
    mot600_handle_t handle = (mot600_handle_t)calloc(1, sizeof(struct mot600_dev_t));
    if (handle == NULL) {
        ESP_LOGE(TAG, "内存分配失败");
        return ESP_ERR_NO_MEM;
    }

    // 复制配置
    memcpy(&handle->config, config, sizeof(mot600_config_t));
    handle->use_12bit_format = config->use_12bit_format;

    // 配置GPIO引脚
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << config->pin_ncs),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NCS引脚配置失败");
        free(handle);
        return ret;
    }

    // 初始状态NCS为高
    gpio_set_level(config->pin_ncs, 1);

    // 如果配置了MOT引脚,配置为输入
    if (config->pin_mot >= 0) {
        io_conf.pin_bit_mask = (1ULL << config->pin_mot);
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        ret = gpio_config(&io_conf);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "MOT引脚配置失败");
            free(handle);
            return ret;
        }
    }

    // 配置SPI总线(3线SPI模式:只设置MOSI,它会自动作为双向线)
    spi_bus_config_t buscfg = {
        .mosi_io_num = config->pin_sdio,     // SDIO用作双向数据线
        .miso_io_num = -1,                   // 3线SPI不使用独立的MISO
        .sclk_io_num = config->pin_sclk,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
        .flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_GPIO_PINS
    };

    ret = spi_bus_initialize(config->spi_host, &buscfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI总线初始化失败: %s", esp_err_to_name(ret));
        free(handle);
        return ret;
    }

    // 配置SPI设备(使用3线半双工模式)
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = config->spi_clock_speed_hz,
        .mode = 0,                          // SPI模式0 (CPOL=0, CPHA=0) - 根据MOT600时序图
        .spics_io_num = -1,                 // 使用软件控制CS
        .queue_size = 1,
        .flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_3WIRE,  // 半双工3线模式
        .pre_cb = NULL,
        .post_cb = NULL
    };

    ret = spi_bus_add_device(config->spi_host, &devcfg, &handle->spi_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "添加SPI设备失败: %s", esp_err_to_name(ret));
        spi_bus_free(config->spi_host);
        free(handle);
        return ret;
    }

    // 等待传感器上电稳定
    ESP_LOGI(TAG, "等待传感器上电稳定...");
    vTaskDelay(pdMS_TO_TICKS(100));

    // 软件复位
    ESP_LOGI(TAG, "执行软件复位...");
    ret = mot600_write_reg(handle, MOT600_REG_RESET, MOT600_SOFTWARE_RESET);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "软件复位失败");
    }
    vTaskDelay(pdMS_TO_TICKS(2));  // 等待复位完成

    ESP_LOGI(TAG, "开始读取产品ID...");
    ESP_LOGI(TAG, "SPI配置: 时钟=%lu Hz, 模式=0, NCS引脚=%d, SDIO引脚=%d, SCLK引脚=%d",
             config->spi_clock_speed_hz, config->pin_ncs, config->pin_sdio, config->pin_sclk);

    // 验证产品ID
    uint8_t pid1, pid2;
    ret = mot600_read_product_id(handle, &pid1, &pid2);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "读取产品ID失败");
        goto init_fail;
    }

    ESP_LOGI(TAG, "读取到的ID: PID1=0x%02X, PID2=0x%02X", pid1, pid2);

    if (pid1 != MOT600_PID1_VALUE || pid2 != MOT600_PID2_VALUE) {
        ESP_LOGE(TAG, "产品ID不匹配: PID1=0x%02X (期望0x%02X), PID2=0x%02X (期望0x%02X)",
                 pid1, MOT600_PID1_VALUE, pid2, MOT600_PID2_VALUE);
        ESP_LOGW(TAG, "可能原因:");
        ESP_LOGW(TAG, "  1. 传感器未正确供电(检查VDD/AVDD引脚)");
        ESP_LOGW(TAG, "  2. SPI引脚连接错误");
        ESP_LOGW(TAG, "  3. 传感器未焊接或损坏");
        ESP_LOGW(TAG, "  4. SPI时序或模式不正确");
        ret = ESP_FAIL;
        goto init_fail;
    }

    ESP_LOGI(TAG, "MOT600传感器ID验证成功!");

    // 按照FAE例程的初始化顺序进行配置
    ESP_LOGI(TAG, "配置传感器寄存器...");

    // 禁用写保护
    ret = mot600_write_reg(handle, MOT600_REG_WRITE_PROTECT, MOT600_WRITE_PROTECT_DISABLE);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "禁用写保护失败");
    }

    // 禁用读保护
    ret = mot600_write_reg(handle, MOT600_REG_READ_PROTECT, MOT600_READ_PROTECT_DISABLE);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "禁用读保护失败");
    }

    // 启用睡眠和深度睡眠模式
    ret = mot600_write_reg(handle, MOT600_REG_SLEEP_MODE, 0xB8);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "配置睡眠模式失败");
    }

    // 设置CPI
    ret = mot600_set_cpi(handle, config->cpi_x, config->cpi_y);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "设置CPI失败");
    }

    // 设置数据格式
    ret = mot600_set_data_format(handle, config->use_12bit_format);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "设置数据格式失败");
    }

    // 启用写保护
    ret = mot600_write_reg(handle, MOT600_REG_WRITE_PROTECT, MOT600_WRITE_PROTECT_ENABLE);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "启用写保护失败");
    }

    ESP_LOGI(TAG, "MOT600传感器初始化完成!");

    *out_handle = handle;
    return ESP_OK;

init_fail:
    spi_bus_remove_device(handle->spi_dev);
    spi_bus_free(config->spi_host);
    free(handle);
    return ret;
}

esp_err_t mot600_deinit(mot600_handle_t handle) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    spi_bus_remove_device(handle->spi_dev);
    spi_bus_free(handle->config.spi_host);
    free(handle);

    ESP_LOGI(TAG, "MOT600传感器已反初始化");
    return ESP_OK;
}

esp_err_t mot600_read_product_id(mot600_handle_t handle, uint8_t *pid1, uint8_t *pid2) {
    if (handle == NULL || pid1 == NULL || pid2 == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret;

    ret = mot600_read_reg(handle, MOT600_REG_PID1, pid1);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = mot600_read_reg(handle, MOT600_REG_PID2, pid2);
    return ret;
}

esp_err_t mot600_read_motion_data(mot600_handle_t handle, mot600_motion_data_t *motion_data) {
    if (handle == NULL || motion_data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret;
    uint8_t motion_status;

    // 读取运动状态寄存器(必须先读取此寄存器以冻结Delta_X和Delta_Y)
    ret = mot600_read_reg(handle, MOT600_REG_MOTION_STATUS, &motion_status);
    if (ret != ESP_OK) {
        return ret;
    }

    // 解析运动状态
    motion_data->motion_detected = (motion_status & MOT600_MOTION_BIT) != 0;
    motion_data->overflow_x = (motion_status & MOT600_DXOVF_BIT) != 0;
    motion_data->overflow_y = (motion_status & MOT600_DYOVF_BIT) != 0;

    // 读取Delta_X
    uint8_t delta_x_low;
    ret = mot600_read_reg(handle, MOT600_REG_DELTA_X, &delta_x_low);
    if (ret != ESP_OK) {
        return ret;
    }

    // 读取Delta_Y
    uint8_t delta_y_low;
    ret = mot600_read_reg(handle, MOT600_REG_DELTA_Y, &delta_y_low);
    if (ret != ESP_OK) {
        return ret;
    }

    // 如果是12位模式,读取高4位并使用FAE提供的数据合成函数
    if (handle->use_12bit_format) {
        uint8_t delta_xy_hi;
        ret = mot600_read_reg(handle, MOT600_REG_DELTA_XY_HI, &delta_xy_hi);
        if (ret != ESP_OK) {
            return ret;
        }

        // 使用FAE提供的数据合成函数
        mot600_data_synthesis(delta_x_low, delta_y_low, delta_xy_hi,
                             &motion_data->delta_x, &motion_data->delta_y);

        // 检查是否为溢出值 (±2047)
        if ((abs(motion_data->delta_x) == 2047) || (abs(motion_data->delta_y) == 2047)) {
            ESP_LOGW(TAG, "DX/DY数据溢出");
            // 强制清除中断信号
            uint8_t buf;
            mot600_read_reg(handle, MOT600_REG_MOTION_STATUS, &buf);
            mot600_read_reg(handle, MOT600_REG_MOTION_STATUS, &buf);
        }
    } else {
        // 8位模式,进行符号扩展
        motion_data->delta_x = (int8_t)delta_x_low;
        motion_data->delta_y = (int8_t)delta_y_low;
    }

    ESP_LOGD(TAG, "运动数据: X=%d, Y=%d, Motion=%d, OVF_X=%d, OVF_Y=%d",
             motion_data->delta_x, motion_data->delta_y,
             motion_data->motion_detected, motion_data->overflow_x, motion_data->overflow_y);

    return ESP_OK;
}

esp_err_t mot600_set_cpi(mot600_handle_t handle, uint8_t cpi_x, uint8_t cpi_y) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret;

    ret = mot600_write_reg(handle, MOT600_REG_CPI_X, cpi_x);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = mot600_write_reg(handle, MOT600_REG_CPI_Y, cpi_y);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "CPI设置成功: X=%d (%d CPI), Y=%d (%d CPI)",
                 cpi_x, cpi_x * 60, cpi_y, cpi_y * 60);
    }

    return ret;
}

esp_err_t mot600_set_sleep_mode(mot600_handle_t handle, uint8_t mode) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = mot600_write_reg(handle, MOT600_REG_SLEEP_MODE, mode);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "睡眠模式设置为: 0x%02X", mode);
    }

    return ret;
}

esp_err_t mot600_set_data_format(mot600_handle_t handle, bool use_12bit) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t format_value = use_12bit ? MOT600_FORMAT_12BIT : MOT600_FORMAT_8BIT;
    esp_err_t ret = mot600_write_reg(handle, MOT600_REG_FORMAT_OPTION, format_value);

    if (ret == ESP_OK) {
        handle->use_12bit_format = use_12bit;
        ESP_LOGI(TAG, "数据格式设置为: %s", use_12bit ? "12位" : "8位");
    }

    return ret;
}

esp_err_t mot600_force_clear_interrupt(mot600_handle_t handle) {
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t temp;
    // 连续读取两次Motion Status寄存器来强制清除中断信号
    esp_err_t ret = mot600_read_reg(handle, MOT600_REG_MOTION_STATUS, &temp);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = mot600_read_reg(handle, MOT600_REG_MOTION_STATUS, &temp);
    if (ret == ESP_OK) {
        ESP_LOGD(TAG, "中断信号已强制清除");
    }

    return ret;
}

void mot600_data_synthesis(uint8_t original_dx, uint8_t original_dy, uint8_t high_bit,
                           int16_t* dx, int16_t* dy) {
    // 高位数据处理
    int16_t dx_high = (high_bit << 4) & 0x0F00;
    int16_t dy_high = (high_bit << 8) & 0x0F00;

    // 如果第12 bit为1,则为负数(符号扩展)
    if (dx_high & 0x0800) {
        dx_high |= 0xF000;
    }
    if (dy_high & 0x0800) {
        dy_high |= 0xF000;
    }

    // 数据合成
    *dx = -(dx_high | (int16_t)original_dx);
    *dy = -(dy_high | (int16_t)original_dy);

    // 数据溢出处理
    *dx = (*dx == 2048) ? 0 : *dx;
    *dy = (*dy == 2048) ? 0 : *dy;
}
