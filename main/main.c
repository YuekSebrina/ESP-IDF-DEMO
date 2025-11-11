/**
 * @file main.c
 * @brief MOT600光学追踪传感器测试程序
 */

#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mot600.h"

static const char *TAG = "MAIN";

// 工作模式选择
// #define POLLING_MODE              // 轮询模式
#define INT_PLUS_POLLING_MODE     // 中断+轮询模式

// 全局变量
static mot600_handle_t g_mot600_handle = NULL;
static esp_timer_handle_t g_polling_timer = NULL;
static uint16_t g_timer_cnt = 0;

// GPIO引脚定义(根据你的硬件连接修改这些引脚)
// 注意: GPIO34-39只能作为输入,不能作为输出!
#define MOT600_PIN_NCS   46    // 片选引脚 (必须是输出引脚)
#define MOT600_PIN_SCLK  11   // SPI时钟引脚 (必须是输出引脚)
#define MOT600_PIN_SDIO  10   // SPI数据引脚(双向)
#define MOT600_PIN_MOT   9   // 运动检测中断引脚(可选,可以用输入专用引脚)

// SPI配置
#define MOT600_SPI_HOST  SPI2_HOST
#define MOT600_SPI_CLOCK 1000000  // 1MHz SPI时钟

// 声明测试函数(在mot600_test.c中定义)
extern void app_main_test(void);

// 累积位移量
static int32_t g_total_x = 0;
static int32_t g_total_y = 0;

// 定时器回调函数 (10ms周期轮询)
static void polling_timer_callback(void* arg) {
    if (g_mot600_handle == NULL) {
        return;
    }

    uint8_t motion_status;
    esp_err_t ret = mot600_read_reg(g_mot600_handle, MOT600_REG_MOTION_STATUS, &motion_status);
    if (ret != ESP_OK) {
        return;
    }

    // 检查是否有运动
    if ((motion_status & 0x80) == 0x80) {
        mot600_motion_data_t motion_data;
        ret = mot600_read_motion_data(g_mot600_handle, &motion_data);
        if (ret == ESP_OK) {
            // 检查溢出
            if ((abs(motion_data.delta_x) == 2047) || (abs(motion_data.delta_y) == 2047)) {
                ESP_LOGW(TAG, "DX/DY数据溢出");
                mot600_force_clear_interrupt(g_mot600_handle);
            } else {
                g_total_x += motion_data.delta_x;
                g_total_y += motion_data.delta_y;
                ESP_LOGI(TAG, "DX=%5d, DY=%5d | 累计: X=%6ld, Y=%6ld",
                         motion_data.delta_x, motion_data.delta_y, g_total_x, g_total_y);
            }
        }
        g_timer_cnt = 0;
    }
#ifdef INT_PLUS_POLLING_MODE
    else {
        g_timer_cnt++;
        // 500ms后传感器没有检测到表冠转动就会关闭定时器重新开启中断响应
        if (g_timer_cnt >= 50) {  // 50 * 10ms = 500ms
            esp_timer_stop(g_polling_timer);
            ESP_LOGI(TAG, "停止定时器,重新启用中断");
            mot600_force_clear_interrupt(g_mot600_handle);  // 强制清除中断
            // 重新启用MOT中断 (需要在gpio_int_handler中实现)
            gpio_intr_enable(MOT600_PIN_MOT);
        }
    }
#endif
}

// GPIO中断处理函数
static void IRAM_ATTR gpio_isr_handler(void* arg) {
#ifdef INT_PLUS_POLLING_MODE
    // 禁用中断响应
    gpio_intr_disable(MOT600_PIN_MOT);
    // 启动定时器
    esp_timer_start_periodic(g_polling_timer, 10000);  // 10ms
#endif
}

// 初始化定时器
static esp_err_t init_polling_timer(void) {
    const esp_timer_create_args_t timer_args = {
        .callback = &polling_timer_callback,
        .name = "mot600_polling"
    };
    return esp_timer_create(&timer_args, &g_polling_timer);
}

// 初始化GPIO中断
static esp_err_t init_gpio_interrupt(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << MOT600_PIN_MOT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE  // 下降沿触发
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        return ret;
    }

    // 安装GPIO ISR服务
    ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }

    // 添加ISR处理函数
    return gpio_isr_handler_add(MOT600_PIN_MOT, gpio_isr_handler, NULL);
}

void app_main(void) {
    // 取消注释下面这行来运行诊断测试程序
    // app_main_test();
    // return;
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "MOT600光学追踪传感器测试程序");
    ESP_LOGI(TAG, "========================================");

    // 配置MOT600传感器
    mot600_config_t mot600_config = {
        .spi_host = MOT600_SPI_HOST,
        .pin_ncs = MOT600_PIN_NCS,
        .pin_sclk = MOT600_PIN_SCLK,
        .pin_sdio = MOT600_PIN_SDIO,
        .pin_mot = MOT600_PIN_MOT,
        .spi_clock_speed_hz = MOT600_SPI_CLOCK,
        .cpi_x = 0x20,  // CPI = 0x20 * 60 = 1920
        .cpi_y = 0x20,
        .use_12bit_format = true  // 使用12位数据格式(根据FAE例程)
    };

    // 初始化MOT600传感器
    esp_err_t ret = mot600_init(&mot600_config, &g_mot600_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "MOT600初始化失败: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "传感器初始化成功!");

#ifdef POLLING_MODE
    // 纯轮询模式: 启用定时器
    ESP_LOGI(TAG, "使用轮询模式 (定时器周期: 10ms)");
    ret = init_polling_timer();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "定时器初始化失败: %s", esp_err_to_name(ret));
        return;
    }
    esp_timer_start_periodic(g_polling_timer, 10000);  // 10ms
#endif

#ifdef INT_PLUS_POLLING_MODE
    // 中断+轮询模式
    ESP_LOGI(TAG, "使用中断+轮询模式");

    // 初始化定时器
    ret = init_polling_timer();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "定时器初始化失败: %s", esp_err_to_name(ret));
        return;
    }

    // 初始化GPIO中断
    ret = init_gpio_interrupt();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO中断初始化失败: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "中断响应已启用,等待运动检测...");
#endif

    ESP_LOGI(TAG, "开始监测运动数据...\n");

    // 主循环: 执行其他任务
    while (1) {
        ESP_LOGI(TAG, "MCU运行中...");
        vTaskDelay(pdMS_TO_TICKS(5000));  // 5秒打印一次状态
    }

    // 清理资源(在实际应用中,如果有退出逻辑,可以在这里调用)
    // esp_timer_stop(g_polling_timer);
    // esp_timer_delete(g_polling_timer);
    // mot600_deinit(g_mot600_handle);
}