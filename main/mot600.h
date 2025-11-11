/**
 * @file mot600.h
 * @brief MOT600光学追踪传感器驱动头文件
 *
 * 支持3线SPI接口通信
 */

#ifndef MOT600_H
#define MOT600_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// MOT600寄存器地址定义
#define MOT600_REG_PID1           0x00  // 产品ID1 (0x58)
#define MOT600_REG_PID2           0x01  // 产品ID2 (0x59)
#define MOT600_REG_MOTION_STATUS  0x02  // 运动状态寄存器
#define MOT600_REG_DELTA_X        0x03  // X轴位移寄存器
#define MOT600_REG_DELTA_Y        0x04  // Y轴位移寄存器
#define MOT600_REG_SLEEP_MODE     0x05  // 睡眠模式寄存器
#define MOT600_REG_CPI_X          0x0D  // X轴CPI设置
#define MOT600_REG_CPI_Y          0x0E  // Y轴CPI设置
#define MOT600_REG_DELTA_XY_HI    0x12  // Delta_X和Delta_Y高4位(12位模式)
#define MOT600_REG_FORMAT_OPTION  0x19  // 数据格式选项

// 运动状态寄存器位定义
#define MOT600_MOTION_BIT         (1 << 7)  // 运动检测位
#define MOT600_DYOVF_BIT          (1 << 4)  // Delta Y溢出位
#define MOT600_DXOVF_BIT          (1 << 3)  // Delta X溢出位

// 睡眠模式定义
#define MOT600_MODE_RUN           0x01  // 运行模式
#define MOT600_MODE_SLEEP         0x12  // 睡眠模式
#define MOT600_MODE_DEEP_SLEEP    0x1C  // 深度睡眠模式
#define MOT600_MODE_DISABLE_SLEEP 0x01  // 禁用睡眠,保持运行模式

// 数据格式
#define MOT600_FORMAT_8BIT        0x00  // 8位数据格式
#define MOT600_FORMAT_12BIT       0x04  // 12位数据格式

// SPI操作位
#define MOT600_SPI_WRITE          0x80  // 写操作(bit 7 = 1)
#define MOT600_SPI_READ           0x00  // 读操作(bit 7 = 0)
#define MOT600_SPI_ADDR_MASK      0x7F  // 地址掩码

// 产品ID
#define MOT600_PID1_VALUE         0x58
#define MOT600_PID2_VALUE         0x59

// 其他寄存器地址
#define MOT600_REG_RESET          0x06  // 软件复位寄存器
#define MOT600_REG_WRITE_PROTECT  0x09  // 写保护寄存器
#define MOT600_REG_READ_PROTECT   0x6D  // 读保护寄存器
#define MOT600_REG_SPI_MODE       0x46  // SPI模式寄存器(2线模式配置)

// 保护配置值
#define MOT600_WRITE_PROTECT_DISABLE  0xA5  // 禁用写保护
#define MOT600_WRITE_PROTECT_ENABLE   0x00  // 启用写保护
#define MOT600_READ_PROTECT_DISABLE   0x39  // 禁用读保护
#define MOT600_SPI_2WIRE_MODE         0x34  // 2线SPI模式
#define MOT600_SOFTWARE_RESET         0x91  // 软件复位命令

/**
 * @brief MOT600传感器配置结构体
 */
typedef struct {
    spi_host_device_t spi_host;    // SPI主机
    int pin_ncs;                   // 片选引脚(低电平有效)
    int pin_sclk;                  // SPI时钟引脚
    int pin_sdio;                  // SPI双向数据引脚
    int pin_mot;                   // 运动检测中断引脚(可选,设为-1表示不使用)
    uint32_t spi_clock_speed_hz;   // SPI时钟频率
    uint8_t cpi_x;                 // X轴CPI值 (推荐范围: 0x0D~0x43, 即780~4020 CPI)
    uint8_t cpi_y;                 // Y轴CPI值
    bool use_12bit_format;         // 是否使用12位数据格式
} mot600_config_t;

/**
 * @brief MOT600传感器句柄
 */
typedef struct mot600_dev_t* mot600_handle_t;

/**
 * @brief MOT600运动数据结构体
 */
typedef struct {
    int16_t delta_x;               // X轴位移
    int16_t delta_y;               // Y轴位移
    bool motion_detected;          // 是否检测到运动
    bool overflow_x;               // X轴数据溢出标志
    bool overflow_y;               // Y轴数据溢出标志
} mot600_motion_data_t;

/**
 * @brief 初始化MOT600传感器
 *
 * @param config 传感器配置参数
 * @param out_handle 返回的传感器句柄
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 *     - ESP_ERR_NO_MEM: 内存不足
 *     - ESP_FAIL: 初始化失败
 */
esp_err_t mot600_init(const mot600_config_t *config, mot600_handle_t *out_handle);

/**
 * @brief 反初始化MOT600传感器
 *
 * @param handle 传感器句柄
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_deinit(mot600_handle_t handle);

/**
 * @brief 读取传感器寄存器
 *
 * @param handle 传感器句柄
 * @param reg_addr 寄存器地址
 * @param data 读取的数据
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 *     - ESP_FAIL: 读取失败
 */
esp_err_t mot600_read_reg(mot600_handle_t handle, uint8_t reg_addr, uint8_t *data);

/**
 * @brief 写入传感器寄存器
 *
 * @param handle 传感器句柄
 * @param reg_addr 寄存器地址
 * @param data 要写入的数据
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 *     - ESP_FAIL: 写入失败
 */
esp_err_t mot600_write_reg(mot600_handle_t handle, uint8_t reg_addr, uint8_t data);

/**
 * @brief 读取产品ID
 *
 * @param handle 传感器句柄
 * @param pid1 返回PID1的值
 * @param pid2 返回PID2的值
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_read_product_id(mot600_handle_t handle, uint8_t *pid1, uint8_t *pid2);

/**
 * @brief 读取运动数据
 *
 * @param handle 传感器句柄
 * @param motion_data 返回的运动数据结构体
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_read_motion_data(mot600_handle_t handle, mot600_motion_data_t *motion_data);

/**
 * @brief 设置CPI分辨率
 *
 * @param handle 传感器句柄
 * @param cpi_x X轴CPI值 (实际CPI = cpi_x * 60)
 * @param cpi_y Y轴CPI值 (实际CPI = cpi_y * 60)
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_set_cpi(mot600_handle_t handle, uint8_t cpi_x, uint8_t cpi_y);

/**
 * @brief 设置睡眠模式
 *
 * @param handle 传感器句柄
 * @param mode 睡眠模式值
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_set_sleep_mode(mot600_handle_t handle, uint8_t mode);

/**
 * @brief 设置数据格式(8位或12位)
 *
 * @param handle 传感器句柄
 * @param use_12bit true表示使用12位格式,false表示使用8位格式
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_set_data_format(mot600_handle_t handle, bool use_12bit);

/**
 * @brief 强制清除MOT中断信号
 *
 * @param handle 传感器句柄
 * @return
 *     - ESP_OK: 成功
 *     - ESP_ERR_INVALID_ARG: 无效参数
 */
esp_err_t mot600_force_clear_interrupt(mot600_handle_t handle);

/**
 * @brief 数据合成函数(将12位补码数据合成为有符号整数)
 *
 * @param original_dx 低8位的dx数据
 * @param original_dy 低8位的dy数据
 * @param high_bit 12位模式下高4位的dx/dy数据
 * @param dx 合成后的dx数据
 * @param dy 合成后的dy数据
 */
void mot600_data_synthesis(uint8_t original_dx, uint8_t original_dy, uint8_t high_bit,
                           int16_t* dx, int16_t* dy);

#ifdef __cplusplus
}
#endif

#endif // MOT600_H
