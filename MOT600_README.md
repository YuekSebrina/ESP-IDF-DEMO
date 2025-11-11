# MOT600光学追踪传感器驱动

## 概述

这是一个用于ESP-IDF的MOT600光学追踪传感器驱动程序。MOT600是一个低功耗的光学追踪传感器,采用3线SPI接口通信。

## 特性

- ✅ 支持3线SPI接口通信
- ✅ 8位和12位数据格式可选
- ✅ 可配置CPI分辨率(780~4020 CPI)
- ✅ 运动检测和数据溢出标志
- ✅ 支持睡眠模式和深度睡眠模式
- ✅ 可选的运动检测中断引脚

## 硬件连接

### 引脚定义

| MOT600引脚 | ESP32引脚 | 说明 |
|----------|---------|------|
| NCS (Pin 1) | GPIO 5 | 片选引脚(低电平有效) |
| MOT (Pin 2) | GPIO 21 | 运动检测中断引脚(可选) |
| SDIO (Pin 3) | GPIO 19 | SPI数据输入/输出(双向) |
| SCLK (Pin 4) | GPIO 18 | SPI时钟 |
| LDP (Pin 5) | 3.3V + 470Ω电阻 | VCSEL激光驱动 |
| GND (Pin 6) | GND | 地 |
| VDD (Pin 7) | 1.8V或3.3V + 4.7µF电容 | 数字电源 |
| AVDD (Pin 8) | 1.8V或3.3V + 4.7µF电容 | 模拟电源 |

### 电路参考

根据数据手册:
- VDD和AVDD可以使用1.7~1.9V或2.7~3.6V供电
- 每个电源引脚需要连接4.7µF去耦电容到地
- LDP引脚需要通过470Ω电阻连接到VDD
- MCU的IO电平必须与VDD电平一致

## 软件使用

### 1. 配置传感器

```c
#include "mot600.h"

// 配置参数
mot600_config_t config = {
    .spi_host = SPI2_HOST,
    .pin_ncs = 5,              // 片选引脚
    .pin_sclk = 18,            // SPI时钟引脚
    .pin_sdio = 19,            // SPI数据引脚
    .pin_mot = 21,             // 运动检测引脚(-1表示不使用)
    .spi_clock_speed_hz = 1000000,  // 1MHz SPI时钟
    .cpi_x = 0x20,             // X轴CPI: 0x20 * 60 = 1920
    .cpi_y = 0x20,             // Y轴CPI: 0x20 * 60 = 1920
    .use_12bit_format = false  // 使用8位数据格式
};
```

### 2. 初始化传感器

```c
mot600_handle_t handle;
esp_err_t ret = mot600_init(&config, &handle);
if (ret != ESP_OK) {
    ESP_LOGE(TAG, "初始化失败: %s", esp_err_to_name(ret));
    return;
}
```

### 3. 读取运动数据

```c
mot600_motion_data_t motion_data;

while (1) {
    ret = mot600_read_motion_data(handle, &motion_data);
    if (ret == ESP_OK && motion_data.motion_detected) {
        printf("ΔX=%d, ΔY=%d\n",
               motion_data.delta_x,
               motion_data.delta_y);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
}
```

### 4. 其他功能

#### 读取产品ID

```c
uint8_t pid1, pid2;
mot600_read_product_id(handle, &pid1, &pid2);
// 正常情况: pid1=0x58, pid2=0x59
```

#### 设置CPI分辨率

```c
// 设置CPI为1200 (0x14 * 60 = 1200)
mot600_set_cpi(handle, 0x14, 0x14);
```

#### 设置睡眠模式

```c
// 进入睡眠模式
mot600_set_sleep_mode(handle, MOT600_MODE_SLEEP);

// 进入深度睡眠模式
mot600_set_sleep_mode(handle, MOT600_MODE_DEEP_SLEEP);

// 保持运行模式(禁用睡眠)
mot600_set_sleep_mode(handle, MOT600_MODE_DISABLE_SLEEP);
```

#### 设置数据格式

```c
// 使用12位数据格式(范围: -2048~+2047)
mot600_set_data_format(handle, true);

// 使用8位数据格式(范围: -127~+127)
mot600_set_data_format(handle, false);
```

## API参考

### 数据结构

#### `mot600_config_t`
传感器配置结构体

#### `mot600_motion_data_t`
运动数据结构体:
- `delta_x`: X轴位移
- `delta_y`: Y轴位移
- `motion_detected`: 是否检测到运动
- `overflow_x`: X轴数据溢出标志
- `overflow_y`: Y轴数据溢出标志

### 主要函数

- `mot600_init()` - 初始化传感器
- `mot600_deinit()` - 反初始化传感器
- `mot600_read_motion_data()` - 读取运动数据
- `mot600_read_product_id()` - 读取产品ID
- `mot600_read_reg()` - 读取寄存器
- `mot600_write_reg()` - 写入寄存器
- `mot600_set_cpi()` - 设置CPI分辨率
- `mot600_set_sleep_mode()` - 设置睡眠模式
- `mot600_set_data_format()` - 设置数据格式

## 寄存器映射

| 地址 | 名称 | 默认值 | 说明 |
|-----|------|-------|------|
| 0x00 | PID1 | 0x58 | 产品ID 1 |
| 0x01 | PID2 | 0x59 | 产品ID 2 |
| 0x02 | Motion_Status | 0x07 | 运动状态 |
| 0x03 | Delta_X | 0x00 | X轴位移 |
| 0x04 | Delta_Y | 0x00 | Y轴位移 |
| 0x05 | Sleep_Mode | 0xB8 | 睡眠模式 |
| 0x0D | CPI_X | 0x20 | X轴CPI |
| 0x0E | CPI_Y | 0x20 | Y轴CPI |
| 0x12 | Delta_XY_Hi | 0x00 | Delta_X/Y高4位 |
| 0x19 | Format_Option | 0x00 | 数据格式选项 |

## 性能参数

### 功耗
- 工作模式: 0.6mA @ 1.8V, 1.2mA @ 3.3V
- 睡眠模式: 26µA @ 1.8V, 42µA @ 3.3V
- 深度睡眠: 11µA @ 1.8V, 16µA @ 3.3V
- 关断模式: 5µA @ 1.8V, 8µA @ 3.3V

### 分辨率
- 默认: 8.9 ± 0.8 counts/degree
- CPI范围: 780~4020 (可调)
- 每圈累积误差: < 2%

### 工作条件
- 工作温度: -25°C ~ +60°C
- 供电电压: 1.7~1.9V 或 2.7~3.6V
- SPI时钟: 最大2MHz

## 注意事项

1. **电源匹配**: MCU的IO电平必须与传感器VDD电平一致
2. **去耦电容**: VDD和AVDD引脚必须添加4.7µF去耦电容
3. **LDP电阻**: LDP引脚必须通过470Ω电阻连接到电源
4. **读取顺序**: 必须先读取Motion_Status寄存器,然后再读取Delta_X和Delta_Y
5. **SPI模式**: 使用SPI模式3 (CPOL=1, CPHA=1)
6. **3线SPI**: 这是3线SPI协议,SDIO为双向数据线

## 故障排除

### 问题: 读取产品ID失败
- 检查SPI引脚连接
- 确认电源电压正确
- 检查NCS片选引脚是否正常工作

### 问题: 检测不到运动
- 确认传感器已正确安装(距离旋转表面1.2~2.8mm)
- 检查旋转表面粗糙度(0.8~1.2mm)
- 确认传感器未进入睡眠模式

### 问题: 数据频繁溢出
- 增加数据读取频率
- 使用12位数据格式
- 降低移动速度

## 文件结构

```
main/
├── mot600.h          # 驱动头文件
├── mot600.c          # 驱动实现
├── main.c            # 示例程序
└── CMakeLists.txt    # 构建配置
```

## 编译和烧录

```bash
# 配置项目
idf.py menuconfig

# 编译
idf.py build

# 烧录
idf.py -p /dev/ttyUSB0 flash monitor
```

## 参考资料

- [MOT600产品数据手册](MOT600 Product Datasheet-2022120615(2).pdf)
- [ESP-IDF SPI Master驱动](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/spi_master.html)

## 许可证

本驱动程序遵循Google C++代码规范编写,使用UTF-8编码。

---

**版本**: 1.0
**日期**: 2025-11-10
**作者**: Claude Code
