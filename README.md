# 基于 FreeRTOS 的环境监测与华为云 IoTDA 物联网终端

> 一个基于 **STM32F407ZET6 + FreeRTOS + ESP8266** 的环境监测节点，采集温湿度与光照强度，通过手写 MQTT 客户端上报至华为云 IoTDA，实现云端属性可视化、心跳保活与断线自动重连。

---

## ⚠️ 开源前必读：敏感信息脱敏

本仓库为学习记录，**公开前请务必替换以下真实凭据**：

| 位置 | 内容 | 处理方式 |
|---|---|---|
| `HARDWARE/mqtt.h` 第 14-17 行 | `CLIENT` / `USERNAME` / `PASSWD` / `TOPIC`（华为云设备 ID 与密钥） | 替换为 `"YOUR_DEVICE_ID"`、`"YOUR_DEVICE_SECRET"` |
| `USER/main.c` `mqtt_Start()` 中的 `AT+CWJAP` | WiFi 名称与密码 | 替换为 `"YOUR_WIFI_SSID"` / `"YOUR_WIFI_PASSWORD"` |

> 真实密钥一旦提交到公开仓库，可能被自动扫描程序盗用并产生云资源费用。

---

## 一、项目功能

- 三个 FreeRTOS 任务并发运行：ADC 采集光照、DHT11 采集温湿度、MQTT 通信上报
- 每 5 秒通过 ESP8266 将 `temp` / `humi` / `light` 上报到华为云 IoTDA
- 手写 MQTT 3.1.1 客户端，不依赖第三方 MQTT 库
- PINGREQ / PINGRESP 心跳保活，检测连接存活状态
- 断线自动重连：通过 AT 指令重建 TCP 透传连接
- 互斥锁保护全局收发缓冲区，避免多任务并发改写导致报文错乱

---

## 二、硬件平台与引脚连接

### 2.1 主控

| 项目 | 参数 |
|---|---|
| MCU | STM32F407ZET6（Cortex-M4 @ 168MHz） |
| 系统时钟 | 168MHz（HSE 8MHz → PLL M=8, N=336, P=2） |
| 调度器 | FreeRTOS |
| 开发工具 | Keil MDK 5 |

### 2.2 引脚分配表

| 模块 | 引脚 | 配置 | 说明 |
|---|---|---|---|
| **光照传感器** | `PA0` | ADC1_IN0，模拟输入 | 光敏电阻分压接入 ADC1 通道 0，12 位分辨率（0~4095） |
| **DHT11 温湿度** | `PB9` | 单总线（输入/输出动态切换） | 数据线，需接 4.7kΩ 上拉电阻 |
| **ESP8266 WiFi** | `PB10` (TX) / `PB11` (RX) | USART3，115200bps | AT 指令 + 透明传输模式 |
| **调试串口** | `PA9` (TX) / `PA10` (RX) | USART1，115200bps | 连接电脑串口助手，打印传感器数据与连接状态 |

### 2.3 接线示意

```
STM32F407ZET6              外设
─────────────────────────────────────────
PA0  (ADC1_IN0)  ←── 光敏电阻分压电路
PB9  (GPIO)      ←→ DHT11 DATA（上拉 4.7kΩ）
PB10 (USART3_TX) ──→ ESP8266 RX
PB11 (USART3_RX) ←── ESP8266 TX
PA9  (USART1_TX) ──→ USB-TTL TX（电脑 RX）
PA10 (USART1_RX) ←── USB-TTL RX（电脑 TX）
GND              ──→ 各模块 GND（共地）
```

> **注意**：ESP8266 使用 3.3V 电平，请勿直接接 5V；确保 STM32 与 ESP8266 共地。

---

## 三、工程结构

```
13-FreeRTOS环境监控 - 副本/
├── USER/
│   ├── main.c              # 主程序：任务创建、MQTT 客户端、心跳与重连
│   ├── FreeRTOSConfig.h    # FreeRTOS 配置（tick 频率、优先级等）
│   ├── stm32f4xx_it.c      # 中断服务函数
│   └── pro.uvprojx         # Keil 工程文件
├── HARDWARE/
│   ├── adc.c / adc.h       # ADC1 驱动（PA0 光照采集）
│   ├── DHT11.c / DHT11.h   # DHT11 单总线驱动（PB9）
│   ├── uart.c / uart.h     # USART1/3 驱动（含发送函数）
│   ├── delay.c / delay.h   # 基于 SysTick 的 us/ms 延时
│   └── mqtt.c / mqtt.h     # MQTT 凭据与报文辅助宏
├── SYSTEM/                 # 时钟系统配置（system_stm32f4xx.c）
├── CMSIS/                  # Cortex-M4 内核支持
├── DVICE_LIB/              # STM32F4 标准外设库
├── FreeRTOS_SOURCE/        # FreeRTOS 内核源码
├── FreeRTOS_PORTABLE/      # FreeRTOS 移植层（Keil/M4）
└── FreeRTOS_INCLUDE/       # FreeRTOS 头文件
```

---

## 四、代码解析

### 4.1 全局变量与资源

```c
uint8_t  sendbuf[1024];   // MQTT 报文发送缓冲区
uint32_t sendcont;        // 发送缓冲区已用长度
uint8_t  revbuf[512];     // ESP8266 响应接收缓冲区（中断写入）
uint32_t revcnt;          // 接收缓冲区已用长度
uint8_t  temp, humi;      // DHT11 温湿度
uint32_t light;           // 光照 ADC 值
bool     Is_Net_Connect;  // 网络连接状态标志（状态机）
SemaphoreHandle_t xBufMutex;  // 保护 sendbuf/revbuf 的互斥锁
```

### 4.2 FreeRTOS 任务

| 任务函数 | 优先级 | 周期 | 功能 |
|---|---|---|---|
| `ADC_Start()` | 3 | 5s | 软件触发 ADC1 转换，读取光照值并通过 USART1 打印 |
| `DHT11_Start()` | 2 | 5s | 读取 DHT11 温湿度并通过 USART1 打印 |
| `mqtt_Start()` | 1 | 5s | 网络状态机：未连接时执行 AT 配网+MQTT 连接；已连接时上报数据+心跳检测 |

- 互斥锁 `xBufMutex` 在 `main()` 中通过 `xSemaphoreCreateMutex()` 创建，用于保护全局收发缓冲区。
- 调度器由 `vTaskStartScheduler()` 启动。

### 4.3 MQTT 报文（手写实现）

**CONNECT 报文**（`mqtt_connect()`）：
- 固定报头 `0x10` + 剩余长度（变长编码）
- 可变报头：`00 04 MQTT` + 协议级别 `0x04` + 连接标志 `0xc2`（用户名+密码+清除会话）+ KeepAlive `0x006E`（110s）
- 有效载荷：Client ID / Username / Password（长度前缀 + 内容）
- 发送后等待 CONNACK（`20 02 xx yy`），`yy == 0` 表示连接成功

**PUBLISH 报文**（`mqtt_data()`）：
- 固定报头 `0x30`（QoS0）+ 剩余长度
- 可变报头：Topic 长度 + Topic（`$oc/devices/.../sys/properties/report`）
- 有效载荷：JSON 格式属性数据
```json
{"services":[{"service_id":"dht11","properties":{"temp":25,"humi":60,"light":1854}}]}
```

**PINGREQ 心跳**（`mqtt_Start()` 状态机）：
- 发送 `C0 00`，等待 PINGRESP `D0 00`
- 收到 → 打印 `keep connecting`，保持连接
- 未收到 → 打印 `connecting faild`，将 `Is_Net_Connect` 置 false 触发重连

### 4.4 断线重连状态机

```c
void mqtt_Start(void *arg) {
    while (1) {
        if (!Is_Net_Connect) {           // 未连接：重建连接
            +++ → AT+CWMODE → AT+CWJAP → AT+CIPSTART
            → AT+CIPMODE=1 → AT+CIPSEND → mqtt_connect()
            if (成功) Is_Net_Connect = true;
            else continue;
        } else {                          // 已连接：上报 + 心跳
            mqtt_data();                  // 上报数据
            vTaskDelay(5000);
            发送 PINGREQ;
            if (收到 PINGRESP) continue;
            else Is_Net_Connect = false;  // 触发重连
        }
    }
}
```

### 4.5 中断接收

```c
void USART3_IRQHandler(void) {
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
        revbuf[revcnt++] = USART_ReceiveData(USART3);
}
```
> ESP8266 的 AT 响应与 MQTT 报文通过 USART3 中断逐字节存入 `revbuf`。

---

## 五、编译与运行

1. 用 Keil MDK 5 打开 `USER/pro.uvprojx`
2. 编译工程（Build / Rebuild）
3. 通过 ST-Link / J-Link 下载到 STM32F407ZET6
4. 用串口助手连接 USART1（115200bps）观察传感器数据与连接状态
5. 在华为云 IoTDA 控制台查看设备属性上报

**预期串口输出**：
```
val = 1854
temp = 25 , humi = 60
connected
keep connecting
```

---

## 六、已知问题与改进方向

> 本项目为学习记录，以下为后续可优化点：

- 互斥锁 `xBufMutex` 已创建，但部分 `mqtt_data` / `mqtt_connect` 调用点尚未完整包裹 `xSemaphoreTake/Give`
- `USART3_IRQHandler` 写入 `revbuf` 时缺少边界检查（`revcnt < 512`），极端情况下可能越界
- `delay_ms()` 为阻塞式延时，在 FreeRTOS 中建议改用 `vTaskDelay()`
- `service_id` 需与华为云产品模型定义一致，否则属性上报会被平台丢弃

---

## 七、 License

Copyright (c) 2026 Yan Jin

Released under the MIT License.
