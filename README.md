这是一个小车工程
## 工程结构

```text
Motor_Test/
├── Core/
│   ├── Inc/           # 头文件
│   ├── Src/           # 源码
│   └── Startup/       # 启动代码
├── Drivers/           # STM32 HAL 和 CMSIS
├── Motor_Test.ioc     # CubeMX 配置
└── STM32F103VETX_FLASH.ld  # 链接脚本
```## 调试接口

| 接口 | 引脚 | 用途 |
| --- | --- | --- |
| USART1 | `PA9` TX、`PA10` RX | 串口日志，115200、8N1 |
| SWD | `PA13` SWDIO、`PA14` SWCLK | ST-LINK 烧录和断点调试 |