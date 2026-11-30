# c3-nfc-bridge

ESP32-C3 + PN5180 的 SPI 桥固件：树莓派通过 USB 串口发命令，C3 负责 PN5180 的
CS/BUSY 时序，把 PN5180 当成"远程 SPI 外设"用。

## 接线（ESP32-C3 SuperMini → PN5180 模块）

| PN5180 | C3 | 说明 |
|---|---|---|
| VCC | **5V** | RF 功放靠它，3.3V 会明显弱 |
| GND | GND | 共地 |
| MISO | GPIO5 | |
| MOSI | GPIO6 | |
| SCK | GPIO4 | |
| NSS | GPIO7 | 由固件手动控制 |
| BUSY | GPIO10 | 输入 |
| RST | GPIO3 | 输出（NRSTPD） |

## 帧协议

主机 → C3：`0xA5 | cmd | len | payload`
C3 → 主机：`0xA5 | cmd|0x80 | len | payload`

| cmd | 含义 | 载荷 | 应答 |
|---|---|---|---|
| 0x01 | PING | — | [ver_hi, ver_lo] |
| 0x02 | STAT | — | [busy, rst, speed(4B LE)] |
| 0x10 | XFER_W | 要发送的字节 | [status] |
| 0x11 | XFER_R | （len=要读的字节数） | [status, data...] |
| 0x12 | DELAY | u16 LE 毫秒 | [0] |
| 0x13 | RST | 0/1 | [0] |
| 0x14 | RESET_PULSE | — | [0] |
| 0x15 | SET_SPEED | u32 LE Hz | [0/1] |

status：0=ok，1=前置 BUSY 超时，2=SPI 错误，3=发送后 BUSY 未起来。

## 构建

GitHub Actions（`espressif/idf:release-v5.3` 容器）→ `merged-binary.bin` → Release `fw-latest`。
