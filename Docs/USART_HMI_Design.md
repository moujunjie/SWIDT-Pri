# USART HMI 设计说明

本文件对应原边工程 `SWPDT_PRI` 的串口屏页面设计。

## 1. 串口参数

- 串口: `USART3`
- 波特率: `115200`
- 数据位: `8`
- 停止位: `1`
- 校验: `None`

屏幕接收 MCU 指令遵循 `USART HMI` 标准格式:

- 所有指令为 ASCII 文本
- 指令结束符固定为 `0xFF 0xFF 0xFF`

## 2. 页面结构

建议建立一个主页面 `page0`，页面 ID 为 `0`。

页面控件命名建议如下:

- `tTitle`: 标题, 文本固定 `WPT Primary`
- `tPriV`: 原边电压
- `tPriI`: 原边电流
- `tPriT`: 原边温度
- `tSecV`: 副边电压
- `tSecI`: 副边电流
- `tSecT`: 副边温度
- `tLink`: 通信状态
- `tRun`: 工作状态
- `tTxText`: 本地发送文本显示
- `tRxText`: 接收文本显示
- `tCmd`: 键盘输入框
- `bSend`: 发送按钮
- `bStart`: 启动按钮
- `bStop`: 停止按钮
- `bDebug`: 调试模式切换按钮
- `bDemo`: 演示模式切换按钮

## 3. MCU 到屏幕的更新方式

MCU 固件已经按以下格式刷新页面:

- `page 0`
- `tPriV.txt="xx.xxV"`
- `tPriI.txt="x.xxxA"`
- `tPriT.txt="xx.xC"`
- `tSecV.txt="xx.xxV"`
- `tSecI.txt="x.xxxA"`
- `tSecT.txt="xx.xC"`
- `tLink.txt="ONLINE"` 或 `OFFLINE`
- `tRun.txt="CHARGING"` 或 `STOP`
- `tTxText.txt="..."`
- `tRxText.txt="..."`

因此控件名必须与本文件保持一致。

## 4. 屏幕到 MCU 的发送格式

固件当前把串口屏输入当作 ASCII 行文本处理，推荐屏幕按钮事件直接发送以下字符串:

- 文本发送: `TXT=<用户输入内容>\r\n`
- 启动功率: `CTRL=1\r\n`
- 停止功率: `CTRL=0\r\n`
- 切换调试模式: `DEBUG=TOGGLE\r\n`
- 明确进入调试模式: `DEBUG=1\r\n`
- 明确退出调试模式: `DEBUG=0\r\n`
- 切换演示模式: `DEMO=TOGGLE\r\n`
- 明确进入演示模式: `DEMO=1\r\n`
- 明确退出演示模式: `DEMO=0\r\n`

MCU 会忽略 `0xFF` 结尾和不可打印字符，因此可以直接使用 `prints` 指令发送。

## 5. 建议事件脚本

### 5.1 页面预初始化事件

```text
tTitle.txt="WPT Primary"
tPriV.txt="--"
tPriI.txt="--"
tPriT.txt="--"
tSecV.txt="--"
tSecI.txt="--"
tSecT.txt="--"
tLink.txt="BOOT"
tRun.txt="INIT"
tTxText.txt="--"
tRxText.txt="--"
tCmd.txt=""
```

### 5.2 发送按钮 `bSend` 释放事件

推荐脚本:

```text
prints "TXT=",4
prints tCmd.txt,48
printh 0D 0A
```

如果软件版本对 `prints tCmd.txt,48` 支持不好，可以改成:

```text
covx tCmd.txt,tTxText.txt,0,0
prints "TXT=",4
prints tTxText.txt,48
printh 0D 0A
```

### 5.3 启动按钮 `bStart` 释放事件

```text
prints "CTRL=1",6
printh 0D 0A
```

### 5.4 停止按钮 `bStop` 释放事件

```text
prints "CTRL=0",6
printh 0D 0A
```

### 5.5 调试按钮 `bDebug` 释放事件

```text
prints "DEBUG=TOGGLE",12
printh 0D 0A
```

### 5.6 演示按钮 `bDemo` 释放事件

```text
prints "DEMO=TOGGLE",11
printh 0D 0A
```

## 6. 键盘建议

`D:\\USART HMI\\keyboardch` 下已经存在分辨率分类键盘资源，建议根据屏幕分辨率选择对应目录，例如:

- `480320`
- `800480`

最简单的方式:

- `tCmd` 设为可编辑文本框
- 点击 `tCmd` 时弹出系统键盘
- 输入完成后由 `bSend` 统一发送

## 7. 注意事项

- 当前 MCU 固件默认开机即启动 `PA7` 继电器和 `TIM1` 的 200kHz PWM。如果你上电调试时想先不启功率，可把 `swpdt_config.h` 中 `SWPDT_BOOT_START_ENABLED` 改为 `0`。
- 调试按钮发送的是 `DEBUG=TOGGLE`，MCU 会把它当成“切换命令”而不是“赋值命令”，所以按一次进入 debug，再按一次就会退出 debug。
- 演示按钮发送的是 `DEMO=TOGGLE`，MCU 会把它当成“切换命令”，所以按一次进入演示模式，再按一次就会退出演示模式。
- 演示模式下，原边和副边的电压/电流显示改为模拟数据，原边真实功率输出保持关闭，但通信链路和开始/停止充电状态联动仍然有效。
- 调试模式下，`PB6` 会从 `USART1_TX` 临时切换成 `TIM4_CH1`，输出 `20kHz`、`50%` 占空比 PWM。因此调试模式期间原副边 `USART1` 正常通信会暂停。
- 原边 `tRun` 的显示优先级为：本地 `DEBUG` > 对端 `DEBUG` > `CHARGING/STOP`。
- 电压换算、电流零点和 NTC 参数已经按原理图默认值写入，首次上板后建议用万用表和温度计做一次标定。
- 若后续副边也使用相同协议，建议直接复用 `swpdt_protocol.[ch]` 的帧格式。
