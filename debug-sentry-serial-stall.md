[OPEN] sentry-serial-stall

## 背景
- 现象：`sentry_bp_debug` 启动后只看到 ROS2 节点日志，看不到期望中的串口相关日志。
- 目标：定位问题在 `SentrySerialDriver` 启动、串口接收、协议解码、还是帧校验/分类阶段。

## 初始假设
1. `SentrySerialDriver` 构造阶段未正常走完，程序卡在首帧四元数等待前后。
2. 串口线程已经启动，但 `receive()` 一直返回 0，没有实际收到字节流。
3. 已收到字节流，但 `FrameDecoder` 没有成功吐出完整帧。
4. 已吐出帧，但帧类型、长度或 CRC 不符合预期，导致被 `classify()` 丢弃。
5. 已进入 `handle_sentry_gimbal_msg()`，但四元数非法或日志节流位置不对，导致你看不到关键输出。

## 计划
- 先只加插桩日志，不改业务逻辑。
- 日志覆盖：构造入口、线程启动、每秒接收统计、解码统计、分类命中、丢弃原因。
- 复现后根据证据收窄范围，再决定是否需要进一步修复。

## 本次证据
- 运行输出出现：
  - `[SentrySerialDriver] ctor enter, config_path=configs/sentry.yaml`
  - `[SentrySerialDriver] config loaded, serial_device_name=<auto>, baudrate=2000000`
  - `[SentrySerialDriver] Port created, opening CH343...`
  - `ch343: no available serial device, candidates=[/dev/ttyCH343USB0, /dev/ttyCH343USB1, /dev/ttyCH343USB2], retry_count=1`
  - `[SentrySerialDriver] Failed to open CH343 port.`

## 假设结论
1. `SentrySerialDriver` 构造阶段未正常走完，卡在首帧四元数等待前后。
   - 否。构造已经进入到 `open_port()` 前。
2. 串口线程已经启动，但 `receive()` 一直返回 0，没有实际收到字节流。
   - 否。线程尚未启动到接收阶段。
3. 已收到字节流，但 `FrameDecoder` 没有成功吐出完整帧。
   - 否。尚未进入解码阶段。
4. 已吐出帧，但帧类型、长度或 CRC 不符合预期，导致被 `classify()` 丢弃。
   - 否。尚未进入分类阶段。
5. 已进入 `handle_sentry_gimbal_msg()`，但四元数非法或日志节流位置不对。
   - 否。尚未进入消息处理阶段。

## 当前结论
- 根因已定位：问题发生在 `CH343` 端口打开阶段，当前没有命中任何可用设备节点。
- 当前更像是设备节点不存在 / 名称不对 / 权限问题，而不是协议格式问题。
