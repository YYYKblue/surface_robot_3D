# 通用水下跟随协议 V1

普通黑色和蓝色水下机共用此接口，总线一次接入一台，水下机地址为 2。
本协议在 Nano 上执行；下位机共享 RS485 V4 / 0x42 不变。

## 只有一个入口

Nano 动作客户端 → `/under/follow/command` → `h7_rs485_bridge` 内的执行器 → 同一条共享 485 → 水下。
状态从 `/under/follow/status` 返回。两个 topic 均为 `std_msgs/msg/String`，内容为 JSON，使用默认 reliable、volatile QoS，不使用保留的运动指令。

单动作入口由现有 V4 桥在 `start_under:=true` 时提供，独立运行需要水下中位 ACK 和有效 IMU。

## 执行请求

先订阅状态。只有最新（建议不超过 300 ms）的状态 `ready=true` 时才提交，复制其中的 `session` 和 `next_command_id`。

```json
{"version":1,"op":"execute","session":"状态中的当前会话","command_id":1,"forward_ms":5000,"forward_speed_percent":20,"turn":"RIGHT_90","turn_speed_percent":15}
```

| 字段 | 类型 / 单位 | 约束 |
|---|---|---|
| version | 整数 | 固定 1 |
| op | 字符串 | execute |
| session | 字符串 | 当前水下控制会话；断线、抢占、停止或主站变化后重新读取 |
| command_id | uint32 | 1～4294967295，同会话递增，直接使用 next_command_id |
| forward_ms | 整数，毫秒 | 0～3600000；0 可用于只转弯 |
| forward_speed_percent | 整数，百分比 | 1～100；沿用该机型的速度语义 |
| turn | 枚举 | NONE / LEFT_90 / RIGHT_90 |
| turn_speed_percent | 整数，百分比 | 1～100 |

所有字段必填，拒绝未知字段、布尔值代替整数和非有限值。`forward_ms=0` 且 `turn=NONE` 为空动作，应使用 stop。

一条命令的含义：**前进指定时长 → 停车 → 可选左/右转 90° → 确认停车、航向稳定 → DONE**。
不转弯则前进后确认停车直接 DONE。新动作重新记录当时实际 IMU 航向；直行保向由水下固件完成。IMU 右转减小、左转增大，内部按 ±180° 环绕差计算。转向目标相对本条启动航向；到 ±3° 内且停车后稳定至少 400 ms、至少 3 个新 IMU 样本才完成。

同时只执行一条命令。执行中收到新的编号返回 REJECTED / BUSY，不排队；相同编号与相同参数返回 DUPLICATE，不重新执行、不清零计时，也不延长心跳。相同编号不同参数拒绝。旧编号拒绝。断线后不自动恢复；故障处理后读取新的会话再提交。

前进计时从板端确认 forward 及对应速度后开始，仅在连续新鲜确认期间累计。停车、转弯和等待确认不算前进时间。这里确认的是板端接收的目标，**不是编码器测得的运动时间或实际距离**；机械打滑和动力响应不在此协议内测量。

## 心跳和停止

执行期间发送递增 sequence 的心跳，建议 5 Hz。接受执行后首个心跳也需在 1 秒内到达。

```json
{"version":1,"op":"heartbeat","session":"同一会话","command_id":1,"sequence":1}
```

超过 1 秒没有新心跳则故障停车。重复/倒序心跳不能续期，超时后迟到心跳不能恢复动作。不要用重发 execute 代替心跳。

```json
{"version":1,"op":"stop","session":"该动作的 command_session","command_id":1}
```

stop 取消匹配动作并请求水下停车。CANCELLED/FAULT 表示执行器已撤销输出，不冒充机械停车已完成；检查水下回传。必要时可使用已有 `/under/stop`，不用知道动作编号。

水下遥控抢占、手动命令接管、IMU 无效、状态超过 300 ms 或被确认命令超过 400 ms、板端/总线会话变化、桥调度间隔超过 250 ms均终止动作。前进缺少确认或转向前 / 无转向的停车确认超时为 2 秒。转向连续 5 秒未改善或总计 30 秒失败，转向后的 VERIFY_TURN 停车和稳定确认也受这个 30 秒总时限约束。恢复条件后不会重放动作。

## 状态回报

状态约 20 Hz。上层必须检查本地接收时间及匹配的 `command_session`、`command_id`，不能只看最后的 DONE 字样。

| 字段 | 含义 |
|---|---|
| version / protocol_version | 跟随版本 1 / 总线版本 66（0x42） |
| session / next_command_id | 当前可用会话 / 建议下一编号 |
| command_session / command_id | 当前或最后一条动作的身份 |
| ready / active | 可接受新动作 / 正在执行 |
| phase | IDLE、FORWARD、STOP_BEFORE_TURN、TURNING、VERIFY_TURN、STOPPING、DONE、FAULT、CANCELLED |
| reason | 故障/取消原因；正常可为空 |
| result | 最近请求的 command_id、code、message；code 为 ACCEPTED、DUPLICATE、REJECTED、STOPPED |
| forward_ms / elapsed_ms / remaining_ms | 目标、已确认前进、剩余时间，ms |
| forward_speed_percent / turn / turn_speed_percent | 本次接受的参数 |
| initial_yaw_deg / target_yaw_deg / yaw_deg | 本条起始、转向目标、当前 IMU 航向；无目标为 null |
| imu_valid / imu_age_ms / ack_seq / model | 独立 IMU 有效性、年龄、板端确认序号、机型 |

`result=ACCEPTED` 仅表示接受，`phase=DONE` 才表示本条完成。其它错误请求的 REJECTED 不会停止已经正常执行的任务，应按 result.command_id 关联自己的请求。

## 双机巡游扩展

状态含 `coverage_follow_v1=true` 的桥支持两项可选扩展。直行动作处于 FORWARD 时，递增序号的心跳可带 `forward_ms`，它是本条动作更新后的总时长（毫秒），只能增加或保持相同，重复目标不会多加时间。开始停车后保留已确认的时长，由调用者根据 DONE 回报提交剩余时间。转角动作可指定 `turn=HEADING`、`forward_ms=0` 和 `target_yaw_deg`（当前水下 IMU 坐标系，−180° 至 180°）。沿用转向稳定确认、故障停车和原有心跳时限。原有 NONE 和左右 90° 动作仍按原字段调用。
