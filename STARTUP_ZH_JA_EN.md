# Nero 双臂快速启动 / Nero 双腕クイックスタート / Nero Dual-Arm Quick Start

## 中文

### 原理

使用相机录制人体动作，通过算法生成并记录相应的机械臂关节位置，再将这些位置
按顺序发送给机械臂，使机械臂复现录制的动作。

### 启动实机

```bash
cd /home/techshare/demo_ws/src/nero-demo-dance-RTJ
./run.sh
```

输入方式：

```text
1：键盘设备 /dev/input/event3
2：X11 / NoMachine
```

默认配置为左臂 `can1`、右臂 `can0`、波特率 `1000000`、动作组 `0`。

> 默认会使能机械臂并执行真实动作，启动前必须清空机械臂周围空间。

### 重要：确认 CAN 顺序

系统重启或重新插拔 USB-CAN 后，`can0` 和 `can1` 可能对调。每次启动实机前
必须确认左右机械臂对应的 CAN 接口。

当前 [run.sh](./run.sh) 默认参数：

```bash
left_can_interface:=can1
right_can_interface:=can0
```

如果左右臂反了，请在 `run.sh` 中对调为：

```bash
left_can_interface:=can0
right_can_interface:=can1
```

修改后先运行 dry-run：

```bash
./run.sh mode:=real execute_motion:=false
```

### 启动仿真

```bash
NERO_INPUT_BACKEND=x11 DISPLAY=:0 ./run.sh \
  mode:=sim execute_motion:=false
```

### 停止

在运行终端按 `Ctrl+C`。

---

## 日本語

### 原理

カメラで人の動作を撮影し、アルゴリズムで対応するロボットアームの関節位置を
生成・記録します。その位置を順番にロボットアームへ送信し、撮影した動作を
再現します。

### 実機の起動

```bash
cd /home/techshare/demo_ws/src/nero-demo-dance-RTJ
./run.sh
```

入力方式を選択します：

```text
1：キーボードデバイス /dev/input/event3
2：X11 / NoMachine
```

デフォルト設定は、左腕 `can1`、右腕 `can0`、ビットレート `1000000`、
動作グループ `0` です。

> デフォルトではロボットアームを有効化し、実際に動作させます。起動前に
> ロボットアームの周囲を必ず空けてください。

### 重要：CAN の順番を確認

システムの再起動や USB-CAN の再接続後、`can0` と `can1` が入れ替わる場合が
あります。実機を起動する前に、左右のロボットアームと CAN の対応を必ず確認
してください。

現在の [run.sh](./run.sh) のデフォルト設定：

```bash
left_can_interface:=can1
right_can_interface:=can0
```

左右が逆の場合、`run.sh` を次のように変更します：

```bash
left_can_interface:=can0
right_can_interface:=can1
```

変更後、最初に dry-run を実行します：

```bash
./run.sh mode:=real execute_motion:=false
```

### シミュレーションの起動

```bash
NERO_INPUT_BACKEND=x11 DISPLAY=:0 ./run.sh \
  mode:=sim execute_motion:=false
```

### 停止

実行中のターミナルで `Ctrl+C` を押します。

---

## English

### Principle

A camera records a human movement. An algorithm generates and records the
corresponding robot-arm joint positions. These positions are then sent to the
robot arms in sequence to reproduce the recorded movement.

### Start the real arms

```bash
cd /home/techshare/demo_ws/src/nero-demo-dance-RTJ
./run.sh
```

Select the input method:

```text
1: Keyboard device /dev/input/event3
2: X11 / NoMachine
```

The defaults are left arm `can1`, right arm `can0`, bitrate `1000000`, and
dance group `0`.

> The default configuration enables and moves the physical arms. Clear the
> entire arm workspace before starting.

### Important: verify the CAN order

After a system restart or USB-CAN reconnection, `can0` and `can1` may be
swapped. Always verify which CAN interface controls each arm before starting.

Current defaults in [run.sh](./run.sh):

```bash
left_can_interface:=can1
right_can_interface:=can0
```

If the arms are reversed, change `run.sh` to:

```bash
left_can_interface:=can0
right_can_interface:=can1
```

Run a dry-run after changing the mapping:

```bash
./run.sh mode:=real execute_motion:=false
```

### Start the simulation

```bash
NERO_INPUT_BACKEND=x11 DISPLAY=:0 ./run.sh \
  mode:=sim execute_motion:=false
```

### Stop

Press `Ctrl+C` in the running terminal.

