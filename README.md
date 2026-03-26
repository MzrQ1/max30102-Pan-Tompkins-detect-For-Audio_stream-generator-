# Biolid_s3 - ESP32-S3 实时心率监测系统

## 项目概述

基于 ESP32-S3 和 MAX30102 传感器的实时心率（HR）监测系统。通过处理 100Hz 采样率的反射式 PPG 信号，使用改进的 Pan-Tompkins 算法检测峰值，计算心跳间隔（IBI）和 SDNN（相邻间期标准差）来评估心率变异性（HRV）。

## 硬件配置

### MAX30102 传感器连接
- **I2C SDA**: GPIO17
- **I2C SCL**: GPIO18
- **I2C 地址**: 0x57
- **I2C 频率**: 400kHz
- **LED 电流**: 0x3F（50%）
- **红光波长**: ~660nm

### ESP32-S3 配置
- **芯片**: ESP32-S3
- **Flash**: 2MB
- **采样率**: 100Hz
- **SDNN 窗口**: 15 个 IBI 值
- **Pan-Tompkins 窗口**: 8 点

## 算法原理

### Pan-Tompkins 峰值检测算法

本系统采用改进的 Pan-Tompkins 算法进行 PPG 峰值检测，针对 MAX30102 传感器的红光信号特点进行了优化。算法流程如下：

```
原始 PPG 信号 (Red: ~2,820,000)
    ↓
┌─────────────────────────────┐
│  1. 高通滤波 (基线去除)     │
│  dc_estimate = 0.95*dc +     │
│                0.05*new_val │
│  ac_only = new - dc_estimate│
│  去除直流分量，保留AC信号   │
└─────────────────────────────┘
    ↓
┌─────────────────────────────┐
│  2. 一阶差分                 │
│  derivative = ac_only -      │
│               prev_filtered │
│  突出信号变化率              │
└─────────────────────────────┘
    ↓
┌─────────────────────────────┐
│  3. 平方运算                 │
│  squared = derivative²      │
│  增强峰值特征，抑制负偏移   │
└─────────────────────────────┘
┌─────────────────────────────┐
│  4. 滑动窗口移动平均        │
│  8点缓冲区平滑信号         │
│  sum_sq -= old + squared   │
│  integrated = sum_sq / 8   │
└─────────────────────────────┘
    ↓
┌─────────────────────────────┐
│  5. 动态阈值检测             │
│  条件: int < prev_int AND   │
│        prev_int > threshold │
│        rr > min_interval    │
│  阈值自适应更新             │
└─────────────────────────────┘
    ↓
检测到峰值 → 计算 IBI → 更新 SDNN
```

### 动态阈值检测（Pan-Tompkins）

动态阈值检测是算法的核心，分为**初始化**、**峰值判定**和**阈值更新**三个阶段：

#### 1. 初始化阶段（前 32 个样本）

系统启动后收集 32 个样本建立基准：

```c
if (init_count > PT_WINDOW_SIZE * 4) {
    // 计算缓冲区平均值
    avg_int = sum(buffer) / valid_count;
    
    // 初始化信号和噪声水平
    npki = avg_int * 0.3f;   // 噪声估计
    spki = avg_int * 2.0f;   // 信号估计
    threshold = npki + 0.25f * (spki - npki);
    
    initialized = true;
}
```

**初始化参数**：
- `npki` (Noise Peak Estimate): 噪声水平，约平均值的 30%
- `spki` (Signal Peak Estimate): 信号水平，约平均值的 200%
- `threshold`: 初始检测阈值

#### 2. 峰值判定条件

检测峰值需要满足三个条件：

```c
if (integrated < prev_integrated &&      // 1. 当前值小于前值（下降沿）
    prev_integrated > threshold &&       // 2. 前值超过阈值
    (current_time - last_peak_time) > min_rr_interval) {  // 3. 间隔足够长
    
    // 检测到峰值
    peak_detected = true;
}
```

**判定逻辑**：
- **条件1**: 积分值从峰值下降（零穿越）
- **条件2**: 峰值幅度超过动态阈值
- **条件3**: 与上次峰值间隔 > 272ms（心率 < 220 bpm）

#### 3. 自适应阈值更新

检测到峰值后更新信号估计：

```c
// 更新信号估计（加权平均）
spki = 0.125f * peak_val + 0.875f * spki;

// 更新阈值
threshold = npki + 0.25f * (spki - npki);
```

未检测到峰值但信号较弱时更新噪声估计：

```c
if (integrated < threshold * 0.5f) {
    npki = 0.125f * integrated + 0.875f * npki;
    threshold = npki + 0.25f * (spki - npki);
}
```

**更新原理**：
- **信号估计 (spki)**: 0.125 × 新峰值 + 0.875 × 旧估计
- **噪声估计 (npki)**: 0.125 × 新积分 + 0.875 × 旧估计
- **阈值**: npki + 0.25 × (spki - npki)

#### 4. 阈值自适应示意

```
积分值
    ↑
    │    ╭──峰值──╮
    │   ╱         ╲        阈值自适应调整
    │  ╱           ╲     ↗
    │ ╱             ╲   ↗
────┼╱───────────────╲─╱────────────→ 时间
    │   旧阈值         新阈值
    │
    └─────────────────────────────→

检测到峰值 → spki 上升 → 阈值上升 → 假峰值被抑制
信号变弱 → npki 下降 → 阈值下降 → 真实峰值仍能检测
```

### 手指离开检测

系统自动检测手指是否离开传感器：

```c
if (dc_estimate < 2000000 || ppg_value < 1000000) {
    // 重置检测器
    memset(&pt_det, 0, sizeof(pt_detector_t));
    initialized = false;
    init_count = 0;
}
```

当 DC 值异常低时，自动重置所有状态变量，重新开始初始化。

### IBI 有效性判断

```c
bool is_valid_ibi(float ibi) {
    // 范围检查: 400ms ~ 1200ms (心率 50~150 bpm)
    if (ibi < MIN_IBI || ibi > MAX_IBI) return false;

    // 变化率检查: 与上次有效 IBI 相比变化不超过 40%
    float change_ratio = fabsf(ibi - last_valid_ibi) / last_valid_ibi;
    if (change_ratio > IBI_CHANGE_THRESHOLD) return false;

    return true;
}
```

### SDNN 计算

SDNN（相邻间期标准差）是衡量心率变异性的重要指标：

```c
// 收集有效 IBI
ibi_values[ibi_count % SDNN_WINDOW_SIZE] = ibi;
valid_ibi_count++;

// 实时计算标准差
mean = Σibi / n;
sdnn = sqrt(Σ(ibi - mean)² / n);

// 滑动窗口平均 SDNN
avg_sdnn = Σsdnn_values / SDNN_WINDOW_SIZE;
```

## 代码逻辑流程

### 1. 数据采集 (app_main)

```
MAX30102 传感器 (100Hz)
    ↓
I2C 读取 FIFO (Red + IR)
    ↓
提取 Red 数据
    ↓
写入 RingBuffer (1000 entries)
    ↓
10ms 周期循环
```

### 2. 心率计算 (hr_calculation_task)

```
RingBuffer 接收样本
    ↓
跳过无效值 (≤0)
    ↓
Pan-Tompkins 峰值检测
    │
    ├─ 高通滤波 (DC 去除)
    ├─ 一阶差分
    ├─ 平方运算
    ├─ 移动平均 (8点)
    ├─ 动态阈值判定
    └─ 手指离开检测
    ↓
IBI 有效性判断
    ↓
SDNN 实时计算
    ↓
输出: IBI, SDNN, TIMESTAMP
```

## 系统输出格式

### CSV 格式输出
```
IBI,SDNN,TIMESTAMP
850.50,24.37,1234567890
852.30,24.45,1234568740
848.12,23.89,1234569590
```

### 字段说明

| 字段 | 单位 | 说明 |
|------|------|------|
| IBI | ms | 心跳间隔 (Peak-to-Peak time) |
| SDNN | ms | 实时计算的 IBI 标准差 |
| TIMESTAMP | ms | 从启动到现在的时间戳 |

### 调试输出

系统提供详细的调试信息：

```
PT Init: avg_int=12345.6,npki=3703.7,spki=24691.2,th=9247.2,cnt=8
DC=2826538,AC=-46.0,der=12.2,int=1925.3,th=4500.0
DEBUG: AC=-6019.0,der=342.8,int=163707.6,th=5671482880.0,prev_int=175588.0,rr=2590
FINGER_OFF: Resetting detector
Samples:10000,Peaks:3,IBIs:0,Value:2826568
PEAK! IBI=850.00,TS=1234567890
OUTPUT: 850.00,24.37,1234567890
```

## 内存占用

### 全局变量

| 变量 | 大小 | 说明 |
|------|------|------|
| ibi_values[15] | 60B | IBI 滑动窗口 |
| sdnn_values[15] | 60B | SDNN 滑动窗口 |
| pt_det.buffer[8] | 32B | 积分值缓冲 |
| pt_det | ~40B | 检测器状态 |
| 其他 | ~50B | 状态变量 |

**总计**: < 200 B

## 编译和烧录

### 编译项目
```bash
idf.py build
```

### 烧录到设备
```bash
idf.py -p COM端口 flash
```

### 查看串口输出
```bash
idf.py -p COM端口 monitor
```

## 配置参数

可在 `main.c` 中调整以下参数：

```c
#define SAMPLE_RATE 100              // 采样率 Hz
#define MIN_IBI 400                  // 最小 IBI (ms)
#define MAX_IBI 1200                 // 最大 IBI (ms)
#define IBI_CHANGE_THRESHOLD 0.4     // IBI 变化阈值 (40%)
#define SDNN_WINDOW_SIZE 15          // SDNN 窗口大小
#define PT_WINDOW_SIZE 8             // Pan-Tompkins 窗口大小
#define PT_MIN_HR_BPM 40.0f          // 最小心率 BPM
#define PT_MAX_HR_BPM 220.0f         // 最大心率 BPM
```

## 已知问题与解决方案

### 1. 阈值异常大
**现象**: `th=5000000000+`  
**原因**: 初始化时使用了异常大的 `integrated` 值  
**解决**: 使用缓冲区平均值 `avg_int` 初始化

### 2. 手指离开导致异常
**现象**: 检测到异常大的 IBI 或阈值  
**原因**: 手指离开传感器后读取到低 DC 值  
**解决**: 自动检测并重置检测器

### 3. 峰值漏检
**现象**: 无法检测到心跳峰值  
**原因**: 阈值过高或信号太弱  
**解决**: 
- 确保手指正确放置
- 检查 LED 电流设置
- 观察 AC 信号幅度

## 更新日志

### 2026-03-26 (v1.1)
- **修复**: 阈值异常大问题（使用 avg_int 初始化）
- **新增**: 手指离开自动检测与重置
- **优化**: 改进 Pan-Tompkins 算法实现
- **新增**: 详细调试输出功能
- **修复**: 格式化字符串类型错误

### 2026-03-26 (v1.0)
- 实现 Pan-Tompkins 峰值检测算法
- 添加高通滤波去除直流分量
- 添加动态阈值调整机制
- 移除冗余串口输出
- 更新 README 算法说明

### 2026-03-25
- 初始版本提交
- 实现 MAX30102 传感器驱动
- 实现基础 IBI 和 SDNN 计算
