# stm32-fastchg-lib v1.0.0 — 全系列 STM32 UCPD 多口双向全协议快充核心库

stm32-fastchg-lib v1.0.0 是一套面向生产级多口 GaN 充电器、多槽智能电池管家、大功率双向移动电源与工业 USB-C 供电设备的 纯 ISO C99、零动态内存分配、零可变全局状态（0 B .data / 0 B .bss） 全协议快充协议栈与多口功率协调引擎。

## 核心能力全景

全系列 7 大 STM32 UCPD 家族原生适配与硬件加速

完整覆盖 ST 全部内置 UCPD 外设的 MCU 系列：STM32G0（双口 UCPD1/UCPD2 + SYSCFG UCPDx_STROBE）、STM32G4、STM32L5（TrustZone）、STM32U5、STM32H5（KAT 自动识别无 AES 型号 H563 与带加密型号 H573）、STM32H7RS（Cortex-M7 32B D-Cache 一致性维护）、STM32N6（Cortex-M55 D-Cache + UCPD_CR (+0x0C) DBATTEN 死电池释放）。

同时支持 传统 DMA + DMAMUX（G0/G4/L5）与符合 AN5593 双端口总线规范的 GPDMA（U5/H5/H7RS/N6，SUSP -> SUSPF -> RESET 安全重装 + Port 1 SRAM SAP/DAP）。

hal->user_ctx（每口独立 PHY/电源上下文）与 hal->accel_ctx（全局共享硬件加速上下文）严格分离，内置中断安全 32-bit 突发 HW CRC-32、HW HASH（SHA-256）、HW AES（AES-128-ECB / CMAC）与 HW CORDIC（Q1.31 余弦平滑热降额）及开机 KAT 自检回退。

五大主流私有快充协议完整双向（Sink + Source）全档位适配

小米澎湃秒充（Mi Turbo / HyperCharge）：USB-PD UVDM（SVID 0x2717）+ 双轨 PPS 解锁，完整覆盖 33W / 55W / 67W / 90W / 120W / 210W（PD PPS <=6.35A RDO + UVDM 10.5A 直充扩展），支持 64-bit HMAC-SHA256 挑战应答与 2s Sink 心跳 / 6s Source 看门狗超时降级。

OPPO / 一加 / 真我 VOOC / Warp / SuperVOOC：双物理传输层（10-bit 同步双线 D+ CLK / D- DATA + USB-PD VDM 0x22D9），覆盖 20W / 30W / 50W / 65W / 80W / 100W / 150W / 240W，内置 1S/2S 电芯闭环调压与 AES-128-CMAC 认证。

vivo / iQOO FlashCharge & Super FlashCharge：双物理传输层（120 us 单线脉冲 + USB-PD VDM 0x2D95），覆盖 22.5W / 33W / 44W / 66W / 80W / 120W / 200W 及 AES-128-CMAC 认证。

华为 / 荣耀 SCP 超级快充：单线 SBRRD(0x0B)/SBRWR(0x0C) + 多字节 MBRRD(0x1B)/MBRWR(0x1C) + USB-PD VDM 0x12D1，覆盖 LV-SCP (22.5W/25W) 与 HV-SCP (40W/66W/100W/135W)，自动读取 SCP_REG_CABLE_R 补偿线损并监控 SCP_REG_INSIDE_TEMP 过温保护。

摩托罗拉 TurboPower / Ready For：USB-PD VDM（SVID 0x22B8）HMAC-SHA256 认证 + 大电流 PPS / EPR（68W / 125W / 140W 28V/5A）。

标准规范 100% 完整覆盖

USB Type-C Rev 2.4：SNK / SRC / DRP、Try.SRC / Try.SNK / TryWait、vSafe0V <= 800mV 合闸门控、状态进入沿单次锁存 Ra VCONN（根除 VCONN 电压抬升振荡）、动态 vSinkDisconnectPD（支持 3.3V PPS 不断连）、Hard_Reset / PR_Swap 期间防误断连消抖、SinkTxOk 碰撞避免、音频与调试配件识别。

USB PD 2.0 – 3.3：SPR（最高 100W）、EPR（140W/180W/240W 48V/5A + Copy-PDO 严格校验）、SPR PPS（3.3V–21.0V 20mV/50mA + B27 PDP 限流）、SPR AVS（9V–20V 100mV/50mA）与 EPR AVS（15V–48V 100mV/50mA）、延迟分块/非分块全套扩展消息（pd_prl_tick 遵循 tInterFrameGap 发送后续分块）、SVDM 1.0/2.0/2.1（精确 Major/Minor 编码）+ SOP' 50V/5A E-Marker 探测、完整 Soft_Reset 与双向 PR_Swap、13s PPS / EPR Source 看门狗。

UFCS 1.0 / 2.0（T/TAF 083-2022）：标准两帧握手机制（CTRL_ACK + 业务帧 + CTRL_ACK），完整覆盖控制命令 0x00..0x0F、数据命令 0x01..0x0E（精确 0x18/0x28 步进编码、48B VERIFY_RESPONSE HMAC+Salt、4B REFUSE 序）与 2 字节 Vendor ID 自定义帧。

经典 D+/D- 与脉冲协议：BC1.2（SDP/CDP/DCP）、Apple 1.0A/2.1A/2.4A、Samsung 2A、QC 2.0 Class A/B、QC 3.0 (200mV)、QC 3+ (20mV)、Samsung AFC、Huawei FCP、Samsung SFC / SFC 2.0（25W/45W PPS）、MTK PE+ 1.1 / 2.0。

## 多口快充输入输出协调器（fastchg_multiport_t，支持 1..8 口）

四种输出分配策略：MP_POLICY_PROPORTIONAL、MP_POLICY_PRIORITY、MP_POLICY_FIXED_TABLE、MP_POLICY_EQUAL。

零断连不断电重分配（Make-Before-Break）：Phase A 先预限流新插入口至安全 15W 并向存量高功率口下发缩减 PDO（支持 28V EPR -> 20V SPR 无缝平滑降档），待 PS_RDY 收敛后进入 Phase B 释放新口完整预算（如 100W + 40W），全程 零 Hard Reset、零 VBUS 掉电。

共母线 5V 互锁与自动恢复（FASTCHG_LOCK_SHARED_5V） + 基于 SVDM XID 的跨口 C-to-C 自环回自动检测与保护（FASTCHG_LOCK_LOOPBACK） + 多口输入优选/双路叠加与边充边放（Charge-Through）。

## 快速构建与测试

# 运行全部宿主机单元测试 + 七大 STM32 家族模拟寄存器核验 + 8192 帧模糊测试

make test

# 运行全套 AddressSanitizer + UndefinedBehaviorSanitizer 内存安全检查

make asan

# 运行 MINIMAL / STANDARD / FULL 三档裁剪配置编译与链接完整性验证

make profile_matrix

# 运行 Cortex-M0+ / M4 / M33 / M7 / M55 七大 STM32 系列交叉编译矩阵

make arm_matrix

安全与密钥注入说明

库内 零硬编码任何厂商私有密钥，且完全符合严格别名规则（ISO C99 Sec 6.5.2.3 具名 union 64 字节协议复用池 sizeof(fastchg_vendor_arena_t) <= 64）。所有认证密钥在运行时通过 fastchg_key_store_set() 从 MCU 安全存储区（如 STM32 TrustZone Secure Flash / OBKeys / OTP）注入，拔线或复位时可通过 fastchg_key_store_wipe() 执行防优化清零。
