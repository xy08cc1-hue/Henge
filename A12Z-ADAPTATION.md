# Henge 适配 A12Z（iPad Pro 2020 12.9英寸）报告

目标设备：iPad Pro 2020 12.9英寸，A12Z（Armv8.3），6GB RAM，iPadOS 27.4，剩余存储约 113GB。
上游：Leviidev/Henge（GPL-2.0），要求 A14/M1 以上。本 fork 为一个人改，免费。

## 为什么上游在 A12Z 上跑不了

Henge 不是逐条解释的模拟器：它的 JIT 翻译层把 guest 指令大批**原样复制**到宿主执行
（core/translate.c 的 translate_copy、translate_mem 快速路径），只重写分支、访存地址、
系统寄存器、PAC 等必须拦截的部分。所以 guest 用到的每条指令，宿主芯片必须真有。
上游虚拟 CPU 在 core/sysreg.c 声明了 Armv8.5 级别的特性，macOS 按这个声明选代码路径，
在 A12Z（Armv8.3）上执行缺失指令会直接 SIGILL 崩掉整个 App。

##  guest 声明 vs A12Z 实际

逐字段解码上游 ID 寄存器后，声明了但 A12Z 没有的：

| 特性 | 上游声明 | A12Z | macOS 会不会用 |
|---|---|---|---|
| LRCPC2（LDAPUR/STLUR 带偏移） | ISAR1.LRCPC=2 | 只有 LRCPC（LDAPUR 无偏移版的 RCpc 基础、LDAR/STLR） | 会，原子 acquire 访存编译器可能无条件生成 |
| FRINTTS（FRINT32/64Z/X） | ISAR1.FRINTTS=1 | 无（Armv8.5） | JS 引擎等按 hwcap 选；也可能无条件生成 |
| SB（推测屏障） | ISAR1.SB=1 | 无（Armv8.5），且 SB 编码在旧芯片是 UNDEFINED 不是 NOP | 内核/库里可能无条件生成 |
| FlagM（CFINV/RMIF/SETF） | ISAR0.TS=1 | 无（Armv8.4，A13 起） | 按 hwcap 选为主 |
| SHA512 / SHA3 | ISAR0.SHA2=2、SHA3=1 | 无（A13 起） | 加密库按 hwcap 选 |
| DotProd（SDOT/UDOT） | ISAR0.DP=1 | 无（A13 起） | 按 hwcap 选 |
| FHM（FP16 FML） | ISAR0.FHM=1 | 无（A13 起） | 按 hwcap 选 |

A12Z 有、上游也声明的（不用动）：AES/PMULL、SHA1、SHA256、CRC32、LSE 原子、RDM、
FP16、DPB（DC CVAP）、PAuth（翻译层本来就做 no-op/剥离）、JSCVT、FCMA、PACGA、
LRCPC 基础版。BTI 是 hint 编码，旧芯片上是 NOP，翻译层原样复制也安全。
MTE 上游没声明（STGP 在 memop.c 直接判未定义），macOS 不会用。

## 补丁（4 个文件）

方案取舍：**下调 guest ID 声明 + 翻译层改写无条件指令**，两手一起。
只下调 ID 不够：已按 M1 基线编译的代码可能不查 hwcap 就生成 LDAPUR/SB。
只改写指令也不够：SHA3/DotProd/FHM/FlagM 指令族太多，逐条模拟不现实，
必须靠 ID 声明让 macOS 的库自己避开（它们本来就有 hwcap 分发）。

1. `core/sysreg.c`：ID_AA64ISAR0 `0x0011100110212120` → `0x0000000010211120`
   （SHA2 降为只 SHA256，清 SHA3、DotProd、FHM、FlagM）；
   ID_AA64ISAR1 `0x0000001110211011` → `0x0000000010111011`
   （LRCPC 2→1，清 FRINTTS、SB）。其余 ID 寄存器不动。
   注意：这是 fork 级改动，在 M1 iPad 上跑这个 fork 也会看到降级声明，
   功能不受影响、只是少用几条新指令。
2. `core/translate.c` 屏障：SB（op2=7）改写为 DSB SY（更强的屏障，语义安全）；
   DSB nXS（FEAT_XS，op2=1）改写为普通 DSB。
3. `core/translate.c` 访存：LDAPUR/STLUR 改写为 LDAR/STLR（RCpc 加强为 RCsc，
   顺序只强不弱，安全），LDAPURS* 之后补一条符号扩展（sxtb/sxth/sxtw）。
   地址已含 imm9 偏移，改写时丢弃立即数。
4. `core/translate.c` 浮点：FRINT32/64Z/X（标量+向量）改写为 FRINTZ/FRINTI。
   唯一语义损失：不做 int32/64 范围钳制，超大值不饱和。ID 已不声明 FRINTTS，
   正常代码不该走到这里；走到时近似舍入也比宿主 SIGILL 强。
   编码用 clang `-march=armv8.5-a` 汇编输出逐条核对，改写函数用 15 组
   编码用例（标量/向量、32/64、Z/X、单双精度、误伤检查）验证全过。
5. `ios/Henge/Hardware.swift`：chipTooOld 放行 iPad8,x（A12X/A12Z），
   其他 A14 以下机型仍拦截（没适配没测过，不放）。
   内存建议逻辑不用改：6GB 设备 physicalMemory 约 5.7GB，
   suggestedRAMGB 已返回 3GB，与上游 issue #70 的实测一致
   （6GB 设备装不了 4GB guest、3GB 可以）。
6. `.github/workflows/build-henge.yml`：上游已有现成 workflow
   （GitHub macOS runner、自动拉 Husk 依赖、出未签名 IPA），
   只加了 push 到 a12z 分支自动触发 + 把 IPA 发布到 a12z-ipa Release
   （Actions artifact 要登录才能下，Release 链接 iPad 上直接点）。

## 验证情况

- 本机 Linux：core/translate.c、sysreg.c（加 mach_time 桩头）、classify.c、
  memop.c 语法检查通过（clang -Wall -Wextra，无警告输出）。
- FRINTTS 改写逻辑 15 组编码用例全过（见上）。
- LDAPUR/STLUR、SB、DSB、符号扩展的目标编码用 clang 汇编核对过。
- **未验证**：iOS 构建（靠 GitHub Actions）、真机运行、macOS 能否进桌面。
  本机没有 Mac/Xcode，也没有 A12Z 真机。第一次装机就是第一次真机测试。

## 还剩的风险（可能崩在哪）

1. **无条件生成的缺失指令**：若 Ventura/Sonoma 的内核或系统库在不查 hwcap 的
   路径里用了 SHA512/SHA3、DotProd、FHM、FlagM（RMIF/SETF 是直通复制，
   CFINV/AXFLAG/XAFLAG 会走 guest 未定义异常）、BF16/I8MM 等，
   宿主会 SIGILL。host/vm.c 有 SIGILL 处理器，会把 guest PC 和翻译代码
   打进日志——崩了把 Henge 日志发回来，按 PC 定位是哪条指令，再补改写。
2. **XNU 对降级 ID 的反应未验证**：内核可能对 CPU 特性有最低要求检查，
   理论上 arm64e 基线就是 A12（8.3），但 macOS 的 XNU 只在 M1+ 上跑过，
   不能保证。卡在开机 logo/内核 panic 就看串口日志。
3. **性能**：A12Z 单核比 M1 慢约四成，guest 只有 3GB 内存。
   建议装 **Ventura 13.6**（下载 12.3GB，Henge 官方标注能装能开 Safari），
   不要装 Sequoia/Tahoe/27。进桌面后也会慢，属正常。
4. **签名与内存权限**：未签名 IPA 用全能签签，increased-memory-limit
   权限大概率保不住，Henge 会退到文件 backed guest RAM（上游 workflow
   注释写明有此回退），能跑但更吃存储 IO。113GB 剩余足够。
5. **JIT**：iPadOS 27.4 ≥ 26，Henge 内置 StikJIT helper 可用，
   首次要在 App 内按引导完成配对（可能要连 LocalDevVPN）。
   这一步没在真机验过，按 App 内中文/英文引导走，卡住截图发回来。

## 打包与安装步骤

打包（已自动化）：fork 到她的 GitHub，补丁推 a12z 分支，
GitHub Actions（公开仓库 macOS runner 免费）自动构建，
IPA 发布到 fork 的 a12z-ipa Release。

她装机只需：
1. iPad 上点 Release 里的 Henge-A12Z.ipa 下载。
2. 全能签导入 IPA，签名安装。
3. 打开 Henge，按引导开启 JIT（内置 StikJIT，iPadOS 27.4 适用）。
4. 新建 Mac：选 macOS Ventura 13.6，内存 3GB，存储留足（约 40GB）。
   插电、保持 Henge 前台等下载安装（12.3GB 下载 + 安装，时间较长）。
5. 崩了/卡住：截图 + Henge 内日志发回来，按日志迭代补丁。
