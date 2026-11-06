### nuttx 仓库专项

C-38 中的库代码在本仓库指 `libs/` 下的代码。

#### [NX-01] 自旋锁或调度锁在提前退出路径未释放（critical）
`spin_lock_irqsave`/`spin_lock`/`sched_lock`/`nxmutex_lock` 之后，保护区内的 `break`、`continue`、`return`、`goto` 路径没有调用对应的 `spin_unlock_irqrestore`/`spin_unlock`/`sched_unlock`/`nxmutex_unlock`。循环体内加锁时要逐个检查每个出口。`enter_critical_section` 的同类问题按 C-11 报，不重复报。

#### [NX-02] 临界区被 SMP 条件编译掉（high）
保护调度器状态、任务列表或被中断和线程共享的数据的临界区，放在了 `#ifdef CONFIG_SMP` 内。单核上中断嵌套同样会产生竞争，应无条件进入临界区。只保护 SMP 专属数据（如每 CPU 状态）时除外。

#### [NX-03] 改动已有 ioctl 编号（critical）
适用条件：变更涉及 `include/nuttx/fs/ioctl.h` 或各子系统的 `_xxxIOC(nr)` 命令定义。
修改了已有命令的 `nr`、在已有命令中间插入新命令使后续编号顺延，或修改了其他子系统的 `_xxxIOCBASE`。这会破坏已编译应用和对端核的 ABI。新命令应追加在本子系统已有编号之后，留出空号也不要重排。

#### [NX-05] 改为栈变量或部分赋值后未清零（high）
把 `kmm_zalloc`/`zalloc` 分配的结构体改成栈变量后没有 `memset` 清零；或栈上的结构体、union 只赋值了部分字段就整体传出（拷贝给用户态、作为 RPMSG 消息发送、`memcpy` 到共享内存），未赋值字段和填充字节会带出栈上残留数据。

#### [NX-06] goto 跳过了错误检查（high）
`goto` 的目标标签位于错误检查或部分清理代码之后，跳转后返回值没有被检查、已获取的资源没有释放；或在给 `ret` 赋值之前就跳到返回 `ret` 的标签。

#### [NX-08] 公共结构体新增字段没有配置保护（medium）
适用条件：修改 `include/nuttx/` 下被大量实例化的结构体，如 `struct tcb_s`、`struct file`、`struct inode`、`struct net_driver_s`、`struct iob_s`。
新增字段只服务于某个可选特性，却没有用对应的 `CONFIG_*` 包起来，关闭该特性的配置也要承担内存开销。其他公共结构体按 C-39 报。

#### [NX-09] 唤醒或通知无条件调用（medium）
`nxsem_post`、`poll_notify`、`work_queue` 等唤醒或通知调用，没有放在真正需要它的条件下（有等待者、状态确实发生变化），导致虚假唤醒或信号量计数持续增长。

#### [NX-11] 只修复了 switch 中的一处贯穿（medium）
本次 diff 为某个 `case` 补上了 `break` 或 `return`，但同一个 switch 里还有其他 case 存在同样未标注的贯穿。

#### [NX-12] 头文件不自包含（medium）
适用条件：新增或修改 `include/` 下的头文件。
头文件里新使用了某个类型或宏（`size_t`、`bool`、`FAR`、`CONFIG_*`），却没有 include 定义它的头文件（`<nuttx/config.h>`、`<stddef.h>`、`<stdbool.h>`、`<nuttx/compiler.h>`），依赖使用方先 include。

#### [NX-14] 改名或移除宏、标志、配置保护后残留旧用法（medium）
本次删除、改名或改变语义的预处理宏、标志位或 `#ifdef` 保护，在 diff 涉及的头文件、C++ 包装（`include/cxx/`）、`syscall/syscall.csv` 和本次其他变更文件中仍有旧用法，声明和实现会不一致。Kconfig 选项本身的改名和删除按 K-NX-02 报，不重复报。

#### [NX-15] 跨架构重复实现只改了一个副本（medium）
适用条件：变更位于 `arch/<arch>/`，且修改的是各架构各有一份的实现，如 setjmp/longjmp 寄存器集、上下文保存结构、`up_*` 通用入口。
新增上下文字段或修复 bug 只改了一个架构，本次其他变更文件里没有其他架构的对应修改，commit message 也没有说明其他架构不受影响。IPv4/IPv6 按 C-43 报。

#### [NX-16] 标准接口名称拼写错误（medium）
`include/` 下新增或修改的、与 POSIX/C 标准同名的函数、类型或宏，拼写与标准不一致，会导致链接到错误符号或链接失败。

#### [NX-17] 回调或通知状态放在文件级变量（medium）
驱动或子系统支持多个实例（如注册函数带 minor、devno 或接受多个 lower-half），但新增的回调指针、通知对象或每设备状态写成了文件级 `static` 变量，多个实例会互相覆盖。应放进实例结构体。

#### [NX-18] 新增全模式 syscall 位置或保留计数错误（medium）
适用条件：变更涉及 `syscall/syscall.csv` 或 `include/sys/syscall.h`。
新增的、需要在所有构建模式（含 `CONFIG_BUILD_FLAT`）都可用的 syscall 被放在条件 syscall 之后，或相关的保留计数（如 `CONFIG_SYS_RESERVED`）没有同步，已有 syscall 的编号会随配置变化。

#### [NX-19] 在调用点压制 stub 宏引起的告警（low）
功能关闭时的 stub 宏展开为它的参数，导致未使用变量告警，修改却在调用点加 `UNUSED()` 或 `(void)`，没有修正 stub 宏本身。应让 stub 宏不引用参数，如展开为 `((void)0)`。

#### [NX-20] 诊断输出格式随配置变化（low）
procfs 或诊断输出的格式串、列数被 `#ifdef CONFIG_*` 分成不同版本，输出布局随配置变化。格式串应保持不变，关闭的功能在 `#else` 分支里给对应类型的 0。

#### [NX-21] sensor 数据结构用窄类型引入填充（low）
适用条件：修改 `include/nuttx/sensors/` 或 `include/nuttx/uorb.h` 中的数据结构。
新增字段使用 `int8_t`、`int16_t` 等窄类型，造成隐式填充，结构布局在不同架构上不一致。跨核共享的结构按 P-52 报。
