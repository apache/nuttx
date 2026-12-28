NuttX-13.2.0
============

What's New In This Release
Major Changes to Core OS
Sched
* [#22097](https://github.com/apache/nuttx/pull/22097) sched, arch/risc-v: fix "Missing blank line after declarations" nxstyle errors
* [#22261](https://github.com/apache/nuttx/pull/22261) sched: add per-CPU data infrastructure and the BMP option (BMP part 1)
* [#21904](https://github.com/apache/nuttx/pull/21904) sched: Add process groups and sessions.
* [#22419](https://github.com/apache/nuttx/pull/22419) sched: default NFILE_DESCRIPTORS_PER_BLOCK to 4 on DEFAULT_SMALL
* [#22614](https://github.com/apache/nuttx/pull/22614) sched: Remove the quotes around the SCHED_BACKTRACE default
* [#21929](https://github.com/apache/nuttx/pull/21929) sched: Report stopped and continued children to the parent.
* [#21804](https://github.com/apache/nuttx/pull/21804) sched: split tcb->flags by writer
* [#21567](https://github.com/apache/nuttx/pull/21567) sched_note, libc/syslog: Fix the build with SYSLOG_TO_SCHED_NOTE and DRIVERS_NOTE_STRIP_FORMAT.
* [#22578](https://github.com/apache/nuttx/pull/22578) sched/addrenv: fix misra_c_2012_rule_15_5_violation
* [#21796](https://github.com/apache/nuttx/pull/21796) sched/addrenv: Free the address environment of an ended process at once
* [#22141](https://github.com/apache/nuttx/pull/22141) sched/assert: use LOG_EMERG to bypass setlogmask filter
* [#21709](https://github.com/apache/nuttx/pull/21709) sched/backtrace, libc: fix corner cases in the backtrace and dump helpers
* [#22514](https://github.com/apache/nuttx/pull/22514) sched/clock, drivers/rpmsg_boottime: sync monotonic clock with remote core and move adjtime to ns period
* [#22475](https://github.com/apache/nuttx/pull/22475) sched/clock: extract clock_timespec_validate helper
* [#21644](https://github.com/apache/nuttx/pull/21644) sched/clock: Remove INITIAL_SYSTEM_TIMER_TICKS
* [#21669](https://github.com/apache/nuttx/pull/21669) sched/coredump: fix NULL access when adding the first memory region
* [#21676](https://github.com/apache/nuttx/pull/21676) sched/coredump: option to print the memory regions before dumping
* [#21788](https://github.com/apache/nuttx/pull/21788) sched/coredump: valid PID for the idle task, end marker for tools/coredump.py
* [#21654](https://github.com/apache/nuttx/pull/21654) sched/critmonitor: critmon improvements (suspend/resume split, threadtime, cpuload)
* [#22443](https://github.com/apache/nuttx/pull/22443) sched/fs: move ppoll mask handling into nx_poll
* [#21794](https://github.com/apache/nuttx/pull/21794) sched/group: Do not wait for the threads that wait in pthread_join()
* [#21758](https://github.com/apache/nuttx/pull/21758) sched/hrtimer: optimize the timer queue and use the lock wait policy for waiting
* [#21922](https://github.com/apache/nuttx/pull/21922) sched/init: check work queue startup and remove dead code
* [#22258](https://github.com/apache/nuttx/pull/22258) sched/instrument: use g_running_tasks in stack monitor
* [#21745](https://github.com/apache/nuttx/pull/21745) sched/Kconfig: document 0 and -1 for SCHED_CRITMONITOR_MAXTIME_BUSYWAIT
* [#22073](https://github.com/apache/nuttx/pull/22073) sched/misc: skip non-writeable core segments, own switch for the assert fd dump
* [#22093](https://github.com/apache/nuttx/pull/22093) sched/misc/assert: coredump order, stack dump and panic fixes
* [#21487](https://github.com/apache/nuttx/pull/21487) sched/mqueue: always enforce POSIX checks in mq_send/mq_receive.
* [#22124](https://github.com/apache/nuttx/pull/22124) sched/pthread: validate entry and stacksize in nx_pthread_create
* [#22582](https://github.com/apache/nuttx/pull/22582) sched/sched: End a signal wait that a stop of the thread ends.
* [#22269](https://github.com/apache/nuttx/pull/22269) sched/semaphore: Check the semaphore before using it in nxsem_destroy()
* [#21615](https://github.com/apache/nuttx/pull/21615) sched/semaphore: Fix three errors in the wait of a semaphore
* [#21844](https://github.com/apache/nuttx/pull/21844) sched/signal: clockwait TOCTOU fix, SIGCHLD siginfo init, and small function inlining
* [#21695](https://github.com/apache/nuttx/pull/21695) sched/signal: fix exit path races and signalfd use-after-free
* [#21883](https://github.com/apache/nuttx/pull/21883) sched/signal: fix link error with SIG_PREALLOC_ACTIONS=0
* [#21559](https://github.com/apache/nuttx/pull/21559) sched/signal: Fix the guards of the default action handlers.
* [#21976](https://github.com/apache/nuttx/pull/21976) sched/signal: protect the signal free lists with a spinlock
* [#21831](https://github.com/apache/nuttx/pull/21831) sched/signal: siginfo and TOCTOU fixes, POSIX compliance and Coverity cleanups
* [#22618](https://github.com/apache/nuttx/pull/22618) sched/signal: simplify SIGEV_THREAD notification
* [#21983](https://github.com/apache/nuttx/pull/21983) sched/spinlock: add spinlock debug tools and irq_save/irq_restore wrappers
* [#22005](https://github.com/apache/nuttx/pull/22005) sched/task: Count the last exiting thread of a group under tg_lock.
* [#21899](https://github.com/apache/nuttx/pull/21899) sched/task: Do not end an uninterruptible wait for a deferred cancel.
* [#22268](https://github.com/apache/nuttx/pull/22268) sched/wqueue: Add work_queue_init(), work_queue_run() and work_queue_stop()
* [#22293](https://github.com/apache/nuttx/pull/22293) sched/mqueue: Do not assert on an oversized mq_msgsize
* [#22473](https://github.com/apache/nuttx/pull/22473) sched/wqueue: Do not enter the critical section with the queue lock.
* [#22294](https://github.com/apache/nuttx/pull/22294) sched/wqueue: Return zero from work_timeleft() once the work expire

MM
* [#22544](https://github.com/apache/nuttx/pull/22544) mm fs sim: move #ifdef out of syslog() argument lists
* [#22180](https://github.com/apache/nuttx/pull/22180) mm: add the delay free API and the delay callback
* [#21961](https://github.com/apache/nuttx/pull/21961) mm: Default the heap alignment to 16 on 64-bit architectures.
* [#21722](https://github.com/apache/nuttx/pull/21722) mm: replace mm_heap_config_s.heap with an allocheap flag
* [#21916](https://github.com/apache/nuttx/pull/21916) mm/anonmap: page-align anonymous mmap
* [#22129](https://github.com/apache/nuttx/pull/22129) mm/iob: Undo the waiter count of an IOB wait that ends without an IOB.
* [#22277](https://github.com/apache/nuttx/pull/22277) mm/iob: Remove the dependency of iob debug on SYSLOG_BUFFER.
* [#22278](https://github.com/apache/nuttx/pull/22278) mm/kasan: fixes and __asan_(un)poison_memory_region()
* [#21580](https://github.com/apache/nuttx/pull/21580) mm/kasan: KASAN improvements (bypass, poison, atomic, unregister)
* [#22276](https://github.com/apache/nuttx/pull/22276) mm/map: vm_map_region() interface, munmap group and mm_map_exist()
* [#22108](https://github.com/apache/nuttx/pull/22108) mm/mempool, fs/procfs: free the whole pool on init failure, show the affinity mask
* [#22442](https://github.com/apache/nuttx/pull/22442) mm/mempool: Count the free blocks of a pool that cannot expand.
* [#22515](https://github.com/apache/nuttx/pull/22515) mm/mempool: fix build without procfs when backtrace is enabled
* [#22577](https://github.com/apache/nuttx/pull/22577) mm/mempool: Fix MISRA C-2012 Rule 10.3/10.4 violations
* [#22206](https://github.com/apache/nuttx/pull/22206) mm/mempool: fixes and mempool_zallocate()
* [#22542](https://github.com/apache/nuttx/pull/22542) mm/mempool: include initial blocks in diagnostic traversal
* [#21826](https://github.com/apache/nuttx/pull/21826) mm/mm_heap: Allocate the heap structure with malloc()
* [#21914](https://github.com/apache/nuttx/pull/21914) mm/mm_gran: Check the alignment given to gran_alloc_align().
* [#21909](https://github.com/apache/nuttx/pull/21909) mm/mm_gran: Reserve only the granules that hold the range.
* [#22275](https://github.com/apache/nuttx/pull/22275) mm/mm_heap: memdump and mm_foreach() fixes
* [#21952](https://github.com/apache/nuttx/pull/21952) mm/procfs: refactor mm_notify_pressure to accept heap pointer
* [#22279](https://github.com/apache/nuttx/pull/22279) mm/ubsan: add missing handlers and never report recursively

libs
* [#21998](https://github.com/apache/nuttx/pull/21998) libs/libc: Add getpid, gettid and putchar to libc.csv
* [#21733](https://github.com/apache/nuttx/pull/21733) libs/libc: Add timezone, daylight, getdomainname() and setdomainname()
* [#22181](https://github.com/apache/nuttx/pull/22181) libs/libc: assorted small fixes and libc.csv additions
* [#22068](https://github.com/apache/nuttx/pull/22068) libs/libc: Do not set errno in arc4random_buf(), and fall back to the entropy pool.
* [#21481](https://github.com/apache/nuttx/pull/21481) libs/libc: Export atexit() in the system symbol table.
* [#22162](https://github.com/apache/nuttx/pull/22162) libs/libc: make printf octal formatting optional for DEFAULT_SMALL
* [#21902](https://github.com/apache/nuttx/pull/21902) libs/libc: Open the files of the library without a descriptor of the caller.
* [#21526](https://github.com/apache/nuttx/pull/21526) libs/libc: Support AT_EMPTY_PATH in fchmodat() and fchownat()
* [#21548](https://github.com/apache/nuttx/pull/21548) libs/libc: validate iovcnt bounds and iov_len overflow in preadv/pwritev
* [#21726](https://github.com/apache/nuttx/pull/21726) libs/libc, libs/libm: Fix execvp(), daemon() and the sinpi() helper
* [#21660](https://github.com/apache/nuttx/pull/21660) libs/libc/atomic: add TriCore and generic atomic support
* [#22101](https://github.com/apache/nuttx/pull/22101) libs/libc/backtrace: dynamic record pool and KASAN-free hot path
* [#21523](https://github.com/apache/nuttx/pull/21523) libs/libc/dlfcn: Build lib_dladdr.c in the CMake build
* [#22517](https://github.com/apache/nuttx/pull/22517) libs/libc/elf: add the ARM exception tables to the module link script
* [#22413](https://github.com/apache/nuttx/pull/22413) libs/libc/elf: drop the impossible negative r_offset check
* [#22092](https://github.com/apache/nuttx/pull/22092) libs/libc/gdbstub: register write, thread selection and memory read fixes
* [#21721](https://github.com/apache/nuttx/pull/21721) libs/libc/libc.csv: Fix twelve wrong conditions and export getopt_long()
* [#21645](https://github.com/apache/nuttx/pull/21645) libs/libc/locale: Keep errno in gettext() and accept C.UTF-8 in setlocale()
* [#22053](https://github.com/apache/nuttx/pull/22053) libs/libc/machine: add an option to not inline the atomic functions
* [#21793](https://github.com/apache/nuttx/pull/21793) libs/libc/machine: Do not disable the interrupts in user space atomics
* [#22329](https://github.com/apache/nuttx/pull/22329) libs/libc/machine: Make a branch to an undefined weak symbol a NOP.
* [#22186](https://github.com/apache/nuttx/pull/22186) libs/libc/machine/arm: string function optimizations for ARMv7-A and ARMv7-R
* [#22187](https://github.com/apache/nuttx/pull/22187) libs/libc/machine/arm/armv7-m: string function optimizations
* [#22212](https://github.com/apache/nuttx/pull/22212) libs/libc/machine/arm/armv8-m: string function optimizations with MVE
* [#22211](https://github.com/apache/nuttx/pull/22211) libs/libc/machine/arm/armv8-r: string function optimizations
* [#22184](https://github.com/apache/nuttx/pull/22184) libs/libc/machine/arm64: optimize memcpy() with Advanced SIMD
* [#22188](https://github.com/apache/nuttx/pull/22188) libs/libc/machine/x86_64: add strnlen and AVX2 string functions
* [#22185](https://github.com/apache/nuttx/pull/22185) libs/libc/machine/xtensa: add optimized string and memory functions
* [#21647](https://github.com/apache/nuttx/pull/21647) libs/libc/misc: Create the file in memfd_create()
* [#22496](https://github.com/apache/nuttx/pull/22496) libs/libc/misc: Make backtrace() and dump_stack() functions for programs.
* [#21925](https://github.com/apache/nuttx/pull/21925) libs/libc/misc: remove duplicate crc16ibm implementation
* [#22253](https://github.com/apache/nuttx/pull/22253) libs/libc/misc: Restart the count of a recursive mutex taken over
* [#21656](https://github.com/apache/nuttx/pull/21656) libs/libc/net: Fix inet_pton(AF_INET6) field checks and accept an IPv4 tail
* [#21688](https://github.com/apache/nuttx/pull/21688) libs/libc/net: Make the IPv6 text of inet_ntop() follow RFC 5952
* [#22242](https://github.com/apache/nuttx/pull/22242) libs/libc/netdb: add getaddrinfo_a()
* [#22182](https://github.com/apache/nuttx/pull/22182) libs/libc/netdb: fix resource leaks of cancelled threads
* [#22438](https://github.com/apache/nuttx/pull/22438) libs/libc/netdb: Fail the build if NETDB_BUFSIZE is too small.
* [#22439](https://github.com/apache/nuttx/pull/22439) libs/libc/netdb: gethostbyname() gives AF_INET where the system has IPv4.
* [#22425](https://github.com/apache/nuttx/pull/22425) libs/libc/netdb: Push the cleanup handlers only with cancellation points.
* [#22581](https://github.com/apache/nuttx/pull/22581) libs/libc/pthread: Accept any pshared value in pthread_spin_init().
* [#21693](https://github.com/apache/nuttx/pull/21693) libs/libc/pthread: Implement spin locks with atomics.
* [#22414](https://github.com/apache/nuttx/pull/22414) libs/libc/sched: add user-space fast path for sched_getcpu()
* [#21648](https://github.com/apache/nuttx/pull/21648) libs/libc/search: Add lfind(), lsearch(), insque() and remque()
* [#21659](https://github.com/apache/nuttx/pull/21659) libs/libc/search: Resolve FDPIC descriptors in the tsearch() family
* [#22421](https://github.com/apache/nuttx/pull/22421) libs/libc/sim: write ELF64 relocations without unaligned stores
* [#22057](https://github.com/apache/nuttx/pull/22057) libs/libc/stdio: bypass fdsan for standard streams in freopen
* [#22317](https://github.com/apache/nuttx/pull/22317) libs/libc/stdio: default to LIBC_PRINTF_MINIMAL on DEFAULT_SMALL
* [#22240](https://github.com/apache/nuttx/pull/22240) libs/libc/stdio: scanf fixes
* [#22241](https://github.com/apache/nuttx/pull/22241) libs/libc/stdio: set the file offset on fflush() of a seekable read stream
* [#22179](https://github.com/apache/nuttx/pull/22179) libs/libc/stdio: stream conformance fixes
* [#22175](https://github.com/apache/nuttx/pull/22175) libs/libc/stdlib: fix strtol/strtold, add a heapsort qsort variant
* [#21563](https://github.com/apache/nuttx/pull/21563) libs/libc/stdlib: Stop mktemp() at a stat() error other than ENOENT.
* [#21493](https://github.com/apache/nuttx/pull/21493) libs/libc/stream: Add profiles and options to printf().
* [#21505](https://github.com/apache/nuttx/pull/21505) libs/libc/stream: Add %a, %b and the C23 lengths to printf(), and fix -0.0.
* [#22571](https://github.com/apache/nuttx/pull/22571) libs/libc/stream: fix size_t swallowing negative errno in bufferedoutstream_puts
* [#21474](https://github.com/apache/nuttx/pull/21474) libs/libc/stream: Fix the crashes and overflows of printf() for correct calls.
* [#21507](https://github.com/apache/nuttx/pull/21507) libs/libc/stream: Print floating point on the bits with integers in printf().
* [#21595](https://github.com/apache/nuttx/pull/21595) libs/libc/stream: Print nothing for %n when LIBC_PRINTF_PERCENT_N is off.
* [#21730](https://github.com/apache/nuttx/pull/21730) libs/libc/stream: Store a long double for %Lf in scanf()
* [#22239](https://github.com/apache/nuttx/pull/22239) libs/libc/string: add timingsafe_memcmp()
* [#22177](https://github.com/apache/nuttx/pull/22177) libs/libc/string: small conformance fixes
* [#21495](https://github.com/apache/nuttx/pull/21495) libs/libc/termios: check lib_get_tempbuffer() return in ttyname_r
* [#21921](https://github.com/apache/nuttx/pull/21921) libs/libc/time: fix POSIX TZ string handling without zoneinfo
* [#22610](https://github.com/apache/nuttx/pull/22610) libs/libc/time: Remove the quotes around the LIBC_LOCALTIME default
* [#22178](https://github.com/apache/nuttx/pull/22178) libs/libc/time: time zone and mktime fixes, strftime conversions
* [#22055](https://github.com/apache/nuttx/pull/22055) libs/libc/tls: disable TLS_EMUTLS by default on DEFAULT_SMALL
* [#22183](https://github.com/apache/nuttx/pull/22183) libs/libc/unistd: add fallocate() and statx(), pathconf names, weak getopt_long_option
* [#21674](https://github.com/apache/nuttx/pull/21674) libs/libc/unistd: Answer every POSIX name in sysconf()
* [#21564](https://github.com/apache/nuttx/pull/21564) libs/libc/unistd: End the options at "--" and at "-" in getopt().
* [#21491](https://github.com/apache/nuttx/pull/21491) libs/math32: fix division helpers and add portable 128-bit integer support
* [#22351](https://github.com/apache/nuttx/pull/22351) libs/math32: hoist log2ceil() out of invdiv_init_param(

tools
* [#22036](https://github.com/apache/nuttx/pull/22036) tools: add CMake support to refresh.sh and checkkconfig.py
* [#22259](https://github.com/apache/nuttx/pull/22259) tools: add symbolshare.py
* [#22266](https://github.com/apache/nuttx/pull/22266) tools: add symbolprefix.sh
* [#22408](https://github.com/apache/nuttx/pull/22408) tools/abi_check.py: improve symbol and source path resolution
* [#21602](https://github.com/apache/nuttx/pull/21602) tools/coredump: improvements to coredump.py
* [#22257](https://github.com/apache/nuttx/pull/22257) tools/nxstyle: skip the OpenSSL-to-Mbed-TLS compatibility wrapper
* [#22590](https://github.com/apache/nuttx/pull/22590) tools/stackusage: skip local labels in call graph parsing
* [#22526](https://github.com/apache/nuttx/pull/22526) tools/symbolprefix: pass objcopy rename arguments via a file
* [#22527](https://github.com/apache/nuttx/pull/22527) tools/symbolprefix: extract duplicate archive member

various
* [#21607](https://github.com/apache/nuttx/pull/21607) include: add missing includes and drop pthread.h from nuttx/userspace.h
* [#21797](https://github.com/apache/nuttx/pull/21797) include: Do not define bool through the standard headers
* [#21500](https://github.com/apache/nuttx/pull/21500) include: Make the limits and the formats of int_fast16_t fit the type.
* [#21571](https://github.com/apache/nuttx/pull/21571) include/limits.h: Add LONG_BIT and WORD_BIT.
* [#21529](https://github.com/apache/nuttx/pull/21529) include/limits.h: Set IOV_MAX to 1024
* [#22576](https://github.com/apache/nuttx/pull/22576) include/strings.h: Fix MISRA C-2012 Rule 10.4
* [#22283](https://github.com/apache/nuttx/pull/22283) include/addrenv: Clean the inclusion
* [#21764](https://github.com/apache/nuttx/pull/21764) include/assert: stringify assert expressions at the first macro level
* [#21843](https://github.com/apache/nuttx/pull/21843) include/atomic: add atomic_ptr_t and release_acquire cmpxchg
* [#22594](https://github.com/apache/nuttx/pull/22594) include/netinet: add struct ip.
* [#21600](https://github.com/apache/nuttx/pull/21600) include/nuttx: add unified tag header tag.h
* [#21561](https://github.com/apache/nuttx/pull/21561) include/nuttx/compiler.h: Hide object_size() with NUTTX_NO_EXTENSIONS.
* [#21498](https://github.com/apache/nuttx/pull/21498) include/nuttx/compiler.h: use the user label prefix in asm labels.
* [#21816](https://github.com/apache/nuttx/pull/21816) include/nuttx/i2c: add status and cancel ops
* [#21895](https://github.com/apache/nuttx/pull/21895) include/nuttx/irq.h: add irq_save/irq_restore
* [#21568](https://github.com/apache/nuttx/pull/21568) include/nuttx/lib/math.h: Give NAN with the sign bit clear.
* [#22009](https://github.com/apache/nuttx/pull/22009) include/nuttx/mpsc.h: add an intrusive MPSC lock-free queue
* [#21945](https://github.com/apache/nuttx/pull/21945) include/nuttx/ring.h: add a lock-free ring queue
* [#21675](https://github.com/apache/nuttx/pull/21675) include/nuttx/spi: rename SPI_STATUS_BUSY to SPI_STATUS_DEVBUSY
* [#21576](https://github.com/apache/nuttx/pull/21576) include/nuttx/uorb.h: use sensor_data_t for sensor_eng voltage
* [#21569](https://github.com/apache/nuttx/pull/21569) include/sys/param.h: Define the byte order macros.
* [#21527](https://github.com/apache/nuttx/pull/21527) include/sys/types.h: Make id_t unsigned, as uid_t and gid_t
* [#22583](https://github.com/apache/nuttx/pull/22583) include/sys/wait.h: Add W_EXITCODE() and W_STOPCODE().
* [#21547](https://github.com/apache/nuttx/pull/21547) openamp/libmetal: make metal_mutex a recursive spinlock by default

Build System
* [#21509](https://github.com/apache/nuttx/pull/21509) cmake: add HEAD source directly to nuttx target in cmake
* [#22100](https://github.com/apache/nuttx/pull/22100) cmake: fix and unify the NUTTX_EXTRA_FLAGS collection across arches
* [#22595](https://github.com/apache/nuttx/pull/22595) cmake: fix MSYS2 host detection and stale source copies on Windows
* [#22281](https://github.com/apache/nuttx/pull/22281) cmake: fix section not take effect
* [#21743](https://github.com/apache/nuttx/pull/21743) cmake: keep preprocess depfiles out of the ROMFS staging directory
* [#21712](https://github.com/apache/nuttx/pull/21712) CMake: Multiple bugfix and optimizations for build system reliability
* [#21604](https://github.com/apache/nuttx/pull/21604) cmake: strip absolute paths from __FILE__ macro
* [#21566](https://github.com/apache/nuttx/pull/21566) cmake/nuttx_add_application: Keep the UID, GID and MODE of an application

Architectural Support
New Architecture Support
* [#22513](https://github.com/apache/nuttx/pull/22513) arch/arm/efr32: Add EFR32MG24 and xG24-EK2703A support.

Improvements
* [#21866](https://github.com/apache/nuttx/pull/21866) arch/arm: Let ARM_TOOLCHAIN_CLANG depend on !LIBM_TOOLCHAIN again.
* [#21738](https://github.com/apache/nuttx/pull/21738) arch/arm: add arm_a_r dir
* [#21689](https://github.com/apache/nuttx/pull/21689) arch/arm: prevent unwinding to invalid addresses from signal handlers
* [#21854](https://github.com/apache/nuttx/pull/21854) arch/arm: Disable I2C NACKIE when a transfer ends.
* [#21784](https://github.com/apache/nuttx/pull/21784) arch/arm: move CP15 definitions to arm_a_r
* [#21982](https://github.com/apache/nuttx/pull/21982) arch/arm: consolidate shared ARM A/R sources in arm_a_r
* [#22271](https://github.com/apache/nuttx/pull/22271) arch/arm: allow boards to override the IDLE stack base
* [#22038](https://github.com/apache/nuttx/pull/22038) arch/arm: unify ARM-M NVIC priority header and fix nxstyle issues in touched files
* [#21551](https://github.com/apache/nuttx/pull/21551) arch/arm: armv6/7/8-m: dispatch PendSV only if a handler is attached
* [#22309](https://github.com/apache/nuttx/pull/22309) arch/arm: Add the PortalPlayer PP502x chip and the Apple iPod Video board.
* [#22374](https://github.com/apache/nuttx/pull/22374) arch/arm: Consolidate duplicated ARM Cortex-M support into the common `arch/arm/arm_m` implementation.
* [#22518](https://github.com/apache/nuttx/pull/22518) arch/arm: use architecture-specific CACR address
* [#22148](https://github.com/apache/nuttx/pull/22148) arch/arm_a_r: consolidate common ARM A/R architecture code
* [#22229](https://github.com/apache/nuttx/pull/22229) arch/arm_a_r: consolidate common ARM A/R implementations
* [#21997](https://github.com/apache/nuttx/pull/21997) arch/arm_m: add directory and move arm_tcbinfo into arm_m
* [#22489](https://github.com/apache/nuttx/pull/22489) arch/arm_m: Consolidate ARM-M Architecture Implementations
* [#22210](https://github.com/apache/nuttx/pull/22210) arch/arm_m: Consolidate Common ARM-M Implementations and Headers
* [#22295](https://github.com/apache/nuttx/pull/22295) arch/arm_m: consolidate exception and vector implementations
* [#22151](https://github.com/apache/nuttx/pull/22151) arch/arm_m: consolidate IRQ and barrier headers
* [#22037](https://github.com/apache/nuttx/pull/22037) arch/arm_m: merge ARM-M syscall dispatch implementation
* [#22028](https://github.com/apache/nuttx/pull/22028) arch/arm/armv7-m: Align the MPU region base to the final region size.
* [#22533](https://github.com/apache/nuttx/pull/22533) arch/arm/armv7-r,armv8-r: add CFI directives to the exception vectors
* [#21858](https://github.com/apache/nuttx/pull/21858) arch/arm/armv8-r: AArch32 support for QEMU Cortex-R52
* [#22403](https://github.com/apache/nuttx/pull/22403) arch/arm/armv7-r: add mpu_allocregions() and mpu_modify_regions()
* [#21863](https://github.com/apache/nuttx/pull/21863) arch/arm/armv8-r: fix CP15 header include path
* [#21840](https://github.com/apache/nuttx/pull/21840) arch/arm/clang.cmake: keep -pg out of link flags

ARM
* [#21516](https://github.com/apache/nuttx/pull/21516) arch/arm/imxrt: Add adc driver for IMXRT118x
* [#21555](https://github.com/apache/nuttx/pull/21555) arch/arm/imxrt: imxrt_enet: keep autonegotiation on when it times…
* [#21476](https://github.com/apache/nuttx/pull/21476) arch/arm/imxrt: NETC driver
* [#21552](https://github.com/apache/nuttx/pull/21552) arch/arm/imxrt: no PendSV panic handler with high priority interr…
* [#22015](https://github.com/apache/nuttx/pull/22015) arch/arm/kinetis: Implement basic ADC
* [#21573](https://github.com/apache/nuttx/pull/21573) arch/arm/n32h7: Fix data loss caused by DMA interrupt clearing.
* [#21539](https://github.com/apache/nuttx/pull/21539) arch/arm/nrf91/nrf91_errata.c: fix Kconfig names for errata 15 and 31
* [#22111](https://github.com/apache/nuttx/pull/22111) arch/arm/rp23xx: Fix interrupt disable and priority bugs
* [#22138](https://github.com/apache/nuttx/pull/22138) arch/arm/rp23xx: Fix PSRAM heap init and no-PSRAM fallback
* [#21700](https://github.com/apache/nuttx/pull/21700) arch/arm/rp23xx: Keep atomic operations out of the PSRAM with SMP
* [#22114](https://github.com/apache/nuttx/pull/22114) arch/arm/rzv2h: Add CAN-FD driver for Renesas RZ/V2H
* [#22109](https://github.com/apache/nuttx/pull/22109) arch/arm/rzv2h: Add GPT PWM driver for Renesas RZ/V2H
* [#22130](https://github.com/apache/nuttx/pull/22130) arch/arm/rzv2h: Add OpenAMP/RPMsg support for Renesas RZ/V2H
* [#22112](https://github.com/apache/nuttx/pull/22112) arch/arm/rzv2h: Add RIIC and SCI I2C drivers for Renesas RZ/V2H
* [#22125](https://github.com/apache/nuttx/pull/22125) arch/arm/rzv2h: Add RTC support for Renesas RZ/V2H
* [#21783](https://github.com/apache/nuttx/pull/21783) arch/arm/rzv2h: Add RZ/V2H arch, Cortex-R8, EVK/RDK board and documentation support
* [#22121](https://github.com/apache/nuttx/pull/22121) arch/arm/rzv2h: Add xSPI QSPI driver for Renesas RZ/V2H
* [#22076](https://github.com/apache/nuttx/pull/22076) arch/arm/stm32: Add an optional hook before clock setup.
* [#21591](https://github.com/apache/nuttx/pull/21591) arch/arm/stm32: Add RTC driver for STM32N6 and STM32H5
* [#21814](https://github.com/apache/nuttx/pull/21814) arch/arm/stm32: Address several capture issues
* [#21987](https://github.com/apache/nuttx/pull/21987) arch/arm/stm32: Do not ask for the PHY status register with PHYLIB.
* [#21892](https://github.com/apache/nuttx/pull/21892) arch/arm/stm32: disable UE in stm32_serial_m0_v3 setformat
* [#21882](https://github.com/apache/nuttx/pull/21882) arch/arm/stm32: fix link error when no U(S)ART is enabled
* [#21894](https://github.com/apache/nuttx/pull/21894) arch/arm/stm32: fix UE handling in stm32_serial_m3m4 setformat for F3/G4
* [#21583](https://github.com/apache/nuttx/pull/21583) arch/arm/stm32: Use the common RNG driver for STM32H5, STM32H7 and STM32N6
* [#22313](https://github.com/apache/nuttx/pull/22313) arch/arm/stm32: Unify the DMA2D drivers and add STM32N6 DMA2D
* [#21520](https://github.com/apache/nuttx/pull/21520) arch/arm/stm32g0: fdcan character driver support
* [#21598](https://github.com/apache/nuttx/pull/21598) arch/arm/stm32n6: Add all U(S)ARTs and LPUART1
* [#22306](https://github.com/apache/nuttx/pull/22306) arch/arm/stm32n6: Add DCMIPP and CSI-2 camera support
* [#21969](https://github.com/apache/nuttx/pull/21969) arch/arm/stm32n6: Add Ethernet support
* [#21694](https://github.com/apache/nuttx/pull/21694) arch/arm/stm32n6: add I2C support
* [#22007](https://github.com/apache/nuttx/pull/22007) arch/arm/stm32n6: Add LTDC support
* [#22008](https://github.com/apache/nuttx/pull/22008) arch/arm/stm32n6: Add SDMMC support
* [#21864](https://github.com/apache/nuttx/pull/21864) arch/arm/stm32n6: Add SPI support
* [#22117](https://github.com/apache/nuttx/pull/22117) arch/arm/stm32n6: Add USB host support
* [#22003](https://github.com/apache/nuttx/pull/22003) arch/arm/stm32n6: Enable the L1 caches
* [#21575](https://github.com/apache/nuttx/pull/21575) arch/arm/stm32n6: Fix the clock start-up, boot and MVE support
* [#22022](https://github.com/apache/nuttx/pull/22022) arch/arm/stm32h7: Fail a serial open when no DMA stream is free.
* [#22018](https://github.com/apache/nuttx/pull/22018) arch/arm/stm32h7: Fix QSPI polling transfers.
* [#21503](https://github.com/apache/nuttx/pull/21503) arch/arm/stm32h7: Fix the PCLK1 prescaler mask.
* [#22292](https://github.com/apache/nuttx/pull/22292) arch/arm/stm32u3: Add DAC support
* [#22534](https://github.com/apache/nuttx/pull/22534) arch/arm/stm32h5: usbfs: Fix styles
* [#22531](https://github.com/apache/nuttx/pull/22531) arch/arm/stm32h5: usbfs: Free the PMA buffer on freeep
* [#22532](https://github.com/apache/nuttx/pull/22532) arch/arm/stm32h5: usbfs: Track pending OUT data per endpoint
* [#22530](https://github.com/apache/nuttx/pull/22530) arch/arm/stm32h5: usbfs: Use all PMA buffers

ARM64
* [#22048](https://github.com/apache/nuttx/pull/22048) arch/arm64: add 16-byte alignment to struct arm_mmu_region
* [#21631](https://github.com/apache/nuttx/pull/21631) arch/arm64: add CFI debug frames and use generic high-priority interrupts
* [#21989](https://github.com/apache/nuttx/pull/21989) arch/arm64: add dynamic MPU protection for FVP ARMv8-R
* [#22373](https://github.com/apache/nuttx/pull/22373) arch/arm64: add FVP/R82 BMP support
* [#21663](https://github.com/apache/nuttx/pull/21663) arch/arm64: add NuttX SPD SMC function IDs to syscall.h
* [#21751](https://github.com/apache/nuttx/pull/21751) arch/arm64: add TrustZone idle world-switch and secure SGI support
* [#22080](https://github.com/apache/nuttx/pull/22080) arch/arm64: consolidate common boot sequence and centralize D-Cache lifecycle
* [#21701](https://github.com/apache/nuttx/pull/21701) arch/arm64: Define the GIC PPI numbers for GICv3 too
* [#22173](https://github.com/apache/nuttx/pull/22173) arch/arm64: fix `up_getsp()` to return the real stack pointer
* [#21988](https://github.com/apache/nuttx/pull/21988) arch/arm64: fix compile error
* [#21622](https://github.com/apache/nuttx/pull/21622) arch/arm64: Fix secure-world timer interrupt routing
* [#22096](https://github.com/apache/nuttx/pull/22096) arch/arm64: gicv2: implement up_trigger_irq
* [#22559](https://github.com/apache/nuttx/pull/22559) arch/arm64: Make panic switch registration static
* [#21992](https://github.com/apache/nuttx/pull/21992) arch/arm64: move gicv3_rdist_enable before gic_validate_redist_version
* [#21748](https://github.com/apache/nuttx/pull/21748) arch/arm64: optimize startup by skipping zero-BSS initialization
* [#22090](https://github.com/apache/nuttx/pull/22090) arch/arm64: parenthesize MPU_REGION_ENTRY macro parameters
* [#22312](https://github.com/apache/nuttx/pull/22312) arch/arm64: preserve secondary IDLE TLS during stack coloration
* [#21680](https://github.com/apache/nuttx/pull/21680) arch/arm64: qemu: wait for UART FIFO space
* [#21753](https://github.com/apache/nuttx/pull/21753) arch/arm64: release virtual timer IRQ for non-secure Linux REE
* [#22043](https://github.com/apache/nuttx/pull/22043) arch/arm64: stop storing exception_depth in tpidrro_el0
* [#21990](https://github.com/apache/nuttx/pull/21990) arch/arm64: support more than 8 CPUS when SMP
* [#22460](https://github.com/apache/nuttx/pull/22460) arch/arm64: support BMP SMP calls and secure-world doorbells
* [#21732](https://github.com/apache/nuttx/pull/21732) arch/arm64: Use the arch timer for perf events with SMP
* [#22520](https://github.com/apache/nuttx/pull/22520) arch/arm,arm64: skip null entries when calling static constructors
* [#21699](https://github.com/apache/nuttx/pull/21699) arch/arm64/gic: add TrustZone dual-security GICv3 support
* [#21739](https://github.com/apache/nuttx/pull/21739) arch/arm64/goldfish: align chip.h definitions with QEMU chip.h
* [#22176](https://github.com/apache/nuttx/pull/22176) arch/arm64/imx95: enable SCMI pinctrl, LPUART5, USB device/host, and `/data` automount
* [#22082](https://github.com/apache/nuttx/pull/22082) arch/arm64/imx95: enable SMP on i.MX95, expand DRAM to 512 MB, and align nsh_smp defconfig
* [#21661](https://github.com/apache/nuttx/pull/21661) arch/arm64/qemu: add TrustZone memory layout and shared memory mapping
* [#21670](https://github.com/apache/nuttx/pull/21670) arch/arm64/smp: skip PSCI CPU_ON when running as TrustZone secure OS
* [#21662](https://github.com/apache/nuttx/pull/21662) arch/arm64/timer: add secure and non-secure physical timer support

RISC-V
* [#21865](https://github.com/apache/nuttx/pull/21865) arch/risc-v: add RustSBI firmware build for QEMU virt
* [#21867](https://github.com/apache/nuttx/pull/21867) arch/risc-v: move NuttSBI into sbi directory
* [#21875](https://github.com/apache/nuttx/pull/21875) arch/risc-v: organize SBI implementations
* [#22555](https://github.com/apache/nuttx/pull/22555) arch/risc-v: Read the thread pointer of a fork() child before the copy.
* [#21524](https://github.com/apache/nuttx/pull/21524) arch/risc-v: Use __asm__ and __volatile__ in <arch/syscall.h>
* [#22307](https://github.com/apache/nuttx/pull/22307) arch/risc-v/debug: fix triggers for Debug Spec 1.0
* [#21860](https://github.com/apache/nuttx/pull/21860) arch/risc-v/src/mpfs: fix undefined MPFS_CAN_RX_MSG_AMR_ID_SHIFT

SIM
* [#22004](https://github.com/apache/nuttx/pull/22004) arch/sim: add JPEG M2M decoder driver using libjpeg
* [#22247](https://github.com/apache/nuttx/pull/22247) arch/sim: add missing module link option
* [#22617](https://github.com/apache/nuttx/pull/22617) arch/sim: add the blk, ping, gpio, i2c and spi vdevs to the rptun table
* [#21628](https://github.com/apache/nuttx/pull/21628) arch/sim: camera loop config, sensor controls and m2m buffer leak
* [#21737](https://github.com/apache/nuttx/pull/21737) arch/sim: Deliver a signal after the interrupt, not in it
* [#22280](https://github.com/apache/nuttx/pull/22280) arch/sim: fixes for the customized user heap
* [#22273](https://github.com/apache/nuttx/pull/22273) arch/sim: give the custom heap static its own name
* [#22136](https://github.com/apache/nuttx/pull/22136) arch/sim: Update posix/sim_hostuart with POSIX pseudo-terminal calls.
* [#21633](https://github.com/apache/nuttx/pull/21633) arch/sim/alsa: Skip mixer calls when no host volume element
* [#22074](https://github.com/apache/nuttx/pull/22074) arch/sim/sim_rptun: serial vdev, configured CPU names, vdev carveout names

X86_64
* [#21964](https://github.com/apache/nuttx/pull/21964) arch/x86_64: Offer SCHED_TICKLESS only with a tickless timer driver.
* [#21897](https://github.com/apache/nuttx/pull/21897) arch/x86_64: Put each signal handler of a delivery under the interrupted code.
* [#21965](https://github.com/apache/nuttx/pull/21965) arch/x86_64/intel64: Fix the perf events with the HPET timer.
* [#21966](https://github.com/apache/nuttx/pull/21966) arch/x86_64/intel64: Fix the precision and the SMP step of the TSC RTC.
* [#21489](https://github.com/apache/nuttx/pull/21489) arch/x86_64/intel64: Give the SYSRET selector base the user RPL.
* [#21963](https://github.com/apache/nuttx/pull/21963) arch/x86_64/intel64: Panic on a divide error in the kernel.
* [#21967](https://github.com/apache/nuttx/pull/21967) arch/x86_64/intel64: Require a TSC timer for CONFIG_RTC_HIRES.
* [#21942](https://github.com/apache/nuttx/pull/21942) arch/x86_64/intel64: Use the CMOS clock as the RTC without RTC_HIRES.

TRICORE
* [#22297](https://github.com/apache/nuttx/pull/22297) arch/tricore: Add a GPIO interface and driver for the AURIX ports (12/n)
* [#22556](https://github.com/apache/nuttx/pull/22556) arch/tricore: add DLMU support and TC48x/TC4ZX build variants
* [#21549](https://github.com/apache/nuttx/pull/21549) arch/tricore: add initial protected mode support
* [#21639](https://github.com/apache/nuttx/pull/21639) arch/tricore: add register info to tcbinfo
* [#21874](https://github.com/apache/nuttx/pull/21874) arch/tricore: add vfork support
* [#21635](https://github.com/apache/nuttx/pull/21635) arch/tricore: Adjust hwdebug breakpoint function.
* [#21634](https://github.com/apache/nuttx/pull/21634) arch/tricore: Build without the iLLD (7/n)
* [#21608](https://github.com/apache/nuttx/pull/21608) arch/tricore: change allsysms tmp to c file
* [#21545](https://github.com/apache/nuttx/pull/21545) arch/tricore: Drive the ASCLIN UART without the iLLD (6/n))
* [#21740](https://github.com/apache/nuttx/pull/21740) arch/tricore: fix hwdebug build error
* [#21940](https://github.com/apache/nuttx/pull/21940) arch/tricore: Fix the make build of the PPRS support
* [#22126](https://github.com/apache/nuttx/pull/22126) arch/tricore: Fix vfork lower context restore
* [#22561](https://github.com/apache/nuttx/pull/22561) arch/tricore: improve TASKING toolchain compatibility
* [#21504](https://github.com/apache/nuttx/pull/21504) arch/tricore: Native interrupt vector and interrupt router access (2/n)
* [#21496](https://github.com/apache/nuttx/pull/21496) arch/tricore: Native trap vector table and trap handling
* [#22378](https://github.com/apache/nuttx/pull/22378) arch/tricore: optimize interrupt handling
* [#21951](https://github.com/apache/nuttx/pull/21951) arch/tricore: Optimize the trap/interrupt vectors.s codestyle and small improvment
* [#21518](https://github.com/apache/nuttx/pull/21518) arch/tricore: Program the system timer without the iLLD (3/n)
* [#21519](https://github.com/apache/nuttx/pull/21519) arch/tricore: Set up the watchdogs and clocks without the iLLD (4/n)
* [#21805](https://github.com/apache/nuttx/pull/21805) arch/tricore: Select the AURIX family and chip with Kconfig choices (8/n)
* [#22479](https://github.com/apache/nuttx/pull/22479) arch/tricore: small cache, build and robustness fixes
* [#21546](https://github.com/apache/nuttx/pull/21546) arch/tricore: Start up TC3xx and TC4xx without the iLLD (5/n)
* [#22560](https://github.com/apache/nuttx/pull/22560) arch/tricore: support per-CPU state and stack selection for BMP
* [#21977](https://github.com/apache/nuttx/pull/21977) arch/tricore: Supports  common clock reference across different cores and feature is configurable.
* [#21550](https://github.com/apache/nuttx/pull/21550) arch/tricore: use __asm__/__volatile__ for tasking tc3xx/tc4xx
* [#21486](https://github.com/apache/nuttx/pull/21486) arch/tricore: Use native core register definitions in the common code
XTENSA
* [#22602](https://github.com/apache/nuttx/pull/22602) arch/xtensa: Add current() and CONFIG_ONESHOT_COUNT support to the CCOUNT oneshot
* [#22115](https://github.com/apache/nuttx/pull/22115) arch/xtensa: fix backtrace buffer overflow when size is zero
* [#22612](https://github.com/apache/nuttx/pull/22612) arch/xtensa: Fix the xt-clang toolchain options
* [#22603](https://github.com/apache/nuttx/pull/22603) arch/xtensa: Fix up_getpc(), up_enable_dcache() and the unhandled exception vectors
* [#22604](https://github.com/apache/nuttx/pull/22604) arch/xtensa: Save and restore BR and the MAC16 registers on context switch
* [#22605](https://github.com/apache/nuttx/pull/22605) arch/xtensa: Support single-step debugpoints
* [#22608](https://github.com/apache/nuttx/pull/22608) arch/xtensa: Use per-CPU variables for the SPI flash operation state
* [#22613](https://github.com/apache/nuttx/pull/22613) arch/xtensa/esp32: Include the headers that are used directly
* [#22611](https://github.com/apache/nuttx/pull/22611) arch/xtensa/esp32s3: Deinitialize the SPI slave controller on unbind
* [#22468](https://github.com/apache/nuttx/pull/22468) arch/xtensa/esp32s3: Do not block for ever in the USB-Serial driver without a host.
* [#22465](https://github.com/apache/nuttx/pull/22465) arch/xtensa/esp32s3: Fix the link with DMA and setmode() of the QSPI driver.
* [#21761](https://github.com/apache/nuttx/pull/21761) arch/xtensa/esp32s3: fix USB OTG request lifecycle on SMP
* [#22405](https://github.com/apache/nuttx/pull/22405) arch/xtensa/esp32s3: Fix USB Serial/JTAG console input loss
* [#22463](https://github.com/apache/nuttx/pull/22463) arch/xtensa/esp32s3: Make UART0 usable when it is not the console.

Driver Support
New Driver Support
* [#22153](https://github.com/apache/nuttx/pull/22153) drivers/note: add t32fdx driver
* [#22398](https://github.com/apache/nuttx/pull/22398) drivers/input: Add CST92xx capacitive touch controller driver
* [#21714](https://github.com/apache/nuttx/pull/21714) drivers/ioexpander: add the ARM PL061 GPIO controller driver
* [#22150](https://github.com/apache/nuttx/pull/22150) drivers/leds: Add LED1642GW LED driver
* [#22400](https://github.com/apache/nuttx/pull/22400) drivers/lcd: Add CO5300 QSPI AMOLED driver
* [#22592](https://github.com/apache/nuttx/pull/22592) drivers/net/phy: Add Microchip KSZ9131 PHYLIB driver
* [#21502](https://github.com/apache/nuttx/pull/21502) drivers/note: add note over netdev (with netpoll support)
* [#22399](https://github.com/apache/nuttx/pull/22399) drivers/power: Add AXP2101 PMIC driver
* [#21981](https://github.com/apache/nuttx/pull/21981) drivers/rpmsg: add the rpmsg char driver
* [#22249](https://github.com/apache/nuttx/pull/22249) drivers/sensors: add X-NUCLEO-IKS01A2 shield support for stm32
* [#21980](https://github.com/apache/nuttx/pull/21980) drivers/tee: add dummy OP-TEE server driver
* [#21850](https://github.com/apache/nuttx/pull/21850) drivers/timers: add ARM CMSDK APB watchdog (SP805-class) driver
* [#21935](https://github.com/apache/nuttx/pull/21935) drivers/timers: add i.MX GPT OCU and ICU lower-half driver
* [#22397](https://github.com/apache/nuttx/pull/22397) drivers/timers: Add PCF85063 RTC driver
* [#21887](https://github.com/apache/nuttx/pull/21887) drivers/timers: add SiFive PWM lower-half driver
* [#21849](https://github.com/apache/nuttx/pull/21849) drivers/timers: add SP804 dual timer driver
* [#21851](https://github.com/apache/nuttx/pull/21851) drivers/timers: add the OCU (Output Compare Unit) driver framework
* [#22252](https://github.com/apache/nuttx/pull/22252) drivers/video: Add the Sony IMX335 image sensor driver
* [#22026](https://github.com/apache/nuttx/pull/22026) drivers/video: Add the ST VL53L5CX multizone ToF driver
* [#22167](https://github.com/apache/nuttx/pull/22167) drivers/virtio: add a virtqueue ping device
* [#22011](https://github.com/apache/nuttx/pull/22011) drivers/virtio: add the virtio-crypto driver
* [#21861](https://github.com/apache/nuttx/pull/21861) drivers/virtio: add VirtIO I2C, SPI and GPIO frontend drivers
* [#22170](https://github.com/apache/nuttx/pull/22170) drivers/virtio-crypto: add asymmetric support and the vhost-crypto backend

Improvements
* [#22363](https://github.com/apache/nuttx/pull/22363) drivers: regulator_rpmsg and reset_rpmsg client endpoints at RPMSG_PRIO_RT, reset_rpmsg build fixes
* [#22589](https://github.com/apache/nuttx/pull/22589) drivers: remove the dead return value checks of nxmutex_lock()
* [#21562](https://github.com/apache/nuttx/pull/21562) drivers/audio/audio_null: Set the playback flag of the new device.
* [#21594](https://github.com/apache/nuttx/pull/21594) drivers/analog: replace critical_section to spinlock
* [#21638](https://github.com/apache/nuttx/pull/21638) drivers/can: fixes for Kvaser and CTU CAN FD PCI drivers
* [#21991](https://github.com/apache/nuttx/pull/21991) drivers/can/ctucanfd: Keep TX packets until their TXT buffer is done.
* [#22197](https://github.com/apache/nuttx/pull/22197) drivers/can/ctucanfd: Re-enable RX interrupts without pending RX frames.
* [#22417](https://github.com/apache/nuttx/pull/22417) drivers/can/kvaser_pci.c: Stop the socket ISR when nothing is pending.
* [#22086](https://github.com/apache/nuttx/pull/22086) drivers/clk/clk_rpmsg: client callback in the rx interrupt, drop the response flag
* [#22127](https://github.com/apache/nuttx/pull/22127) drivers/devicetree: register more devices from the device tree
* [#22060](https://github.com/apache/nuttx/pull/22060) drivers/dma-buf: add an optional reserved region for the system heap
* [#22095](https://github.com/apache/nuttx/pull/22095) drivers/goldfish/battery: start the battery work during driver initialization
* [#21642](https://github.com/apache/nuttx/pull/21642) drivers/i2c-slave: use a spinlock instead of a mutex
* [#22219](https://github.com/apache/nuttx/pull/22219) drivers/i2c: add dummy bus and rpmsg support
* [#21658](https://github.com/apache/nuttx/pull/21658) drivers/input: add mouse GRAB ioctl
* [#21606](https://github.com/apache/nuttx/pull/21606) drivers/input: Add virtual mouse support through uinput
* [#22370](https://github.com/apache/nuttx/pull/22370) drivers/input: use spinlocks in the touchscreen upper half
* [#22051](https://github.com/apache/nuttx/pull/22051) drivers/input/virtio_key_decode: Decode the bracket keys as '[' and ']'
* [#21697](https://github.com/apache/nuttx/pull/21697) drivers/ioexpander: use a spinlock in the GPIO driver and add GPIOC_TOGGLE
* [#22478](https://github.com/apache/nuttx/pull/22478) drivers/ivshmem: add the QEMU ivshmem-flat backend
* [#22453](https://github.com/apache/nuttx/pull/22453) drivers/ivshmem: split the ivshmem bus out of pci_ivshmem
* [#21587](https://github.com/apache/nuttx/pull/21587) drivers/loop: fix wrong-offset transfers from unprotected f_pos
* [#22091](https://github.com/apache/nuttx/pull/22091) drivers/misc: make /dev/mem a linearized file with seek support
* [#21800](https://github.com/apache/nuttx/pull/21800) drivers/misc/optee: fix compile error
* [#21934](https://github.com/apache/nuttx/pull/21934) drivers/misc/rpmsgdev: add BATIOC_CAPACITY/CHIPID
* [#22234](https://github.com/apache/nuttx/pull/22234) drivers/misc/rpmsgdev: split reads, request buffers (part 2/3)
* [#22338](https://github.com/apache/nuttx/pull/22338) drivers/misc/rpmsgdev_server: keep the work queue per CPU in BMP mode
* [#22364](https://github.com/apache/nuttx/pull/22364) drivers/misc/rpmsgblk: keep a copy of the remote cpu and path, no ioctl copy from NULL
* [#22110](https://github.com/apache/nuttx/pull/22110) drivers/misc/ramdisk: support register with config and unregister
* [#22525](https://github.com/apache/nuttx/pull/22525) drivers/mtd: zero-initialize the NVS config state
* [#22020](https://github.com/apache/nuttx/pull/22020) drivers/mtd/filemtd: report I/O errors of the backing file
* [#22191](https://github.com/apache/nuttx/pull/22191) drivers/mtd/rpmsgmtd: unregister, wait for the server, RT client, build and UBSan fixes
* [#22039](https://github.com/apache/nuttx/pull/22039) drivers/net: Take the device lock around each received frame.
* [#21931](https://github.com/apache/nuttx/pull/21931) drivers/net/vlan: strip VLAN RX off the real device lock, plus VLAN fixes
* [#22288](https://github.com/apache/nuttx/pull/22288) drivers/net: replace the TX quota of the lower half with the -EBUSY contract
* [#22230](https://github.com/apache/nuttx/pull/22230) drivers/net: Retry a transient TX failure instead of dropping the packet
* [#22432](https://github.com/apache/nuttx/pull/22432) drivers/net/tun.c: Let a signal end a blocked read() or write().
* [#22389](https://github.com/apache/nuttx/pull/22389) drivers/note: add CONFIG_DRIVERS_NOTE_CPUID
* [#21926](https://github.com/apache/nuttx/pull/21926) drivers/note: add NOTERAM_TEXT_DUMP to optionally exclude text dump
* [#21708](https://github.com/apache/nuttx/pull/21708) drivers/note: fix note length handling
* [#22302](https://github.com/apache/nuttx/pull/22302) drivers/note: noteram text dump format fixes
* [#22250](https://github.com/apache/nuttx/pull/22250) drivers/note: noteram, noterpmsg and note driver fixes
* [#22551](https://github.com/apache/nuttx/pull/22551) drivers/note: start the rpmsg note server on one CPU in BMP mode
* [#22103](https://github.com/apache/nuttx/pull/22103) drivers/pci: fix minor issue about mismatch member
* [#22152](https://github.com/apache/nuttx/pull/22152) drivers/pci: multi domains
* [#22346](https://github.com/apache/nuttx/pull/22346) drivers/pci/pci_epc: create the DMA heap with mm_initialize()
* [#21938](https://github.com/apache/nuttx/pull/21938) drivers/pipes: validate parameters and flags in pipe2 and file_pipe
* [#22348](https://github.com/apache/nuttx/pull/22348) drivers/pipes: default DEV_PIPE_NPOLLWAITERS to 2 on DEFAULT_SMALL
* [#21592](https://github.com/apache/nuttx/pull/21592) drivers/pipes: replace rmutex with rspinlock
* [#22406](https://github.com/apache/nuttx/pull/22406) drivers/pipes: support global var under bmp mode
* [#21636](https://github.com/apache/nuttx/pull/21636) drivers/power/pm: fix deadlock in pm_auto_update
* [#21846](https://github.com/apache/nuttx/pull/21846) drivers/pwm: using ub32_t to support fixed point frequency
* [#21586](https://github.com/apache/nuttx/pull/21586) drivers/rc: using small spin lock to instead enter_critical_section
* [#22504](https://github.com/apache/nuttx/pull/22504) drivers/reset: add reset_ipc cross-core panic/reset module
* [#22194](https://github.com/apache/nuttx/pull/22194) drivers/reset: give reset_control_ops::reset and ::assert a reason
* [#22502](https://github.com/apache/nuttx/pull/22502) drivers/reset: make the controller list per-CPU under BMP
* [#22290](https://github.com/apache/nuttx/pull/22290) drivers/rptun: add a synchronous start mode without a worker thread
* [#22335](https://github.com/apache/nuttx/pull/22335) drivers/rptun: BMP per-CPU instance list and notifiers, reboot-notifier reset by default
* [#21765](https://github.com/apache/nuttx/pull/21765) drivers/rptun: complete the peer reset on reboot, poweroff and panic
* [#22285](https://github.com/apache/nuttx/pull/22285) drivers/rptun: double free on autostart failure, keep the instance until the last close after unlink
* [#22318](https://github.com/apache/nuttx/pull/22318) drivers/rptun: go back to offline when the start fails before running
* [#22232](https://github.com/apache/nuttx/pull/22232) drivers/rptun: name the remote core in its panic, pause peers during a panic, peer coredump regions, STOP request, unlink
* [#22326](https://github.com/apache/nuttx/pull/22326) drivers/rptun: optionally silence syslog on a remote-triggered panic
* [#22284](https://github.com/apache/nuttx/pull/22284) drivers/rptun: peer status handling (foreach continues, lstatus, TrustZone PAUSE, PAUSE timeout)
* [#21542](https://github.com/apache/nuttx/pull/21542) drivers/rptun: replace the command mailbox with a status bitmap
* [#22286](https://github.com/apache/nuttx/pull/22286) drivers/rptun: reset wait log, _emerg(), RPTUN_TRACE_DUMP for the peer syslog dump
* [#22192](https://github.com/apache/nuttx/pull/22192) drivers/rptun: rptun_dump_resource(), peer syslog dump on halt, 1 ms device poll
* [#22616](https://github.com/apache/nuttx/pull/22616) drivers/rptun: rptun_ivshmem CAN/crypto/ping/GPIO vdevs, 8 KiB default thread stack
* [#22327](https://github.com/apache/nuttx/pull/22327) drivers/rptun: select what RPTUNIOC_DUMP dumps
* [#22601](https://github.com/apache/nuttx/pull/22601) drivers/rptun: stop the peer without the local teardown in a dying core
* [#21723](https://github.com/apache/nuttx/pull/21723) drivers/rptun: use the nuttx list instead of libmetal for the instances
* [#21818](https://github.com/apache/nuttx/pull/21818) drivers/rptun/rptun_ivshmem: vsock and net entries, vendor resource tables
* [#21947](https://github.com/apache/nuttx/pull/21947) drivers/rptun/rptun_ivshmem: add vhost i2c/spi/rpmb vdevs to the resource table
* [#21968](https://github.com/apache/nuttx/pull/21968) drivers/rpmsg: add a memory pool and rpmsg_alloc_buf()/rpmsg_free_buf()
* [#22334](https://github.com/apache/nuttx/pull/22334) drivers/rpmsg: BMP per-CPU state (rpmsg core)
* [#22058](https://github.com/apache/nuttx/pull/22058) drivers/rpmsg: Coverity cleanups in rpmsg.c and rpmsg_virtio.c
* [#22248](https://github.com/apache/nuttx/pull/22248) drivers/rpmsg: default the work queue stack to 8192 on 64-bit
* [#21971](https://github.com/apache/nuttx/pull/21971) drivers/rpmsg: dispatch rx in per-device work queues
* [#22140](https://github.com/apache/nuttx/pull/22140) drivers/rpmsg: local alloc signal, configurable recursion limit, inline rx helpers
* [#22237](https://github.com/apache/nuttx/pull/22237) drivers/rpmsg: ns-bind records from the rpmsg pool, unbound RT endpoint on the ns work queue
* [#22195](https://github.com/apache/nuttx/pull/22195) drivers/rpmsg: set endpoint priority to RT for ioe_rpmsg and rpmsgblk
* [#22075](https://github.com/apache/nuttx/pull/22075) drivers/rpmsg: support rpmsg_alloc_buf() on the virtio device side
* [#22291](https://github.com/apache/nuttx/pull/22291) drivers/rpmsg: tune the recursion limit for stack size and sim
* [#22564](https://github.com/apache/nuttx/pull/22564) drivers/rpmsg: use _emerg() instead of syslog(LOG_EMERG)
* [#21757](https://github.com/apache/nuttx/pull/21757) drivers/rpmsg: use the nuttx list, container_of and syslog
* [#22265](https://github.com/apache/nuttx/pull/22265) drivers/rpmsg: unregister endpoints before destroying the device
* [#21609](https://github.com/apache/nuttx/pull/21609) drivers/rpmsg: verbose dump ops and panic-time dump
* [#21873](https://github.com/apache/nuttx/pull/21873) drivers/rpmsg/rpmsg_ping: add a real-time ping endpoint
* [#22255](https://github.com/apache/nuttx/pull/22255) drivers/rpmsg/rpmsg_ping: log the start and end of each ping run
* [#22372](https://github.com/apache/nuttx/pull/22372) drivers/rpmsg/rpmsg_port: call ns_bound_cb when data arrives before the ns ack
* [#22264](https://github.com/apache/nuttx/pull/22264) drivers/rpmsg/rpmsg_port: reuse the common name service handling
* [#22482](https://github.com/apache/nuttx/pull/22482) drivers/rpmsg/rpmsg_port_spi: never send a zero CRC
* [#22491](https://github.com/apache/nuttx/pull/22491) drivers/rpmsg/rpmsg_port_spi: fix the 64-bit build
* [#22123](https://github.com/apache/nuttx/pull/22123) drivers/rpmsg/rpmsg_port: do not take the ready lock twice in dump
* [#22366](https://github.com/apache/nuttx/pull/22366) drivers/rpmsg/rpmsg_router_edge: destroy the router endpoints with the edge, dump op
* [#22303](https://github.com/apache/nuttx/pull/22303) drivers/rpmsg/rpmsg_virtio: add an option to start the device synchronously
* [#22254](https://github.com/apache/nuttx/pull/22254) drivers/rpmsg/rpmsg_virtio: destroy the services before unregistering
* [#21593](https://github.com/apache/nuttx/pull/21593) drivers/rpmsg/rpmsg_virtio: dispatch rx in the interrupt, run RT endpoints there
* [#22203](https://github.com/apache/nuttx/pull/22203) drivers/rpmsg/rpmsg_virtio: give up on a stuck tx buffer after 15s, NAPI rx polling, role macros
* [#21582](https://github.com/apache/nuttx/pull/21582) drivers/rpmsg/rpmsg_virtio: return RPMSG_EOPNOTSUPP from notify_wait
* [#21713](https://github.com/apache/nuttx/pull/21713) drivers/rpmsg/rpmsg_virtio: trace the rx endpoint callbacks
* [#21601](https://github.com/apache/nuttx/pull/21601) drivers/segger: note sysview/rtt improvements (1/2)
* [#21629](https://github.com/apache/nuttx/pull/21629) drivers/serial: Add console over netdev (UDP and CAN ISO-TP)
* [#21803](https://github.com/apache/nuttx/pull/21803) drivers/serial: always set MCR OUT2 in 16550 setup
* [#21823](https://github.com/apache/nuttx/pull/21823) drivers/serial: cast the winsize ioctl argument through uintptr_t
* [#21924](https://github.com/apache/nuttx/pull/21924) drivers/serial: drain xmit buffer before direct write on panic
* [#21716](https://github.com/apache/nuttx/pull/21716) drivers/serial: extend open_count to uint16_t type in uart_dev_s
* [#22104](https://github.com/apache/nuttx/pull/22104) drivers/serial: keep the c_cc settings in the termios helpers
* [#22149](https://github.com/apache/nuttx/pull/22149) drivers/serial: make serial line break optional for DEFAULT_SMALL
* [#22133](https://github.com/apache/nuttx/pull/22133) drivers/serial: make terminal window size optional for DEFAULT_SMALL
* [#22228](https://github.com/apache/nuttx/pull/22228) drivers/serial: reduce default SERIAL_NPOLLWAITERS for DEFAULT_SMALL
* [#21625](https://github.com/apache/nuttx/pull/21625) drivers/serial: report short writes for non-blocking irq-context writes
* [#21839](https://github.com/apache/nuttx/pull/21839) drivers/serial: share the termios processing of serial and pty
* [#21795](https://github.com/apache/nuttx/pull/21795) drivers/serial: Support TIOCGWINSZ and TIOCSWINSZ
* [#21746](https://github.com/apache/nuttx/pull/21746) drivers/serial: use a per-device spinlock instead of the critical section
* [#21715](https://github.com/apache/nuttx/pull/21715) drivers/serial/gdbstub: fix the panic prompt read and add SERIAL_GDBSTUB_WAIT_CONNECT
* [#22024](https://github.com/apache/nuttx/pull/22024) drivers/serial/uart_pci_16550: Share the device interrupt between its ports
* [#22021](https://github.com/apache/nuttx/pull/22021) drivers/serial/uart_rpmsg: fix the error path, flush tx on bind, copy the names
* [#22361](https://github.com/apache/nuttx/pull/22361) drivers/serial/uart_rpmsg: receive under the uart spinlock, tx path locking fixes
* [#22393](https://github.com/apache/nuttx/pull/22393) drivers/serial/uart_rpmsg: rework into an rpmsg-pty character device
* [#22392](https://github.com/apache/nuttx/pull/22392) drivers/serial/uart_rpmsg: scope and lock the dmatx abort
* [#21801](https://github.com/apache/nuttx/pull/21801) drivers/serial/pty: fix two Coverity issues in pty_read() and pty_poll()
* [#21782](https://github.com/apache/nuttx/pull/21782) drivers/serial/pty: Fixed use-after-free issue when pty_register2 failed
* [#22523](https://github.com/apache/nuttx/pull/22523) drivers/serial/pty: Free a pair and its pipes once.
* [#22227](https://github.com/apache/nuttx/pull/22227) drivers/serial/pty: Map CR to NL with ICRNL of the slave
* [#22084](https://github.com/apache/nuttx/pull/22084) drivers/sensors: Fix sensor_rpmsg races and add SNIOC_DISCARD.
* [#21705](https://github.com/apache/nuttx/pull/21705) drivers/sensors: Fix sensor rpmsg deadlock, ioctl forwarding and gnss userlist locking
* [#22035](https://github.com/apache/nuttx/pull/22035) drivers/sensors: Fix sensor unregister, rpmsg state sync and add fakesensor types.
* [#21521](https://github.com/apache/nuttx/pull/21521) drivers/sensors: guard drivers without b16 support
* [#21641](https://github.com/apache/nuttx/pull/21641) drivers/spi: add api trans multiple packets function
* [#22220](https://github.com/apache/nuttx/pull/22220) drivers/spi: add dummy bus and rpmsg support
* [#22064](https://github.com/apache/nuttx/pull/22064) drivers/spi: extend spi_transfer for protocol backend use
* [#21817](https://github.com/apache/nuttx/pull/21817) drivers/spi: return int from the exchange method
* [#22094](https://github.com/apache/nuttx/pull/22094) drivers/syslog: /dev/log and ramlog fixes
* [#22349](https://github.com/apache/nuttx/pull/22349) drivers/syslog: add SYSLOG_DEFAULT_PANIC_ONLY
* [#22260](https://github.com/apache/nuttx/pull/22260) drivers/syslog: drop the unused syslog_stream_force prototype
* [#21787](https://github.com/apache/nuttx/pull/21787) drivers/syslog: fix full-channel writes, CR/LF and color reset output
* [#21853](https://github.com/apache/nuttx/pull/21853) drivers/syslog: Make openlog() ident optional
* [#22341](https://github.com/apache/nuttx/pull/22341) drivers/syslog: start the rpmsg syslog server on one CPU in BMP mode
* [#21789](https://github.com/apache/nuttx/pull/21789) drivers/syslog, drivers/segger: interrupt buffer and RTT channel fixes
* [#21923](https://github.com/apache/nuttx/pull/21923) drivers/syslog/ramlog: support reading the log from interrupt context
* [#22044](https://github.com/apache/nuttx/pull/22044) drivers/syslog/syslog_rpmsg: buffer fixes, drop suspend/resume (part 2)
* [#22034](https://github.com/apache/nuttx/pull/22034) drivers/syslog/syslog_rpmsg: driver-owned self-describing log buffer (part 1)
* [#22190](https://github.com/apache/nuttx/pull/22190) drivers/supply: remove powerled.c critical_section
* [#21920](https://github.com/apache/nuttx/pull/21920) drivers/timers: fix tickless arch timer unit conversion
* [#21710](https://github.com/apache/nuttx/pull/21710) drivers/timers: fix tm_nsec and strict-aliasing warnings in the RTC reads
* [#21833](https://github.com/apache/nuttx/pull/21833) drivers/timers/arch_timer: add up_timer_cancel() and up_timer_start() for tickless
* [#21848](https://github.com/apache/nuttx/pull/21848) drivers/timers/capture: add ioctl pass-through and ops extension
* [#21847](https://github.com/apache/nuttx/pull/21847) drivers/timers/pwm: extend pwm_ops_s with optional lower-half callbacks
* [#22030](https://github.com/apache/nuttx/pull/22030) drivers/timers/rpmsg_rtc: sync log, clock sync, server cpuname, RT callback
* [#21837](https://github.com/apache/nuttx/pull/21837) drivers/timers/watchdog: allow the auto-monitor to run on the high priority work queue
* [#21835](https://github.com/apache/nuttx/pull/21835) drivers/timers/watchdog: Optimize ops operation logic and add null handling.
* [#22067](https://github.com/apache/nuttx/pull/22067) drivers/timers/watchdog: status format and unregister race fixes
* [#21993](https://github.com/apache/nuttx/pull/21993) drivers/usbdev/cdcacm: fix sndpacket races and refine locking
* [#21995](https://github.com/apache/nuttx/pull/21995) drivers/usbdev/usbmsc: fix WRITE deadlock and enlarge bulk request buffers
* [#22042](https://github.com/apache/nuttx/pull/22042) drivers/usbhost/usbhost_bthci: typo fix
* [#22340](https://github.com/apache/nuttx/pull/22340) drivers/usrsock: run usrsock over rpmsg per CPU in BMP mode
* [#22223](https://github.com/apache/nuttx/pull/22223) drivers/usrsock: rpmsg server ioctl on HPWORK, poll lock order, SIOCGIFCONF over rpmsg
* [#21584](https://github.com/apache/nuttx/pull/21584) drivers/video/goldfish: Add empty updatearea and fix sign extension
* [#21585](https://github.com/apache/nuttx/pull/21585) drivers/video/mipidsi: Fix realloc leak and missing mutex include
* [#21742](https://github.com/apache/nuttx/pull/21742) drivers/virtio: add /dev/virtio and VIRTIOIOC_DUMP
* [#22072](https://github.com/apache/nuttx/pull/22072) drivers/virtio: Do not clear the device status bits in virtio-mmio.
* [#22336](https://github.com/apache/nuttx/pull/22336) drivers/virtio: keep the driver state per CPU in BMP mode
* [#22549](https://github.com/apache/nuttx/pull/22549) drivers/virtio: serial lock and TX poll, virtio-rpmb map and EXT_CSD, VLAN frame size
* [#22333](https://github.com/apache/nuttx/pull/22333) drivers/virtio, drivers/vhost: keep the bus per CPU in BMP mode
* [#21790](https://github.com/apache/nuttx/pull/21790) drivers/virtio, net/vsock: make the vsock virtio/vhost transports build
* [#21577](https://github.com/apache/nuttx/pull/21577) drivers/virtio, vhost: use dq_queue_s for the bus lists
* [#21830](https://github.com/apache/nuttx/pull/21830) drivers/virtio/virtio-snd: print ac_chmap with PRIx32
* [#21912](https://github.com/apache/nuttx/pull/21912) drivers/virtio/virtio-blk: Wait for free descriptors before a request is added.
* [#21913](https://github.com/apache/nuttx/pull/21913) drivers/virtio/virtio-snd: Do not add a buffer to a full queue.
* [#22052](https://github.com/apache/nuttx/pull/22052) drivers/virtio/virtio-input: Report every key of an update.
* [#22322](https://github.com/apache/nuttx/pull/22322) drivers/virtio/virtio-net: restore the RX and TX flow control.
* [#22345](https://github.com/apache/nuttx/pull/22345) drivers/virtio/virtio-pci: keep the PCI driver per CPU in BMP mode
* [#21813](https://github.com/apache/nuttx/pull/21813) drivers/vhost: add /dev/vhost and VHOSTIOC_DUMP
* [#21872](https://github.com/apache/nuttx/pull/21872) drivers/vhost: add the vhost (device-side) GPIO backend
* [#21871](https://github.com/apache/nuttx/pull/21871) drivers/vhost: add the vhost (device-side) SPI backend
* [#22236](https://github.com/apache/nuttx/pull/22236) drivers/vhost: add the vhost-ping backend
* [#22552](https://github.com/apache/nuttx/pull/22552) drivers/vhost: fix the vhost-can build, vhost-i2c callback, vhost-can BMP/CAN FD, blk/rpmb dump
* [#22337](https://github.com/apache/nuttx/pull/22337) drivers/vhost: keep the driver structures per CPU in BMP mode
* [#22565](https://github.com/apache/nuttx/pull/22565) drivers/vhost: vhost-can BRS, START/STOP, RX filters, negotiated features; vhost-crypto errors
* [#22041](https://github.com/apache/nuttx/pull/22041) drivers/xhci: fix build error
* [#21886](https://github.com/apache/nuttx/pull/21886) drivers/watchdog: write any value to enable the watchdog

Board Support
New Board Support
* [#21480](https://github.com/apache/nuttx/pull/21480) boards/esp32s3: add esp32s3-r8 board
* [#22224](https://github.com/apache/nuttx/pull/22224) boards/tricore: Add the TC375 Lite Kit board (10/n)
* [#22244](https://github.com/apache/nuttx/pull/22244) boards/tricore: Add the TC4D7 Lite Kit board (11/n)
* [#22396](https://github.com/apache/nuttx/pull/22396) boards/esp32s3: Add Waveshare ESP32-S3-Touch-AMOLED-2.16 board

Improvements
* [#21683](https://github.com/apache/nuttx/pull/21683) boards: allow BOARD_CRASHDUMP_CUSTOM with a core dump method
* [#22620](https://github.com/apache/nuttx/pull/22620) boards: enable NET_SOCKOPTS where ping is built
* [#21819](https://github.com/apache/nuttx/pull/21819) boards: Exclude /proc/memdump from two configurations that overflow their flash
* [#21729](https://github.com/apache/nuttx/pull/21729) boards: Fit verdin-mx8mp:rpmsg and the STM32G431 nsh configurations in their flash
* [#22081](https://github.com/apache/nuttx/pull/22081) boards: free flash in the STM32G431 cansock and stm32l0538-disco:nsh configurations
* [#21747](https://github.com/apache/nuttx/pull/21747) boards: verdin-mx8mp and ab32vg1-generic fit rpmsg and ostest in memory
* [#21778](https://github.com/apache/nuttx/pull/21778) boards/ab32vg1-generic: Disable procfs in ostest to fit the SRAM
* [#21488](https://github.com/apache/nuttx/pull/21488) boards/arm/stm32g0/weact=stm32g0b1: Add userled and button configs
* [#22023](https://github.com/apache/nuttx/pull/22023) boards/arm/stm32h7/nucleo-h743zi2,nucleo-h753zi: Clock FDCAN from PLL2Q.
* [#22587](https://github.com/apache/nuttx/pull/22587) boards/arm/stm32l4: Reduce knsh irq action preallocation
* [#22539](https://github.com/apache/nuttx/pull/22539) boards/arm/stm32n6/stm32n6570-dk: Fix the IOB settings of lvglcam.
* [#22554](https://github.com/apache/nuttx/pull/22554) boards/arm64/qemu: Size the kernel memory regions from the configuration.
* [#21558](https://github.com/apache/nuttx/pull/21558) boards/arm64/qemu-armv8a: Start NSH again in rpserver and rpproxy.
* [#22454](https://github.com/apache/nuttx/pull/22454) boards/imx93-qsb: disable RPMSG_PROCFS in the rpmsg configuration
* [#22574](https://github.com/apache/nuttx/pull/22574) boards/imx93-qsb: enable LTO on the rpmsg config
* [#21962](https://github.com/apache/nuttx/pull/21962) boards/lm3s6965-ek: Exclude six procfs entries from qemu-protected.
* [#21972](https://github.com/apache/nuttx/pull/21972) boards/mps2-an500: Add citest configurations; tools/ci: Do not build lm3s6965-ek.
* [#22477](https://github.com/apache/nuttx/pull/22477) boards/mps3-an547: follow the QEMU 9.1 UART RX/TX interrupt order
* [#21975](https://github.com/apache/nuttx/pull/21975) boards/nucleo-l432kc: Disable four NSH file commands in wgen
* [#21974](https://github.com/apache/nuttx/pull/21974) boards/qemu-armv7a: Add the citest and citest_knsh configurations
* [#21905](https://github.com/apache/nuttx/pull/21905) boards/qemu-armv8a: Enable process groups and pgrptest in citest.
* [#22106](https://github.com/apache/nuttx/pull/22106) boards/qemu-armv8r-aarch32: drop CONFIG_NSH_ARCHINIT from nsh
* [#21532](https://github.com/apache/nuttx/pull/21532) boards/qemu-intel64: Add board_power_off()
* [#21908](https://github.com/apache/nuttx/pull/21908) boards/rv-virt: Run the packet socket test in citest.
* [#22267](https://github.com/apache/nuttx/pull/22267) boards/risc-v/esp32c3: add gdbstub WiFi configuration
* [#22320](https://github.com/apache/nuttx/pull/22320) boards/risc-v/qemu-rv/rv-virt: add gdbstub configuration
* [#22607](https://github.com/apache/nuttx/pull/22607) boards/sam3u-ek: enable LTO on the knsh config
* [#21479](https://github.com/apache/nuttx/pull/21479) boards/sim: Add zblue configuration
* [#22289](https://github.com/apache/nuttx/pull/22289) boards/sim: enable the virtio serial device in rpserver and rpproxy
* [#22382](https://github.com/apache/nuttx/pull/22382) boards/sim: enable wzipfs write mode in the zipfs configuration
* [#21936](https://github.com/apache/nuttx/pull/21936) boards/stm32: Move ostest out of nsh and feature configurations
* [#22324](https://github.com/apache/nuttx/pull/22324) boards/esp32c3-devkit: use LIBC_GDBSTUB in the gdbstub configuration
* [#21808](https://github.com/apache/nuttx/pull/21808) boards/stm32f334-disco: disable uptime in buckboost to fit flash
* [#22001](https://github.com/apache/nuttx/pull/22001) boards/stm32f4discovery/gnsspps: enable the minmea library
* [#22387](https://github.com/apache/nuttx/pull/22387) boards/stm32n6570-dk: Add the lvglcam configuration
* [#22310](https://github.com/apache/nuttx/pull/22310) boards/stm32n6570-dk: Replace sdcard and usbhost with jumbo.
* [#22066](https://github.com/apache/nuttx/pull/22066) boards/verdin-mx8mp/rpmsg: enable LTO
* [#21841](https://github.com/apache/nuttx/pull/21841) boards/weact-stm32h750: Remove debug symbols and enable LTO
* [#21541](https://github.com/apache/nuttx/pull/21541) boards/xtensa/esp32: Add support for M5Stack M5StickC Plus
* [#21744](https://github.com/apache/nuttx/pull/21744) boards/xtensa/esp32: switch esp32-m5-stickc-plus to nxinit entrypoint

File System
* [#21917](https://github.com/apache/nuttx/pull/21917) fs: add CONFIG_FS_MTD_PROXY to make MTD-to-block auto-conversion optional
* [#22360](https://github.com/apache/nuttx/pull/22360) fs: add mempool for file objects
* [#22404](https://github.com/apache/nuttx/pull/22404) fs: add mempool for socket objects
* [#22013](https://github.com/apache/nuttx/pull/22013) fs: add umount_all() to force-unmount all mountpoints
* [#22529](https://github.com/apache/nuttx/pull/22529) fs: centralize device ioctl argument sizing for RPMSG forwarding
* [#22569](https://github.com/apache/nuttx/pull/22569) fs: Do not read past size in fs_heap_strndup.
* [#22006](https://github.com/apache/nuttx/pull/22006) fs: Do not sync in the reboot notifier from interrupt context
* [#22226](https://github.com/apache/nuttx/pull/22226) fs: decouple block/MTD driver support from DISABLE_MOUNTPOINT
* [#21679](https://github.com/apache/nuttx/pull/21679) fs: fix the CMake build with FS_HEAPBUF_SECTION
* [#21759](https://github.com/apache/nuttx/pull/21759) fs: fix the fs_heap_memalign alloc_size index and missing prototypes
* [#21613](https://github.com/apache/nuttx/pull/21613) fs: Open a directory as POSIX says, and fail O_DIRECTORY on a file
* [#21727](https://github.com/apache/nuttx/pull/21727) fs: open the root of a mount as a directory with a clean path
* [#21620](https://github.com/apache/nuttx/pull/21620) fs: stop leaking struct uio through <nuttx/fs/fs.h>
* [#21682](https://github.com/apache/nuttx/pull/21682) fs: Set st_ino in procfs, d_ino in every readdir() and st_dev per mounted volume
* [#22540](https://github.com/apache/nuttx/pull/22540) fs_heap: fix fs_heap mempool init_chunksize
* [#21672](https://github.com/apache/nuttx/pull/21672) fs/aio: accept O_DSYNC in aio_fsync()
* [#21792](https://github.com/apache/nuttx/pull/21792) fs/aio: Guard lpwork_restorepriority() with CONFIG_SCHED_LPWORK.
* [#22575](https://github.com/apache/nuttx/pull/22575) fs/aio: ignore aio_reqprio/aio_offset in aio_fsync()
* [#21725](https://github.com/apache/nuttx/pull/21725) fs/aio: stop the worker from touching a released aiocb
* [#22119](https://github.com/apache/nuttx/pull/22119) fs/driver: unify proxy temp-name generation
* [#21686](https://github.com/apache/nuttx/pull/21686) fs/epoll: decide the last close under the lock
* [#21832](https://github.com/apache/nuttx/pull/21832) fs/epoll: EPOLLET, poll the epoll fd, POLLALWAYS handshake and fixes
* [#21762](https://github.com/apache/nuttx/pull/21762) fs/epoll: keep failed MOD nodes out of the setup list
* [#21599](https://github.com/apache/nuttx/pull/21599) fs/fat: Fix five POSIX errors in writes, statfs() and stat()
* [#21703](https://github.com/apache/nuttx/pull/21703) fs/gpt: check the backup header at its own LBA
* [#21664](https://github.com/apache/nuttx/pull/21664) fs/hostfs: fail mount when host dir does not exist
* [#21949](https://github.com/apache/nuttx/pull/21949) fs/hostfs: Implement syncfs operation
* [#22535](https://github.com/apache/nuttx/pull/22535) fs/inode: always define i_mode
* [#22166](https://github.com/apache/nuttx/pull/22166) fs/inode: build the foreach_inode() path without snprintf()
* [#21868](https://github.com/apache/nuttx/pull/21868) fs/inode: fix fdlist use-after-free during sync
* [#22411](https://github.com/apache/nuttx/pull/22411) fs/inode: inline fdlist_count
* [#22444](https://github.com/apache/nuttx/pull/22444) fs/inode: inline inode_addref
* [#22626](https://github.com/apache/nuttx/pull/22626) fs/inode: inline inode_initialize
* [#21530](https://github.com/apache/nuttx/pull/21530) fs/inode: Keep the close-on-exec flag of descriptors in a fork() child
* [#22418](https://github.com/apache/nuttx/pull/22418) fs/inode: use static storage for the root inode
* [#21763](https://github.com/apache/nuttx/pull/21763) fs/inode: update pseudo directory and link target times
* [#21884](https://github.com/apache/nuttx/pull/21884) fs/inode: validate parameters and avoid premature allocation in dup3
* [#21979](https://github.com/apache/nuttx/pull/21979) fs/inode: validate parameters and minfd bounds in fdlist_dupfile
* [#21678](https://github.com/apache/nuttx/pull/21678) fs/inotify: free the realpath buffer in the right heap
* [#22116](https://github.com/apache/nuttx/pull/22116) fs/inotify: let file systems take part in inotify, and use it in userfs
* [#21655](https://github.com/apache/nuttx/pull/21655) fs/inotify: replace private ROUND_UP with ALIGN_UP
* [#21702](https://github.com/apache/nuttx/pull/21702) fs/inotify: skip path work when no watch can receive the event
* [#21955](https://github.com/apache/nuttx/pull/21955) fs/littlefs: pass LFS_CONFIG and LFS_DEFINES as relative paths
* [#22541](https://github.com/apache/nuttx/pull/22541) fs/littlefs: report the file type without optional attributes
* [#21756](https://github.com/apache/nuttx/pull/21756) fs/littlefs: report the opened path from FIOC_FILEPATH
* [#22225](https://github.com/apache/nuttx/pull/22225) fs/littlefs: upgrade littlefs to v2.11.2
* [#22498](https://github.com/apache/nuttx/pull/22498) fs/mmap: copy writable private mappings of XIP-backed files
* [#21754](https://github.com/apache/nuttx/pull/21754) fs/mmap: fix MAP_PRIVATE, partial shm munmap and msync flags
* [#22476](https://github.com/apache/nuttx/pull/22476) fs/mmap: ignore the file descriptor for anonymous mappings
* [#22499](https://github.com/apache/nuttx/pull/22499) fs/mmap: preserve XIP subranges when mapping and unmapping
* [#22494](https://github.com/apache/nuttx/pull/22494) fs/mmap: reject rammap when restoring the file position fails
* [#22459](https://github.com/apache/nuttx/pull/22459) fs/mmap: retain the prefix when partially unmapping anonymous memory
* [#22497](https://github.com/apache/nuttx/pull/22497) fs/mmap: skip writeback for read-only RAM mappings
* [#22480](https://github.com/apache/nuttx/pull/22480) fs/mmap: stop msync when a write makes no progress
* [#21824](https://github.com/apache/nuttx/pull/21824) fs/mount: Build fs_procfs_mount.c when any of its entries is enabled
* [#22445](https://github.com/apache/nuttx/pull/22445) fs/mqueue: change default FS_MQUEUE_NPOLLWAITERS to 2
* [#21791](https://github.com/apache/nuttx/pull/21791) fs/mqueue: Derive MAX_MQUEUE_PATH from the VFS path and NAME_MAX.
* [#21773](https://github.com/apache/nuttx/pull/21773) fs/nfs: support FIOC_FILEPATH
* [#21779](https://github.com/apache/nuttx/pull/21779) fs/nfs: support symbolic and hard links
* [#22331](https://github.com/apache/nuttx/pull/22331) fs/nfs: return ENOMEM when RPC client allocation fails
* [#22354](https://github.com/apache/nuttx/pull/22354) fs/nfs: use temporary buffers for pathname components
* [#21490](https://github.com/apache/nuttx/pull/21490) fs/poll: Tear down a poll through the file of its setup.
* [#21775](https://github.com/apache/nuttx/pull/21775) fs/procfs: bound the cmdline argument copy by the user buffer
* [#22521](https://github.com/apache/nuttx/pull/22521) fs/procfs: Call no file method in the critical section of group/fd.
* [#21673](https://github.com/apache/nuttx/pull/21673) fs/procfs: handle entries without a read method
* [#22447](https://github.com/apache/nuttx/pull/22447) fs/procfs: handle zero-sized procfs_snprintf buffers
* [#22567](https://github.com/apache/nuttx/pull/22567) fs/procfs: Ignore a failed vsnprintf in procfs_sprintf.
* [#21724](https://github.com/apache/nuttx/pull/21724) fs/procfs: list registered entries once and in their directory
* [#21652](https://github.com/apache/nuttx/pull/21652) fs/procfs: Make FS_PROCFS depend on !DISABLE_MOUNTPOINT
* [#21570](https://github.com/apache/nuttx/pull/21570) fs/procfs: Print the uptime with integers in all configurations.
* [#22014](https://github.com/apache/nuttx/pull/22014) fs/procfs: refuse MAP_SHARED mappings with ENODEV
* [#21891](https://github.com/apache/nuttx/pull/21891) fs/procfs: remove redundant preprocessor guards duplicating build system
* [#21687](https://github.com/apache/nuttx/pull/21687) fs/procfs: Remove the DISABLE_MOUNTPOINT terms that FS_PROCFS implies
* [#22553](https://github.com/apache/nuttx/pull/22553) fs/procfs: Return 0 from procfs_snprintf on format error.
* [#22538](https://github.com/apache/nuttx/pull/22538) fs/procfs: support partial reads of memory pressure
* [#22524](https://github.com/apache/nuttx/pull/22524) fs/procfs, sched/signal: Let kill() and /proc see an ended process as POSIX says.
* [#21889](https://github.com/apache/nuttx/pull/21889) fs/procfs/mempool: remove unnecessary dependencies about /proc/mempool
* [#22296](https://github.com/apache/nuttx/pull/22296) fs/psedofs: add a readonly defconfig for psedo file
* [#22071](https://github.com/apache/nuttx/pull/22071) fs/romfs: add compatible for kernel build mmap
* [#21684](https://github.com/apache/nuttx/pull/21684) fs/romfs: hold the mount while a directory is open
* [#22207](https://github.com/apache/nuttx/pull/22207) fs/romfs: use a per-file lock for read and seek with XIP media
* [#21706](https://github.com/apache/nuttx/pull/21706) fs/rpmsgfs: carry 32-bit uid and gid
* [#21749](https://github.com/apache/nuttx/pull/21749) fs/rpmsgfs: fix client teardown races and 64-bit lseek offsets
* [#22174](https://github.com/apache/nuttx/pull/22174) fs/rpmsgfs: forward inotify watches and remote events
* [#22087](https://github.com/apache/nuttx/pull/22087) fs/rpmsgfs: read/write offset, readdir/readlink bounds checks, RT client endpoint
* [#21704](https://github.com/apache/nuttx/pull/21704) fs/rpmsgfs: report fsync errors from the server
* [#21677](https://github.com/apache/nuttx/pull/21677) fs/shm: free the object when unlinked with no users
* [#22274](https://github.com/apache/nuttx/pull/22274) fs/shm: keep the backing store while mapped and support resizing
* [#21665](https://github.com/apache/nuttx/pull/21665) fs/shm: reject mmap larger than the backing object
* [#22016](https://github.com/apache/nuttx/pull/22016) fs/shm: replace inode_lock with per-object lock
* [#21770](https://github.com/apache/nuttx/pull/21770) fs/shm: round the shm buffer up to a page for mmap()
* [#21755](https://github.com/apache/nuttx/pull/21755) fs/socket: add readv/writev and release the listener on canceled accept
* [#21810](https://github.com/apache/nuttx/pull/21810) fs/tmpfs: add configurable timestamp support
* [#22543](https://github.com/apache/nuttx/pull/22543) fs/tmpfs: add link,symlink,readlink,lstat for tmpfs
* [#22330](https://github.com/apache/nuttx/pull/22330) fs/tmpfs: allow mmap() past the end of the file
* [#22500](https://github.com/apache/nuttx/pull/22500) fs/tmpfs: check read EOF with the file locked
* [#22510](https://github.com/apache/nuttx/pull/22510) fs/tmpfs: Do not keep the directory of an unlinked open file.
* [#21901](https://github.com/apache/nuttx/pull/21901) fs/tmpfs: Give the root directory the sticky bit (01777).
* [#21822](https://github.com/apache/nuttx/pull/21822) fs/tmpfs: implement readv/writev natively
* [#22256](https://github.com/apache/nuttx/pull/22256) fs/tmpfs: keep the data buffer in place while the file is mapped
* [#21776](https://github.com/apache/nuttx/pull/21776) fs/tmpfs: lock parent dir in tmpfs_getpath()
* [#21821](https://github.com/apache/nuttx/pull/21821) fs/tmpfs: return the correct status from dup and syncfs
* [#22458](https://github.com/apache/nuttx/pull/22458) fs/tmpfs: validate seek offsets before changing the file position
* [#22501](https://github.com/apache/nuttx/pull/22501) fs/tmpfs: validate write offsets before computing the end
* [#21666](https://github.com/apache/nuttx/pull/21666) fs/uio: drop always-true uio_resid >= 0 asserts
* [#21780](https://github.com/apache/nuttx/pull/21780) fs/unionfs: add link, symlink, readlink and lstat
* [#21728](https://github.com/apache/nuttx/pull/21728) fs/unionfs: fix open leak, file position, opendir error and statfs
* [#22205](https://github.com/apache/nuttx/pull/22205) fs/userfs: add syncfs and link operations support
* [#22287](https://github.com/apache/nuttx/pull/22287) fs/userfs: clean up userfs implementation
* [#21720](https://github.com/apache/nuttx/pull/21720) fs/userfs: fix chstat/truncate response codes and track f_pos
* [#21807](https://github.com/apache/nuttx/pull/21807) fs/userfs: include null terminator in pathlen and use memcpy
* [#22065](https://github.com/apache/nuttx/pull/22065) fs/v9fs: Do not release the directory fid twice in unlink.
* [#21691](https://github.com/apache/nuttx/pull/21691) fs/v9fs: unregister driver when no device found
* [#21911](https://github.com/apache/nuttx/pull/21911) fs/v9fs/virtio_9p: Wait for free descriptors before a request is added.
* [#22113](https://github.com/apache/nuttx/pull/22113) fs/vfs: add file_setlk_async and use it for rpmsgfs F_SETLKW
* [#21915](https://github.com/apache/nuttx/pull/21915) fs/vfs: bump ctime in the common layer on metadata change
* [#22522](https://github.com/apache/nuttx/pull/22522) fs/vfs: Call no file method in the critical section of sync().
* [#21769](https://github.com/apache/nuttx/pull/21769) fs/vfs: change fs_heap to lib_tempbuffer
* [#21692](https://github.com/apache/nuttx/pull/21692) fs/vfs: do not keep open-time flags in f_oflags
* [#22099](https://github.com/apache/nuttx/pull/22099) fs/vfs: do not touch the poll set of select() without descriptors
* [#21825](https://github.com/apache/nuttx/pull/21825) fs/vfs: fix pseudofs readdir use-after-free on SMP
* [#22431](https://github.com/apache/nuttx/pull/22431) fs/vfs: Fix two poll and epoll results that differ from Linux.
* [#21896](https://github.com/apache/nuttx/pull/21896) fs/vfs: fstatfs() of a directory gives its file system.
* [#22509](https://github.com/apache/nuttx/pull/22509) fs/vfs: Give IN_CREATE only for a file that the open made.
* [#21690](https://github.com/apache/nuttx/pull/21690) fs/vfs: hold the inode lock in read_pseudodir()
* [#22536](https://github.com/apache/nuttx/pull/22536) fs/vfs: initialize the path suffix after pseudo-file creation
* [#21651](https://github.com/apache/nuttx/pull/21651) fs/vfs: Let a signal end the wait of F_SETLKW
* [#22615](https://github.com/apache/nuttx/pull/22615) fs/vfs: Let a signal end the wait of inotify read().
* [#21862](https://github.com/apache/nuttx/pull/21862) fs/vfs: make FIOC_FILEPATH and F_GETPATH optional for DEFAULT_SMALL
* [#22046](https://github.com/apache/nuttx/pull/22046) fs/vfs: pass readonly to foreach_inode() in sync()
* [#21752](https://github.com/apache/nuttx/pull/21752) fs/vfs: POSIX error handling for symlink, unlink, rmdir and readlink
* [#22422](https://github.com/apache/nuttx/pull/22422) fs/vfs: preserve names when renaming hard links to the same file
* [#22416](https://github.com/apache/nuttx/pull/22416) fs/vfs: preserve the inode number across pseudorename
* [#22448](https://github.com/apache/nuttx/pull/22448) fs/vfs: refine pseudoFS rename directory targets
* [#22547](https://github.com/apache/nuttx/pull/22547) fs/vfs: Release inode unconditionally in file_close()
* [#22573](https://github.com/apache/nuttx/pull/22573) fs/vfs: result_independent_of_operands
* [#21671](https://github.com/apache/nuttx/pull/21671) fs/vfs: return ENOENT from rename() on empty path
* [#21827](https://github.com/apache/nuttx/pull/21827) fs/vfs: return ENOTDIR if rename a directory to an existing file
* [#21944](https://github.com/apache/nuttx/pull/21944) fs/vfs: Return the count of a partial sendfile().
* [#21999](https://github.com/apache/nuttx/pull/21999) fs/vfs: sync mounted filesystems in sync()
* [#21685](https://github.com/apache/nuttx/pull/21685) fs/vfs: update atime when reading a pseudo directory
* [#22423](https://github.com/apache/nuttx/pull/22423) fs/vfs: update child parents after renaming a pseudoFS directory
* [#21544](https://github.com/apache/nuttx/pull/21544) fs/vfs: validate iovcnt bounds and iov_len overflow in readv/writev
* [#21812](https://github.com/apache/nuttx/pull/21812) fs/vfs: validate nfds bounds and timeout in select and poll
* [#21855](https://github.com/apache/nuttx/pull/21855) fs/vfs: validate parameters and buffer alignment in eventfd
* [#21852](https://github.com/apache/nuttx/pull/21852) fs/vfs: validate parameters and buffer alignment in signalfd
* [#21856](https://github.com/apache/nuttx/pull/21856) fs/vfs: validate parameters and fix error codes in fcntl
* [#21842](https://github.com/apache/nuttx/pull/21842) fs/vfs: validate parameters and fix error handling in timerfd
* [#22128](https://github.com/apache/nuttx/pull/22128) fs/vfs: validate parameters and preserve 64-bit counts in sendfile
* [#21815](https://github.com/apache/nuttx/pull/21815) fs/vfs: validate parameters in epoll_create, epoll_ctl, and epoll_wait
* [#22508](https://github.com/apache/nuttx/pull/22508) fs/vfs, sched/signal: Call no poll method in the critical section of pselect() and epoll_pwait().
* [#21809](https://github.com/apache/nuttx/pull/21809) fs/vfs/link: update target ctime on link creation.
* [#22511](https://github.com/apache/nuttx/pull/22511) fs/vfs/fs_epoll: Keep a reported level-triggered file watched.
* [#21943](https://github.com/apache/nuttx/pull/21943) fs/vfs/fs_epoll: Keep the mask of epoll_pwait() until its signals run.
* [#21806](https://github.com/apache/nuttx/pull/21806) fs/vfs/fs_rename: remove dead subdir code in mountptrename

Networking
* [#21869](https://github.com/apache/nuttx/pull/21869) net: add rmutex-based netdev_lock macros and conn_dev_iobtimedalloc
* [#21574](https://github.com/apache/nuttx/pull/21574) net: add s_ prefix for node, list and list_tail in socket_conn_s
* [#22032](https://github.com/apache/nuttx/pull/22032) net: avoid temporary allocation in procfs device lookup
* [#22375](https://github.com/apache/nuttx/pull/22375) net: Build the ICMP replies only with the ICMP stack.
* [#21766](https://github.com/apache/nuttx/pull/21766) net: centralize socket_conn_s s_lock init with conn_init/conn_uninit
* [#22168](https://github.com/apache/nuttx/pull/22168) net: Clear pool-allocated structures that used to arrive zeroed.
* [#22131](https://github.com/apache/nuttx/pull/22131) net: Do not lose the wakeup of a send that waits on the send limit.
* [#21650](https://github.com/apache/nuttx/pull/21650) net: Do not unlock the socket if recvmsg finds no device
* [#21616](https://github.com/apache/nuttx/pull/21616) net: Fix kernel panics of CAN and packet sockets on the loopback device
* [#22143](https://github.com/apache/nuttx/pull/22143) net: Fix recv(), readv(), connect() and getpeername() of TCP and IPv6 sockets.
* [#22145](https://github.com/apache/nuttx/pull/22145) net: Fix TCP lock orders and the line count of /proc/net/tcp and udp.
* [#22433](https://github.com/apache/nuttx/pull/22433) net: Fix the build of four network configurations.
* [#22377](https://github.com/apache/nuttx/pull/22377) net: Fix the builds without IPv4 or without a link layer address.
* [#22356](https://github.com/apache/nuttx/pull/22356) net: Fix the EPOLLET edges of TCP, UDP and packet sockets.
* [#22430](https://github.com/apache/nuttx/pull/22430) net: Honour SO_RCVTIMEO in accept().
* [#22332](https://github.com/apache/nuttx/pull/22332) net: replace net_bufpool with mempool
* [#21985](https://github.com/apache/nuttx/pull/21985) net: replace NET_BUFPOOL with MEMPOOL_DEFINE
* [#21877](https://github.com/apache/nuttx/pull/21877) net: Report a failed address resolution as EHOSTUNREACH.
* [#21900](https://github.com/apache/nuttx/pull/21900) net: Report a socket hang-up in poll() as Linux does.
* [#22147](https://github.com/apache/nuttx/pull/22147) net: Use MEMPOOL_DEFINE for connections.
* [#22012](https://github.com/apache/nuttx/pull/22012) net/arp: Allocate send state from a mempool and lock across retries.
* [#21535](https://github.com/apache/nuttx/pull/21535) net/bluetooth: fix HCI receive device lookup
* [#21649](https://github.com/apache/nuttx/pull/21649) net/bluetooth: validate msg_iovlen and defer iov dereference in sendmsg/recvmsg
* [#21597](https://github.com/apache/nuttx/pull/21597) net/can: Add ISO-TP socket support.
* [#21879](https://github.com/apache/nuttx/pull/21879) net/can: add rx sync callback and transceiver/flush ioctls
* [#21501](https://github.com/apache/nuttx/pull/21501) net/ethtool: add ethtool-ioctl to get/set hardware channel info
* [#21515](https://github.com/apache/nuttx/pull/21515) net/forward: rework IP forwarding into a generic netforward framework
* [#21698](https://github.com/apache/nuttx/pull/21698) net/icmp: validate msg_iovlen and defer iov dereference
* [#21653](https://github.com/apache/nuttx/pull/21653) net/icmpv6: Fix the build with NET_ICMPv6_NEIGHBOR and no ICMPv6 socket
* [#21707](https://github.com/apache/nuttx/pull/21707) net/icmpv6: validate msg_iovlen and defer iov dereference
* [#21681](https://github.com/apache/nuttx/pull/21681) net/ieee802154: validate msg_iovlen and defer iov dereference in sendmsg/recvmsg
* [#22376](https://github.com/apache/nuttx/pull/22376) net/inet: Check the option length of IPv6 multicast options.
* [#21528](https://github.com/apache/nuttx/pull/21528) net/inet: fail recvmsg when the sum of iov_len overflows SSIZE_MAX
* [#22434](https://github.com/apache/nuttx/pull/22434) net/inet: Truncate the address of getsockname() and getpeername().
* [#22481](https://github.com/apache/nuttx/pull/22481) net/ipfilter: Lock the filter chains against IPT_SO_SET_REPLACE.
* [#22367](https://github.com/apache/nuttx/pull/22367) net/ipfilter: Match TCP flags and a packet rate.
* [#22146](https://github.com/apache/nuttx/pull/22146) net/ipfrag: Fix IPv4/IPv6 incomplete/incontiguous fragments reassembly.
* [#21632](https://github.com/apache/nuttx/pull/21632) net/local: assorted fixes plus atomic-frame DGRAM send over an opt-in pipe writev
* [#21508](https://github.com/apache/nuttx/pull/21508) net/local: Do not release the control files of a closed peer.
* [#21614](https://github.com/apache/nuttx/pull/21614) net/local: Fix addresses, SO_PEERCRED, socket pairs and EINTR in recv()
* [#21492](https://github.com/apache/nuttx/pull/21492) net/local: fix integer overflow in sendpacket and SCM leak in sendmsg
* [#21494](https://github.com/apache/nuttx/pull/21494) net/local: Fix the build of recvmsg with datagram sockets off.
* [#22436](https://github.com/apache/nuttx/pull/22436) net/local: Give the ends of a socket pair an unnamed address.
* [#21534](https://github.com/apache/nuttx/pull/21534) net/local: Give the whole address of a datagram sender.
* [#22435](https://github.com/apache/nuttx/pull/22435) net/local: Keep the lock while a listener frees its waiting connections.
* [#21767](https://github.com/apache/nuttx/pull/21767) net/local: Make a datagram frame atomic without SERIAL and with more than six iovecs
* [#22469](https://github.com/apache/nuttx/pull/22469) net/local: Name the FIFOs of a socket pair with a counter.
* [#21768](https://github.com/apache/nuttx/pull/21768) net/local: Send a socket pair datagram as one frame and let a signal end a stream send
* [#21560](https://github.com/apache/nuttx/pull/21560) net/netdev: Build the checksum helpers without MM_IOB.
* [#21565](https://github.com/apache/nuttx/pull/21565) net/netdev: Return the broadcast address for SIOCGIFBRDADDR.
* [#21811](https://github.com/apache/nuttx/pull/21811) net/netforward/Kconfig: fix Kconfig syntax error
* [#21978](https://github.com/apache/nuttx/pull/21978) net/netforward: limit the forward callbacks cached on a device
* [#22472](https://github.com/apache/nuttx/pull/22472) net/netlink: add RTM_NEWROUTE and CAN gateway rule configuration
* [#22487](https://github.com/apache/nuttx/pull/22487) net/netlink: add the Generic Netlink protocol
* [#22428](https://github.com/apache/nuttx/pull/22428) net/netlink: Answer a request with NLM_F_ACK.
* [#22437](https://github.com/apache/nuttx/pull/22437) net/netlink: Dump all families for a route GET with AF_UNSPEC.
* [#22593](https://github.com/apache/nuttx/pull/22593) net/netlink: enable and disable a CAN gateway rule.
* [#22474](https://github.com/apache/nuttx/pull/22474) net/netlink: fix the RTM_GETLINK dump and export the NLA types
* [#22470](https://github.com/apache/nuttx/pull/22470) net/netlink, net/can: Truncate a short socket address and check its length.
* [#21785](https://github.com/apache/nuttx/pull/21785) net/netlink: validate msg_iovlen and defer iov dereference in sendmsg/recvmsg
* [#22339](https://github.com/apache/nuttx/pull/22339) net/rpmsg: BMP per-CPU socket name counter and listening list
* [#21522](https://github.com/apache/nuttx/pull/21522) net/rpmsg: fix integer overflow in sendmsg and datagram truncation
* [#22365](https://github.com/apache/nuttx/pull/22365) net/rpmsg: report a rejected connect via SO_ERROR
* [#22369](https://github.com/apache/nuttx/pull/22369) net/rpmsg: mmap() on rpmsg sockets
* [#22045](https://github.com/apache/nuttx/pull/22045) net/rpmsg: refuse connections nobody listens on, fix unbind races and leaks
* [#22394](https://github.com/apache/nuttx/pull/22394) net/rpmsg: use spinlocks for the rpmsg socket locks
* [#21533](https://github.com/apache/nuttx/pull/21533) net/socket: Limit the kernel copy of an address to its size.
* [#21538](https://github.com/apache/nuttx/pull/21538) net/socket: validate msg_iovlen against IOV_MAX and non-zero in sendmsg/recvmsg
* [#21485](https://github.com/apache/nuttx/pull/21485) net/phy: A general Phylib driver framework implementation
* [#21626](https://github.com/apache/nuttx/pull/21626) net/phy: add sim:phylib config and fix stale PHYLIB docs/comments
* [#22426](https://github.com/apache/nuttx/pull/22426) net/pkt: Fix sendto() and the receive timeout of raw packet sockets.
* [#21906](https://github.com/apache/nuttx/pull/21906) net/pkt: Free the read-ahead queues in pkt_free().
* [#21517](https://github.com/apache/nuttx/pull/21517) net/pkt: improve AF_PACKET socket delivery, buffering and loopback
* [#21735](https://github.com/apache/nuttx/pull/21735) net/pkt: validate msg_iovlen and defer iov dereference in sendmsg/recvmsg
* [#22452](https://github.com/apache/nuttx/pull/22452) net/procfs: Do not write past the buffer of a read of /proc/net/tcp or udp.
* [#22586](https://github.com/apache/nuttx/pull/22586) net/procfs: Format /proc/net/udp under the connection lock.
* [#22441](https://github.com/apache/nuttx/pull/22441) net/tcp: Accept TCP_CORK.
* [#21667](https://github.com/apache/nuttx/pull/21667) net/tcp: bind() and listen() fixes
* [#22137](https://github.com/apache/nuttx/pull/22137) net/tcp: Do not answer an empty segment in the receive window
* [#22132](https://github.com/apache/nuttx/pull/22132) net/tcp: Do not free a write buffer before its data is acknowledged.
* [#22450](https://github.com/apache/nuttx/pull/22450) net/tcp: Do not leak a connection when shutdown() gets no callback.
* [#21531](https://github.com/apache/nuttx/pull/21531) net/tcp: Do not panic when a socket has no free poll waiter
* [#22033](https://github.com/apache/nuttx/pull/22033) net/tcp: Do not wait for the timer work in tcp_free().
* [#22077](https://github.com/apache/nuttx/pull/22077) net/tcp: Fix accept() and connect() when the peer closes or resets early.
* [#22144](https://github.com/apache/nuttx/pull/22144) net/tcp: Fix data sent back after a FIN, ACKs after a gap, and the timing of connect().
* [#22000](https://github.com/apache/nuttx/pull/22000) net/tcp: fix stalls while the IOB pool runs out
* [#22025](https://github.com/apache/nuttx/pull/22025) net/tcp: Fix the close path of TCP connections.
* [#22107](https://github.com/apache/nuttx/pull/22107) net/tcp: fix the receive window over-promising the IOB pool
* [#22078](https://github.com/apache/nuttx/pull/22078) net/tcp: Fix the retransmission timer and the duplicate ACK count.
* [#21893](https://github.com/apache/nuttx/pull/21893) net/tcp: fixes for close, accept, connect and timer handling
* [#22429](https://github.com/apache/nuttx/pull/22429) net/tcp: Give the errors of Linux for connect().
* [#22089](https://github.com/apache/nuttx/pull/22089) net/tcp: Limit the buffers of a connection by default.
* [#22358](https://github.com/apache/nuttx/pull/22358) net/tcp: Limit the connections in SYN_RCVD by the listen() backlog.
* [#22440](https://github.com/apache/nuttx/pull/22440) net/tcp: Reset the pending connections of a backlog.
* [#22355](https://github.com/apache/nuttx/pull/22355) net/tcp: Reset the retry count at each ACK of new data.
* [#22359](https://github.com/apache/nuttx/pull/22359) net/tcp: Send no RST when a connection in SYN_RCVD times out.
* [#22029](https://github.com/apache/nuttx/pull/22029) net/tcp: Report a reset of the peer as ECONNRESET.
* [#21960](https://github.com/apache/nuttx/pull/21960) net/tcp: Return the count of a partial sendfile().
* [#21946](https://github.com/apache/nuttx/pull/21946) net/tcp: Unlock the listener once in tcp_accept_connection().
* [#21820](https://github.com/apache/nuttx/pull/21820) net/udp: a batch of UDP fixes and diagnostics
* [#21612](https://github.com/apache/nuttx/pull/21612) net/udp: Fix dual-stack sockets and implement IPV6_V6ONLY
* [#22231](https://github.com/apache/nuttx/pull/22231) net/udp: Fix read-ahead accounting and add SO_TIMESTAMPING on the TX path
* [#22213](https://github.com/apache/nuttx/pull/22213) net/utils: pack only the new data in net_iob_concat()
* [#21627](https://github.com/apache/nuttx/pull/21627) net/vsock: add AF_VSOCK virtual socket stack with virtio/vhost/local transports
* [#22049](https://github.com/apache/nuttx/pull/22049) net/vsock: Fail connect() with ECONNREFUSED when the peer resets it
* [#22342](https://github.com/apache/nuttx/pull/22342) net/vsock: keep the socket layer state per CPU in BMP mode

Audio
* [#21623](https://github.com/apache/nuttx/pull/21623) audio: add AUDIOIOC_DUMP to record the data of a device
* [#21777](https://github.com/apache/nuttx/pull/21777) audio: add codec format ids, encoder options
* [#21798](https://github.com/apache/nuttx/pull/21798) audio: add kernel-managed message queues and AUDIOIOC_GETPARAMTER
* [#21910](https://github.com/apache/nuttx/pull/21910) audio: Do not sleep under the spinlock of the upper half.
* [#21799](https://github.com/apache/nuttx/pull/21799) audio: fix audio_fake stop
* [#21621](https://github.com/apache/nuttx/pull/21621) audio: fix upper-half error paths and add audio_unregister()
* [#22401](https://github.com/apache/nuttx/pull/22401) audio/pcm_decode: Complete the stream on every first-buffer failure
Video
* [#22221](https://github.com/apache/nuttx/pull/22221) video/fake: add software V4L2 capture driver
* [#22059](https://github.com/apache/nuttx/pull/22059) video/fb: enqueue pan information before calling pandisplay
* [#22031](https://github.com/apache/nuttx/pull/22031) video/fb: use per-device spinlocks and fix pan queue wakeups
Crypto
* [#21619](https://github.com/apache/nuttx/pull/21619) crypto: split the backend registration from /dev/crypto and pass type info to kprocess
* [#21939](https://github.com/apache/nuttx/pull/21939) crypto: add a constant-time RSA core and use it in cryptosoft
* [#21957](https://github.com/apache/nuttx/pull/21957) crypto: add AES-192/256-CBC, cipher streaming, arbitrary GCM IV and AES-256-CMAC
* [#22062](https://github.com/apache/nuttx/pull/22062) crypto: add an asynchronous path for symmetric cryptodev operations
* [#21624](https://github.com/apache/nuttx/pull/21624) crypto: add ASN.1 DER helpers for RSA keys
* [#21932](https://github.com/apache/nuttx/pull/21932) crypto: add session clone
* [#22199](https://github.com/apache/nuttx/pull/22199) crypto: add the rpmsg crypto client and server
* [#21589](https://github.com/apache/nuttx/pull/21589) crypto: fix UB, use-after-free and key handling in software crypto
* [#22054](https://github.com/apache/nuttx/pull/22054) crypto: pass ECC integers little-endian and add ECDH key agreement commands
* [#22061](https://github.com/apache/nuttx/pull/22061) crypto: support referencing keys by id in cipher, mac and asymmetric operations
* [#22063](https://github.com/apache/nuttx/pull/22063) crypto: selectable polynomial, crc8/crc16 and reflect in/out for the CRC xforms
* [#21930](https://github.com/apache/nuttx/pull/21930) crypto/cryptosoft: do not skip an IV byte in the CMAC authenc path

Unsorted
* [#21473](https://github.com/apache/nuttx/pull/21473) syscall: Read a path from user memory once in a kernel build.
* [#21513](https://github.com/apache/nuttx/pull/21513) usbdev_fs: allow multi-packet bulk requests
* [#21525](https://github.com/apache/nuttx/pull/21525) syscall: Add issetugid()
* [#21557](https://github.com/apache/nuttx/pull/21557) rpmsg: Remove rpmsg_lite transport support
* [#21588](https://github.com/apache/nuttx/pull/21588) I3C: Avoid of do_daa() for i2c device on i3c bus
* [#21590](https://github.com/apache/nuttx/pull/21590) sensors/goldfish_gnss_uorb: Using different nbuffer for each topic of GNSS
* [#21610](https://github.com/apache/nuttx/pull/21610) usbdev/cdcacm: send up to the request buffer size actually allocated
* [#21617](https://github.com/apache/nuttx/pull/21617) tee: improve OP-TEE shared memory allocation and IDR mappings
* [#21618](https://github.com/apache/nuttx/pull/21618) tasking: merge get_tasking_ctc_root function
* [#21630](https://github.com/apache/nuttx/pull/21630) arch: add up_getpc for sched note
* [#21640](https://github.com/apache/nuttx/pull/21640) clk: use rspinlock to replace critical_section
* [#21643](https://github.com/apache/nuttx/pull/21643) lwl/console: Improve LWL console and add board example
* [#21657](https://github.com/apache/nuttx/pull/21657) spinlock: fix compile issues and add lock query helpers
* [#21668](https://github.com/apache/nuttx/pull/21668) touchscreen: Add a single-click gesture definition.
* [#21711](https://github.com/apache/nuttx/pull/21711) binfmt/exec_module: fix double free of the TCB on late failures
* [#21717](https://github.com/apache/nuttx/pull/21717) bluetooth: bth4 adjust critical section to spin lock
* [#21718](https://github.com/apache/nuttx/pull/21718) Add rtl82x1f phys
* [#21734](https://github.com/apache/nuttx/pull/21734) Investigate/adc setup failure
* [#21736](https://github.com/apache/nuttx/pull/21736) power/npzero: Add support to nanopower nPZero and NPZ_G1S_DK board
* [#21750](https://github.com/apache/nuttx/pull/21750) tee: reorganize OP-TEE drivers and preserve runtime capabilities
* [#21760](https://github.com/apache/nuttx/pull/21760) nuttx/arch/sm: add the secure monitor setup procedure
* [#21771](https://github.com/apache/nuttx/pull/21771) qemu-armv7a: Enable explicit input tool dependencies.
* [#21772](https://github.com/apache/nuttx/pull/21772) gdbstub: replace process ID 0 to a valid value
* [#21781](https://github.com/apache/nuttx/pull/21781) serial/cmsdk: fix RX stalls of the CMSDK UART
* [#21786](https://github.com/apache/nuttx/pull/21786) gdbstub: use poll to attach to uart
* [#21802](https://github.com/apache/nuttx/pull/21802) pty: allow pipe resizing and close the pipes of a pty_register() master
* [#21828](https://github.com/apache/nuttx/pull/21828) Port llvm21 libcxx & libcxxabi
* [#21829](https://github.com/apache/nuttx/pull/21829) mq_open: fix when two thread open at same time with SMP
* [#21836](https://github.com/apache/nuttx/pull/21836) timers/oneshot: Add fast path for perf_gettime.
* [#21838](https://github.com/apache/nuttx/pull/21838) Imx9 mu imx93 support
* [#21845](https://github.com/apache/nuttx/pull/21845) build: Run repeated $(shell) commands once per build.
* [#21857](https://github.com/apache/nuttx/pull/21857) timers/ptppps: Add disciplined clock and using GNSS PTP with example to STM32F4Discovery
* [#21890](https://github.com/apache/nuttx/pull/21890) inode:use inode_addref API instead of atomic API
* [#21918](https://github.com/apache/nuttx/pull/21918) aio: use list_node for the AIO container lists
* [#21919](https://github.com/apache/nuttx/pull/21919) trace: replace sched_note_mark to xxx_trace_mark
* [#21898](https://github.com/apache/nuttx/pull/21898) binfmt, sched/task: Fix the error paths of exec_module() and nxtask_uninit().
* [#21953](https://github.com/apache/nuttx/pull/21953) nuttx/Kconfig: add option to select linker defined image configuration
* [#21973](https://github.com/apache/nuttx/pull/21973) kconfig: Fix Kconfig style
* [#22017](https://github.com/apache/nuttx/pull/22017) mtd_partition: fix NULL erase dereference in part_ioctl()
* [#22019](https://github.com/apache/nuttx/pull/22019) mtd/cfi: add rwsem to serialize CFI command sequences
* [#22056](https://github.com/apache/nuttx/pull/22056) mtd/rpmsgmtd: propagate the remote result for ioctl and geometry
* [#22079](https://github.com/apache/nuttx/pull/22079) stdio: make __FS_FLAG_* stream flag macros unsigned
* [#22085](https://github.com/apache/nuttx/pull/22085) power/battery: cancel pending work before freeing priv on close
* [#22105](https://github.com/apache/nuttx/pull/22105) kasan: fix the virtio transport write address error caused by kasan tag
* [#22120](https://github.com/apache/nuttx/pull/22120) build system: fix several CMake build issues
* [#22154](https://github.com/apache/nuttx/pull/22154) sent: add sent framework for nuttx
* [#22161](https://github.com/apache/nuttx/pull/22161) fdt_cfi: fix printf format for size_t and uintptr_t
* [#22165](https://github.com/apache/nuttx/pull/22165) arch.h: declare up_affinity_irq() outside of SMP mode
* [#22189](https://github.com/apache/nuttx/pull/22189) fakegauge: keep initval temp in fake gauge driver
* [#22193](https://github.com/apache/nuttx/pull/22193) power/regulator: remove redundant boot_on/always_on check in register
* [#22196](https://github.com/apache/nuttx/pull/22196) misc/rpmsgblk: add unregister and wait for bound state in all operations
* [#22198](https://github.com/apache/nuttx/pull/22198) pci/pci_ramdisk_ivshmem: support register ramdisk with ivshmem device
* [#22204](https://github.com/apache/nuttx/pull/22204) iob: Eliminate the iob_qentry_s pool and use pointer low-bit flags
* [#22215](https://github.com/apache/nuttx/pull/22215) spinlock: complete the debug and monitoring tools
* [#22218](https://github.com/apache/nuttx/pull/22218) supply: remove smps.c critical_section
* [#22243](https://github.com/apache/nuttx/pull/22243) spinlock: mark the lock unlocked before releasing it
* [#22282](https://github.com/apache/nuttx/pull/22282) nuttx: Adapt for Tasking compiler
* [#22299](https://github.com/apache/nuttx/pull/22299) rh850/qemu-rh850-u2c: Run NTFC on QEMU in CI and check RLIN3 baud rates
* [#22300](https://github.com/apache/nuttx/pull/22300) signal: rework the signal functions that MISRA Coverity flagged
* [#22305](https://github.com/apache/nuttx/pull/22305) arch: use stack alignment macros instead of open-coded bit operations
* [#22311](https://github.com/apache/nuttx/pull/22311) arch: add stack underflow check in up_schedule_sigaction
* [#22323](https://github.com/apache/nuttx/pull/22323) scanf: handle hexadecimal floating-point notation.
* [#22328](https://github.com/apache/nuttx/pull/22328) rpmsg: carry service data in name service announcements
* [#22352](https://github.com/apache/nuttx/pull/22352) serial/uart_ram: register as a chardev on the shared rings
* [#22353](https://github.com/apache/nuttx/pull/22353) assert/coredump: designate a single CPU for coredump in BMP mode
* [#22368](https://github.com/apache/nuttx/pull/22368) mtd: config: mark the entry released when the data write fails
* [#22371](https://github.com/apache/nuttx/pull/22371) mtd: config: check the release-marker write
* [#22379](https://github.com/apache/nuttx/pull/22379) mtd: config: propagate consolidation errors from SET
* [#22381](https://github.com/apache/nuttx/pull/22381) serial/pl011: fix pl011_putc SMP race on IMSC causing RX input loss
* [#22383](https://github.com/apache/nuttx/pull/22383) rptun: give each side a pool carveout of its own
* [#22385](https://github.com/apache/nuttx/pull/22385) mtd: config: bounds-check the RAM consolidation source
* [#22388](https://github.com/apache/nuttx/pull/22388) fcntl: give O_RSYNC its own flag bit
* [#22390](https://github.com/apache/nuttx/pull/22390) compiler-rt: add LLVM 21 support
* [#22407](https://github.com/apache/nuttx/pull/22407) pci: Skip already-initialized devices in pci_register_device
* [#22409](https://github.com/apache/nuttx/pull/22409) rptun: implement get_shm_region with named carveouts
* [#22410](https://github.com/apache/nuttx/pull/22410) rptun: place shm regions in the vdev heap
* [#22415](https://github.com/apache/nuttx/pull/22415) serial: return the actual byte count from uart_gdbstub_receive
* [#22446](https://github.com/apache/nuttx/pull/22446) wireless/bluetooth: Continue without flow control if it is rejected.
* [#22457](https://github.com/apache/nuttx/pull/22457) power: pm: treat any non-OK pm_changestate() return as failure
* [#22466](https://github.com/apache/nuttx/pull/22466) power: pm: fix nxstyle alignment in pm_runtime.c
* [#22471](https://github.com/apache/nuttx/pull/22471) arch/ceva: align exit with the arch interface
* [#22495](https://github.com/apache/nuttx/pull/22495) usbdev/cdcacm: return write request to txfree when EP_SUBMIT fails
* [#22503](https://github.com/apache/nuttx/pull/22503) mtd/config_nvs: validate block size and count before buffer allocation
* [#22506](https://github.com/apache/nuttx/pull/22506) power: pm: zero the runtime suspend work item at init
* [#22557](https://github.com/apache/nuttx/pull/22557) mutex: do not return in case of EINTR or ECANCELED
* [#22570](https://github.com/apache/nuttx/pull/22570) limits: decouple _POSIX_SSIZE_MAX/_POSIX_SSIZE_MIN from CONFIG_SMALL_MEMORY
* [#22579](https://github.com/apache/nuttx/pull/22579) irq: Modify the behavior of irq_unexpected_isr.
* [#22609](https://github.com/apache/nuttx/pull/22609) arch: Remove the quotes around bool default values
* [#22622](https://github.com/apache/nuttx/pull/22622) arch/mips/jz4780: Fix PR #20450 NSH input lockup regression
* [#22623](https://github.com/apache/nuttx/pull/22623) usbdev/pl2303: return write request to reqlist when EP_SUBMIT fails




Compatibility Concerns
* [#21472](https://github.com/apache/nuttx/pull/21472) !include/sys/videoio: align v4l2 structs with the Linux UAPI

the V4L2 structs in <sys/videoio.h> change size and layout, so applications and drivers that use them must be rebuilt.
Quick fix:
rebuild everything. The buf_type field of v4l2_frmsizeenum and v4l2_frmivalenum and the ctrl_class field of v4l2_queryctrl,
v4l2_query_ext_ctrl and v4l2_querymenu are removed; drop those assignments, as on Linux. raw_data of v4l2_streamparm moved
into the parm union. Control ids are 32-bit now, so store them in uint32_t: code that passes &ctrl.id or &qctrl.id to a uint16_t *
reads the id into a local uint32_t first. v4l2_ext_control is packed, so read its fields in place instead of through a pointer
to the struct.

* [#21696](https://github.com/apache/nuttx/pull/21696) !boards/boardctl: Remove BOARDIOC_SPINLOCK.

The BOARDIOC_SPINLOCK boardctl() command and CONFIG_BOARDCTL_SPINLOCK are removed.

Quick fix:
an application that called boardctl(BOARDIOC_SPINLOCK) uses pthread_spin_lock(), pthread_spin_trylock()
and pthread_spin_unlock() (CONFIG_PTHREAD_SPINLOCKS); kernel code uses spin_lock() and spin_unlock()
from <nuttx/spinlock.h>. A defconfig drops CONFIG_BOARDCTL_SPINLOCK.

* [#21741](https://github.com/apache/nuttx/pull/21741) !audio: add apb userdata and codec parameters, widen ac_chmap to 32 bits

all three change user-visible struct layout; each commit carries its own BREAKING CHANGE note with the details:

    struct ap_buffer_s grows by one pointer. No member moves.
    struct audio_caps_s and struct audio_caps_desc_s change size: every member after ac_chmap moves (ac_format from offset 6 to 8), and the reserved member is removed.
    struct audio_codec_s grows by 72 bytes, and so do the structures that embed it (audio_caps_s, audio_caps_desc_s, audio_info_s, ap_buffer_s); in ap_buffer_s
    the members after the embedded audio_info_s move.

The kernel and applications including nuttx/audio/audio.h must be rebuilt together. No behavior changes otherwise, and the audio documentation describes the new userdata member.

* [#21834](https://github.com/apache/nuttx/pull/21834) !libc/pthread, sched: Fix PSE52 conformance issues.

 two commits change the values of public constants:

    SCHED_FIFO, SCHED_RR, SCHED_SPORADIC, SCHED_OTHER and
    SCHED_NORMAL (commit "sched: Make the SCHED_* values match the TCB
    policy bits.").
    PTHREAD_PROCESS_PRIVATE, PTHREAD_PROCESS_SHARED and the CLOCK_*
    IDs (commit "libc/pthread: Return EINVAL for invalid pthread objects.").

Code that uses the symbolic names only needs to be rebuilt. Code that
takes numeric values from the user must map them to the names; the
nuttx-apps PR above does this for the -c option of cyclictest.
pthread_cond_destroy() now returns EBUSY while threads wait on the
condition; the nuttx-apps PR updates the ostest cancel test for it.


* [#21876](https://github.com/apache/nuttx/pull/21876) !mm/mempool: static definition, maxalloc and timed allocation

out-of-tree callers of the mempool API need:

    mempool_allocate(pool) -> mempool_allocate(pool, UINT_MAX) (same
    waiting behavior), or 0 to never wait;
    mempool_init(pool, name) -> pool->name = name; mempool_init(pool);;
    MEMPOOL_REALBLOCKSIZE(pool) -> MEMPOOL_REALBLOCKSIZE(pool->blocksize);
    positional initializers of struct mempool_s -> designated
    initializers.


* [#21878](https://github.com/apache/nuttx/pull/21878) !net/icmpv6: Default the Neighbor Solicitation interval to RetransTimer.

with the default 5 tries, resolving an unreachable IPv6
neighbor and the duplicate address check of address autoconfiguration now
take up to 5 s instead of 100 ms. Quick fix: set
CONFIG_ICMPv6_NEIGHBOR_DELAYMSEC=20 to restore the old timing.

* [#22298](https://github.com/apache/nuttx/pull/22298) !debug, rpmsg: DEBUG_FUNCTIONNAME, rename RPMSG_PANIC_DUMP_LEVEL to RPMSG_DUMP_LEVEL, fit imx93-qsb:rpmsg in the ITCM

CONFIG_RPMSG_PANIC_DUMP_LEVEL is renamed to CONFIG_RPMSG_DUMP_LEVEL
and its values shift by one. A configuration that sets the old option
falls back to the new default, which dumps on panic. Quick fix: replace
CONFIG_RPMSG_PANIC_DUMP_LEVEL=N with CONFIG_RPMSG_DUMP_LEVEL=N+1.
The only in-tree user, verdin-mx8mp:rpmsg, is updated here.

* [#21941](https://github.com/apache/nuttx/pull/21941) !drivers/sensors: Replace nonwakeup with wakeup and avoid waking sleeping cores in sensor_rpmsg.

rename SNIOC_SET_NONWAKEUP to SNIOC_SET_WAKEUP (same
number, argument true enables wakeup), sensor_ops_s::set_nonwakeup to
set_wakeup, and the nonwakeup state fields to wakeup. Non-wakeup is
already the default for every user, so the only request left is to turn
wakeup on.

* [#21928](https://github.com/apache/nuttx/pull/21928) !boards/nucleo-g431rb: Use small defaults for NSH.

This configuration enables DEFAULT_SMALL, disabling
optional POSIX APIs, many NSH commands and some OSTEST cases. It is not
a size-only compiler optimization. Remove CONFIG_DEFAULT_SMALL=y and
regenerate the configuration to restore the previous defaults, subject
to the flash capacity limit.

* [#21937](https://github.com/apache/nuttx/pull/21937) !arch/arm/stm32: use the netdev upper half in all Ethernet drivers.

the RX/TX rings take their buffers from the IOB pool, soconfigurations with too few IOBs fail to build.
Quick fix:
set CONFIG_IOB_NBUFFERS=100 and CONFIG_IOB_THROTTLE=8. With a D-Cache,
CONFIG_IOB_ALIGNMENT and CONFIG_IOB_BUFSIZE must be multiples of the
D-Cache line size. All in-tree STM32 Ethernet defconfigs are updated.

* [#21950](https://github.com/apache/nuttx/pull/21950) !fs/zipfs: Read zip files with libarchive and add the wzipfs writer.

FS_ZIPFS now depends on UTILS_LIBARCHIVE, ZIPFS_SEEK_BUFSIZE is removed, and the fs/zipfs/zlib link is replaced by fs/zipfs/libarchive.
Quick fix: enable UTILS_LIBARCHIVE (nuttx-apps), and set FS_ZIPFS_BUFFER_SIZE, the size of the read buffer of each open file.

* [#22233](https://github.com/apache/nuttx/pull/22233) !syslog: make setlogmask() per process, add nx_setlogmask()

in the flat and protected builds, setlogmask() no longer changes the log level of other tasks. Code
that must change the log level of the whole system calls nx_setlogmask() instead, as the setlogmask command and the
coredump code now do.

* [#22235](https://github.com/apache/nuttx/pull/22235) !drivers/misc/rpmsgdev: preallocated opens (part 3/3)

New DEV_RPMSG_OPEN_MAX (default 2): a device can be open at most that many times at once, a further open() fails with -ENOMEM
Quick fix:
raise CONFIG_DEV_RPMSG_OPEN_MAX


* [#22245](https://github.com/apache/nuttx/pull/22245) !arch/arm/stm32: unify the I2C v2 driver for all STM32 families

CONFIG_STM32_I2Cn_ANFOFF now defaults to 0 (analog filter on, was off), which changes the STM32H5 and STM32N6 I2C timing.
Quick fix: set CONFIG_STM32_I2Cn_ANFOFF=1.

A board whose I2C kernel clock has no default (STM32H7PLL3 or CSI) stops the build with an #error.
Quick fix:
define STM32_I2Cn_FREQUENCY in board.h.

* [#22272](https://github.com/apache/nuttx/pull/22272) !libc/gdbstub: rename config symbols to LIBC_GDBSTUB

CONFIG_LIB_GDBSTUB is renamed to CONFIG_LIBC_GDBSTUB.
Replace CONFIG_LIB_GDBSTUB, CONFIG_LIB_GDBSTUB_DEBUG, and
CONFIG_LIB_GDBSTUB_PKTSIZE with the corresponding LIBC_GDBSTUB
symbols in your defconfig.
A deprecated LIB_GDBSTUB alias is kept for the transition.

* [#22347](https://github.com/apache/nuttx/pull/22347) !arch/stm32: unify CAN drivers and move to common/stm32

removed IP flags and per-family headers and drivers (FDCAN m0/m3m4, H5, F7, L4);
STM32_HAVE_FDCAN_H7 renamed to STM32_HAVE_IP_FDCAN_MCAN_V2;
SocketCAN frames now come from the IOB pool.

* [#22362](https://github.com/apache/nuttx/pull/22362) !drivers/rpmsg/rpmsg_port: add Go-Back-N retransmission

With the default RPMSG_PORT_RETX=y the port frame header grows by 8
bytes on every rpmsg_port transport (SPI and UART), so a peer built
without this change cannot talk to one built with it.
Quick fix:
set CONFIG_RPMSG_PORT_RETX=n on both sides to keep the old frame format,
or update both sides together.

* [#22391](https://github.com/apache/nuttx/pull/22391) !drivers/serial/uart_rpmsg: counter-based flow control

The uart_rpmsg wire protocol changes: a core with this change cannot
talk to one with the old request/response protocol.
Quick fix: update both ends together.


* [#22395](https://github.com/apache/nuttx/pull/22395) !net/rpmsg: change the default socket endpoint priority to 255

by default, rpmsg sockets now run their endpoint
callback in the transport's rx path, which is interrupt context on an
interrupt-driven transport. The callback copies the received payload
into the socket buffer with interrupts disabled.
Quick fix:
set CONFIG_NET_RPMSG_EPT_PRIORITY=127 to get the previous behaviour back.
SO_PRIORITY still overrides the default per socket.

* [#22512](https://github.com/apache/nuttx/pull/22512) !drivers/rpmsg/rpmsg_port: always carry the timestamps in the port header

without CONFIG_RPMSG_PORT_RETX the port header grows from
8 to 24 bytes and the timestamps move from the tail of the buffer into it.
Both ends of an rpmsg_port link (SPI or UART) must use the same layout, so
update them together. With CONFIG_RPMSG_PORT_RETX (the default) nothing
changes. The payload a buffer can carry is the same in both cases: the 16
bytes come out of the header instead of the tail.

* [#22546](https://github.com/apache/nuttx/pull/22546) !drivers/rpmsg: check the rpmsg_port frame checksum unconditionally

CONFIG_RPMSG_PORT_UART_CRC and CONFIG_RPMSG_PORT_SPI_CRC
are removed. A peer built without them sends crc == 0, which this side now
rejects, so both ends of an rpmsg_port link (UART or SPI) must be updated
together. No in-tree defconfig sets either option. Peers that already had
the checksum enabled interoperate unchanged. The documentation of the UART
frame format is updated.

