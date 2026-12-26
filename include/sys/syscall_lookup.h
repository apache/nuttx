/****************************************************************************
 * include/sys/syscall_lookup.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/* SYSCALL_LOOKUP must be defined before including this file.
 *
 * These first system calls are supported regardless of the NuttX
 * configuration
 */

SYSCALL_LOOKUP1(_exit,                     1)
SYSCALL_LOOKUP(_assert,                    3)
SYSCALL_LOOKUP(prctl,                      2)

#if defined(CONFIG_BUILD_PROTECTED) && defined(CONFIG_FS_PROCFS) && \
    !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO)
  SYSCALL_LOOKUP(procfs_register_meminfo,  4)
  SYSCALL_LOOKUP(procfs_unregister_meminfo, 1)
#endif

#ifdef CONFIG_SCHED_HAVE_PARENT
  SYSCALL_LOOKUP(getppid,                  0)
#endif

SYSCALL_LOOKUP(sched_getcpu,               0)
SYSCALL_LOOKUP(sched_getparam,             2)
SYSCALL_LOOKUP(sched_getscheduler,         1)
SYSCALL_LOOKUP(sched_lock,                 0)
SYSCALL_LOOKUP(sched_lockcount,            0)
SYSCALL_LOOKUP(sched_rr_get_interval,      2)
SYSCALL_LOOKUP(sched_setparam,             2)
SYSCALL_LOOKUP(sched_setscheduler,         3)
SYSCALL_LOOKUP(sched_unlock,               0)
SYSCALL_LOOKUP(sched_yield,                0)
SYSCALL_LOOKUP(nxsched_get_stackinfo,      2)

#ifdef CONFIG_SCHED_BACKTRACE
  SYSCALL_LOOKUP(sched_backtrace,          4)
#endif

#ifdef CONFIG_SMP
  SYSCALL_LOOKUP(sched_getaffinity,        3)
  SYSCALL_LOOKUP(sched_setaffinity,        3)
#endif

SYSCALL_LOOKUP(sysinfo,                    1)
SYSCALL_LOOKUP(getrlimit,                  2)
SYSCALL_LOOKUP(setrlimit,                  2)
SYSCALL_LOOKUP(umask,                      1)
SYSCALL_LOOKUP(getumask,                   0)

SYSCALL_LOOKUP(gethostname,                2)
SYSCALL_LOOKUP(sethostname,                2)

/* User identity */

#ifdef CONFIG_SCHED_USER_IDENTITY
  SYSCALL_LOOKUP(setuid,                   1)
  SYSCALL_LOOKUP(getuid,                   0)
  SYSCALL_LOOKUP(setgid,                   1)
  SYSCALL_LOOKUP(getgid,                   0)
  SYSCALL_LOOKUP(seteuid,                  1)
  SYSCALL_LOOKUP(geteuid,                  0)
  SYSCALL_LOOKUP(setegid,                  1)
  SYSCALL_LOOKUP(getegid,                  0)
#  if CONFIG_SCHED_NGROUPS > 0
  SYSCALL_LOOKUP(setgroups,                2)
  SYSCALL_LOOKUP(getgroups,                2)
#  endif
  SYSCALL_LOOKUP(setreuid,                 2)
  SYSCALL_LOOKUP(setregid,                 2)
  SYSCALL_LOOKUP(setresuid,                3)
  SYSCALL_LOOKUP(setresgid,                3)
  SYSCALL_LOOKUP(getresuid,                3)
  SYSCALL_LOOKUP(getresgid,                3)
  SYSCALL_LOOKUP(issetugid,                0)
#endif

/* Semaphores */

SYSCALL_LOOKUP(nxsem_destroy,              1)
SYSCALL_LOOKUP(nxsem_post_slow,            1)
SYSCALL_LOOKUP(nxsem_reset,                2)
SYSCALL_LOOKUP(nxsem_tickwait,             2)
SYSCALL_LOOKUP(nxsem_clockwait,            3)
SYSCALL_LOOKUP(nxsem_cond_wait,            4)
SYSCALL_LOOKUP(nxsem_cond_wake,            2)
SYSCALL_LOOKUP(nxsem_timedwait,            2)
SYSCALL_LOOKUP(nxsem_trywait_slow,         1)
SYSCALL_LOOKUP(nxsem_wait_slow,            1)

#ifdef CONFIG_PRIORITY_INHERITANCE
  SYSCALL_LOOKUP(nxsem_set_protocol,       2)
#endif

#ifdef CONFIG_PRIORITY_PROTECT
  SYSCALL_LOOKUP(nxsem_setprioceiling,     3)
  SYSCALL_LOOKUP(nxsem_getprioceiling,     2)
#endif

/* Named semaphores */

#ifdef CONFIG_FS_NAMED_SEMAPHORES
  SYSCALL_LOOKUP(nxsem_open,               5)
  SYSCALL_LOOKUP(nxsem_close,              1)
  SYSCALL_LOOKUP(nxsem_unlink,             1)
#endif

#ifndef CONFIG_BUILD_KERNEL
  SYSCALL_LOOKUP(task_create,              5)
  SYSCALL_LOOKUP(task_spawn,               6)
  SYSCALL_LOOKUP(task_delete,              1)
  SYSCALL_LOOKUP(task_restart,             1)
#else
  SYSCALL_LOOKUP(pgalloc,                  2)
#endif

/* The following can be individually enabled */

#if defined(CONFIG_ARCH_HAVE_VFORK) || defined(CONFIG_ARCH_HAVE_FORK)
  SYSCALL_LOOKUP(up_fork,                  1)
#endif

#ifdef CONFIG_SCHED_WAITPID
  SYSCALL_LOOKUP(waitpid,                  3)
#ifdef CONFIG_SCHED_HAVE_PARENT
  SYSCALL_LOOKUP(wait,                     1)
  SYSCALL_LOOKUP(waitid,                   4)
#endif
#endif

/* The following can only be defined if we are configured to load
 * OS modules from a file system.
 */

#ifdef CONFIG_MODULE
  SYSCALL_LOOKUP(insmod,                   2)
  SYSCALL_LOOKUP(rmmod,                    1)
  SYSCALL_LOOKUP(modhandle,                1)
#endif

/* The following can only be defined if we are configured to execute
 * programs from a file system.
 */

#ifndef CONFIG_BINFMT_DISABLE
#ifndef CONFIG_BUILD_KERNEL
  SYSCALL_LOOKUP(exec,                     4)
#endif
#ifdef CONFIG_LIBC_EXECFUNCS
  SYSCALL_LOOKUP(posix_spawn,              6)
  SYSCALL_LOOKUP(execve,                   3)
#endif
#endif

/* The following are only defined is signals are supported in the NuttX
 * configuration.
 */

SYSCALL_LOOKUP(kill,                       2)
SYSCALL_LOOKUP(tgkill,                     3)
#ifdef CONFIG_ENABLE_ALL_SIGNALS
SYSCALL_LOOKUP(sigaction,                  3)
SYSCALL_LOOKUP(sigpending,                 1)
#endif
#ifndef CONFIG_DISABLE_ALL_SIGNALS
SYSCALL_LOOKUP(sigprocmask,                3)
SYSCALL_LOOKUP(sigqueue,                   3)
SYSCALL_LOOKUP(sigsuspend,                 1)
SYSCALL_LOOKUP(sigtimedwait,               3)
SYSCALL_LOOKUP(sigwaitinfo,                2)
SYSCALL_LOOKUP(pause,                      0)
#endif
SYSCALL_LOOKUP(clock_nanosleep,            4)

/* The following are only defined if the system clock is enabled in the
 * NuttX configuration.
 */

SYSCALL_LOOKUP(clock,                      0)
SYSCALL_LOOKUP(clock_getres,               2)
SYSCALL_LOOKUP(clock_gettime,              2)
SYSCALL_LOOKUP(clock_settime,              2)
#ifdef CONFIG_CLOCK_ADJTIME
  SYSCALL_LOOKUP(clock_adjtime,            2)
  SYSCALL_LOOKUP(adjtime,                  2)
#endif

/* Perf monitoring cycle counters */

#ifndef CONFIG_ARCH_PERF_EVENTS_USER_ACCESS
  SYSCALL_LOOKUP(perf_gettime,             0)
#endif
SYSCALL_LOOKUP(perf_convert,               2)

/* The following are defined only if POSIX timers are supported */

#ifndef CONFIG_DISABLE_POSIX_TIMERS
  SYSCALL_LOOKUP(timer_create,             3)
  SYSCALL_LOOKUP(timer_delete,             1)
  SYSCALL_LOOKUP(timer_getoverrun,         1)
  SYSCALL_LOOKUP(timer_gettime,            2)
  SYSCALL_LOOKUP(timer_settime,            4)
  SYSCALL_LOOKUP(getitimer,                2)
  SYSCALL_LOOKUP(setitimer,                3)
#endif

/* System logging */

#ifdef CONFIG_SYSLOG
SYSCALL_LOOKUP(nx_vsyslog,                 3)
SYSCALL_LOOKUP(nx_setlogmask,              1)
#endif

/* The following are defined if either file or socket descriptor are
 * enabled.
 */

SYSCALL_LOOKUP(close,                      1)
SYSCALL_LOOKUP(ioctl,                      3)
SYSCALL_LOOKUP(read,                       3)
SYSCALL_LOOKUP(write,                      3)
SYSCALL_LOOKUP(readv,                      3)
SYSCALL_LOOKUP(writev,                     3)
SYSCALL_LOOKUP(pread,                      4)
SYSCALL_LOOKUP(pwrite,                     4)
#ifdef CONFIG_FS_AIO
  SYSCALL_LOOKUP(aio_read,                 1)
  SYSCALL_LOOKUP(aio_write,                1)
  SYSCALL_LOOKUP(aio_fsync,                2)
  SYSCALL_LOOKUP(aio_cancel,               2)
#endif
  SYSCALL_LOOKUP(poll,                     3)
  SYSCALL_LOOKUP(select,                   5)
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  SYSCALL_LOOKUP(ppoll,                    4)
  SYSCALL_LOOKUP(pselect,                  6)
#endif
#ifdef CONFIG_EVENT_FD
  SYSCALL_LOOKUP(eventfd,                  2)
#endif
#ifdef CONFIG_TIMER_FD
  SYSCALL_LOOKUP(timerfd_create,           2)
  SYSCALL_LOOKUP(timerfd_settime,          4)
  SYSCALL_LOOKUP(timerfd_gettime,          2)
#endif
#ifdef CONFIG_SIGNAL_FD
  SYSCALL_LOOKUP(signalfd,                 3)
#endif

/* Board support */

#ifdef CONFIG_BOARDCTL
  SYSCALL_LOOKUP(boardctl,                 2)
#endif

/* The following are defined if file descriptors are enabled */

SYSCALL_LOOKUP(dup,                        1)
SYSCALL_LOOKUP(dup2,                       2)
SYSCALL_LOOKUP(fcntl,                      3)
SYSCALL_LOOKUP(ftruncate,                  2)
SYSCALL_LOOKUP(lseek,                      3)
SYSCALL_LOOKUP(mlock,                      2)
SYSCALL_LOOKUP(mlockall,                   1)
SYSCALL_LOOKUP(mprotect,                   3)
SYSCALL_LOOKUP(mmap,                       6)
SYSCALL_LOOKUP(open,                       3)
SYSCALL_LOOKUP(rename,                     2)
SYSCALL_LOOKUP(stat,                       2)
SYSCALL_LOOKUP(lstat,                      2)
SYSCALL_LOOKUP(fstat,                      2)
SYSCALL_LOOKUP(statfs,                     2)
SYSCALL_LOOKUP(fstatfs,                    2)
SYSCALL_LOOKUP(sendfile,                   4)
SYSCALL_LOOKUP(sync,                       0)
SYSCALL_LOOKUP(fsync,                      1)
SYSCALL_LOOKUP(chmod,                      2)
SYSCALL_LOOKUP(lchmod,                     2)
SYSCALL_LOOKUP(fchmod,                     2)
SYSCALL_LOOKUP(chown,                      3)
SYSCALL_LOOKUP(lchown,                     3)
SYSCALL_LOOKUP(fchown,                     3)
SYSCALL_LOOKUP(utimens,                    2)
SYSCALL_LOOKUP(lutimens,                   2)
SYSCALL_LOOKUP(futimens,                   2)
SYSCALL_LOOKUP(chdir,                      1)
SYSCALL_LOOKUP(fchdir,                     1)
SYSCALL_LOOKUP(getcwd,                     2)
SYSCALL_LOOKUP(msync,                      3)
SYSCALL_LOOKUP(munmap,                     2)
SYSCALL_LOOKUP(munlock,                    2)
SYSCALL_LOOKUP(munlockall,                 0)

#if defined(CONFIG_FS_LINKS)
  SYSCALL_LOOKUP(link,                     2)
  SYSCALL_LOOKUP(symlink,                  2)
  SYSCALL_LOOKUP(readlink,                 3)
#endif

#ifdef CONFIG_FS_CHROOT
  SYSCALL_LOOKUP(chroot,                   1)
#endif

#if defined(CONFIG_PIPES) && CONFIG_DEV_PIPE_SIZE > 0
  SYSCALL_LOOKUP(pipe2,                    2)
#endif

#if defined(CONFIG_PIPES) && CONFIG_DEV_FIFO_SIZE > 0
  SYSCALL_LOOKUP(nx_mkfifo,                3)
#endif

#ifndef CONFIG_DISABLE_MOUNTPOINT
  SYSCALL_LOOKUP(mount,                    5)
  SYSCALL_LOOKUP(mkdir,                    2)
  SYSCALL_LOOKUP(rmdir,                    1)
  SYSCALL_LOOKUP(umount2,                  2)
  SYSCALL_LOOKUP(unlink,                   1)
#endif

/* Shared memory interfaces */

#ifdef CONFIG_MM_SHM
  SYSCALL_LOOKUP(shmget,                   3)
  SYSCALL_LOOKUP(shmat,                    3)
  SYSCALL_LOOKUP(shmctl,                   3)
  SYSCALL_LOOKUP(shmdt,                    1)
#endif

#ifdef CONFIG_FS_SHMFS
  SYSCALL_LOOKUP(shm_open,                 3)
  SYSCALL_LOOKUP(shm_unlink,               1)
#endif

/* The following are defined if the file system notify is enabled */

#ifdef CONFIG_FS_NOTIFY
  SYSCALL_LOOKUP(inotify_add_watch,        3)
  SYSCALL_LOOKUP(inotify_init,             0)
  SYSCALL_LOOKUP(inotify_init1,            1)
  SYSCALL_LOOKUP(inotify_rm_watch,         2)
#endif

/* The following are defined if pthreads are enabled */

#ifndef CONFIG_DISABLE_PTHREAD
  SYSCALL_LOOKUP(pthread_cancel,           1)
  SYSCALL_LOOKUP(nx_pthread_create,        5)
  SYSCALL_LOOKUP(pthread_detach,           1)
  SYSCALL_LOOKUP(nx_pthread_exit,          1)
  SYSCALL_LOOKUP(pthread_getschedparam,    3)
  SYSCALL_LOOKUP(pthread_join,             2)
  SYSCALL_LOOKUP(pthread_setschedparam,    3)
  SYSCALL_LOOKUP(pthread_setschedprio,     2)
#ifdef CONFIG_SMP
  SYSCALL_LOOKUP(pthread_setaffinity_np,   3)
  SYSCALL_LOOKUP(pthread_getaffinity_np,   3)
#endif
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  SYSCALL_LOOKUP(pthread_sigmask,          3)
  SYSCALL_LOOKUP(pthread_sigqueue,         3)
#endif
#endif

/* The following are defined only if message queues are enabled */

#ifndef CONFIG_DISABLE_MQUEUE
  SYSCALL_LOOKUP(mq_close,                 1)
  SYSCALL_LOOKUP(mq_getattr,               2)
  SYSCALL_LOOKUP(mq_notify,                2)
  SYSCALL_LOOKUP(mq_open,                  4)
  SYSCALL_LOOKUP(mq_receive,               4)
  SYSCALL_LOOKUP(mq_send,                  4)
  SYSCALL_LOOKUP(mq_setattr,               3)
  SYSCALL_LOOKUP(mq_timedreceive,          5)
  SYSCALL_LOOKUP(mq_timedsend,             5)
  SYSCALL_LOOKUP(mq_unlink,                1)
#endif

/* The following are defined only if System V message queues are enabled */

#ifndef CONFIG_DISABLE_MQUEUE_SYSV
  SYSCALL_LOOKUP(msgctl,                   3)
  SYSCALL_LOOKUP(msgget,                   2)
  SYSCALL_LOOKUP(msgrcv,                   5)
  SYSCALL_LOOKUP(msgsnd,                   4)
#endif

/* The following are defined only if networking AND sockets are supported */

#ifdef CONFIG_NET
  SYSCALL_LOOKUP(accept4,                  4)
  SYSCALL_LOOKUP(bind,                     3)
  SYSCALL_LOOKUP(connect,                  3)
  SYSCALL_LOOKUP(getpeername,              3)
  SYSCALL_LOOKUP(getsockname,              3)
#  ifdef CONFIG_NET_SOCKOPTS
  SYSCALL_LOOKUP(getsockopt,               5)
#  endif
  SYSCALL_LOOKUP(listen,                   2)
  SYSCALL_LOOKUP(recv,                     4)
  SYSCALL_LOOKUP(recvfrom,                 6)
  SYSCALL_LOOKUP(recvmsg,                  3)
  SYSCALL_LOOKUP(send,                     4)
  SYSCALL_LOOKUP(sendto,                   6)
  SYSCALL_LOOKUP(sendmsg,                  3)
#  ifdef CONFIG_NET_SOCKOPTS
  SYSCALL_LOOKUP(setsockopt,               5)
#  endif
  SYSCALL_LOOKUP(shutdown,                 2)
  SYSCALL_LOOKUP(socket,                   3)
  SYSCALL_LOOKUP(socketpair,               4)
#endif

SYSCALL_LOOKUP(nanosleep,                  2)

/* I/O event notification facility */

SYSCALL_LOOKUP(epoll_close,                1)
SYSCALL_LOOKUP(epoll_create,               1)
SYSCALL_LOOKUP(epoll_create1,              1)
SYSCALL_LOOKUP(epoll_ctl,                  4)
SYSCALL_LOOKUP(epoll_pwait,                5)
SYSCALL_LOOKUP(epoll_wait,                 4)

/* POSIX timers */

SYSCALL_LOOKUP(time,                       1)
SYSCALL_LOOKUP(gettimeofday,               2)
SYSCALL_LOOKUP(settimeofday,               2)

/* ANSI C signal handling */

#ifdef CONFIG_ENABLE_ALL_SIGNALS
SYSCALL_LOOKUP(signal,                     2)
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
  SYSCALL_LOOKUP(sched_note_vprintf_ip,    6)
  SYSCALL_LOOKUP(sched_note_event_ip,      6)
#endif

/* NIS domain name */

SYSCALL_LOOKUP(getdomainname,              2)
SYSCALL_LOOKUP(setdomainname,              2)

/* Code coverage */

#if defined(CONFIG_COVERAGE_ALL) && defined(CONFIG_COVERAGE_MINI)
  SYSCALL_LOOKUP(gcov,                     1)
#endif

/* Process groups and sessions.  They are at the end, so that the numbers
 * of the other system calls do not depend on CONFIG_SCHED_PROCESS_GROUPS.
 */

#ifdef CONFIG_SCHED_PROCESS_GROUPS
  SYSCALL_LOOKUP(setpgid,                  2)
  SYSCALL_LOOKUP(getpgid,                  1)
  SYSCALL_LOOKUP(setsid,                   0)
  SYSCALL_LOOKUP(getsid,                   1)
#endif

/* Performance monitoring.  Placed at the end so that the numbers of the
 * other system calls do not depend on CONFIG_PERF_EVENTS.
 */

#ifdef CONFIG_PERF_EVENTS
  SYSCALL_LOOKUP(perf_event_open,          5)
#endif

/* Resource use of the process and of its children.  At the end, so that
 * the numbers of the other system calls do not change.
 */

SYSCALL_LOOKUP(getrusage,                  2)

#ifdef CONFIG_SCHED_WAITPID
  SYSCALL_LOOKUP(wait4,                    4)
#endif
