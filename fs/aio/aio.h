/****************************************************************************
 * fs/aio/aio.h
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

#ifndef __FS_AIO_AIO_H
#define __FS_AIO_AIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <string.h>
#include <aio.h>

#include <nuttx/atomic.h>
#include <nuttx/list.h>
#include <nuttx/signal.h>
#include <nuttx/wqueue.h>

#ifdef CONFIG_FS_AIO

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Configuration ************************************************************/

/* Number of pre-allocated AIO Control block containers */

#ifndef CONFIG_FS_NAIOC
#  define CONFIG_FS_NAIOC 8
#endif

/* True if the sigevent asks for a SIGEV_THREAD notification.  The work
 * queue then uses the sigwork of the request until it runs the function.
 */

#ifdef CONFIG_SIG_EVTHREAD
#  define AIO_THREAD_NOTIFY(e) \
     (((e)->sigev_notify & (SIGEV_SIGNAL | SIGEV_THREAD)) == SIGEV_THREAD)
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* A lio_listio() call with LIO_NOWAIT and a sigevent: the notification
 * when all of its requests are complete.  lio_listio() and each request
 * in progress hold a reference.
 */

struct aio_lio_s
{
  struct sigevent lio_sigevent;    /* Copy of the sigevent of the caller */
  struct sigwork_s lio_sigwork;    /* Work for a SIGEV_THREAD notification */
#ifdef CONFIG_SIG_EVTHREAD
  struct work_s lio_free;          /* Frees the object after the notification */
#endif
  pid_t lio_pid;                   /* ID of the task to notify */
  atomic_t lio_refs;               /* References */
};

/* This structure contains the kernel data of one AIO request.  The I/O and
 * the notification use only the copies made when the request was queued.
 * The user AIO control block receives only the result.  These structures
 * are pre-allocated, the number pre-allocated controlled by CONFIG_FS_NAIOC.
 */

struct file;
struct addrenv_s;
struct aio_container_s
{
  struct list_node aioc_link;      /* Supports a doubly linked list */
  FAR struct aiocb *aioc_aiocbp;   /* The user AIO control block */
  FAR struct file *aioc_filep;     /* File structure to use with the I/O */
  FAR struct aio_lio_s *aioc_lio;  /* lio_listio() notification or NULL */
#ifdef CONFIG_ARCH_ADDRENV
  FAR struct addrenv_s *aioc_addrenv; /* Address environment of the task */
#endif
  CODE ssize_t (*aioc_op)(FAR struct aio_container_s *aioc);
  struct work_s aioc_work;         /* Used to defer I/O to the work thread */
  struct sigevent aioc_sigevent;   /* Copy of aio_sigevent */
  struct sigwork_s aioc_sigwork;   /* Work for a SIGEV_THREAD notification */
  FAR volatile void *aioc_buf;     /* Copy of aio_buf */
  off_t aioc_offset;               /* Copy of aio_offset */
  size_t aioc_nbytes;              /* Copy of aio_nbytes */
  int aioc_fildes;                 /* Copy of aio_fildes */
  pid_t aioc_pid;                  /* ID of the waiting task.  Set to
                                    * INVALID_PROCESS_ID once aio_cleanup()
                                    * has taken ownership of the container;
                                    * aio_signal() and aioc_decant() then
                                    * leave it alone.
                                    */
#ifdef CONFIG_PRIORITY_INHERITANCE
  uint8_t aioc_prio;               /* Priority of the waiting task */
#endif
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/* This is a list of pending asynchronous I/O.  The user must hold the
 * lock on this list in order to access the list.
 */

extern struct list_node g_aio_pending;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: aio_initialize
 *
 * Description:
 *   Perform one-time initialization of the asynchronous I/O sub-system
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aio_initialize(void);

/****************************************************************************
 * Name: aio_lock/aio_unlock
 *
 * Description:
 *   Take/give the lock on the pending asynchronous I/O list.  These locks
 *   are implemented with re-entrant semaphores -- deadlocks will not occur
 *   if the lock is taken multiple times on the same thread.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   aio_lock() return -ECANCELED if the calling thread is canceled.
 *
 ****************************************************************************/

int aio_lock(void);
void aio_unlock(void);

/****************************************************************************
 * Name: aioc_alloc
 *
 * Description:
 *   Allocate a new AIO container by taking the next, pre-allocated
 *   container from the free list.  This function will wait until
 *   aioc_free() is called in the event that there is no free container
 *   available in the free list.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   A reference to the allocated AIO container.  This allocation never
 *   fails because the logic will wait in the event that there is no free
 *   container.
 *
 ****************************************************************************/

FAR struct aio_container_s *aioc_alloc(void);

/****************************************************************************
 * Name: aioc_free
 *
 * Description:
 *   Free an AIO container by returning it to the free list and, perhaps,
 *   awakening any threads waiting for that resource
 *
 * Input Parameters:
 *   aioc - The AIO container to be free
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aioc_free(FAR struct aio_container_s *aioc);

/****************************************************************************
 * Name: aio_contain
 *
 * Description:
 *   Create and initialize a container for the provided AIO control block.
 *   Copy the request from the user AIO control block into the container.
 *
 * Input Parameters:
 *   aiocbp - The AIO control block pointer
 *   lio    - The lio_listio() notification of the request, or NULL
 *
 * Returned Value:
 *   A reference to the new AIO control block container.   This function
 *   will not fail but will wait if necessary for the resources to perform
 *   this operation.  NULL will be returned on certain errors with the
 *   errno value already set appropriately.
 *
 ****************************************************************************/

FAR struct aio_container_s *aio_contain(FAR struct aiocb *aiocbp,
                                        FAR struct aio_lio_s *lio);

/****************************************************************************
 * Name: aioc_decant
 *
 * Description:
 *   Remove the AIO control block from the container and free all resources
 *   used by the container.
 *
 * Input Parameters:
 *   aioc - Pointer to the AIO control block container
 *
 * Returned Value:
 *   A pointer to the no-longer contained AIO control block.
 *
 ****************************************************************************/

FAR struct aiocb *aioc_decant(FAR struct aio_container_s *aioc);

/****************************************************************************
 * Name: aio_queue
 *
 * Description:
 *   Schedule the asynchronous I/O on the low priority work queue
 *
 * Input Parameters:
 *   aioc - The AIO container of the request
 *   op   - The operation to do on the worker thread.  It returns the
 *          result of the I/O.
 *
 * Returned Value:
 *   Zero (OK) on success.  Otherwise, -1 is returned and the errno is set
 *   appropriately.
 *
 ****************************************************************************/

int aio_queue(FAR struct aio_container_s *aioc,
              CODE ssize_t (*op)(FAR struct aio_container_s *aioc));

/****************************************************************************
 * Name: aio_signal
 *
 * Description:
 *   Publish the final result of an I/O, signal the client that it has
 *   completed and release the container.  The caller must be in the
 *   address environment of the client.  The container must not be used
 *   by the caller after this call.
 *
 * Input Parameters:
 *   aioc   - The AIO container of the request
 *   result - The final result of the I/O, stored into aio_result
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aio_signal(FAR struct aio_container_s *aioc, ssize_t result);

/****************************************************************************
 * Name: aio_fail
 *
 * Description:
 *   Complete a request that failed before it was queued, as if it failed
 *   in the worker: publish the error and send the notification of the
 *   request.
 *
 * Input Parameters:
 *   aiocbp - The AIO control block of the request
 *   result - The negated errno value, stored into aio_result
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aio_fail(FAR struct aiocb *aiocbp, ssize_t result);

/****************************************************************************
 * Name: aio_lio_put
 *
 * Description:
 *   Give back a reference to a lio_listio() notification.  The last
 *   reference sends the notification if 'notify' is true, and frees the
 *   object.
 *
 * Input Parameters:
 *   lio    - The lio_listio() notification
 *   notify - Send the notification with the last reference
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void aio_lio_put(FAR struct aio_lio_s *lio, bool notify);

int aio_read_internal(FAR struct aiocb *aiocbp, FAR struct aio_lio_s *lio);
int aio_write_internal(FAR struct aiocb *aiocbp, FAR struct aio_lio_s *lio);

#if defined(__cplusplus)
}
#endif

#endif /* CONFIG_FS_AIO */
#endif /* __FS_AIO_AIO_H */
