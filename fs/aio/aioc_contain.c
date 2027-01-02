/****************************************************************************
 * fs/aio/aioc_contain.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/fs/fs.h>

#include "aio/aio.h"

#ifdef CONFIG_FS_AIO

/****************************************************************************
 * Public Functions
 ****************************************************************************/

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
                                        FAR struct aio_lio_s *lio)
{
  FAR struct aio_container_s *aioc;
  FAR struct file *filep;
  struct sigevent event;

#ifdef CONFIG_PRIORITY_INHERITANCE
  struct sched_param param;
#endif
  int ret;

  /* Check the copy of the sigevent that the worker will use */

  event = aiocbp->aio_sigevent;
  ret = nxsig_event_valid(&event);
  if (ret < 0)
    {
      goto errout;
    }

  /* Get the file structure corresponding to the file descriptor. */

  ret = file_get(aiocbp->aio_fildes, &filep);
  if (ret < 0)
    {
      goto errout;
    }

  /* Allocate the AIO control block container, waiting for one to become
   * available if necessary.  This should not fail except for in the case
   * where the calling thread is canceled.
   */

  aioc = aioc_alloc();
  if (aioc == NULL)
    {
      ret = -ENOMEM;
      goto err_putfilep;
    }

  /* Initialize the container.  The worker uses only these copies: the
   * task can change its aiocb while the request is in progress.
   */

  memset(aioc, 0, sizeof(struct aio_container_s));
  aioc->aioc_aiocbp   = aiocbp;
  aioc->aioc_filep    = filep;
  aioc->aioc_sigevent = event;
  aioc->aioc_buf      = aiocbp->aio_buf;
  aioc->aioc_offset   = aiocbp->aio_offset;
  aioc->aioc_nbytes   = aiocbp->aio_nbytes;
  aioc->aioc_fildes   = aiocbp->aio_fildes;
  aioc->aioc_pid      = nxsched_getpid();

#ifdef CONFIG_ARCH_ADDRENV
  /* The worker does the I/O in the address environment of the task */

  aioc->aioc_addrenv  = nxsched_self()->group->tg_addrenv_own;
#endif

#ifdef CONFIG_PRIORITY_INHERITANCE
  DEBUGVERIFY(nxsched_get_param(aioc->aioc_pid, &param));
  aioc->aioc_prio     = param.sched_priority;
#endif

  /* Add the container to the pending transfer list. */

  ret = aio_lock();
  if (ret < 0)
    {
      aioc_free(aioc);
      goto err_putfilep;
    }

  if (lio != NULL)
    {
      atomic_add(&lio->lio_refs, 1);
      aioc->aioc_lio = lio;
    }

  list_add_tail(&g_aio_pending, &aioc->aioc_link);
  aio_unlock();

  return aioc;

err_putfilep:
  file_put(filep);
errout:
  set_errno(-ret);
  return NULL;
}

/****************************************************************************
 * Name: aioc_decant
 *
 * Description:
 *   Remove the AIO control block from the container and free all resources
 *   used by the container.
 *
 *   If aioc_pid is INVALID_PROCESS_ID, ownership of the container has been
 *   transferred to aio_cleanup() and the container is left untouched:
 *   it has already been detached from the pending list and the task exit
 *   path releases it once the worker thread has finished.
 *
 * Input Parameters:
 *   aioc - Pointer to the AIO control block container
 *
 * Returned Value:
 *   A pointer to the no-longer contained AIO control block.  NULL if the
 *   container is owned by the task exit path and was not de-canted.
 *
 ****************************************************************************/

FAR struct aiocb *aioc_decant(FAR struct aio_container_s *aioc)
{
  FAR struct aiocb *aiocbp = NULL;
  FAR struct aio_lio_s *lio = NULL;
  int ret;

  DEBUGASSERT(aioc);

  /* Remove the container to the pending transfer list. */

  ret = aio_lock();
  if (ret >= 0)
    {
      /* An INVALID_PROCESS_ID marks a container owned by aio_cleanup():
       * it is no longer in the pending list and freeing it here would race
       * with (or double-free against) the task exit path.  Leave it alone.
       */

      if (aioc->aioc_pid != INVALID_PROCESS_ID)
        {
          list_delete(&aioc->aioc_link);

          /* De-cant the AIO control block and return the container to the
           * free list.
           */

          aiocbp = aioc->aioc_aiocbp;
          lio    = aioc->aioc_lio;
          file_put(aioc->aioc_filep);
          aioc_free(aioc);
        }

      aio_unlock();
    }

  /* The request was not queued: it does not count for lio_listio() */

  if (lio != NULL)
    {
      aio_lio_put(lio, false);
    }

  return aiocbp;
}

#endif /* CONFIG_FS_AIO */
