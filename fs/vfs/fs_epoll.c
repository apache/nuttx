/****************************************************************************
 * fs/vfs/fs_epoll.c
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

#include <sys/epoll.h>

#include <inttypes.h>
#include <stdint.h>
#include <poll.h>
#include <errno.h>
#include <sched.h>
#include <string.h>
#include <nuttx/debug.h>

#include <nuttx/nuttx.h>
#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/list.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/spinlock.h>
#include <nuttx/tls.h>

#include "inode/inode.h"
#include "fs_heap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_EPOLL_NPOLLWAITERS
#  define CONFIG_EPOLL_NPOLLWAITERS 2
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct epoll_node_s
{
  struct list_node         node;
  epoll_data_t             data;
  bool                     notified;
  bool                     armed;    /* The poll of the file is set up */
  struct pollfd_s          pfd;
  FAR struct file         *filep;
  FAR struct epoll_head_s *eph;
};

typedef struct epoll_node_s epoll_node_t;

struct epoll_head_s
{
  int                   size;
  int                   crefs;
  rmutex_t              lock;
  sem_t                 sem;
  struct list_node      setup;    /* The setup list, store all the setuped
                                   * epoll node.
                                   */
  struct list_node      teardown; /* The teardown list: the level-triggered
                                   * nodes that the last epoll_wait() saw
                                   * notified.  Their poll stays set up, so
                                   * a new event still wakes the set and
                                   * the pollers of the set.  The next
                                   * epoll_wait() sets them up again to
                                   * check what is still pending.
                                   */
  struct list_node      oneshot;  /* The oneshot list, store all the epoll
                                   * node notified after epoll_wait and with
                                   * EPOLLONESHOT events, these oneshot epoll
                                   * nodes can be reset by epoll_ctl (move
                                   * from oneshot list to the setup list).
                                   */
  struct list_node      free;     /* The free list, store all the freed epoll
                                   * node.
                                   */
  struct list_node      extend;   /* The extend list, store all the malloced
                                   * first node, used to free the malloced
                                   * memory in epoll_do_close().
                                   */
  spinlock_t            poll_lock;
  bool                  insetup;  /* epoll_setup() runs: a set that holds
                                   * itself through other sets ends there.
                                   */
  FAR struct pollfd_s  *fds[CONFIG_EPOLL_NPOLLWAITERS];
};

typedef struct epoll_head_s epoll_head_t;

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int epoll_do_open(FAR struct file *filep);
static int epoll_do_close(FAR struct file *filep);
static int epoll_do_poll(FAR struct file *filep,
                         FAR struct pollfd_s *fds, bool setup);
static int epoll_setup(FAR epoll_head_t *eph);
static int epoll_teardown(FAR epoll_head_t *eph, FAR struct epoll_event *evs,
                          int maxevents);
static void epoll_cleanup(FAR void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_epoll_ops =
{
  epoll_do_open,    /* open */
  epoll_do_close,   /* close */
  NULL,             /* read */
  NULL,             /* write */
  NULL,             /* seek */
  NULL,             /* ioctl */
  NULL,             /* truncate */
  epoll_do_poll     /* poll */
};

static DEFINE_PER_CPU_BMP(struct inode, g_epoll_inode) =
{
  NULL,                   /* i_parent */
  NULL,                   /* i_peer */
  NULL,                   /* i_child */
  1,                      /* i_crefs */
  FSNODEFLAG_TYPE_DRIVER, /* i_flags */
  {
    &g_epoll_ops          /* u */
  }
};
#define g_epoll_inode this_cpu_var_bmp(g_epoll_inode)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: epoll_arm, epoll_disarm
 *
 * Description:
 *   Set up and take down the poll of the file of a node.  A node knows if
 *   its poll is set up, so each list can hold nodes in either state.
 *
 ****************************************************************************/

static int epoll_arm(FAR epoll_node_t *epn)
{
  int ret = file_poll(epn->filep, &epn->pfd, true);

  epn->armed = ret >= 0;
  return ret;
}

static void epoll_disarm(FAR epoll_node_t *epn)
{
  if (epn->armed)
    {
      file_poll(epn->filep, &epn->pfd, false);
      epn->armed = false;
    }
}

static FAR epoll_head_t *epoll_head_from_fd(int fd, FAR struct file **filep)
{
  int ret;

  /* Push a cancellation point onto the stack.  This will be called if
   * the thread is canceled.
   */

  tls_cleanup_push(tls_get_info(), epoll_cleanup, filep);

  /* Get file pointer by file descriptor */

  ret = file_get(fd, filep);
  if (ret < 0)
    {
      tls_cleanup_pop(tls_get_info(), 0);
      set_errno(-ret);
      return NULL;
    }

  /* Check fd come from us */

  if ((*filep)->f_inode == NULL ||
      (*filep)->f_inode->u.i_ops != &g_epoll_ops)
    {
      file_put(*filep);
      tls_cleanup_pop(tls_get_info(), 0);
      set_errno(EINVAL);
      return NULL;
    }

  return (*filep)->f_priv;
}

static void epoll_filep_close(FAR struct file *filep)
{
  file_put(filep);
  tls_cleanup_pop(tls_get_info(), 0);
}

static int epoll_do_open(FAR struct file *filep)
{
  FAR epoll_head_t *eph = filep->f_priv;
  int ret;

  ret = nxrmutex_lock(&eph->lock);
  if (ret < 0)
    {
      return ret;
    }

  eph->crefs++;
  nxrmutex_unlock(&eph->lock);
  return ret;
}

static int epoll_do_close(FAR struct file *filep)
{
  FAR epoll_head_t *eph = filep->f_priv;
  FAR epoll_node_t *epn;
  FAR epoll_node_t *tmp;
  int ret;

  ret = nxrmutex_lock(&eph->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (--eph->crefs <= 0)
    {
      list_for_every_entry(&eph->setup, epn, epoll_node_t, node)
        {
          epoll_disarm(epn);
          file_put(epn->filep);
        }

      list_for_every_entry(&eph->teardown, epn, epoll_node_t, node)
        {
          epoll_disarm(epn);
          file_put(epn->filep);
        }

      list_for_every_entry(&eph->oneshot, epn, epoll_node_t, node)
        {
          epoll_disarm(epn);
          file_put(epn->filep);
        }

      list_for_every_entry_safe(&eph->extend, epn, tmp, epoll_node_t, node)
        {
          list_delete(&epn->node);
          fs_heap_free(epn);
        }

      nxrmutex_unlock(&eph->lock);
      nxrmutex_destroy(&eph->lock);
      nxsem_destroy(&eph->sem);
      fs_heap_free(eph);
    }
  else
    {
      nxrmutex_unlock(&eph->lock);
    }

  return ret;
}

/****************************************************************************
 * Name: epoll_notify
 ****************************************************************************/

static void epoll_notify(FAR epoll_head_t *eph, pollevent_t eventset)
{
  irqstate_t flags;
  int i;

  /* Called for every member notification; most epoll fds are never
   * polled themselves, so skip the locking when no one waits.
   */

  for (i = 0; i < CONFIG_EPOLL_NPOLLWAITERS; i++)
    {
      if (eph->fds[i] != NULL)
        {
          break;
        }
    }

  if (i == CONFIG_EPOLL_NPOLLWAITERS)
    {
      return;
    }

  sched_lock();
  flags = spin_lock_irqsave(&eph->poll_lock);
  poll_notify(eph->fds, CONFIG_EPOLL_NPOLLWAITERS, eventset);
  spin_unlock_irqrestore(&eph->poll_lock, flags);
  sched_unlock();
}

static int epoll_do_poll(FAR struct file *filep,
                         FAR struct pollfd_s *fds, bool setup)
{
  FAR epoll_head_t *eph = filep->f_priv;
  irqstate_t flags;
  int ret = OK;
  int i;

  flags = spin_lock_irqsave(&eph->poll_lock);
  if (setup)
    {
      FAR epoll_node_t *epn;
      pollevent_t eventset = 0;

      for (i = 0; i < CONFIG_EPOLL_NPOLLWAITERS; i++)
        {
          if (eph->fds[i] == NULL)
            {
              eph->fds[i] = fds;
              fds->priv   = &eph->fds[i];
              break;
            }
        }

      if (i == CONFIG_EPOLL_NPOLLWAITERS)
        {
          fds->priv = NULL;
          ret       = -EBUSY;
          goto errout;
        }

      spin_unlock_irqrestore(&eph->poll_lock, flags);

      /* The set is ready while a member is ready, as for epoll_wait().  So
       * check again the members that the last epoll_wait() reported: a
       * member with data left notifies at once.
       */

      epoll_setup(eph);

      nxrmutex_lock(&eph->lock);

      /* A node of the teardown list still has its poll set up: an event
       * that came after the last epoll_wait() notified it.
       */

      list_for_every_entry(&eph->setup, epn, epoll_node_t, node)
        {
          if (epn->notified && atomic_read(&epn->pfd.revents) != 0)
            {
              eventset |= POLLIN;
              break;
            }
        }

      if (eventset == 0)
        {
          list_for_every_entry(&eph->teardown, epn, epoll_node_t, node)
            {
              if (epn->notified && atomic_read(&epn->pfd.revents) != 0)
                {
                  eventset |= POLLIN;
                  break;
                }
            }
        }

      nxrmutex_unlock(&eph->lock);

      epoll_notify(eph, eventset);
    }
  else
    {
      /* This is a request to tear down the poll. */

      FAR struct pollfd_s **slot = (FAR struct pollfd_s **)fds->priv;

#ifdef CONFIG_DEBUG_FEATURES
      if (slot == NULL)
        {
          ret = -EIO;
          goto errout;
        }
#endif

      /* Remove all memory of the poll setup */

      *slot     = NULL;
      fds->priv = NULL;
      spin_unlock_irqrestore(&eph->poll_lock, flags);
    }

  return ret;

errout:
  spin_unlock_irqrestore(&eph->poll_lock, flags);
  return ret;
}

static int epoll_do_create(int size, int flags)
{
  FAR epoll_head_t *eph;
  FAR epoll_node_t *epn;
  int fd;
  int i;

  if (size <= 0)
    {
      size = 1;
    }
  else if (size > (SIZE_MAX - sizeof(epoll_head_t)) / sizeof(epoll_node_t))
    {
      set_errno(EINVAL);
      return ERROR;
    }

  eph = fs_heap_zalloc(sizeof(epoll_head_t) + sizeof(epoll_node_t) * size);
  if (eph == NULL)
    {
      set_errno(ENOMEM);
      return ERROR;
    }

  eph->size = size;
  nxrmutex_init(&eph->lock);
  nxsem_init(&eph->sem, 0, 0);
  spin_lock_init(&eph->poll_lock);

  /* List initialize */

  epn = (FAR epoll_node_t *)(eph + 1);

  list_initialize(&eph->setup);
  list_initialize(&eph->teardown);
  list_initialize(&eph->oneshot);
  list_initialize(&eph->extend);
  list_initialize(&eph->free);
  for (i = 0; i < size; i++)
    {
      list_add_tail(&eph->free, &epn[i].node);
    }

  eph->crefs++;

  /* Alloc the file descriptor */

  fd = file_allocate_from_inode(&g_epoll_inode, flags, 0, eph, 0);
  if (fd < 0)
    {
      nxrmutex_destroy(&eph->lock);
      nxsem_destroy(&eph->sem);
      fs_heap_free(eph);
      set_errno(-fd);
      return ERROR;
    }

  return fd;
}

/****************************************************************************
 * Name: epoll_setup
 *
 * Description:
 *   Setup all the fd.
 *
 * Input Parameters:
 *   eph       - The epoll head pointer
 *
 * Returned Value:
 *   Positive on success, negative on fail
 *
 ****************************************************************************/

static int epoll_setup(FAR epoll_head_t *eph)
{
  FAR epoll_node_t *tepn;
  FAR epoll_node_t *epn;
  int ret;

  ret = nxrmutex_lock(&eph->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* A poll of a member that is an epoll set sets that set up too.  Sets
   * that hold each other come back here, with the lock of this set.
   */

  if (eph->insetup)
    {
      nxrmutex_unlock(&eph->lock);
      return OK;
    }

  eph->insetup = true;

  list_for_every_entry_safe(&eph->teardown, epn, tepn, epoll_node_t, node)
    {
      /* Setup again to check the notified pollfd last epoll_wait() to
       * cover the situation several poll event pending on one fd.
       */

      epoll_disarm(epn);
      epn->notified    = false;
      atomic_set(&epn->pfd.revents, 0);
      ret = epoll_arm(epn);
      if (ret < 0)
        {
          ferr("epoll setup failed, filep=%p, events=%08" PRIx32 ", "
               "ret=%d\n", epn->filep, epn->pfd.events, ret);
          break;
        }

      list_delete(&epn->node);
      list_add_tail(&eph->setup, &epn->node);
    }

  eph->insetup = false;
  nxrmutex_unlock(&eph->lock);
  return ret;
}

/****************************************************************************
 * Name: epoll_take
 *
 * Description:
 *   Take the events of a notified node, under the lock of the set.  The
 *   file can notify the node on another CPU at the same time, without this
 *   lock (poll_notify()).  So clear the flag first, then take the events in
 *   one atomic operation.  An event that comes after that sets the flag
 *   again, and no event that was taken comes back.
 *
 * Input Parameters:
 *   epn - The epoll node
 *
 * Returned Value:
 *   The events of the node, or zero
 *
 ****************************************************************************/

static pollevent_t epoll_take(FAR epoll_node_t *epn)
{
  epn->notified = false;
  return atomic_xchg(&epn->pfd.revents, 0);
}

/****************************************************************************
 * Name: epoll_teardown
 *
 * Description:
 *   Teardown all the notified fd and check the notified fd's event with user
 *   expected event.
 *
 * Input Parameters:
 *   eph       - The epoll head pointer
 *   evs       - The epoll events array
 *   maxevents - The epoll events array size
 *
 * Returned Value:
 *   Return the number of fd that notified and the events is also user
 *   expected.
 *
 ****************************************************************************/

static int epoll_teardown(FAR epoll_head_t *eph, FAR struct epoll_event *evs,
                          int maxevents)
{
  struct list_node reported = LIST_INITIAL_VALUE(reported);
  FAR epoll_node_t *tepn;
  FAR epoll_node_t *epn;
  pollevent_t revents;
  bool pending = false;
  int i = 0;
  int ret;

  ret = nxrmutex_lock(&eph->lock);
  if (ret < 0)
    {
      return ret;
    }

  list_for_every_entry_safe(&eph->setup, epn, tepn, epoll_node_t, node)
    {
      /* Only check the notified fd */

      if (!epn->notified)
        {
          continue;
        }

      /* Edge-triggered mode: do not teardown the poll registration.
       * Keep the node in the setup list so only NEW events from the
       * driver will trigger notification. Reset notified flag so
       * epoll_wait won't report stale events.
       */

      if ((epn->pfd.events & EPOLLET) != 0)
        {
          if (i >= maxevents)
            {
              /* Array full.  An ET node stays registered, so the driver
               * will not notify again; post the semaphore below or the
               * next epoll_wait() blocks with this event pending.  A node
               * with nothing to report keeps its flag until then.
               */

              if (atomic_read(&epn->pfd.revents) != 0)
                {
                  pending = true;
                }

              continue;
            }

          /* A node with nothing to report (a POLLALWAYS notification) also
           * loses its flag: the registration is still valid, and leaving
           * the flag set would strand this node, never reported nor
           * registered again.
           */

          revents = epoll_take(epn);
          if (revents != 0)
            {
              evs[i].data      = epn->data;
              evs[i++].events  = revents;
              if ((epn->pfd.events & EPOLLONESHOT) != 0)
                {
                  epoll_disarm(epn);
                  list_delete(&epn->node);
                  list_add_tail(&eph->oneshot, &epn->node);
                }
            }
        }
      else
        {
          /* Level-triggered mode: move the node to the teardown list.
           * epoll_setup() sets it up again and checks it at the next
           * epoll_wait().  Its poll stays set up until then: an event that
           * comes before that wait must still wake the set, a poll() of
           * the set and an epoll set that holds this set.  A reported
           * event is consumed, so the node waits for a new one.
           */

          list_delete(&epn->node);

          /* A node with no room in the array keeps its event for the next
           * epoll_wait().
           */

          revents = i < maxevents ? epoll_take(epn) : 0;
          if (revents != 0)
            {
              evs[i].data      = epn->data;
              evs[i++].events  = revents;
              if ((epn->pfd.events & EPOLLONESHOT) != 0)
                {
                  epoll_disarm(epn);
                  list_add_tail(&eph->oneshot, &epn->node);
                }
              else
                {
                  list_add_tail(&reported, &epn->node);
                }
            }
          else
            {
              /* A notification with nothing to report: the node waits for
               * a new one.
               */

              list_add_tail(&eph->teardown, &epn->node);
            }
        }
    }

  /* Re-arm the reported nodes last, so ready fds left out by maxevents
   * are reported first next time.
   */

  list_splice_tail_init(&reported, &eph->teardown);

  nxrmutex_unlock(&eph->lock);

  if (pending)
    {
      int semcount = 0;

      nxsem_get_value(&eph->sem, &semcount);
      if (semcount < 1)
        {
          nxsem_post(&eph->sem);
        }
    }

  return i;
}

/****************************************************************************
 * Name: epoll_cleanup
 *
 * Description:
 *   Cleanup the epoll operation.
 *
 ****************************************************************************/

static void epoll_cleanup(FAR void *arg)
{
  file_put(*(FAR struct file **)arg);
}

/****************************************************************************
 * Name: epoll_default_cb
 *
 * Description:
 *   The default epoll callback function, this function do the final step of
 *   poll notification.
 *
 * Input Parameters:
 *   fds - The fds
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void epoll_default_cb(FAR struct pollfd_s *fds)
{
  FAR epoll_node_t *epn = fds->arg;
  int semcount = 0;

  epn->notified = true;
  if (atomic_read(&fds->revents) != 0)
    {
      nxsem_get_value(&epn->eph->sem, &semcount);
      if (semcount < 1)
        {
          nxsem_post(&epn->eph->sem);
        }

      epoll_notify(epn->eph, POLLIN);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: epoll_create
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

int epoll_create(int size)
{
  if (size <= 0 ||
      size > (SIZE_MAX - sizeof(epoll_head_t)) / sizeof(epoll_node_t))
    {
      set_errno(EINVAL);
      return ERROR;
    }

  return epoll_do_create(size, 0);
}

/****************************************************************************
 * Name: epoll_create1
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

int epoll_create1(int flags)
{
  if ((flags & ~EPOLL_CLOEXEC) != 0)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  return epoll_do_create(CONFIG_FS_NEPOLL_DESCRIPTORS, flags);
}

/****************************************************************************
 * Name: epoll_close
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

void epoll_close(int epfd)
{
  close(epfd);
}

/****************************************************************************
 * Name: epoll_ctl
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

int epoll_ctl(int epfd, int op, int fd, FAR struct epoll_event *ev)
{
  FAR struct list_node *extend;
  FAR struct file *filep = NULL;
  FAR epoll_head_t *eph;
  FAR epoll_node_t *epn;
  int ret;
  int i;

  if (epfd == fd)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  if ((op == EPOLL_CTL_ADD || op == EPOLL_CTL_MOD) && ev == NULL)
    {
      set_errno(EFAULT);
      return ERROR;
    }

  eph = epoll_head_from_fd(epfd, &filep);
  if (eph == NULL)
    {
      return ERROR;
    }

  ret = nxrmutex_lock(&eph->lock);
  if (ret < 0)
    {
      goto err_without_lock;
    }

  switch (op)
    {
      case EPOLL_CTL_ADD:
        finfo("%p CTL ADD: fd=%d ev=%08" PRIx32 "\n", eph, fd, ev->events);

        /* Check repetition */

        list_for_every_entry(&eph->setup, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                ret = -EEXIST;
                goto err;
              }
          }

        list_for_every_entry(&eph->teardown, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                ret = -EEXIST;
                goto err;
              }
          }

        list_for_every_entry(&eph->oneshot, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                ret = -EEXIST;
                goto err;
              }
          }

        if (list_is_empty(&eph->free))
          {
            /* Malloc new epoll node, insert the first list_node to the
             * extend list and insert the remaining epoll nodes to the free
             * list.
             */

            extend = fs_heap_zalloc(sizeof(*extend) +
                                2 * sizeof(epoll_node_t) * eph->size);
            if (extend == NULL)
              {
                ret = -ENOMEM;
                goto err;
              }

            eph->size *= 2;
            list_add_tail(&eph->extend, extend);
            epn = (FAR epoll_node_t *)(extend + 1);
            for (i = 0; i < eph->size; i++)
              {
                list_add_tail(&eph->free, &epn[i].node);
              }
          }

        epn = container_of(list_remove_head(&eph->free), epoll_node_t, node);
        epn->eph         = eph;
        epn->data        = ev->data;
        epn->notified    = false;
        epn->armed       = false;
        epn->pfd.events  = ev->events | POLLALWAYS;
        epn->pfd.fd      = fd;
        epn->pfd.arg     = epn;
        epn->pfd.cb      = epoll_default_cb;
        atomic_set(&epn->pfd.revents, 0);

        ret = file_get(fd, &epn->filep);
        if (ret < 0)
          {
            list_add_tail(&eph->free, &epn->node);
            goto err;
          }

        ret = epoll_arm(epn);
        if (ret < 0)
          {
            file_put(epn->filep);
            list_add_tail(&eph->free, &epn->node);
            goto err;
          }

        list_add_tail(&eph->setup, &epn->node);
        break;

      case EPOLL_CTL_DEL:
        finfo("%p CTL DEL: fd=%d\n", eph, fd);
        list_for_every_entry(&eph->setup, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                epoll_disarm(epn);
                file_put(epn->filep);
                list_delete(&epn->node);
                list_add_tail(&eph->free, &epn->node);
                goto out;
              }
          }

        list_for_every_entry(&eph->teardown, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                epoll_disarm(epn);
                file_put(epn->filep);
                list_delete(&epn->node);
                list_add_tail(&eph->free, &epn->node);
                goto out;
              }
          }

        list_for_every_entry(&eph->oneshot, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                epoll_disarm(epn);
                file_put(epn->filep);
                list_delete(&epn->node);
                list_add_tail(&eph->free, &epn->node);
                goto out;
              }
          }

        /* The file descriptor is not in the set */

        ret = -ENOENT;
        goto err;

      case EPOLL_CTL_MOD:
        finfo("%p CTL MOD: fd=%d ev=%08" PRIx32 "\n", eph, fd, ev->events);
        list_for_every_entry(&eph->setup, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                epn->data = ev->data;

                if (epn->pfd.events != (ev->events | POLLALWAYS))
                  {
                    epoll_disarm(epn);

                    epn->notified    = false;
                    epn->pfd.events  = ev->events | POLLALWAYS;
                    atomic_set(&epn->pfd.revents, 0);

                    ret = epoll_arm(epn);
                    if (ret < 0)
                      {
                        /* Only registered nodes may stay in the setup list:
                         * the next epoll_wait() tries this one again.
                         */

                        list_delete(&epn->node);
                        list_add_tail(&eph->teardown, &epn->node);
                        goto err;
                      }
                  }

                goto out;
              }
          }

        list_for_every_entry(&eph->teardown, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                epn->data = ev->data;

                if (epn->pfd.events != (ev->events | POLLALWAYS))
                  {
                    epoll_disarm(epn);

                    epn->notified    = false;
                    epn->pfd.events  = ev->events | POLLALWAYS;
                    atomic_set(&epn->pfd.revents, 0);

                    ret = epoll_arm(epn);
                    if (ret < 0)
                      {
                        goto err;
                      }

                    list_delete(&epn->node);
                    list_add_tail(&eph->setup, &epn->node);
                  }

                goto out;
              }
          }

        list_for_every_entry(&eph->oneshot, epn, epoll_node_t, node)
          {
            if (epn->pfd.fd == fd)
              {
                epn->notified    = false;
                epn->data        = ev->data;
                epn->pfd.events  = ev->events | POLLALWAYS;
                atomic_set(&epn->pfd.revents, 0);

                ret = epoll_arm(epn);
                if (ret < 0)
                  {
                    goto err;
                  }

                list_delete(&epn->node);
                list_add_tail(&eph->setup, &epn->node);
                goto out;
              }
          }

        /* The file descriptor is not in the set */

        ret = -ENOENT;
        goto err;

      default:
        ret = -EINVAL;
        goto err;
    }

out:
  nxrmutex_unlock(&eph->lock);
  epoll_filep_close(filep);
  return OK;
err:
  nxrmutex_unlock(&eph->lock);
err_without_lock:
  epoll_filep_close(filep);
  set_errno(-ret);
  return ERROR;
}

/****************************************************************************
 * Name: epoll_pwait
 ****************************************************************************/

int epoll_pwait(int epfd, FAR struct epoll_event *evs,
                int maxevents, int timeout, FAR const sigset_t *sigmask)
{
  FAR struct file *filep = NULL;
  FAR epoll_head_t *eph;
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  sigset_t oldsigmask;
  sigset_t tmpsigmask;
  FAR sigset_t *saved = &oldsigmask;
  irqstate_t flags;
#endif
  int ret;

  if (maxevents <= 0)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  if (evs == NULL)
    {
      set_errno(EFAULT);
      return ERROR;
    }

  eph = epoll_head_from_fd(epfd, &filep);
  if (eph == NULL)
    {
      goto out;
    }

retry:
  ret = epoll_setup(eph);
  if (ret < 0)
    {
      goto err;
    }

  /* Set the mask after the setup, as nx_poll() does: the poll methods can
   * take a spinlock of their driver, so they must not run in the critical
   * section.  The section closes the window from the test of the pending
   * signals to the wait.  Without signals, there is no mask to set.  Save
   * the old mask only once: in a system call, the temporary mask stays set
   * after nxsig_waitmask_restore().
   */

#ifndef CONFIG_DISABLE_ALL_SIGNALS
  flags = enter_critical_section();
  if (nxsig_waitmask_set(sigmask, saved))
    {
      ret = -EINTR;
      goto err_with_mask;
    }

  saved = &tmpsigmask;
#endif

  /* Wait the poll ready */

  if (timeout == 0)
    {
      ret = -ETIMEDOUT;
    }
  else if (timeout > 0)
    {
      ret = nxsem_tickwait(&eph->sem, MSEC2TICK(timeout));
    }
  else
    {
      ret = nxsem_wait(&eph->sem);
    }

#ifndef CONFIG_DISABLE_ALL_SIGNALS
  nxsig_waitmask_restore(&oldsigmask);
  leave_critical_section(flags);
#endif

  if (ret < 0 && ret != -ETIMEDOUT)
    {
      goto err;
    }
  else /* ret >= 0 or ret == -ETIMEDOUT */
    {
      int num = epoll_teardown(eph, evs, maxevents);

      if (num == 0 && ret >= 0)
        {
          goto retry;
        }

      ret = num;
    }

  epoll_filep_close(filep);

  return ret;

#ifndef CONFIG_DISABLE_ALL_SIGNALS
err_with_mask:
  nxsig_waitmask_restore(&oldsigmask);
  leave_critical_section(flags);
#endif

err:
  epoll_filep_close(filep);
  set_errno(-ret);
out:
  ferr("epoll wait failed:%d, timeout:%d\n", errno, timeout);
  return ERROR;
}

/****************************************************************************
 * Name: epoll_wait
 *
 * Description:
 *
 * Input Parameters:
 *
 * Returned Value:
 *
 ****************************************************************************/

int epoll_wait(int epfd, FAR struct epoll_event *evs,
               int maxevents, int timeout)
{
  FAR struct file *filep = NULL;
  FAR epoll_head_t *eph;
  int ret;

  if (maxevents <= 0)
    {
      set_errno(EINVAL);
      return ERROR;
    }

  if (evs == NULL)
    {
      set_errno(EFAULT);
      return ERROR;
    }

  eph = epoll_head_from_fd(epfd, &filep);
  if (eph == NULL)
    {
      goto out;
    }

retry:
  ret = epoll_setup(eph);
  if (ret < 0)
    {
      goto err;
    }

  /* Wait the poll ready */

  if (timeout == 0)
    {
      ret = -ETIMEDOUT;
    }
  else if (timeout > 0)
    {
      ret = nxsem_tickwait(&eph->sem, MSEC2TICK(timeout));
    }
  else
    {
      ret = nxsem_wait(&eph->sem);
    }

  if (ret < 0 && ret != -ETIMEDOUT)
    {
      goto err;
    }
  else /* ret >= 0 or ret == -ETIMEDOUT */
    {
      int num = epoll_teardown(eph, evs, maxevents);

      if (num == 0 && ret >= 0)
        {
          goto retry;
        }

      ret = num;
    }

  epoll_filep_close(filep);

  return ret;

err:
  epoll_filep_close(filep);
  set_errno(-ret);
out:
  ferr("epoll wait failed:%d, timeout:%d\n", errno, timeout);
  return ERROR;
}
