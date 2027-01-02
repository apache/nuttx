/****************************************************************************
 * mm/heapguard/heapguard_test.c
 *
 * heapguard_test.c - NSH command 'heap_test' for on-target verification.
 *
 * Registered when CONFIG_HEAPGUARD_NSH=y.  Usage from nsh>:
 *   heap_test             run UAF/overflow/double-free scenarios + leak scan
 *   heap_test leak        only run the leak scenario
 *
 * Expected: each anomaly prints a HEAPGUARD ANOMALY block with address,
 * size, call stack and task name; the leak scan prints a HEAPGUARD
 * LEAK WARNING.
 ***************************************************************************
 */

/****************************************************************************
 * Included Files
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_HEAPGUARD_NSH

#include <nuttx/debug.h>
#include <nuttx/mm/mm.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/heapguard.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void cmd_heap_test(int argc, char **argv)
{
  const char *mode = argc > 1 ? argv[1] : "all";
  int i;

  minfo("===== heapguard on-target test =====\n");
  minfo("task: %s\n", "");   /* report itself prints pid/comm */

  if (strcmp(mode, "leak") == 0)
    {
      /* leak scenario: allocate and retain from one site
       */

      void *hold[24];

      for (i = 0; i < 24; i++)
        {
          hold[i] = malloc(256);
          memset(hold[i], i & 0xff, 256);
        }

      minfo("-- leak scan (24 x 256B retained) --\n");
      hg_leak_scan(1);
      for (i = 0; i < 24; i++)
        {
          free(hold[i]);
        }

      return;
    }

  /* T1: double free ------------------------------------------------------ */

  minfo("-- T1 double free (expect anomaly) --\n");
  {
    void *p = malloc(32);

    memset(p, 0x5a, 32);
    free(p);
    free(p);
  }

  /* T2: heap overflow (software canary, reported on free) ---------------- */

  minfo("-- T2 heap overflow (expect anomaly) --\n");
  {
    unsigned char *p = (unsigned char *)malloc(16);

    memset(p, 0xaa, 16);
    p[16] = 0xbb;
    free(p);
  }

  /* T3: use-after-free (reuse of poisoned quarantined block)
   */

  minfo("-- T3 use-after-free (expect anomaly on reuse) --\n");
  {
    void *p = malloc(64);

    memset(p, 1, 64);
    free(p);
    hg_alloc(64);             /* reuse triggers poison check in debug builds */
  }

  /* T4: clean cycle (expect NO anomaly) ---------------------------------- */

  minfo("-- T4 clean cycle (expect no anomaly) --\n");
  {
    void *p = malloc(48);

    memset(p, 2, 48);
    free(p);
  }

  minfo("-- final leak scan --\n");
  hg_leak_scan(1);

  minfo("===== done; errors so far: %llu =====\n",
         (unsigned long long)hg_error_count());
}

int heapguard_test_register(void)
{
  /* NuttX NSH command registration; adapt macro name to your NuttX version:
   *   nsh_registercmd("heap_test", cmd_heap_test);
   * or add to nsh_romfsetc via CONFIG_NSH_BUILTIN_APPS + apps builtin list.
   */

  return 0;
}

#endif /* CONFIG_HEAPGUARD_NSH */
