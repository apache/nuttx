/****************************************************************************
 * arch/sim/src/sim/sim_head.c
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

#include <stdio.h>
#include <stdlib.h>
#include <setjmp.h>
#include <syslog.h>
#include <assert.h>
#include <string.h>

#include <nuttx/init.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/symtab.h>
#include <nuttx/rptun/rptun.h>

#include "sim_internal.h"
#ifdef CONFIG_SIM_HCISOCKET
#  include "sim_hosthcisocket.h"
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

int g_argc;
char **g_argv;

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_ALLSYMS
extern struct symtab_s g_allsyms[];
extern int             g_nallsyms;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: allsyms_relocate
 *
 * Description:
 *   Simple relocate to redirect the address from symbol table.
 *
 ****************************************************************************/

#ifdef CONFIG_ALLSYMS
static void allsyms_relocate(void)
{
  uintptr_t offset;
  int       i;

  for (i = 0; i < g_nallsyms; i++)
    {
      if (strcmp("allsyms_relocate", g_allsyms[i].sym_name) == 0)
        {
          offset = (uintptr_t)allsyms_relocate -
                   (uintptr_t)g_allsyms[i].sym_value;
          for (i = 0; i < g_nallsyms; i++)
            {
              g_allsyms[i].sym_value =
                (void *)((uintptr_t)g_allsyms[i].sym_value + offset);
            }
          break;
        }
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: sim_main
 *
 * Description:
 *   This is the main entry point into the simulation.
 *
 ****************************************************************************/

int sim_main(int argc, char **argv, char **envp)
{
#ifdef CONFIG_SIM_BSIM_TIME
  const char *bsim_sim_id = CONFIG_SIM_BSIM_SIM_ID;
  const char *bsim_phy_id = CONFIG_SIM_BSIM_PHY_ID;
  unsigned int bsim_dev_nbr = CONFIG_SIM_BSIM_DEVICE_NBR;
#endif
  int i;

  g_argc = argc;
  g_argv = argv;

  /* Parse simulator-specific options before handing control to NuttX.
   * --sim-rt-ratio=<percent>  Set simulated-to-real time ratio in percent
   *   (default 100).  Values > 100 speed up simulated time; < 100 slow down.
   * --sim-bsim-sid=<id>  Override the BabbleSim simulation ID.
   * --sim-bsim-pid=<id>  Override the BabbleSim PHY ID.
   * --sim-bsim-dev=<n>   Override the BabbleSim device number.
   */

  for (i = 1; i < argc; i++)
    {
      if (strncmp(argv[i], "--sim-rt-ratio=", 15) == 0)
        {
          host_set_timeratio(atoi(argv[i] + 15));
        }
#ifdef CONFIG_SIM_HCISOCKET
      else if (strncmp(argv[i], "--bt-dev=", 9) == 0)
        {
          if (host_bthcisock_configure(argv[i] + 9) < 0)
            {
              host_printf("invalid --bt-dev target: %s\n", argv[i] + 9);
              return EXIT_FAILURE;
            }
        }
#endif
#ifdef CONFIG_SIM_BSIM_TIME
      else if (strncmp(argv[i], "--sim-bsim-sid=", 15) == 0)
        {
          bsim_sim_id = argv[i] + 15;
        }
      else if (strncmp(argv[i], "--sim-bsim-pid=", 15) == 0)
        {
          bsim_phy_id = argv[i] + 15;
        }
      else if (strncmp(argv[i], "--sim-bsim-dev=", 15) == 0)
        {
          bsim_dev_nbr = atoi(argv[i] + 15);
        }
#endif
    }

#ifdef CONFIG_SIM_BSIM_TIME
  if (host_bsimtime_init(bsim_sim_id, bsim_phy_id, bsim_dev_nbr) < 0)
    {
      return EXIT_FAILURE;
    }
#endif

#ifdef CONFIG_ALLSYMS
  allsyms_relocate();
#endif

  /* Start NuttX */

#ifdef CONFIG_SMP
  /* Start the CPU0 emulation.  This should not return. */

  host_cpu0_start();
#endif
  /* Start the NuttX emulation.  This should not return. */

  nx_start();

  return EXIT_FAILURE;
}

/****************************************************************************
 * Name: board_power_off
 *
 * Description:
 *   Power off the board.  This function may or may not be supported by a
 *   particular board architecture.
 *
 * Input Parameters:
 *   status - Status information provided with the power off event.
 *
 * Returned Value:
 *   If this function returns, then it was not possible to power-off the
 *   board due to some constraints.  The return value int this case is a
 *   board-specific reason for the failure to shutdown.
 *
 ****************************************************************************/

#ifdef CONFIG_BOARDCTL_POWEROFF
int board_power_off(int status)
{
#ifdef CONFIG_RPTUN
  rptun_poweroff(NULL);
#endif

  sim_uartuninit();

  /* Abort simulator */

  host_abort(status);

  /* Does not really return */

  return 0;
}
#endif

#ifdef CONFIG_BOARDCTL_RESET
int board_reset(int status)
{
  /* Reset simulator */

  host_reset(status);
  return 0;
}
#endif
