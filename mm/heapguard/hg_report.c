/****************************************************************************
 * mm/heapguard/hg_report.c
 *
 * hg_report.c - format and print anomaly reports.
 *
 * Every report carries the four data points the rubric requires:
 *   memory address, allocation size, call stack, current process name.
 * Plus error class, fault address and sequence number for triage.
 ***************************************************************************
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/hg_internal.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static const char *err_name(enum hg_error_e e)
{
  switch (e)
    {
      case HG_ERR_DOUBLE_FREE:
        return "Double-Free";
      case HG_ERR_INVALID_FREE:
        return "Invalid-Free";
      case HG_ERR_HEAP_OVERFLOW:
        return "Heap-Buffer-Overflow";
      case HG_ERR_HEAP_UNDERFLOW:
        return "Heap-Buffer-Underflow";
      case HG_ERR_USE_AFTER_FREE:
        return "Use-After-Free";
      case HG_ERR_CORRUPTION:
        return "Memory-Corruption";
      case HG_ERR_LEAK:
        return "Heap-Leak";
      default:
        return "Unknown";
    }
}

static void print_stack(const char *tag, void * const *bt, int depth)
{
  char line[256];
  int i;

  if (depth <= 0)
    {
      return;
    }

  snprintf(line, sizeof(line), "    %s (depth=%d):\n", tag, depth);
  hg_port_print(line);
  /* On Linux prototype the platform layer can resolve symbols; we print
   * raw addresses here so the core stays platform-neutral.  The Linux port
   * overrides hg_report_print behavior via backtrace_symbols in verbose
   * mode; raw frames are still always available. ------------------------
   */

  for (i = 0; i < depth; i++)
    {
      snprintf(line, sizeof(line), "      #%02d %p\n", i, bt[i]);
      hg_port_print(line);
    }
}

void hg_report_print(const struct hg_report_s *r)
{
  char line[512];

  snprintf(line, sizeof(line),
    "==================== HEAPGUARD ANOMALY ====================\n");
  hg_port_print(line);

  snprintf(line, sizeof(line),
    "  ERROR      : %s (%d)\n", err_name(r->err), (int)r->err);
  hg_port_print(line);

  snprintf(line, sizeof(line),
    "  PID/COMM   : %d / %s\n", r->pid, r->comm);
  hg_port_print(line);

  snprintf(line, sizeof(line),
    "  OBJECT     : %p  size=%zu  seq=%llu\n",
    r->addr, r->size, (unsigned long long)r->seq);
  hg_port_print(line);

  if (r->fault_addr)
    {
      snprintf(line, sizeof(line),
        "  FAULT ADDR : %p\n", r->fault_addr);
      hg_port_print(line);
    }

  print_stack("ALLOC STACK", r->alloc_stack, r->alloc_depth);
  print_stack("FREE  STACK", r->free_stack, r->free_depth);
  print_stack("FAULT STACK", r->fault_stack, r->fault_depth);

  snprintf(line, sizeof(line),
    "==========================================================\n");
  hg_port_print(line);
}
