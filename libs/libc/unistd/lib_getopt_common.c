/****************************************************************************
 * libs/libc/unistd/lib_getopt_common.c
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

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "unistd.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* getopt_long_option() lives in lib_getopt_long.c and is declared weak here
 * so the linker can drop lib_getopt_long.o - and with it the entire
 * long-option implementation - when an application references only getopt().
 * Applications that use getopt_long()/getopt_long_only() pull in
 * lib_getopt_long.o, providing the strong definition.  When weak functions
 * are unavailable weak_function expands to nothing, the reference becomes a
 * normal extern, and lib_getopt_long.o is pulled in unconditionally.
 */

int weak_function getopt_long_option(FAR struct getopt_s *go,
                                     FAR char * const argv[],
                                     FAR const struct option *longopts,
                                     FAR int *longindex, int noarg_ret);

/****************************************************************************
 * Name: getopt_next_char
 *
 * Description:
 *   Go to the next character of the argument.  After the last one, optind
 *   is the index of the next argument, and optptr stays at the end of this
 *   argument.  Only here can optptr be not NULL when getopt() returns an
 *   option, so remember the position for the next call.
 *
 ****************************************************************************/

static void getopt_next_char(FAR struct getopt_s *go)
{
  go->go_optptr++;
  go->go_bended = *go->go_optptr == '\0';
  if (go->go_bended)
    {
      go->go_optind++;
    }

  go->go_lastind = go->go_optind;
}

/****************************************************************************
 * Name: getopt_is_same_argv
 *
 * Description:
 *   Check if optptr is where the last call left it in this argv.  A program
 *   can end its loop before getopt() has returned -1, and then optptr can
 *   point to the arguments of another argv, which do not exist anymore.  So
 *   it must not be read before this check.
 *
 *   This cannot find out all of these cases: the new arguments can be in
 *   the same place of the memory, and have the same length.
 *
 ****************************************************************************/

static bool getopt_is_same_argv(FAR struct getopt_s *go, int argc,
                                FAR char * const argv[])
{
  int ndx = go->go_bended ? go->go_optind - 1 : go->go_optind;
  FAR const char *end;

  if (ndx < 1 || ndx >= argc || argv[ndx] == NULL)
    {
      return false;
    }

  end = argv[ndx] + strlen(argv[ndx]);
  return go->go_bended ? go->go_optptr == end :
                         go->go_optptr > argv[ndx] && go->go_optptr < end;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: getopt_print_error
 *
 * Description:
 *   Print a message about a wrong option on stderr, unless opterr is 0 or
 *   optstring starts with ':'.
 *
 * Input Parameters:
 *   go        - The getopt() variables
 *   argv      - The arguments, argv[0] is the name of the program
 *   noarg_ret - ':' if optstring starts with ':'
 *   msg       - What is wrong
 *   opt       - The option
 *   len       - The length of the option, or -1 for the complete string
 *
 ****************************************************************************/

void getopt_print_error(FAR struct getopt_s *go, FAR char * const argv[],
                        int noarg_ret, FAR const char *msg,
                        FAR const char *opt, int len)
{
  if (go->go_opterr != 0 && noarg_ret != ':')
    {
      dprintf(STDERR_FILENO, "%s: %s -- %.*s\n", argv[0], msg, len, opt);
    }
}

/****************************************************************************
 * Name: getopt_common
 *
 * Description:
 *
 *   getopt_common() is the common, internal implementation of getopt(),
 *   getopt_long(), and getopt_long_only().
 *
 *   getopt() parses command-line arguments.  Its arguments argc and argv
 *   are the argument count and array as passed to the main() function on
 *   program invocation.  An element of argv that starts with '-' is an
 *   option element. The characters of this element (aside from the initial
 *   '-') are option characters. If getopt() is called repeatedly, it
 *   returns successively each of the option characters from each of the
 *   option elements.
 *
 *   If getopt() finds another option character, it returns that character,
 *   updating the external variable optind and a static variable nextchar so
 *   that the next call to getopt() can resume the scan with the following
 *   option character or argv-element.
 *
 *   If there are no more option characters, getopt() returns -1. Then optind
 *   is the index in argv of the first argv-element that is not an option.
 *
 *   The 'optstring' argument is a string containing the legitimate option
 *   characters. If such a character is followed by a colon, this indicates
 *   that the option requires an argument.  If an argument is required for an
 *   option so getopt() places a pointer to the following text in the same
 *   argv-element, or the text of the following argv-element, in optarg.
 *
 *   The getopt_long() function works like getopt() except that it also
 *   accepts long options, started with two dashes. (If the program accepts
 *   only long options, then optstring should be specified as an empty
 *   string (""), not NULL.) Long option names may be abbreviated if the
 *   abbreviation is unique or is an exact match for some defined option
 *
 *   getopt_long_only() is like getopt_long(), but '-' as well as "--" can
 *   indicate a long option. If an option that starts with '-' (not "--")
 *   doesn't match a long option, but does match a short option, it is
 *   parsed as a short option instead.
 *
 *   NOTES:
 *   1. getopt() prints a message on stderr for an unknown option or a
 *      missing argument, unless opterr is 0 or optstring starts with ':'
 *      (after a leading '+').
 *   2. getopt is NOT threadsafe!
 *   3. This version of getopt() does not reset global variables until
 *      -1 is returned.  As a result, your command line parsing loops
 *      must call getopt() repeatedly and continue to parse if other
 *      errors are returned ('?' or ':') until getopt() finally returns -1.
 *     (You can also set optind to -1 to force a reset).
 *   4. Standard getopt() permutes the contents of argv as it scans, so that
 *      eventually all the nonoptions are at the end.  This implementation
 *      does not do this: it stops at the first nonoption, as other
 *      implementations do when optstring starts with '+'.  A '+' at the
 *      start of optstring is accepted and has no other effect.
 *
 * Returned Value:
 *   If an option was successfully found, then getopt() returns the option
 *   character. If all command-line options have been parsed, then getopt()
 *   returns -1.  If getopt() encounters an option character that was not
 *   in optstring, then '?' is returned. If getopt() encounters an option
 *   with a missing argument, then the return value depends on the first
 *   character in optstring (after a leading '+'): if it is ':', then ':' is
 *   returned; otherwise '?' is returned.
 *
 ****************************************************************************/

int getopt_common(int argc, FAR char * const argv[],
                  FAR const char *optstring,
                  FAR const struct option *longopts,
                  FAR int *longindex,
                  enum getopt_mode_e mode)
{
  int ret;

  /* Get thread-specific getopt() variables */

  FAR struct getopt_s *go = getoptvars();

  if (go == NULL)
    {
      return '?';
    }

  /* Verify input parameters. */

  if (argv != NULL && argc > 0)
    {
      FAR char *optchar;
      int noarg_ret = '?';

      /* A leading '+' asks to stop at the first nonoption.  This is always
       * the case here.
       */

      if (optstring != NULL && *optstring == '+')
        {
          optstring++;
        }

      if (optstring != NULL && *optstring == ':')
        {
          noarg_ret = ':';
          optstring++;
        }

      /* The initial value of optind is 1.  If getopt() is called again in
       * the program, optind must be reset to some value <= 1.
       *
       * If the program has set optind to something else, continue at the
       * beginning of this argument.
       */

      if (go->go_binitialized && go->go_optind != go->go_lastind)
        {
          go->go_optptr = NULL;
        }

      if (go->go_optind < 1 || !go->go_binitialized ||
          (go->go_optptr != NULL && !getopt_is_same_argv(go, argc, argv)))
        {
          go->go_optarg       = NULL;
          go->go_optind       = 1;     /* Skip over the program name */
          go->go_optopt       = '?';
          go->go_optptr       = NULL;  /* Start at the beginning of the first argument */
          go->go_binitialized = true;  /* Now we are initialized */
        }

      /* Are we resuming in the middle, or at the end of a string of
       * arguments? optptr == NULL means that we are started at the
       * beginning of argv[optind]; *optptr == \0 means the same after the
       * end of another argument.
       */

      while (!go->go_optptr || !*go->go_optptr)
        {
          /* We need to start at the beginning of the next argv.  Check for
           * the end of the argument list.
           */

          go->go_optptr = go->go_optind < argc ? argv[go->go_optind] : NULL;
          if (!go->go_optptr)
            {
              /* There are no more arguments, we are finished */

              go->go_binitialized = false;
              return ERROR;
            }

          /* We are starting at the beginning of argv[optind].  In this case,
           * the first character must be '-'
           */

          if (*go->go_optptr != '-' || go->go_optptr[1] == '\0')
            {
              /* The argument does not start with '-' or it is "-" (an
               * operand), we are finished
               */

              go->go_binitialized = false;
              return ERROR;
            }

          /* "--" ends the options: skip over it and stop */

          if (strcmp(go->go_optptr, "--") == 0)
            {
              go->go_optind++;
              go->go_binitialized = false;
              return ERROR;
            }

          /* Skip over the '-' */

          go->go_optptr++;
        }

      /* Handle the case of "-:" */

      if (*go->go_optptr == ':')
        {
          getopt_print_error(go, argv, noarg_ret, "unknown option",
                             go->go_optptr, 1);
          go->go_optopt = ':';
          getopt_next_char(go);
          return '?';
        }

      /* go->go_optptr now points at the next option and it is not something
       * crazy.  Possibilities:
       *
       *  FORM              APPLICABILITY
       *  -o                getopt(), getopt_long_only()
       *  -o reqarg         getopt(), getopt_long_only()
       *  -o optarg         getopt_long_only()
       *  -option           getopt_long_only()
       *  -option reqarg    getopt_long_only()
       *  -option optarg    getopt_long_only()
       *  --option          getopt_long(), getopt_long_only()
       *  --option reqarg   getopt_long(), getopt_long_only()
       *  --option optarg   getopt_long(), getopt_long_only()
       *
       * Where:
       *  o      - Some short option
       *  option - Some long option
       *  reqarg - A required argument
       *  optarg - An optional argument
       */

      /* Check for --option forms or -option forms */

      if (GETOPT_HAVE_LONG(mode))
        {
          /* Handle -option and --option forms. */

          if (*go->go_optptr == '-')
            {
              /* Skip over the second '-' */

              go->go_optptr++;

              /* And parse the long option */

              ret = getopt_long_option(go, argv, longopts, longindex,
                                       noarg_ret);
              if (ret == '?' && go->go_optptr != NULL)
                {
                  /* Skip over the unrecognized long option. */

                  getopt_print_error(go, argv, noarg_ret, "unknown option",
                                     go->go_optptr, -1);
                  go->go_optind++;
                  go->go_optptr = NULL;
                }

              return ret;
            }

          /* The -option form is only valid in getop_long_only() mode and
           * must be distinguished from the -o case forms.
           */

          else if (GETOPT_HAVE_LONGONLY(mode))
            {
              /* If an option starting with '-' does not match a long option,
               * fall through to the short option logic if its first
               * character matches a valid short option in optstring.
               */

              ret = getopt_long_option(go, argv, longopts, longindex,
                                       noarg_ret);
              if (ret != '?' || go->go_optptr == NULL)
                {
                  /* Return success, missing-argument error, or ERROR */

                  return ret;
                }
              else if (optstring == NULL ||
                       strchr(optstring, *go->go_optptr) == NULL)
                {
                  /* Skip over the unrecognized long option. */

                  getopt_print_error(go, argv, noarg_ret, "unknown option",
                                     go->go_optptr, -1);
                  go->go_optind++;
                  go->go_optptr = NULL;
                  return ret;
                }
            }
        }

      /* Check if the option is in the list of valid short options.
       * In long option modes, opstring may be NULL. However, that is
       * an error in any case here because we have not found any
       * long options.
       */

      if (optstring == NULL)
        {
          /* Not an error with getopt_long() */

          if (GETOPT_HAVE_LONG(mode))
            {
              /* Return '?'.  optptr is reset to the next argv entry,
               * discarding everything else that follows in the argv string
               * (which could be another single character command).
               */

              DEBUGASSERT(go->go_optptr != NULL);

              getopt_print_error(go, argv, noarg_ret, "unknown option",
                                 go->go_optptr, 1);
              go->go_optopt = *go->go_optptr;
              go->go_optptr = NULL;
              go->go_optind++;
              return '?';
            }
          else
            {
              /* Restore the initial, uninitialized state, and return an
               * error.
               */

              go->go_binitialized = false;
              return ERROR;
            }
        }

      /* Check if the option appears in 'optstring' */

      DEBUGASSERT(go->go_optptr != NULL);

      optchar = strchr(optstring, *go->go_optptr);
      if (!optchar)
        {
          /* No this character is not in the list of valid options */

          getopt_print_error(go, argv, noarg_ret, "unknown option",
                             go->go_optptr, 1);
          go->go_optopt = *go->go_optptr;
          getopt_next_char(go);
          return '?';
        }

      /* Yes, the character is in the list of valid options.  Does it have a
       * required argument?
       */

      if (optchar[1] != ':')
        {
          /* No, no arguments. Just return the character that we found */

          getopt_next_char(go);
          return *optchar;
        }

      /* Yes, it may have an argument.  Is the argument immediately after
       * the command in this same argument?
       */

      if (go->go_optptr[1] != '\0')
        {
          /* Yes, return a pointer into the current argument */

          go->go_optarg = &go->go_optptr[1];
          go->go_optind++;
          go->go_optptr = NULL;
          return *optchar;
        }

      /* No.. is there an argument in the next value of argv[] ?
       * For optional arguments (two colons), do not consume a following
       * argument that begins with '-'.  For required arguments (one colon),
       * POSIX requires consuming the next argv element even if it starts
       * with '-' (e.g., negative numbers or "-").
       */

      if (argv[go->go_optind + 1] != NULL &&
          (optchar[2] != ':' || *argv[go->go_optind + 1] != '-'))
        {
          /* Yes.. return that */

          go->go_optarg = argv[go->go_optind + 1];
          go->go_optind += 2;
          go->go_optptr = NULL;
          return *optchar;
        }

      /* No argument was supplied */

      go->go_optptr = NULL;
      go->go_optarg = NULL;
      go->go_optopt = *optchar;
      go->go_optind++;

      /* Two colons means that the argument is optional. */

      if (optchar[2] == ':')
        {
          return *optchar;
        }

      getopt_print_error(go, argv, noarg_ret,
                         "option requires an argument", optchar, 1);
      return noarg_ret;
    }

  /* Restore the initial, uninitialized state, and return an error. */

  go->go_binitialized = false;
  return ERROR;
}
