==================================================
``inetnetof`` - inet_netof() and inet_lnaof() test
==================================================

``CONFIG_TESTING_INETNETOF=y``

Tests ``inet_netof()``, ``inet_lnaof()`` and ``inet_makeaddr()``.  For each
address in a table of class A, B and C addresses (and class D and E
addresses, which are split like class C), the test checks the network number
and the host part against the values that glibc gives, then joins them again
with ``inet_makeaddr()`` and checks that the same address comes back.

Usage::

    inetnetof

Each case prints ``PASS`` or ``FAIL``.  The test ends with the number of
errors and returns ``EXIT_FAILURE`` if there is any::

    nsh> inetnetof
    PASS: 0.0.0.0: net 0x0 host 0x0
    PASS: 10.1.2.3: net 0xa host 0x10203
    ...
    PASS: inet_makeaddr(0x7f000000, 1)
    inetnetof: 0 errors
