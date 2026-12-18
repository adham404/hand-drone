#pragma once
#include <stdio.h>

extern int g_checks, g_failures;
#define CHECK(cond, what)                                   \
  do {                                                      \
    g_checks++;                                             \
    if (cond) printf("  ok    %s\n", what);                 \
    else { printf("  FAIL  %s  (%s:%d)\n", what, __FILE__, __LINE__); g_failures++; } \
  } while (0)
#define NEAR(a, b, tol) ((a) - (b) <= (tol) && (b) - (a) <= (tol))
